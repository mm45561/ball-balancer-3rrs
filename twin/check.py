"""Checks of the twin (no window):  ~/mujoco_env/bin/python check.py
1) kinematics.py against the MuJoCo closed chain  2) hollow-ball roll test  3) CAD ball joints stay together when tilted"""
import math
import numpy as np, mujoco
import twin_model as T, kinematics as K, cad_visuals as C

ARMS = {ch: dict(x=u[0], y=u[1], direction=1) for ch, u in T.ARMS.items()}


def bid(m, n):
    return mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, n)


def settle(m, d, roll, pitch, seconds=1.5):
    ang = K.arm_angles(T.GEOM, ARMS, roll, pitch)
    for i, ch in enumerate(T.ARMS):
        d.ctrl[i] = math.radians(ang[ch] - T.GEOM["home_arm_deg"])
    for _ in range(int(seconds / m.opt.timestep)):
        mujoco.mj_step(m, d)


def kinematics_and_joints():
    m = mujoco.MjModel.from_xml_string(T.build_xml((0, 0)))
    m.opt.gravity[:] = 0                      # pure geometry: no sag of the soft servos and joints
    worst = gap = tilt = 0.0
    for roll in (-8, -4, 0, 4, 8):
        for pitch in (-8, -4, 0, 4, 8):
            d = mujoco.MjData(m)
            d.qpos[m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "ball_free")] + 2] = 1.0
            settle(m, d, roll, pitch)
            n = d.xmat[bid(m, "plate")].reshape(3, 3)[:, 2]
            r_, p_ = math.degrees(math.atan(-n[0] / n[2])), math.degrees(math.atan(-n[1] / n[2]))
            tilt = max(tilt, abs(r_), abs(p_))
            ang = K.arm_angles(T.GEOM, ARMS, r_, p_)
            for ch in T.ARMS:
                q = d.qpos[m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, f"servo{ch}")]]
                worst = max(worst, abs(T.GEOM["home_arm_deg"] + math.degrees(q) - ang[ch]))
            # CAD joint: ball of the link mesh against the socket of the ring mesh (both from the placed geoms)
            for L in C.cad_legs():
                link = f"link{L['ch']}"
                ball = _mesh_point(m, d, link, "Link1_Ball", (0, 74, 0))
                a = math.radians(-120 * L["k"])      # ring part axes: socket k sits at -120 k deg
                sock = _mesh_point(m, d, "plate", "Plate_Ring", (71.39 * math.cos(a), -20, 71.39 * math.sin(a)))
                gap = max(gap, np.linalg.norm(ball - sock) * 1000)
    return worst, gap, tilt


def _mesh_point(m, d, body, part, local_mm):
    """World position of a point given in PART coordinates, through the placed visual mesh geom."""
    mid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_MESH, part)
    b = bid(m, body)
    g = next(i for i in range(m.ngeom) if m.geom_bodyid[i] == b and m.geom_type[i] == mujoco.mjtGeom.mjGEOM_MESH
             and m.geom_dataid[i] == mid)
    raw = (np.array(local_mm, float) + C.SHIFT[part]) * 1e-3     # point in STL coordinates
    Rm = np.zeros(9); mujoco.mju_quat2Mat(Rm, m.mesh_quat[mid])  # MuJoCo re-centres meshes: undo it
    inner = Rm.reshape(3, 3).T @ (raw - m.mesh_pos[mid])
    return d.geom_xpos[g] + d.geom_xmat[g].reshape(3, 3) @ inner


def roll_test(theta=3.0):
    m = mujoco.MjModel.from_xml_string(T.build_xml((-20, 0), dict(ball_friction=(0.6, 0.002, 1e-7)), theta, 0.0))
    d = mujoco.MjData(m)
    bq = m.jnt_dofadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "ball_free")]
    rows = []
    for _ in range(int(0.45 / m.opt.timestep)):
        mujoco.mj_step(m, d)
        if d.time >= 0.15:
            n = d.xmat[bid(m, "plate")].reshape(3, 3)[:, 2]
            g = m.opt.gravity
            along = g - (g @ n) * n
            rows.append((d.time, d.qvel[bq:bq + 3] @ (along / np.linalg.norm(along)), np.linalg.norm(along)))
    t, v, gt = np.array(rows).T
    return np.polyfit(t, v, 1)[0] / (0.6 * gt.mean())


if __name__ == "__main__":
    worst, gap, tilt = kinematics_and_joints()
    print(f"largest plate tilt reached: {tilt:.2f} deg")
    print(f"kinematics.py vs MuJoCo, 25 poses, roll/pitch -8..+8 deg: worst {worst:.4f} deg  (limit 0.01)")
    print(f"hollow-ball roll test: {roll_test():.3f} of (3/5) g sin(theta)")
    print(f"CAD ball joints (mesh ball to mesh socket), same poses: worst {gap:.3f} mm")
    print("PASS" if worst < 0.01 and gap < 0.2 else "FAIL")
