"""CAD look for the twin: VISUAL geoms only (contype=0, conaffinity=0, mass=0). Physics is not touched.

Placement of every part follows Assembly/build_assembly2.py of the SolidWorks design (CAD frame, mm).
CAD frame -> twin frame:  turn CAD_YAW_DEG about +z, then raise by 9.79 mm (the CAD shaft axes are at z = -9.79).
The exported STL files were shifted by SolidWorks into positive space, in part axes; SHIFT undoes that shift.

Groups (keys 0-5 in the viewer window): 2 = your printed parts, 1 = stand-ins for parts with no STL,
4 = the old simple shapes (hidden, still there, they carry the same mass as before).
"""
import math, os
import xml.etree.ElementTree as ET
import numpy as np
import mujoco

HERE = os.path.dirname(os.path.abspath(__file__))
MESH_DIR = os.path.join(HERE, "meshes")

CAD_YAW_DEG = 180.0      # 60, 180 or 300 all put the CAD legs on ch4/ch5/ch6; change if the base looks turned
SHAFT_Z_CAD = -9.79
R_B, L1, L2, R_P, H_HOME, BALL_DROP = 40.0, 45.0, 74.0, 71.39, 91.0, 20.0

# STL coordinates = part coordinates + SHIFT (mm)
SHIFT = {
    "Base": (80, 80, 25.9), "Middle_Plate": (80, 80, 0), "Bottom_Plate": (80, 80, 0),
    "Camera_Mount": (22.5, 22.5, 0), "Camera_Holder": (12.75, 16.75, 7.0),   # holder height: inferred (under the PCB)
    "Barrel_Jack_Cover": (8, 7.75, 5),
    "Link1_Ball": (7.5, 7.5, 5.5), "Link2": (10, 10, 0),
    "Plate_Ring": (64, 20, 79.825), "Socket_Cap": (18, 6.7214, 18),
}
STATIC = {"Base": (0, 0, 5.2052), "Middle_Plate": (0, 0, -27.795), "Bottom_Plate": (0, 0, -55.795),
          "Camera_Mount": (0, 0, 5.2052), "Camera_Holder": (0, 0, 5.2052),
          "Barrel_Jack_Cover": (-68.7, 4.75, -42.295)}
COLOR = {"Base": "0.16 0.17 0.19 1", "Middle_Plate": "0.16 0.17 0.19 1", "Bottom_Plate": "0.16 0.17 0.19 1",
         "Camera_Mount": "0.85 0.45 0.1 1", "Camera_Holder": "0.85 0.45 0.1 1", "Barrel_Jack_Cover": "0.85 0.45 0.1 1",
         "Link1_Ball": "0.9 0.9 0.88 1", "Link2": "0.85 0.45 0.1 1",
         "Plate_Ring": "0.2 0.21 0.24 1", "Socket_Cap": "0.85 0.45 0.1 1"}
# optional: put SolidWorks exports of the purchased parts in meshes/purchased/ (mm, NOT moved to positive space)
PURCHASED_STATIC = ("PCA9685_Board", "Raspberry_Pi", "Barrel_Jack", "Base_Fasteners", "Electronics_Fasteners",
                    "Stack_Hardware")
PURCHASED_ARM = ("Servo_Horn_25T", "Arm_Hardware", "Bearing_MR104ZZ")

Z = np.array([0.0, 0.0, 1.0])


def cad_legs():
    """The three legs exactly as build_assembly2.py computes them (CAD frame, mm), with the twin channel of each."""
    a = math.radians(CAD_YAW_DEG)
    out = []
    for k, phi in enumerate((90.0, 210.0, 330.0)):
        f = math.radians(phi)
        u = np.array([math.cos(f), math.sin(f), 0.0]); T = np.array([-math.sin(f), math.cos(f), 0.0])
        S = R_B * u + SHAFT_Z_CAD * Z; P = R_P * u + (H_HOME + SHAFT_Z_CAD) * Z
        rho, z = R_P - R_B, H_HOME
        K = (rho ** 2 + z ** 2 + L1 ** 2 - L2 ** 2) / (2 * L1)
        t = math.atan2(z, rho) - math.acos(K / math.hypot(rho, z))
        arm = math.cos(t) * u + math.sin(t) * Z; pin = S + L1 * arm
        ang = math.degrees(math.atan2(u[1], u[0]) + a) % 360
        ch = {270: 4, 150: 5, 30: 6}[int(round(ang)) % 360]
        out.append(dict(k=k, ch=ch, phi=phi, u=u, T=T, S=S, P=P, t=t, arm=arm, pin=pin, l=(P - pin) / np.linalg.norm(P - pin)))
    return out


def _frame(X, Y, Zz):
    return np.column_stack([X, Y, Zz])


def instances():
    """[(part, body, rotation part->CAD, origin CAD mm)] for every printed part."""
    I = np.eye(3)
    out = [(n, "world", I, np.array(o, float)) for n, o in STATIC.items()]
    legs = cad_legs()
    for L in legs:
        X = L["arm"]; Zl = -L["T"]
        out.append(("Link2", f"arm{L['ch']}", _frame(X, np.cross(Zl, X), Zl), L["S"] - 2.0 * L["T"]))
        Y = L["l"]
        out.append(("Link1_Ball", f"link{L['ch']}", _frame(np.cross(Y, Zl), Y, Zl), L["pin"]))
        X = -L["T"]
        out.append(("Socket_Cap", "plate", _frame(X, Z, np.cross(X, Z)), L["P"]))
    u = legs[0]["u"]
    out.append(("Plate_Ring", "plate", _frame(u, Z, np.cross(u, Z)), (H_HOME + SHAFT_Z_CAD + BALL_DROP) * Z))
    return out


def apply(xml, meshdir=MESH_DIR):
    """Return the same model with the CAD look added."""
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)                      # home pose: where each body frame is
    root = ET.fromstring(xml)
    root.find("compiler").set("meshdir", meshdir)
    asset = root.find("asset")
    world = root.find("worldbody")
    bodies = {b.get("name"): b for b in world.iter("body")}
    bodies["world"] = world
    for g in world.iter("geom"):                 # hide the simple shapes (same mass, just not drawn)
        if g.get("name") not in ("ball", "acrylic", "floor"):
            g.set("group", "4")
    for s in world.iter("site"):
        s.set("group", "4")
    for g in world.findall("geom"):
        if g.get("name") == "floor":
            g.set("pos", "0 0 -0.0461")          # under the bottom plate (drawing only, no contact)

    a = math.radians(CAD_YAW_DEG)
    Rz = np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1.0]])
    up = -SHAFT_Z_CAD * Z

    def pose(body, R_cad, o_cad):
        """geom pos (m) and quat, in the body's frame, for a CAD placement (rotation, origin mm)."""
        bid = 0 if body == "world" else mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, body)
        Rb = d.xmat[bid].reshape(3, 3); pb = d.xpos[bid]
        R = Rb.T @ Rz @ R_cad
        p = Rb.T @ ((Rz @ o_cad + up) * 1e-3 - pb)
        q = np.zeros(4); mujoco.mju_mat2Quat(q, R.flatten())
        return p, q

    def fmt(v):
        return " ".join(f"{x:.9f}" for x in v)

    def geom(body, R_cad, o_cad, group, rgba, **kw):
        p, q = pose(body, R_cad, o_cad)
        ET.SubElement(bodies[body], "geom", dict(pos=fmt(p), quat=fmt(q), group=str(group), rgba=rgba,
                                                 contype="0", conaffinity="0", mass="0", **kw))

    meshes = set()

    def mesh(body, name, file, R, o, rgba, group=2):
        if name not in meshes:
            meshes.add(name)
            ET.SubElement(asset, "mesh", name=name, file=file, scale="0.001 0.001 0.001")
        geom(body, R, o, group, rgba, type="mesh", mesh=name)

    for part, body, R, o in instances():
        mesh(body, part, part + ".STL", R, o - R @ np.array(SHIFT[part], float), COLOR[part])

    # ---- stand-ins (group 1): parts that have no STL ----
    I = np.eye(3)

    def box(body, center, half, rgba, R=I):
        geom(body, R, np.array(center, float), 1, rgba, type="box", size=fmt(np.array(half) * 1e-3))

    def cyl(body, p0, p1, radius, rgba):
        p0, p1 = np.array(p0, float), np.array(p1, float)
        h = np.linalg.norm(p1 - p0); z = (p1 - p0) / h
        x = np.cross([0, 1, 0] if abs(z[1]) < 0.9 else [1, 0, 0], z); x /= np.linalg.norm(x)
        geom(body, _frame(x, np.cross(z, x), z), (p0 + p1) / 2, 1, rgba, type="cylinder",
             size=fmt(np.array([radius, h / 2]) * 1e-3))

    have = lambda n: os.path.isfile(os.path.join(MESH_DIR, "purchased", n + ".STL"))
    legs = cad_legs()
    for L in legs:
        c, s = math.cos(math.radians(120 * L["k"])), math.sin(math.radians(120 * L["k"]))
        R = _frame([c, s, 0], [-s, c, 0], Z)     # leg 0 sits on +y; leg k is turned k * 120 deg
        if have("DS3218MG"):
            mesh("world", "DS3218MG", "purchased/DS3218MG.STL", R, np.zeros(3), "0.08 0.08 0.09 1")
        else:                                    # body 40 x 20 x 40.5, shaft 10 mm from one end (from the mounts)
            box("world", R @ [34.0, 30.0, SHAFT_Z_CAD], (20.25, 20.0, 10.0), "0.08 0.08 0.09 1", R)
            cyl("world", R @ [6.0, 40.0, SHAFT_Z_CAD], R @ [14.0, 40.0, SHAFT_Z_CAD], 6.0, "0.75 0.6 0.25 1")
        for dx in (-20.0, 20.0):                 # standoffs between the three plates
            for z0, z1 in ((-24.795, 5.2052), (-52.795, -27.795)):
                if not have("Stack_Hardware"):
                    cyl("world", R @ [dx, 70.0, z0], R @ [dx, 70.0, z1], 3.0, "0.72 0.62 0.3 1")
        # socket cap screws (M3 socket head, under each cap)
        for side in (1, -1):
            o = L["P"] - side * 13.5 * L["T"] - 3.3 * Z
            cyl("plate", o - 3.0 * Z, o, 2.75, "0.6 0.62 0.66 1")
        _frameA = _frame(L["arm"], np.cross(-L["T"], L["arm"]), -L["T"])
        for n in PURCHASED_ARM:
            if have(n):
                mesh(f"arm{L['ch']}", n, f"purchased/{n}.STL", _frameA, L["S"] - 2.0 * L["T"], "0.65 0.67 0.7 1")
    for n in PURCHASED_STATIC:
        if have(n):
            mesh("world", n, f"purchased/{n}.STL", I, np.zeros(3), "0.1 0.4 0.2 1")
    # Pi Camera Module 3, dimensions from build_parts.py
    box("world", (0, 2.6, 4.7), (12.5, 12.0, 0.5), "0.1 0.45 0.2 1")
    box("world", (0, 0, 7.7), (4.25, 4.25, 2.5), "0.05 0.05 0.05 1")
    cyl("world", (0, 0, 10.2), (0, 0, 15.7), 3.7, "0.1 0.1 0.12 1")
    return ET.tostring(root, encoding="unicode")


if __name__ == "__main__":                        # write the standalone XML for the MuJoCo viewer
    import twin_model as T
    out = os.path.join(HERE, "rrs_ball_balancer.xml")
    open(out, "w").write(apply(T.build_xml(visuals=False), meshdir="meshes"))
    print("written", out)
