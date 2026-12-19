"""MuJoCo digital twin of the 3-RRS ball balancer: model builder. SI units in the model (m, kg, s).
Legs are R-R-S: servo hinge, knee hinge parallel to it (keeps each socket in its leg's vertical plane), and a
spherical socket (equality connect) on the plate ring.
Geometry from kinematics.py / SolidWorks (mm): shaft radius 40, arm 45, link 74, socket radius 71.39, socket plane
91 above the shaft axes at home (arm 23.13125 deg), sockets 20 mm below the acrylic underside, acrylic disc
radius 50 mm, thickness 3 mm (assumed inside the 2-3 mm range). Ball: hollow shell, 25 mm, 4 g.
Every parameter not in that list is ASSUMED and marked so; none is fitted to robot data yet."""
import math
import numpy as np

GEOM = dict(shaft_radius_mm=40.0, arm_mm=45.0, link_mm=74.0, plate_radius_mm=71.39, home_arm_deg=23.13125,
            plate_height_mm=91.0)
ARMS = {4: (0.0, -1.0), 5: (-0.866025, 0.5), 6: (0.866025, 0.5)}      # unit vectors, same as config.yaml
SOCKET_BELOW_UNDERSIDE_MM = 20.0
ACRYLIC_T_MM = 3.0            # ASSUMED (2-3 mm)
DISC_R_MM = 50.0
BALL_R_MM = 12.5
BALL_MASS_KG = 0.004

ASSUMED = dict(
    ball_friction=(0.6, 0.002, 2e-5),     # sliding, torsional (m), rolling (m): not measured
    servo_kp=30.0,                        # N*m/rad position servo stiffness on the arm: not measured
    servo_damping=0.15, servo_armature=2e-4,
    plate_mass_kg=0.060, arm_mass_kg=0.010, link_mass_kg=0.006,
    timestep=0.0005,
)


def _rot_about(axis, ang):
    axis = np.asarray(axis, float) / np.linalg.norm(axis)
    w = math.cos(ang / 2); x, y, z = axis * math.sin(ang / 2)
    return np.array([w, x, y, z])


def _quat_mat(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def build_xml(ball_xy_mm=(10.0, 0.0), params=None, slope_deg=0.0, slope_dir_deg=0.0, visuals=True):
    """slope: the whole robot stands on a surface tilted down by slope_deg towards slope_dir_deg (0 = +x right,
    90 = +y front). Modelled by tilting gravity in the robot frame."""
    p = dict(ASSUMED, **(params or {}))
    s_, d_ = math.radians(slope_deg), math.radians(slope_dir_deg)
    grav = f"{9.81 * math.sin(s_) * math.cos(d_):.6f} {9.81 * math.sin(s_) * math.sin(d_):.6f} {-9.81 * math.cos(s_):.6f}"
    mm = 1e-3
    a0 = math.radians(GEOM["home_arm_deg"])
    H = GEOM["plate_height_mm"]
    legs, eqs, acts, sensors = [], [], [], []
    for ch, (ux, uy) in ARMS.items():
        u = np.array([ux, uy, 0.0]); t = np.array([-uy, ux, 0.0])
        axis = -t                                   # positive rotation raises the arm tip
        qa = _rot_about(axis, a0)                   # arm body already at the home angle: qpos 0 = home
        R = _quat_mat(qa)
        shaft = GEOM["shaft_radius_mm"] * u
        tip_w = shaft + R @ (GEOM["arm_mm"] * u)
        sock_w = GEOM["plate_radius_mm"] * u + np.array([0, 0, H])
        d_local = R.T @ (sock_w - tip_w)            # link direction in the arm frame
        assert abs(np.linalg.norm(d_local) - GEOM["link_mm"]) < 1e-3, np.linalg.norm(d_local)
        tip_local = GEOM["arm_mm"] * u              # in the arm frame (arm frame = world rotated by qa)
        f = lambda v: " ".join(f"{x * mm:.6f}" for x in v)
        legs.append(f'''
    <body name="arm{ch}" pos="{f(shaft)}" quat="{' '.join(f'{x:.9f}' for x in qa)}">
      <joint name="servo{ch}" type="hinge" axis="{f(axis / mm)}" damping="{p['servo_damping']}" armature="{p['servo_armature']}" range="-0.6 0.6" limited="true"/>
      <geom type="capsule" fromto="0 0 0 {f(tip_local)}" size="0.004" mass="{p['arm_mass_kg']}" rgba="0.15 0.15 0.18 1" contype="0" conaffinity="0"/>
      <geom type="cylinder" fromto="{f(-6 * t)} {f(6 * t)}" size="0.006" mass="0" rgba="0.6 0.6 0.65 1" contype="0" conaffinity="0"/>
      <body name="link{ch}" pos="{f(tip_local)}">
        <joint name="knee{ch}" type="hinge" axis="{f(axis / mm)}" damping="1e-5"/>
        <geom type="capsule" fromto="0 0 0 {f(d_local)}" size="0.0025" mass="{p['link_mass_kg']}" rgba="0.75 0.75 0.78 1" contype="0" conaffinity="0"/>
        <site name="linkend{ch}" pos="{f(d_local)}" size="0.003"/>
      </body>
    </body>''')
        eqs.append(f'<connect name="sock{ch}" body1="link{ch}" body2="plate" anchor="{f(d_local)}" solref="0.002 1" solimp="0.95 0.99 0.001"/>')
        acts.append(f'<position name="act{ch}" joint="servo{ch}" kp="{p["servo_kp"]}" ctrlrange="-0.6 0.6" ctrllimited="true"/>')
        sensors.append(f'<jointpos name="q{ch}" joint="servo{ch}"/>')
    top = SOCKET_BELOW_UNDERSIDE_MM + ACRYLIC_T_MM            # acrylic top above the socket plane
    sock_sites = "".join(f'<site name="sock{ch}" pos="{GEOM["plate_radius_mm"] * ux * mm:.6f} {GEOM["plate_radius_mm"] * uy * mm:.6f} 0" size="0.003" rgba="0.8 0.2 0.2 1"/>'
                         for ch, (ux, uy) in ARMS.items())
    spokes = "".join(f'<geom type="capsule" fromto="0 0 {SOCKET_BELOW_UNDERSIDE_MM * mm:.4f} {GEOM["plate_radius_mm"] * ux * mm:.6f} {GEOM["plate_radius_mm"] * uy * mm:.6f} 0" size="0.003" mass="0" rgba="0.2 0.2 0.22 1" contype="0" conaffinity="0"/>'
                     for ch, (ux, uy) in ARMS.items())
    bx, by = ball_xy_mm
    sf, tf, rf = p["ball_friction"]
    xml = f'''<mujoco model="rrs_ball_balancer">
  <compiler angle="radian" autolimits="true"/>
  <option timestep="{p['timestep']}" gravity="{grav}" integrator="implicitfast" cone="elliptic" impratio="10"/>
  <visual><global offwidth="1280" offheight="720"/><quality shadowsize="2048"/></visual>
  <asset>
    <texture name="grid" type="2d" builtin="checker" rgb1="0.92 0.92 0.92" rgb2="0.85 0.85 0.85" width="256" height="256"/>
    <material name="floor" texture="grid" texrepeat="8 8"/>
  </asset>
  <worldbody>
    <light pos="0 -0.3 0.6" dir="0 0.4 -1" diffuse="0.9 0.9 0.9"/>
    <geom name="floor" type="plane" pos="0 0 -0.03" size="0.4 0.4 0.01" material="floor" contype="0" conaffinity="0"/>
    <geom name="base" type="cylinder" pos="0 0 -0.02" size="0.075 0.01" rgba="0.25 0.25 0.3 1" contype="0" conaffinity="0"/>
    {''.join(legs)}
    <body name="plate" pos="0 0 {H * mm:.6f}">
      <freejoint name="plate_free"/>
      <inertial pos="0 0 {top * mm * 0.7:.5f}" mass="{p['plate_mass_kg']}" diaginertia="4e-5 4e-5 7e-5"/>
      {sock_sites}{spokes}
      <geom name="acrylic" type="cylinder" pos="0 0 {(top - ACRYLIC_T_MM / 2) * mm:.5f}" size="{DISC_R_MM * mm:.4f} {ACRYLIC_T_MM / 2 * mm:.5f}" mass="0" rgba="0.75 0.88 0.95 0.45" friction="{sf} {tf} {rf}" condim="6"/>
      <site name="plate_top" pos="0 0 {top * mm:.5f}" size="0.002"/>
    </body>
    <body name="ball" pos="{bx * mm:.5f} {by * mm:.5f} {(H + top + BALL_R_MM + 0.05) * mm:.6f}">
      <freejoint name="ball_free"/>
      <geom name="ball" type="sphere" size="{BALL_R_MM * mm}" mass="{BALL_MASS_KG}" shellinertia="true" rgba="0.05 0.05 0.05 1" friction="{sf} {tf} {rf}" condim="6"/>
    </body>
  </worldbody>
  <equality>{''.join(eqs)}</equality>
  <actuator>{''.join(acts)}</actuator>
  <sensor>{''.join(sensors)}</sensor>
</mujoco>'''
    if visuals:                      # CAD meshes: drawing only, physics unchanged
        import cad_visuals
        xml = cad_visuals.apply(xml)
    return xml
