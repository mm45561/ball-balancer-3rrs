"""Plate tilt to servo pulses, from the real 3-RRS geometry. No hardware access.

Roll is positive when the right side of the plate goes up. Pitch is positive when the front goes
up. Each arm turns about a shaft at shaft_radius_mm from the centre, pointing outwards, and home_arm_deg
above horizontal. A link of link_mm joins the arm tip to a ball joint on the plate, at plate_radius_mm.
Each ball joint can only move in its own leg's vertical plane, so the plate also shifts sideways and
turns a little as it tilts. arm_angles() solves for that shift and turn, then for each arm's angle.

The arm positions and direction values in config.yaml decide which channel moves which way. This
module doesn't prove them on the hardware.
"""
import math

SOLVE_STEPS = 4
HOME_TOLERANCE_DEG = 0.1


class DirectionUnknown(ValueError):
    """An arm's direction hasn't been observed on the hardware yet."""


class OutOfReach(ValueError):
    """The links can't reach this plate pose."""


def _unit_arms(arms):
    units = {}
    for channel, arm in arms.items():
        length = math.hypot(arm["x"], arm["y"])
        units[channel] = (arm["x"] / length, arm["y"] / length)
    return units


def _plate_axes(roll_deg, pitch_deg):
    """Plate-frame x and y unit vectors in the base frame, with no turn about the plate's normal."""
    a = -math.tan(math.radians(roll_deg))
    b = -math.tan(math.radians(pitch_deg))
    scale = math.sqrt(1 + a * a + b * b)
    nx, ny, nz = a / scale, b / scale, 1 / scale
    k = 1 / (1 + nz)  # smallest rotation taking straight up to the normal
    return (1 - k * nx * nx, -k * nx * ny, -nx), (-k * nx * ny, 1 - k * ny * ny, -ny)


def plate_pose(geometry, arms, roll_deg, pitch_deg):
    """Return (centre_x, centre_y, turn_rad, {channel: (radial, height)}) of the ball joints."""
    radius = geometry["plate_radius_mm"]
    units = _unit_arms(arms)
    ex, ey = _plate_axes(roll_deg, pitch_deg)
    cx = cy = turn = 0.0
    for _ in range(SOLVE_STEPS + 1):
        joints = {}
        cos_turn, sin_turn = math.cos(turn), math.sin(turn)
        residual_sum = residual_x = residual_y = 0.0
        for channel, (ux, uy) in units.items():
            # The joint's plate-frame position, turned by the parasitic turn.
            jx = radius * (ux * cos_turn - uy * sin_turn)
            jy = radius * (ux * sin_turn + uy * cos_turn)
            px = cx + jx * ex[0] + jy * ey[0]
            py = cy + jx * ex[1] + jy * ey[1]
            pz = geometry["plate_height_mm"] + jx * ex[2] + jy * ey[2]
            off_plane = -px * uy + py * ux  # sideways out of this leg's plane
            residual_sum += off_plane
            residual_x += off_plane * -uy
            residual_y += off_plane * ux
            joints[channel] = (px * ux + py * uy, pz)
        # The legs are 120 degrees apart, so the correction for the three unknowns is direct.
        turn -= residual_sum / (3 * radius)
        cx -= 2 / 3 * residual_x
        cy -= 2 / 3 * residual_y
    return cx, cy, turn, joints


def _arm_angle(geometry, radial, height):
    arm = geometry["arm_mm"]
    dx = radial - geometry["shaft_radius_mm"]
    reach = (dx * dx + height * height + arm * arm - geometry["link_mm"] ** 2) / (2 * arm)
    distance = math.hypot(dx, height)
    if abs(reach) > distance:
        raise OutOfReach(f"radial {radial:.1f} mm, height {height:.1f} mm")
    # The arm points outwards, the lower of the two solutions.
    return math.degrees(math.atan2(height, dx) - math.acos(reach / distance))


def arm_angles(geometry, arms, roll_deg, pitch_deg):
    """Return {channel: arm angle above horizontal in degrees} for a plate tilt."""
    _, _, _, joints = plate_pose(geometry, arms, roll_deg, pitch_deg)
    return {channel: _arm_angle(geometry, radial, height) for channel, (radial, height) in joints.items()}


def tilt_to_pulses(config, roll_deg, pitch_deg, assumed_direction=None):
    """Return {channel: pulse_us} for a plate tilt, before clamping to the saved limits.

    A level plate gives exactly the saved neutrals. A geometry whose level pose disagrees with
    home_arm_deg is refused. assumed_direction is for simulation only. Real motion must use observed
    directions.
    """
    kinematics = config["kinematics"]
    geometry, arms = kinematics["geometry"], kinematics["arms"]
    level = arm_angles(geometry, arms, 0.0, 0.0)
    tilted = arm_angles(geometry, arms, roll_deg, pitch_deg)
    pulses = {}
    for channel, arm in arms.items():
        if abs(level[channel] - geometry["home_arm_deg"]) > HOME_TOLERANCE_DEG:
            raise ValueError(f"channel {channel}: level arm angle {level[channel]:.2f} deg doesn't "
                             f"match home_arm_deg {geometry['home_arm_deg']}")
        direction = arm["direction"] if assumed_direction is None else assumed_direction
        if direction not in (1, -1):
            raise DirectionUnknown(f"channel {channel}: direction is {arm['direction']}, "
                                   "it must be 1 or -1")
        offset_us = direction * (tilted[channel] - level[channel]) * kinematics["us_per_servo_deg"]
        pulses[channel] = config["servos"][channel]["neutral_us"] + offset_us
    return pulses
