"""Small-angle mapping from plate tilt to servo pulses. No hardware access.

Roll is positive when the right side of the plate goes up. Pitch is positive when the
front goes up. Each arm lifts its point of the plate by an amount proportional to the
servo angle, so a servo's angle is a linear mix of roll and pitch at that arm's position.
"""


class DirectionUnknown(ValueError):
    """An arm's direction hasn't been observed on the hardware yet."""


def servo_degrees(arm, roll_deg, pitch_deg, gain):
    return gain * (arm["x"] * roll_deg + arm["y"] * pitch_deg)


def tilt_to_pulses(config, roll_deg, pitch_deg, assumed_direction=None):
    """Return {channel: pulse_us} for a plate tilt, before clamping to the saved limits.

    assumed_direction is for simulation only. Real motion must use observed directions.
    """
    kinematics = config["kinematics"]
    gain = kinematics["gain_servo_deg_per_tilt_deg"]
    pulses = {}
    for channel, arm in kinematics["arms"].items():
        direction = arm["direction"] if assumed_direction is None else assumed_direction
        if direction not in (1, -1):
            raise DirectionUnknown(f"channel {channel}: direction is {arm['direction']}, "
                                   "it must be 1 or -1")
        offset_us = (direction * servo_degrees(arm, roll_deg, pitch_deg, gain)
                     * kinematics["us_per_servo_deg"])
        pulses[channel] = config["servos"][channel]["neutral_us"] + offset_us
    return pulses
