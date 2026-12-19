"""Tilt mapping and circle demo tests on a simulated bus. Run: python3 -m unittest -v"""
import copy
import math
import unittest

from circle_demo import circle, envelope
from fake_bus import FakeBus
from kinematics import DirectionUnknown, OutOfReach, arm_angles, plate_pose, tilt_to_pulses
from servo_driver import ServoController

CONFIG = {
    "pca9685": {"bus": 1, "address": 0x40, "frequency_hz": 50},
    "servos": {channel: {"neutral_us": 1498, "min_us": 1442, "max_us": 1554}
               for channel in (4, 5, 6)},
    "kinematics": {
        "geometry": {"shaft_radius_mm": 40.0, "arm_mm": 45.0, "link_mm": 74.0, "plate_radius_mm": 71.39,
                     "home_arm_deg": 23.13, "plate_height_mm": 91.0},
        "us_per_servo_deg": 11.11,
        "arms": {4: {"x": 0.0, "y": -1.0, "direction": 1},
                 5: {"x": -0.866, "y": 0.5, "direction": 1},
                 6: {"x": 0.866, "y": 0.5, "direction": 1}},
    },
}


def no_sleep(seconds):
    pass


class TiltMappingTest(unittest.TestCase):
    def test_level_gives_neutrals(self):
        self.assertEqual(tilt_to_pulses(CONFIG, 0, 0), {4: 1498, 5: 1498, 6: 1498})

    def test_front_up_lowers_back_and_raises_left_and_right(self):
        pulses = tilt_to_pulses(CONFIG, 0, 1)
        self.assertAlmostEqual(pulses[4], 1498 - 1.619 * 11.11, delta=0.1)
        self.assertAlmostEqual(pulses[5], 1498 + 0.817 * 11.11, delta=0.1)
        self.assertAlmostEqual(pulses[5], pulses[6], delta=0.01)

    def test_right_up_raises_right_lowers_left_leaves_back(self):
        pulses = tilt_to_pulses(CONFIG, 1, 0)
        self.assertAlmostEqual(pulses[4], 1498, delta=0.1)
        self.assertLess(pulses[5], 1498)
        self.assertGreater(pulses[6], 1498)

    def test_tilt_keeps_mean_height_nearly(self):
        pulses = tilt_to_pulses(CONFIG, 0.7, -1.3)
        self.assertAlmostEqual(sum(pulses.values()) / 3, 1498, delta=0.2)

    def test_direction_flips_one_arm_only(self):
        config = copy.deepcopy(CONFIG)
        config["kinematics"]["arms"][4]["direction"] = -1
        pulses = tilt_to_pulses(config, 0, 1)
        self.assertAlmostEqual(pulses[4], 1498 + 1.619 * 11.11, delta=0.1)
        self.assertAlmostEqual(pulses[5], 1498 + 0.817 * 11.11, delta=0.1)

    def test_about_0_6_plate_degrees_per_servo_degree(self):
        kinematics = CONFIG["kinematics"]
        level = arm_angles(kinematics["geometry"], kinematics["arms"], 0, 0)
        tilted = arm_angles(kinematics["geometry"], kinematics["arms"], 0, -3)
        self.assertAlmostEqual(3 / (tilted[4] - level[4]), 0.60, delta=0.005)

    def test_links_keep_their_length(self):
        geometry = CONFIG["kinematics"]["geometry"]
        arms = CONFIG["kinematics"]["arms"]
        angles = arm_angles(geometry, arms, 2.0, -3.0)
        _, _, _, joints = plate_pose(geometry, arms, 2.0, -3.0)
        for channel, (radial, height) in joints.items():
            angle = math.radians(angles[channel])
            tip_radial = geometry["shaft_radius_mm"] + geometry["arm_mm"] * math.cos(angle)
            tip_height = geometry["arm_mm"] * math.sin(angle)
            self.assertAlmostEqual(math.hypot(radial - tip_radial, height - tip_height), 74.0, places=6)

    def test_joints_stay_in_their_leg_planes(self):
        geometry = CONFIG["kinematics"]["geometry"]
        arms = {4: {"x": 0.0, "y": -1.0}, 5: {"x": -math.sqrt(3) / 2, "y": 0.5},
                6: {"x": math.sqrt(3) / 2, "y": 0.5}}
        centre_x, centre_y, turn, _ = plate_pose(geometry, arms, 3.0, 2.0)
        self.assertLess(math.hypot(centre_x, centre_y), 0.2)
        self.assertLess(abs(math.degrees(turn)), 0.1)

    def test_wrong_home_angle_refused(self):
        config = copy.deepcopy(CONFIG)
        config["kinematics"]["geometry"]["home_arm_deg"] = 30.0
        with self.assertRaises(ValueError):
            tilt_to_pulses(config, 0, 0)

    def test_out_of_reach_refused(self):
        kinematics = CONFIG["kinematics"]
        with self.assertRaises(OutOfReach):
            arm_angles(dict(kinematics["geometry"], link_mm=20.0), kinematics["arms"], 0, 0)

    def test_unknown_direction_refused(self):
        config = copy.deepcopy(CONFIG)
        config["kinematics"]["arms"][5]["direction"] = None
        with self.assertRaises(DirectionUnknown):
            tilt_to_pulses(config, 0, 0)


class CircleDemoTest(unittest.TestCase):
    def run_circle(self, tilt_deg=1):
        bus = FakeBus()
        controller = ServoController(CONFIG, bus, sleep=no_sleep, log=lambda message: None)
        seen, clamped = circle(controller, CONFIG, tilt_deg, 10, 2, no_sleep)
        return bus, seen, clamped

    def test_envelope_fades_in_and_out(self):
        self.assertEqual(envelope(0, 2), 0)
        self.assertEqual(envelope(0.5, 2), 0.5)
        self.assertEqual(envelope(2, 2), 1)
        self.assertEqual(envelope(4, 2), 0)

    def test_one_degree_stays_small_and_is_not_clamped(self):
        _, seen, clamped = self.run_circle()
        self.assertEqual(clamped, 0)
        for low_us, high_us in seen.values():
            self.assertGreaterEqual(low_us, 1498 - 19)
            self.assertLessEqual(high_us, 1498 + 19)

    def test_large_tilt_is_clamped_to_limits(self):
        bus, seen, clamped = self.run_circle(tilt_deg=8)
        self.assertGreater(clamped, 0)
        for low_us, high_us in seen.values():
            self.assertGreaterEqual(low_us, 1442)
            self.assertLessEqual(high_us, 1554)

    def test_pulse_changes_are_gentle(self):
        bus, _, _ = self.run_circle(tilt_deg=3)
        last = {}
        for register, value in bus.writes:
            if isinstance(value, list):
                counts = value[2] | value[3] << 8
                if register in last:
                    self.assertLessEqual(abs(counts - last[register]), 1)
                last[register] = counts

    def test_finishes_at_neutral_with_signal_on(self):
        bus, _, _ = self.run_circle()
        for channel in (4, 5, 6):
            self.assertEqual(bus.off_counts(channel), 307)


if __name__ == "__main__":
    unittest.main()
