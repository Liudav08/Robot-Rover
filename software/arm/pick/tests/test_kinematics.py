"""Checks the arm's kinematics against its model, without any hardware.

    .venv/bin/python -m unittest discover tests
"""

import sys
import unittest
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).parents[1]))

from kinematics import BODY, Arm, OutOfReach, opening, percent_for       # noqa: E402

CONFIG = Path(__file__).parents[1] / 'config.yaml'
LIMITS = yaml.safe_load(CONFIG.read_text())['arm']['limits']
SHOULDER = np.array([0.0388353, 0])      # the pan axis, from so101.urdf
FLOORS = (0.0, -0.10)                    # arm on the floor, and on a deck 10 cm up
GRASP = 0.012


def turn_between(a, b):
    """The angle from one heading to another in degrees, ignoring full turns."""
    return abs((a - b + 180) % 360 - 180)


class Kinematics(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.arm = Arm(LIMITS)

    def check(self, joints, position, yaw, tilt):
        """The answer is inside the limits and puts the tip where it was asked to go."""
        self.assertEqual(list(joints), BODY)
        for name, (low, high) in LIMITS.items():
            self.assertTrue(low - 1e-6 <= joints[name] <= high + 1e-6, f'{name} is at {joints[name]}')
        pose = self.arm.tip_pose(joints)
        self.assertLess(np.linalg.norm(pose[:3, 3] - position), 0.001)
        jaw, approach = pose[:3, 0], pose[:3, 2]
        self.assertLess(turn_between(np.degrees(np.arctan2(jaw[1], jaw[0])), yaw), 1)
        outwards = np.array(position[:2]) - SHOULDER
        lean = np.degrees(np.arctan2(approach[:2] @ outwards / np.linalg.norm(outwards), -approach[2]))
        self.assertAlmostEqual(lean, tilt, delta=1)
        # The tip is 8 mm off the wrist's roll axis, so a leaning gripper also leans up to 1 degree sideways
        sideways = approach[:2] @ [-outwards[1], outwards[0]] / np.linalg.norm(outwards)
        self.assertAlmostEqual(sideways, 0, delta=0.0175)

    def test_zero_pose(self):
        """At zero the gripper points straight ahead. Bending the wrist 90 degrees points it down."""
        zero = dict.fromkeys(BODY, 0)
        pose = self.arm.tip_pose(zero)
        np.testing.assert_allclose(pose[:3, 3], [0.3914, 0, 0.2265], atol=0.0005)
        np.testing.assert_allclose(pose[:3, 2], [1, 0, 0], atol=0.001)
        np.testing.assert_allclose(pose[:3, :3] @ pose[:3, :3].T, np.eye(3), atol=1e-9)
        down = self.arm.tip_pose({**zero, 'wrist_flex': 90, 'gripper': 50})
        np.testing.assert_allclose(down[:3, 2], [0, 0, -1], atol=0.001)

    def test_solutions_land_on_target(self):
        for floor in FLOORS:
            for radius in (0.15, 0.20, 0.25):
                for heading in (-80, -40, 0, 40, 80):
                    direction = [np.cos(np.radians(heading)), np.sin(np.radians(heading))]
                    position = [*(SHOULDER + radius * np.array(direction)), floor + GRASP]
                    for turn in (-120, -60, 0, 60, 120):
                        for tilt in (0, 15):
                            # At turn 0 the jaws open along the arm and the wrist roll is near 0
                            yaw = heading + 180 + turn
                            with self.subTest(position=position, yaw=yaw, tilt=tilt):
                                self.check(self.arm.solve(position, yaw, tilt), position, yaw, tilt)

    def test_near_gives_the_same_answer(self):
        position = [0.24, 0.05, GRASP]
        expected = self.arm.solve(position, 170)
        for near in ({**expected, 'gripper': 45}, dict.fromkeys(BODY, 0),
                     {name: high for name, (_, high) in LIMITS.items()}):
            joints = self.arm.solve(position, 170, near=near)
            for name in BODY:
                self.assertAlmostEqual(joints[name], expected[name], delta=0.1)

    def test_cube_is_between_the_jaws(self):
        """The fixed jaw is at x = 0 in the tip frame, so the cube's centre has to be at -offset."""
        offset = 0.021
        for floor in FLOORS:
            for x, y in ((0.22, 0), (0.17, 0.14), (0.17, -0.14)):
                for yaw in range(0, 90, 15):
                    with self.subTest(floor=floor, x=x, y=y, yaw=yaw):
                        joints = self.arm.reach_cube(x, y, floor + GRASP, yaw, offset, [0, 15])
                        pose = self.arm.tip_pose(joints)
                        cube = np.linalg.inv(pose) @ [x, y, floor + GRASP, 1]
                        np.testing.assert_allclose(cube[:3], [-offset, 0, 0], atol=0.001)

    def test_quarter_turns_are_the_same_cube(self):
        first = self.arm.reach_cube(0.22, 0.03, GRASP, 20, 0.021, [0])
        for turn in (90, 180, 270):
            joints = self.arm.reach_cube(0.22, 0.03, GRASP, 20 + turn, 0.021, [0])
            for name in BODY:
                self.assertAlmostEqual(joints[name], first[name], delta=0.1)

    def test_cube_keeps_the_wrist_still(self):
        """The grip chosen is within an eighth of a turn of where the wrist already is."""
        for roll in (-90, 0, 90):
            near = {**self.arm.solve([0.22, 0, 0.05], 180), 'wrist_roll': roll}
            joints = self.arm.reach_cube(0.22, 0, GRASP, 10, 0.021, [0], near)
            self.assertLess(abs(joints['wrist_roll'] - roll), 50)

    def test_tilts_are_tried_in_order(self):
        # Too far to reach pointing straight down, but not with a lean
        x = SHOULDER[0] + 0.33
        with self.assertRaises(OutOfReach):
            self.arm.reach_cube(x, 0, GRASP, 0, 0.021, [0])
        joints = self.arm.reach_cube(x, 0, GRASP, 0, 0.021, [0, 30])
        self.assertAlmostEqual(self.arm.tip_pose(joints)[0, 2], np.sin(np.radians(30)), delta=0.02)

    def test_out_of_reach(self):
        for position in ([0.60, 0, GRASP], [0.22, 0, 0.60], [-0.25, 0, GRASP]):
            with self.assertRaises(OutOfReach):
                self.arm.solve(position, 0)
            with self.assertRaises(OutOfReach) as caught:
                self.arm.reach_cube(*position, 0, 0.021, [0, 15])
            self.assertIn('can\'t reach', str(caught.exception))


class Gripper(unittest.TestCase):
    def test_opening_and_back(self):
        for percent in (0, 5, 20, 30, 45):
            self.assertAlmostEqual(percent_for(opening(percent)), percent)
        for width in (0.010, 0.020, 0.030, 0.050):
            self.assertAlmostEqual(opening(percent_for(width)), width)

    def test_known_openings(self):
        self.assertEqual(opening(0), 0)
        self.assertAlmostEqual(opening(100 * 10 / 110), 0.022)
        self.assertAlmostEqual(opening(100 * 40 / 110), 0.052)

    def test_stops_at_the_ends_of_the_table(self):
        self.assertAlmostEqual(opening(100), 0.066)
        self.assertEqual(opening(-5), 0)
        self.assertAlmostEqual(percent_for(0.2), 100 * 50 / 110)


if __name__ == '__main__':
    unittest.main()
