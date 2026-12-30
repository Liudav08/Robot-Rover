"""Runs whole picks in the simulation, without any hardware.

    .venv/bin/python -m unittest discover tests

A pass means the geometry works out. It says nothing about friction, forces or the real camera.
"""

import copy
import itertools
import sys
import unittest
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).parents[1]))

from camera import Camera                                                # noqa: E402
from kinematics import BODY, Arm                                         # noqa: E402
from pick import Picker                                                  # noqa: E402
from sim import FINGERTIP, SimRobot                                      # noqa: E402

CONFIG = yaml.safe_load((Path(__file__).parents[1] / 'config.yaml').read_text())
FLOORS = (0.0, -0.10)                    # arm on the floor, and on a deck 10 cm up
SPOTS = [(0.18, 0.00, 0), (0.18, 0.12, 25), (0.18, -0.12, 50), (0.22, 0.06, 75), (0.22, -0.06, 10),
         (0.22, 0.15, 40), (0.26, 0.00, 45), (0.26, 0.12, 65), (0.26, -0.12, 5), (0.30, 0.06, 30),
         (0.30, -0.06, 85), (0.34, 0.00, 20)]
TWO_SPOTS = [(0.20, 0.03, 20), (0.28, -0.06, 55)]


class Jogged(SimRobot):
    """Somebody moves the cube the first time the gripper starts going down to it."""
    jogged = False

    def move(self, joints, speed):
        if not self.jogged and self.arm.tip_pose({**self.at, **joints})[2, 3] < self.floor + 0.09:
            self.jogged = True
            self.put_cube(0.20, -0.08, 15)
        super().move(joints, speed)


class Picking(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.arm = Arm(CONFIG['arm']['limits'])

    def run_pick(self, cube, floor=0.0, size=0.030, wrong_camera=None, robot=SimRobot, start=None, **changes):
        config = copy.deepcopy(CONFIG)
        config['floor_z'], config['object']['size'] = floor, size
        camera = Camera(config['camera'])
        if wrong_camera:
            changes['camera_error'] = Camera({**config['camera'], **wrong_camera})
        self.robot = robot(config, self.arm, camera, cube, **changes)
        self.robot.at.update(start or {})
        self.looks = []
        picker = Picker(self.robot, self.arm, camera, config, log=lambda text: None,
                        on_look=lambda image, cube, tip: self.looks.append(cube))
        return picker.pick()

    def lowest(self):
        """The lowest the fingertips really got, above the floor."""
        return min(tip[2, 3] for tip, _ in self.robot.path) - FINGERTIP - self.robot.floor

    def check_safe(self, sideways=0.002):
        self.assertFalse(self.robot.hit_cube, 'a finger came down on the cube')
        self.assertGreaterEqual(self.lowest(), 0, 'the fingers went into the floor')
        came_down_at = None
        for tip, _ in self.robot.path:
            if tip[2, 3] > self.robot.floor + self.robot.size + 0.01:
                came_down_at = None
                continue
            if came_down_at is None:
                came_down_at = tip[:2, 3]
            self.assertLess(np.linalg.norm(tip[:2, 3] - came_down_at), sideways, 'moved sideways while low')

    def check_picked(self, result, attempts=1, **limits):
        self.assertEqual((result.ok, result.reason, result.attempts), (True, 'picked up', attempts))
        self.assertIsNotNone(self.robot.held)
        self.assertGreater(self.robot.cube[2, 3], self.robot.floor + 0.09)     # the cube really is in the air
        self.check_safe(**limits)

    def test_positions(self):
        for floor, cube in itertools.product(FLOORS, SPOTS):
            with self.subTest(floor=floor, cube=cube):
                result = self.run_pick(cube, floor)
                self.check_picked(result)
                self.assertLess(np.hypot(result.cube.x - cube[0], result.cube.y - cube[1]), 0.002)

    def test_sizes(self):
        for size, floor, cube in itertools.product((0.025, 0.030, 0.040), FLOORS, TWO_SPOTS):
            with self.subTest(size=size, floor=floor, cube=cube):
                self.check_picked(self.run_pick(cube, floor, size))

    def test_joint_errors(self):
        """Every mix of joints reading 1 degree too high or too low."""
        for signs, cube in itertools.product(itertools.product((-1, 1), repeat=5), TWO_SPOTS):
            with self.subTest(signs=signs, cube=cube):
                self.check_picked(self.run_pick(cube, joint_error=dict(zip(BODY, signs))))

    def test_larger_joint_errors(self):
        """1.5 degrees works while the shoulder and elbow errors pull opposite ways.

        When they add up, the gripper can end up 9 mm too high or too low. That can miss the cube or touch
        the floor, because the camera only corrects sideways errors and not height.
        """
        errors = itertools.product((-1.5, 1.5), repeat=4)
        for (pan, lift, wrist, roll), cube in itertools.product(errors, TWO_SPOTS):
            error = dict(zip(BODY, (pan, lift, -lift, wrist, roll)))
            with self.subTest(error=error, cube=cube):
                self.check_picked(self.run_pick(cube, joint_error=error))

    def test_camera_errors(self):
        position, aim = (np.array(CONFIG['camera'][key]) for key in ('position', 'aim'))
        for axis, way, cube in itertools.product(range(3), (-0.003, 0.003), TWO_SPOTS):
            shift = np.eye(3)[axis] * way
            with self.subTest(shift=shift, cube=cube):
                wrong = {'position': position + shift, 'aim': aim + shift}
                self.check_picked(self.run_pick(cube, wrong_camera=wrong))
        # Each about 1 degree
        for turned in ({'aim': aim + [0.002, 0, 0]}, {'aim': aim + [0, 0.002, 0]}, {'roll': 1}):
            with self.subTest(turned=turned):
                self.check_picked(self.run_pick(TWO_SPOTS[0], wrong_camera=turned))

    def test_no_cube(self):
        result = self.run_pick(None)
        self.assertEqual((result.ok, result.reason, result.cube), (False, 'not found', None))
        self.assertGreater(self.lowest(), 0.08)

    def test_too_far(self):
        for floor in FLOORS:
            result = self.run_pick((0.45, 0.0, 10), floor)
            self.assertEqual((result.ok, result.reason), (False, 'out of reach'))
            self.assertAlmostEqual(result.cube.x, 0.45, delta=0.005)
            self.assertGreater(self.lowest(), 0.08)

    def test_partly_seen_cube_is_centred(self):
        self.check_picked(self.run_pick((0.22, 0.06, 0)))
        self.assertEqual([cube.cut_off for cube in self.looks[:2]], [True, False])

    def test_moved_cube_is_retried(self):
        result = self.run_pick((0.24, 0.05, 30), robot=Jogged)
        self.check_picked(result, attempts=2)
        self.assertAlmostEqual(result.cube.x, 0.20, delta=0.002)

    def test_cube_that_never_stays_put(self):
        """Gives up after the configured number of attempts, high up and with the gripper open."""
        class Slippery(SimRobot):
            def between_jaws(self):
                return False
        result = self.run_pick((0.22, 0.03, 0), robot=Slippery)
        self.assertEqual((result.ok, result.reason, result.attempts), (False, 'missed', 3))
        self.assertEqual(self.robot.at['gripper'], CONFIG['pick']['open'])
        self.assertGreater(self.robot.tip()[2, 3], 0.09)
        self.check_safe()

    def test_dropped_cube_is_retried(self):
        class Weak(SimRobot):
            """Lets go of the cube once, on the way up."""
            dropped = False

            def move(self, joints, speed):
                super().move(joints, speed)
                if self.held is not None and not self.dropped and self.tip()[2, 3] > 0.05:
                    self.dropped = True
                    self.at['gripper'] = 0
                    self.drop()
        self.check_picked(self.run_pick((0.22, 0.03, 0), robot=Weak), attempts=2)

    def test_starting_low(self):
        for floor in FLOORS:
            start = self.arm.solve([0.24, 0.0, floor + 0.02], 180)
            with self.subTest(floor=floor):
                self.check_picked(self.run_pick((0.22, 0.12, 0), floor, start=start))


if __name__ == '__main__':
    unittest.main()
