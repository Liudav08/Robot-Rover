"""A pretend arm, wrist camera and cube, for trying the picker without any hardware.

It checks geometry only. NOT simulated: forces, friction, the cube slipping, being pushed or tipping over,
the gripper showing up in the picture, lens distortion (unless the config sets some), blur, shadows, or
time. The fingers are thin lines, the moving finger stays parallel to the fixed one, and the rest of the
arm can pass through anything. A pick that works here can still fail on the real arm.
"""

import cv2
import numpy as np

from kinematics import BODY, opening, percent_for

FINGERTIP = 0.006         # the jaws reach this far past the tip
FINGER = 0.05             # how much of each finger to check for hitting the cube
SIDEWAYS = 0.008          # furthest the cube's centre can be from the middle of the jaws and still be gripped
MAX_TWIST = 20            # most the cube can be turned from square with the jaws, in degrees
STEP = 1.0                # moves are checked every this many degrees

# Corners of a cube of side 1 around its centre, then the corners of each face, in order around it
CORNERS = np.array([[x, y, z] for x in (-.5, .5) for y in (-.5, .5) for z in (-.5, .5)])
FACES = [(0, 1, 3, 2), (4, 5, 7, 6), (0, 1, 5, 4), (2, 3, 7, 6), (0, 2, 6, 4), (1, 3, 7, 5)]
SHADES = [0.35, 0.5, 0.65, 0.8, 0.2, 0.95]    # brightness of each face within the allowed range


class SimRobot:
    """Has the three methods the picker needs, plus the truth about the cube for the tests to check.

    `cube` is (x, y, yaw) on the floor, or None for an empty floor. `joint_error` is degrees to add to each
    joint to get where the arm really is. joints() doesn't include it, like flex or a poor calibration.
    `camera` is the one the picker believes in, and `camera_error` is the real one if that's different.
    """

    def __init__(self, config, arm, camera, cube=None, joint_error=None, camera_error=None, seed=0):
        self.arm, self.camera = arm, camera_error or camera
        self.limits = {**config['arm']['limits'], 'gripper': [0, 100]}
        self.size, self.floor, self.colours = config['object']['size'], config['floor_z'], config['object']
        self.joint_error = joint_error or {}
        self.random = np.random.default_rng(seed)
        self.at = {**dict.fromkeys(BODY, 0.0), 'gripper': 0.0}
        self.path = []            # (true tip pose, gripper) all along every move
        self.hit_cube = False     # a finger came down on the cube
        self.held = None          # the cube's pose in the tip frame while it's gripped
        self.cube = None          # the cube's pose in the base frame
        if cube:
            self.put_cube(*cube)

    def put_cube(self, x, y, yaw):
        turn = np.radians(yaw)
        self.cube = np.eye(4)
        self.cube[:2, :2] = [[np.cos(turn), -np.sin(turn)], [np.sin(turn), np.cos(turn)]]
        self.cube[:3, 3] = x, y, self.floor + self.size / 2

    def tip(self):
        """Where the tip really is."""
        return self.arm.tip_pose({name: self.at[name] + self.joint_error.get(name, 0) for name in BODY})

    def joints(self):
        return dict(self.at)

    def move(self, joints, speed):
        start, grip = dict(self.at), percent_for(self.size)
        goal = {name: float(np.clip(value, *self.limits[name])) for name, value in joints.items()}
        closing = goal.get('gripper', 100) < start['gripper']
        gripping = closing and self.held is None and self.cube is not None and self.between_jaws()
        if closing and (gripping or self.held is not None):
            goal['gripper'] = max(goal['gripper'], grip)      # the cube stops the jaws
        steps = max(1, int(np.ceil(max(abs(goal[name] - start[name]) for name in goal) / STEP)))
        for part in np.linspace(0, 1, steps + 1)[1:]:
            self.at.update({name: start[name] + part * (goal[name] - start[name]) for name in goal})
            tip = self.tip()
            self.path.append((tip, self.at['gripper']))
            if self.held is not None:
                self.cube = tip @ self.held
            elif self.cube is not None and any(name in BODY for name in goal):
                self.hit_cube = self.hit_cube or self.finger_in_cube(tip)
        self.at.update(goal)      # exactly, without the rounding error from adding up
        if gripping and self.at['gripper'] == grip:
            self.held = np.linalg.inv(self.tip()) @ self.cube
        elif self.held is not None and self.at['gripper'] > grip:
            self.drop()

    def drop(self):
        """The cube lands on the floor straight below, lying flat."""
        x, y = self.cube[:2, 3]
        self.held = None
        self.put_cube(x, y, np.degrees(np.arctan2(self.cube[1, 0], self.cube[0, 0])))

    def between_jaws(self):
        """Whether closing the jaws here would grip the cube."""
        cube = np.linalg.inv(self.tip()) @ self.cube
        x, y, z = cube[:3, 3]
        gap, half = opening(self.at['gripper']), self.size / 2
        # A cube looks the same every quarter turn, so this is how far it is from the nearest one
        twist = (np.degrees(np.arctan2(cube[1, 0], cube[0, 0])) + 45) % 90 - 45
        beside = half - FINGER < z < FINGERTIP      # fingertips past its middle, palm above it
        return half - gap < x < -half and abs(y) < SIDEWAYS and beside and abs(twist) < MAX_TWIST

    def finger_in_cube(self, tip):
        points = np.array([[x, 0, z, 1] for x in (0, -opening(self.at['gripper']))
                           for z in np.linspace(FINGERTIP - FINGER, FINGERTIP, 26)])
        in_cube = points @ (np.linalg.inv(self.cube) @ tip).T
        return bool(np.any(np.all(np.abs(in_cube[:, :3]) < self.size / 2, axis=1)))

    def image(self):
        noise = self.random.normal(0, 6, (self.camera.height, self.camera.width, 1))
        image = np.repeat(np.clip(150 + noise, 0, 255).astype(np.uint8), 3, axis=2)
        if self.cube is None:
            return image
        tip = self.tip()
        eye = (np.linalg.inv(self.cube) @ tip @ self.camera.in_tip)[:3, 3]    # the camera, seen from the cube
        corners = CORNERS * self.size @ self.cube[:3, :3].T + self.cube[:3, 3]
        pixels = self.camera.project(corners, tip)
        for face, shade in zip(FACES, SHADES):
            normal = CORNERS[list(face)].mean(axis=0) * 2
            shape = pixels[list(face)]
            if eye @ normal > self.size / 2 and np.isfinite(shape).all():      # facing the camera
                cv2.fillConvexPoly(image, shape.round().astype(int), self.colour(shade))
        return image

    def colour(self, shade):
        """A colour well inside the range the config looks for, as BGR."""
        low, high = self.colours['hsv_low'], self.colours['hsv_high']
        hue = (low[0] + (high[0] - low[0]) % 180 / 2) % 180
        saturation, value = (low[i] + part * (high[i] - low[i]) for i, part in ((1, 0.6), (2, shade)))
        pixel = np.uint8([[[round(hue), round(saturation), round(value)]]])
        return cv2.cvtColor(pixel, cv2.COLOR_HSV2BGR)[0, 0].tolist()
