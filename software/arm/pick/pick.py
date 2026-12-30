"""Finds a cube with the wrist camera and picks it up.

The picker works with any robot that has these three methods. Only the simulated one in sim.py exists so
far, so nothing here can move a real arm.

    joints()             measured joint values: degrees, and `gripper` in percent (0 is closed)
    move(joints, speed)  moves the joints it's given, at `speed` degrees per second, and returns when done
    image()              a picture from the wrist camera, as an OpenCV BGR array

Distances are in metres and heights are above the floor, unless a name says otherwise.
"""

from dataclasses import dataclass

import numpy as np

from detect import Cube, locate
from kinematics import OutOfReach, percent_for

STEP = 0.01          # longest move between waypoints on a straight line
CLEARANCE = 0.015    # the fingers only change their lean when the tip is this far above the cube's top
CENTRING_MOVES = 3   # how often to move the camera to get the whole cube in the picture


@dataclass
class Result:
    ok: bool
    reason: str      # picked up, not found, out of reach or missed
    attempts: int
    cube: Cube       # where the cube was last seen, or None


class Picker:
    def __init__(self, robot, arm, camera, config, log=print, on_look=None):
        self.robot, self.arm, self.camera, self.log, self.on_look = robot, arm, camera, log, on_look
        self.settings, self.object, self.floor = config['pick'], config['object'], config['floor_z']
        self.speed, self.tilts = config['arm']['speed'], config['arm']['tilts']
        self.look_tilts = config['arm']['look_tilts']
        self.size = self.object['size']

    def pick(self):
        cube, attempt = None, 0
        try:
            self.open()
            self.rise()
            for attempt in range(1, self.settings['attempts'] + 1):
                self.log(f'Attempt {attempt}: looking for the cube')
                seen = self.search()
                if seen is None:
                    return self.finish('not found', attempt, cube)
                cube = seen
                seen = self.line_up(cube)
                if seen is None:
                    self.log('Lost sight of the cube from above it')
                    continue
                cube = seen
                if self.grasp(cube):
                    return self.finish('picked up', attempt, cube)
            return self.finish('missed', attempt, cube)
        except OutOfReach as error:
            self.log(str(error))
            return self.finish('out of reach', attempt, cube)

    def finish(self, reason, attempts, cube):
        self.log(f'Result: {reason}')
        return Result(reason == 'picked up', reason, attempts, cube)

    # Looking

    def look(self):
        """Take a picture and return the cube in it, or None."""
        image = self.robot.image()
        # Where the camera really is, not where it was told to go: the arm sags and stops a little short
        tip = self.arm.tip_pose(self.robot.joints())
        cube = locate(image, tip, self.camera, self.object, self.floor)
        if self.on_look:
            self.on_look(image, cube, tip)
        if cube:
            note = ', but only part of it' if cube.cut_off else ''
            self.log(f'Saw the cube at x {cube.x * 1000:.0f}, y {cube.y * 1000:.0f} mm, '
                     f'turned {cube.yaw:.0f} degrees{note}')
        return cube

    def search(self):
        """Look down from each place in turn. A cube that was only partly seen is better than none."""
        partly_seen = None
        for x, y in self.settings['look_from']:
            try:
                self.look_down_at(x, y)
                cube = self.look()
                for _ in range(CENTRING_MOVES):
                    if cube is None or not cube.cut_off:
                        break
                    partly_seen = cube
                    self.centre_on(cube)
                    cube = self.look()
            except OutOfReach:
                continue
            if cube and not cube.cut_off:
                return cube
            partly_seen = cube or partly_seen
        return partly_seen

    def look_down_at(self, x, y):
        z = self.floor + self.settings['look_height']
        self.move(self.arm.reach_cube(x, y, z, 0, 0, self.look_tilts, self.robot.joints()))

    def centre_on(self, cube):
        """Slide the camera sideways so the cube is near the middle of the picture."""
        tip = self.arm.tip_pose(self.robot.joints())
        middle = [[self.camera.width / 2, self.camera.height / 2]]
        aim = self.camera.on_plane(middle, tip, self.floor + self.size / 2)[0]
        self.look_down_at(*(tip[:2, 3] + [cube.x, cube.y] - aim))

    def line_up(self, cube):
        """Move above the cube and look again until the answer settles. None if the cube can't be seen."""
        for _ in range(self.settings['max_looks']):
            down, _ = self.plan(cube)
            self.log('Moving above the cube')
            self.move(down[0])
            seen = self.look()
            if seen is None:
                return None
            moved = np.hypot(seen.x - cube.x, seen.y - cube.y)
            cube = seen
            if moved < self.settings['close_enough'] and not cube.cut_off:
                break
        return None if cube.cut_off else cube

    # Moving

    def plan(self, cube):
        """Every waypoint for going down to the cube and lifting it, worked out before moving.

        Raises OutOfReach if the arm can't get down to the cube, so it never has to stop halfway.
        """
        bottom = self.floor + self.settings['grasp_height']
        offset = self.size / 2 + self.settings['jaw_clearance']
        now = self.robot.joints()
        for tilt in self.tilts:
            try:
                grip = self.arm.reach_cube(cube.x, cube.y, bottom, cube.yaw, offset, [tilt], now)
                down = self.straight_up(grip, tilt, self.settings['hover_height'])[::-1]
            except OutOfReach as error:
                problem = error
                continue
            try:
                return down, self.straight_up(grip, tilt, self.settings['lift_height'])
            except OutOfReach:
                return down, down[::-1]      # can't lift that high here, so only go back up to the hover
        raise problem

    def straight_up(self, joints, tilt, top):
        """Waypoints from `joints`, leaning by `tilt`, straight up to height `top`.

        High up the arm may have to lean more than it does at the bottom. The lean only changes above the
        cube, so that the fingers don't sweep into it.
        """
        pose = self.arm.tip_pose(joints)
        (x, y, bottom), yaw = pose[:3, 3], np.degrees(np.arctan2(pose[1, 0], pose[0, 0]))
        top += self.floor
        clear = max(bottom, self.floor + self.size + CLEARANCE)
        heights = np.linspace(bottom, top, int(np.ceil((top - bottom) / STEP)) + 1)
        for top_tilt in sorted(self.look_tilts, key=lambda choice: abs(choice - tilt)):
            line = [joints]
            try:
                for z in heights[1:]:
                    lean = np.interp(z, [clear, top], [tilt, top_tilt])
                    line.append(self.arm.solve([x, y, z], yaw, lean, line[-1]))
                return line
            except OutOfReach as error:
                problem = error
        raise problem

    def rise(self):
        """If the gripper starts out low, go straight up before anything else."""
        joints = self.robot.joints()
        pose = self.arm.tip_pose(joints)
        if pose[2, 3] < self.floor + self.settings['hover_height']:
            self.log('Starting low, so going straight up first')
            outwards = pose[:2, 3] - self.arm.origins[0][:2, 3]
            lean = np.arctan2(pose[:2, 2] @ outwards / np.linalg.norm(outwards), -pose[2, 2])
            self.follow(self.straight_up(joints, np.degrees(lean), self.settings['hover_height']))

    def grasp(self, cube):
        """Go down, close and lift. True if the cube is held. If not, the arm ends up high and open."""
        down, up = self.plan(cube)
        self.log('Going down')
        self.follow(down)
        self.log('Closing the gripper')
        self.robot.move({'gripper': 0}, self.speed)
        if not self.holding():
            self.log('Missed: the gripper closed too far')
            self.open()
            self.follow(down[::-1])
            return False
        self.log('Lifting')
        self.follow(up)
        if not self.holding():
            self.log('Dropped it on the way up')
            self.open()
            return False
        return True

    def holding(self):
        """The cube stops the gripper from closing any further than the cube's width."""
        return self.robot.joints()['gripper'] > percent_for(self.size) - self.settings['miss_margin']

    def open(self):
        self.robot.move({'gripper': self.settings['open']}, self.speed)

    def follow(self, line):
        for joints in line:
            self.move(joints)

    def move(self, joints):
        """Move the arm but not the gripper."""
        self.robot.move({name: value for name, value in joints.items() if name != 'gripper'}, self.speed)
