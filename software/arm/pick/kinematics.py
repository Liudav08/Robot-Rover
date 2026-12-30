"""Works out where the gripper is from the joint angles, and which joint angles put it somewhere.

Joint values are in degrees, the same as in the arm model (so101.urdf) and the dashboard. The gripper
is 0 (closed) to 100 (open). Distances are in metres. Poses are 4x4 matrices in the arm's base frame:
x forward, z up.

The tip frame is the model's gripper_frame_link. Its z axis points out of the fingers. The fixed
jaw's inner face is at about x = 0 and the moving jaw is on the -x side, so a gripped cube sits at
negative x. The jaws reach about 6 mm past the tip.
"""

import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

DEFAULT = Path(__file__).resolve().parents[1] / 'dashboard/web/model/so101.urdf'
BODY = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll']

POSITION_ERROR = 0.001              # metres
ANGLE_ERROR = np.radians(1)
SCALE = 0.1                         # makes 1 mm count the same as 0.01 radians in the search

# Elbow-up arm shapes to start searching from: shoulder_lift, elbow_flex, wrist_flex
SHAPES = [(0, 0, 90), (-50, 60, 80), (40, -20, 70)]


class OutOfReach(Exception):
    pass


def turn_z(angle):
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]])


def origin_matrix(joint):
    """Where a joint sits on the link before it, as a 4x4 matrix."""
    origin = joint.find('origin')
    xyz, rpy = ([float(number) for number in origin.get(key).split()] for key in ('xyz', 'rpy'))
    matrix = np.eye(4)
    matrix[:3, :3] = Rotation.from_euler('xyz', rpy).as_matrix()
    matrix[:3, 3] = xyz
    return matrix


def wrap(angle):
    """The same angle, between -pi and pi."""
    return (angle + np.pi) % (2 * np.pi) - np.pi


class Arm:
    def __init__(self, limits, urdf=DEFAULT):
        self.low, self.high = np.radians([limits[name] for name in BODY]).T
        joints = {joint.get('name'): joint for joint in ET.parse(urdf).getroot().findall('joint')}
        self.origins = [origin_matrix(joints[name]) for name in BODY]
        self.tip = origin_matrix(joints['gripper_frame_joint'])

    def _pose(self, angles):
        """The tip's pose. `angles` are in radians, in BODY order."""
        pose = np.eye(4)
        for origin, angle in zip(self.origins, angles):
            pose = pose @ origin @ turn_z(angle)      # every joint in this model turns about its own z
        return pose @ self.tip

    def tip_pose(self, joints):
        return self._pose(np.radians([joints[name] for name in BODY]))

    def solve(self, position, yaw, tilt=0.0, near=None):
        """Joint angles that put the tip at `position`, pointing down.

        `yaw` is the heading of the tip's x axis, the direction the jaws open along. `tilt` leans the
        fingers outwards from straight down, directly away from the shoulder. `near` is the joint
        values to start searching from. Raises OutOfReach if there is no answer.
        """
        position = np.asarray(position, float)
        yaw, tilt = np.radians([yaw, tilt])
        outwards = position[:2] - self.origins[0][:2, 3]
        heading = np.arctan2(outwards[1], outwards[0])
        outwards = np.array([np.cos(heading), np.sin(heading)])

        def errors(angles):
            pose = self._pose(angles)
            jaw, approach = pose[:3, 0], pose[:3, 2]
            lean = np.arctan2(approach[:2] @ outwards, -approach[2])
            return np.array([*(pose[:3, 3] - position) / SCALE, wrap(lean - tilt),
                             wrap(np.arctan2(jaw[1], jaw[0]) - yaw)])

        shapes = list(SHAPES)
        if near:
            shapes.insert(0, [near[name] for name in BODY[1:4]])
        for shape in shapes:
            # The pan and roll can be worked out closely from the target, so only the shape is a guess.
            # In the model a positive pan turns the arm clockwise seen from above.
            start = np.array([-heading, *np.radians(shape), 0])
            start[4] = -errors(start)[4]
            found = least_squares(errors, np.clip(start, self.low, self.high),
                                  bounds=(self.low, self.high), max_nfev=40)
            if (np.linalg.norm(found.fun[:3]) * SCALE < POSITION_ERROR
                    and np.all(np.abs(found.fun[3:]) < ANGLE_ERROR)):
                return dict(zip(BODY, np.degrees(found.x).tolist()))
        x, y, z = position
        raise OutOfReach(f'The arm can\'t reach x {x:.3f}, y {y:.3f}, height {z:.3f} m with the jaws at '
                         f'{np.degrees(yaw):.0f} degrees and a tilt of {np.degrees(tilt):.0f} degrees.')

    def reach_cube(self, x, y, z, yaw, offset, tilts, near=None):
        """Joint angles for gripping a cube centred at (x, y), with the tip at height z.

        `offset` is how far the cube's centre is from the tip, towards the moving jaw. A cube looks the
        same every quarter turn, so of the four ways to grip it this picks the one that turns the
        wrist least.
        """
        roll = near['wrist_roll'] if near else 0
        for tilt in tilts:
            answers = []
            for turn in (0, 90, 180, 270):
                angle = np.radians(yaw + turn)
                tip = [x + offset * np.cos(angle), y + offset * np.sin(angle), z]
                try:
                    answers.append(self.solve(tip, yaw + turn, tilt, near))
                except OutOfReach:
                    pass
            if answers:
                return min(answers, key=lambda joints: abs(joints['wrist_roll'] - roll))
        raise OutOfReach(f'The arm can\'t reach a cube at x {x:.3f}, y {y:.3f} with the tip at '
                         f'height {z:.3f} m.')


# The gap between the jaws at each gripper angle, 15 mm back from the tip. Worked out from the model's
# meshes, not measured on the real gripper. The first gap is really 9 mm in the model, but the jaws
# already touch at the very tip there, so it counts as closed.
JAW_DEGREES = [-10, 0, 10, 15, 20, 25, 30, 40]
JAW_GAPS = [0, 0.022, 0.032, 0.037, 0.042, 0.047, 0.052, 0.066]
JAW_PERCENT = [(degrees + 10) / 110 * 100 for degrees in JAW_DEGREES]    # 0 to 100 is -10 to 100 degrees


def opening(percent):
    """The gap between the jaws, in metres. Stops at the ends of the table."""
    return float(np.interp(percent, JAW_PERCENT, JAW_GAPS))


def percent_for(width):
    """The gripper value that leaves a gap of `width` metres."""
    return float(np.interp(width, JAW_GAPS, JAW_PERCENT))
