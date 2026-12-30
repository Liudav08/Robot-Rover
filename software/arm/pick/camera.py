"""The wrist camera: turns points in the arm's base frame into pixels, and pixels back into points.

Distances are in metres and angles in degrees. A pose is a 4x4 matrix that maps points from the
named frame to its parent. The camera frame is OpenCV's: x right, y down, z forward.
"""

import cv2
import numpy as np


class Camera:
    def __init__(self, settings):
        self.width, self.height = settings['width'], settings['height']
        self.matrix = np.array([[settings['fx'], 0, settings['cx']],
                                [0, settings['fy'], settings['cy']],
                                [0, 0, 1]], float)
        self.distortion = np.array(settings['distortion'], float)
        self.in_tip = camera_pose(settings['position'], settings['aim'], settings['roll'])

    def project(self, points, tip_pose):
        """Pixels where base-frame points appear. Points behind the camera give NaN."""
        points = np.asarray(points, float).reshape(-1, 3)
        pose = tip_pose @ self.in_tip
        seen = (points - pose[:3, 3]) @ pose[:3, :3]    # the same points in the camera frame
        pixels = np.full((len(points), 2), np.nan)
        front = seen[:, 2] > 1e-6
        if front.any():
            flat, _ = cv2.projectPoints(seen[front], np.zeros(3), np.zeros(3), self.matrix, self.distortion)
            pixels[front] = flat.reshape(-1, 2)
        return pixels

    def on_plane(self, pixels, tip_pose, z):
        """Where the rays through these pixels meet the horizontal plane at height z, as (x, y).

        Rays that never meet it give NaN.
        """
        pixels = np.asarray(pixels, float).reshape(-1, 1, 2)
        # OpenCV undoes distortion by repeated guessing. Its default of 5 rounds is too few for a wide lens
        stop = (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 50, 1e-9)
        flat = cv2.undistortPointsIter(pixels, self.matrix, self.distortion, None, None, stop).reshape(-1, 2)
        pose = tip_pose @ self.in_tip
        rays = np.column_stack([flat, np.ones(len(flat))]) @ pose[:3, :3].T
        drop = rays[:, 2]
        distance = np.full(len(rays), np.nan)
        np.divide(z - pose[2, 3], drop, out=distance, where=np.abs(drop) > 1e-9)
        distance[distance <= 0] = np.nan
        return pose[:2, 3] + distance[:, None] * rays[:, :2]


def camera_pose(position, aim, roll):
    """Pose of a camera at `position` looking at `aim`, both in the tip frame."""
    position = np.array(position, float)
    forward = np.array(aim, float) - position
    forward /= np.linalg.norm(forward)
    right = np.array([1.0, 0, 0]) - forward[0] * forward    # tip x, made perpendicular to the line of sight
    right /= np.linalg.norm(right)
    down = np.cross(forward, right)
    turn = np.radians(roll)
    pose = np.eye(4)
    pose[:3, 0] = np.cos(turn) * right + np.sin(turn) * down
    pose[:3, 1] = np.cos(turn) * down - np.sin(turn) * right
    pose[:3, 2] = forward
    pose[:3, 3] = position
    return pose


def cube_corners(x, y, yaw, size, floor_z):
    """Corners of a cube standing on the floor: four at the bottom, then the four above them."""
    turn = np.radians(yaw)
    along = np.array([np.cos(turn), np.sin(turn)]) * size / 2
    across = np.array([-along[1], along[0]])
    square = np.array([x, y]) + [along + across, across - along, -along - across, along - across]
    return np.vstack([np.column_stack([square, np.full(4, z)]) for z in (floor_z, floor_z + size)])
