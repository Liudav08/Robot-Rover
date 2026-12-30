"""Finds the coloured cube in a camera image and works out where it stands on the floor.

The camera sees the cube's sides as well as its top, so the middle of the coloured blob is not the
middle of the cube. Instead, a cube of the known size is moved and turned until its outline fits the blob.
"""

from dataclasses import dataclass

import cv2
import numpy as np

from camera import cube_corners

WHITE, RED = (255, 255, 255), (0, 0, 255)


@dataclass
class Cube:
    x: float
    y: float
    yaw: float       # 0 to 90, because a cube looks the same every quarter turn
    match: float     # overlap between the blob and the fitted cube, 0 to 1
    cut_off: bool    # the blob touches the edge of the image, so don't trust the position


def find_blob(image, settings):
    """Contour of the largest patch of the object's colour, or None."""
    hsv = cv2.cvtColor(cv2.GaussianBlur(image, (5, 5), 0), cv2.COLOR_BGR2HSV)
    low, high = settings['hsv_low'], settings['hsv_high']
    if low[0] <= high[0]:
        mask = cv2.inRange(hsv, np.array(low), np.array(high))
    else:    # red sits at both ends of the hue scale
        mask = cv2.inRange(hsv, np.array(low), np.array([179, *high[1:]]))
        mask |= cv2.inRange(hsv, np.array([0, *low[1:]]), np.array(high))
    brush = np.ones((5, 5), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, brush)     # drop specks
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, brush)    # fill pinholes
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    blob = max(contours, key=cv2.contourArea, default=None)
    if blob is None or cv2.contourArea(blob) < settings['min_area']:
        return None
    return blob


def locate(image, tip_pose, camera, settings, floor_z):
    """The cube's position on the floor, or None if nothing in the image fits a cube of this size."""
    blob = find_blob(image, settings)
    if blob is None:
        return None
    left, top, width, height = cv2.boundingRect(blob)
    cut_off = (left <= 1 or top <= 1 or
               left + width >= image.shape[1] - 1 or top + height >= image.shape[0] - 1)

    hull = cv2.convexHull(blob).astype(np.float32)
    middle_z = floor_z + settings['size'] / 2
    target = camera.on_plane(centroid(hull), tip_pose, middle_z)[0]
    if np.isnan(target).any():
        return None

    def fit(yaw, start):
        """Slide a cube with this yaw until it is centred on the blob. Returns (score, yaw, position)."""
        position = start
        for _ in range(3):
            shape = outline(position, yaw, tip_pose, camera, settings, floor_z)
            if shape is None:
                return 0, yaw, start
            position = position + target - camera.on_plane(centroid(shape), tip_pose, middle_z)[0]
        shape = outline(position, yaw, tip_pose, camera, settings, floor_z)
        if shape is None:
            return 0, yaw, start
        # Compare shapes at equal size. Blurred edges make the blob a pixel or so too big, and
        # without this the best score would go to whichever yaw has the biggest outline
        middle = np.float32(centroid(shape))
        scale = np.sqrt(cv2.contourArea(hull) / cv2.contourArea(shape))
        return overlap(hull, middle + np.float32(scale) * (shape - middle)), yaw, position

    best = max((fit(yaw, target) for yaw in range(0, 90, 10)), key=lambda result: result[0])
    for step in (5, 2.5, 1.2, 0.6):
        _, yaw, position = best
        best = max(best, fit(yaw - step, position), fit(yaw + step, position), key=lambda result: result[0])

    _, yaw, (x, y) = best
    shape = outline((x, y), yaw, tip_pose, camera, settings, floor_z)
    match = 0 if shape is None else overlap(hull, shape)    # at true size, so a wrong-sized blob scores low
    if match < settings['min_match'] and not cut_off:
        return None
    return Cube(float(x), float(y), float(yaw % 90), float(match), cut_off)


def outline(position, yaw, tip_pose, camera, settings, floor_z):
    """The cube's silhouette in the image, or None if part of it is behind the camera."""
    pixels = camera.project(cube_corners(*position, yaw, settings['size'], floor_z), tip_pose)
    if np.isnan(pixels).any():
        return None
    return cv2.convexHull(pixels.astype(np.float32))


def centroid(shape):
    m = cv2.moments(shape)
    return m['m10'] / m['m00'], m['m01'] / m['m00']


def overlap(a, b):
    """Shared area divided by total area: 1 for identical shapes, 0 for shapes that don't touch."""
    shared, _ = cv2.intersectConvexConvex(a, b)
    return shared / (cv2.contourArea(a) + cv2.contourArea(b) - shared)


def draw(image, cube, tip_pose, camera, settings, floor_z):
    """A copy of the image with the fitted cube drawn on it, in red if it was cut off."""
    image = image.copy()
    if cube is None:
        return image
    corners = camera.project(cube_corners(cube.x, cube.y, cube.yaw, settings['size'], floor_z), tip_pose)
    if np.isnan(corners).any():
        return image
    corners = corners.round().astype(int).tolist()
    colour = RED if cube.cut_off else WHITE
    for i in range(4):
        after = (i + 1) % 4
        for start, end in ((i, after), (i + 4, after + 4), (i, i + 4)):    # bottom, top and upright edges
            cv2.line(image, corners[start], corners[end], colour, 2)
    text = f'x {cube.x * 1000:.0f} mm  y {cube.y * 1000:.0f} mm  yaw {cube.yaw:.0f}  match {cube.match:.2f}'
    cv2.putText(image, text, (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 1, colour, 2)
    return image
