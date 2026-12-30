"""Checks the camera maths and the cube detector on drawn images. No camera needed.

    .venv/bin/python -m unittest discover tests        (Windows: .venv\\Scripts\\python)
"""

import sys
import unittest
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).parents[1]))

from camera import Camera, cube_corners                             # noqa: E402
from detect import draw, find_blob, locate                          # noqa: E402

# Fixed here, not read from config.yaml, so that tuning the real settings can't break the tests
CAMERA = {'width': 1280, 'height': 720, 'fx': 616.0, 'fy': 616.0, 'cx': 640.0, 'cy': 360.0,
          'distortion': [0.0, 0.0, 0.0, 0.0, 0.0],
          'position': [0.0, 0.055, -0.090], 'aim': [-0.015, 0.0, 0.020], 'roll': 0.0}
OBJECT = {'size': 0.030, 'hsv_low': [45, 90, 50], 'hsv_high': [85, 255, 255],
          'min_area': 150, 'min_match': 0.75}
BENT = [-0.25, 0.06, 0.001, -0.001, 0.0]    # made-up distortion
GREEN, RED, BLUE = 60, 0, 115               # OpenCV hues
FACES = [[4, 5, 6, 7], [0, 1, 5, 4], [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7]]    # top, then sides


def looking_down(x, y, z, turn=0, tilt=0):
    """Tip pose with the fingers pointing at the floor, leaning by `tilt`, then turned about the vertical."""
    a, b = np.radians([turn, 180 + tilt])
    about_z = np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]])
    about_x = np.array([[1, 0, 0], [0, np.cos(b), -np.sin(b)], [0, np.sin(b), np.cos(b)]])
    pose = np.eye(4)
    pose[:3, :3] = about_z @ about_x
    pose[:3, 3] = x, y, z
    return pose


def empty_floor(seed=0):
    noise = np.random.default_rng(seed).normal(130, 8, (CAMERA['height'], CAMERA['width'], 3))
    return noise.clip(0, 255).astype(np.uint8)


def add_cube(image, camera, tip_pose, x, y, yaw, floor_z=0.0, size=0.030, hue=GREEN):
    """Paint the cube's visible faces, each in its own shade."""
    corners = cube_corners(x, y, yaw, size, floor_z)
    eye = (tip_pose @ camera.in_tip)[:3, 3]
    for face, brightness in zip(FACES, (230, 120, 170, 140, 190)):
        square = corners[face]
        centre = square.mean(axis=0)
        if (eye - centre) @ (centre - corners.mean(axis=0)) <= 0:
            continue    # facing away
        # Several points along each edge, because distortion bends straight edges
        steps = np.linspace(0, 1, 12, endpoint=False)[:, None]
        edge = np.vstack([a + steps * (b - a) for a, b in zip(square, np.roll(square, -1, axis=0))])
        pixels = camera.project(edge, tip_pose)
        colour = cv2.cvtColor(np.uint8([[[hue, 200, brightness]]]), cv2.COLOR_HSV2BGR)[0, 0].tolist()
        cv2.fillPoly(image, [(pixels * 16).round().astype(np.int32)], colour, cv2.LINE_AA, shift=4)
    return image


class CameraMaths(unittest.TestCase):

    def test_there_and_back(self):
        points = np.random.default_rng(1).uniform([0.15, -0.06], [0.25, 0.06], (50, 2))
        for distortion in (CAMERA['distortion'], BENT):
            for z in (0.0, 0.015, -0.10):
                camera = Camera({**CAMERA, 'distortion': distortion, 'roll': 20})
                tip = looking_down(0.20, 0.0, z + 0.14, turn=30, tilt=10)
                pixels = camera.project(np.column_stack([points, np.full(50, z)]), tip)
                np.testing.assert_allclose(camera.on_plane(pixels, tip, z), points, atol=1e-6)

    def test_aim_lands_in_the_middle_of_the_image(self):
        camera = Camera({**CAMERA, 'roll': 35})
        tip = looking_down(0.2, 0.05, 0.15, turn=50)
        aim = tip @ [*CAMERA['aim'], 1]
        np.testing.assert_allclose(camera.project(aim[:3], tip), [[640, 360]], atol=1e-6)

    def test_image_x_follows_the_jaws(self):
        straight = Camera({**CAMERA, 'aim': [0, 0, 0.02]}).in_tip
        np.testing.assert_allclose(straight[:3, 0], [1, 0, 0], atol=1e-9)
        # A quarter roll carries the image's x axis to where its y axis was
        flat, rolled = Camera(CAMERA).in_tip, Camera({**CAMERA, 'roll': 90}).in_tip
        np.testing.assert_allclose(rolled[:3, 0], flat[:3, 1], atol=1e-9)

    def test_impossible_points_are_nan(self):
        camera, tip = Camera(CAMERA), looking_down(0.2, 0, 0.15)
        pixels = camera.project([[0.2, 0, 0.0], [0.2, 0, 1.0]], tip)
        self.assertTrue(np.isfinite(pixels[0]).all() and np.isnan(pixels[1]).all())
        self.assertTrue(np.isnan(camera.on_plane([[640, 360]], tip, 1.0)).all())


class FindingTheCube(unittest.TestCase):

    def setUp(self):
        self.camera = Camera(CAMERA)
        self.tip = looking_down(0.20, 0.0, 0.14)

    def look(self, image, floor_z=0.0, **changes):
        return locate(image, self.tip, self.camera, {**OBJECT, **changes}, floor_z)

    def check(self, camera, tip, x, y, yaw, floor_z=0.0):
        image = add_cube(empty_floor(), camera, tip, x, y, yaw, floor_z)
        cube = locate(image, tip, camera, OBJECT, floor_z)
        self.assertIsNotNone(cube)
        self.assertFalse(cube.cut_off)
        off = np.hypot(cube.x - x, cube.y - y)
        turned = abs((cube.yaw - yaw + 45) % 90 - 45)
        self.assertLess(off, 0.0015)
        self.assertLess(turned, 3)
        self.assertTrue(0 <= cube.yaw < 90)
        return off, turned

    def test_accuracy(self):
        random = np.random.default_rng(2)
        errors = []
        for i in range(60):
            floor_z = (0.0, -0.10)[i % 2]
            camera = Camera({**CAMERA, 'distortion': (CAMERA['distortion'], BENT)[i // 2 % 2]})
            height, turn, tilt = random.uniform([0.10, -90, 0], [0.18, 90, 15])
            tip = looking_down(0.20, 0.0, floor_z + height, turn, tilt)
            # Around the spot the camera looks at, so the whole cube stays in the image
            x, y = camera.on_plane([[640, 360]], tip, floor_z)[0] + random.uniform(-0.035, 0.035, 2)
            with self.subTest(i=i):
                errors.append(self.check(camera, tip, x, y, random.uniform(0, 90), floor_z))
        worst = np.max(errors, axis=0)
        print(f'\nworst errors: {worst[0] * 1000:.2f} mm, {worst[1]:.1f} degrees')

    def test_empty_floor(self):
        self.assertIsNone(self.look(empty_floor()))

    def test_wrong_colour(self):
        self.assertIsNone(self.look(add_cube(empty_floor(), self.camera, self.tip, 0.2, 0, 20, hue=BLUE)))

    def test_red_wraps_round(self):
        red = {'hsv_low': [170, 90, 50], 'hsv_high': [10, 255, 255]}
        for hue in (RED, 175, 5):
            image = add_cube(empty_floor(), self.camera, self.tip, 0.2, 0, 20, hue=hue)
            self.assertAlmostEqual(self.look(image, **red).x, 0.2, delta=0.0015)
        image = add_cube(empty_floor(), self.camera, self.tip, 0.2, 0, 20, hue=GREEN)
        self.assertIsNone(self.look(image, **red))

    def test_specks_are_ignored(self):
        image = empty_floor()
        for x, y in np.random.default_rng(3).integers([20, 20], [1260, 700], (40, 2)).tolist():
            cv2.circle(image, (x, y), 3, (40, 200, 40), -1)
        self.assertIsNone(find_blob(image, OBJECT))
        cube = self.look(add_cube(image, self.camera, self.tip, 0.2, 0.01, 20))
        self.assertAlmostEqual(cube.x, 0.2, delta=0.0015)
        self.assertAlmostEqual(cube.y, 0.01, delta=0.0015)

    def test_wrong_size_is_rejected(self):
        for size in (0.055, 0.015):
            image = add_cube(empty_floor(), self.camera, self.tip, 0.2, 0, 20, size=size)
            self.assertIsNotNone(find_blob(image, OBJECT))
            self.assertIsNone(self.look(image))

    def test_cut_off_at_the_edge(self):
        for pixel in ([5, 360], [1275, 360], [640, 5], [640, 715]):
            x, y = self.camera.on_plane([pixel], self.tip, 0.015)[0]
            cube = self.look(add_cube(empty_floor(), self.camera, self.tip, x, y, 20))
            self.assertTrue(cube.cut_off)
            self.assertLess(np.hypot(cube.x - x, cube.y - y), 0.03)    # good enough to go and look closer

    def test_drawing(self):
        image = add_cube(empty_floor(), self.camera, self.tip, 0.2, 0, 20)
        before = image.copy()
        marked = draw(image, self.look(image), self.tip, self.camera, OBJECT, 0.0)
        self.assertTrue((image == before).all())
        self.assertTrue((marked != before).any())


if __name__ == '__main__':
    unittest.main()
