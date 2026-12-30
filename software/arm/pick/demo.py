"""Runs one simulated pick and saves what the camera saw.

    .venv/bin/python demo.py --x 0.25 --y 0.05 --yaw 30

Distances are in metres, measured from the arm's base: x is forward and y is left.
"""

import argparse
from pathlib import Path

import cv2
import yaml

from camera import Camera
from detect import draw
from kinematics import Arm
from pick import Picker
from sim import SimRobot

HERE = Path(__file__).resolve().parent
OUTPUT = HERE / 'output'


def main():
    config = yaml.safe_load((HERE / 'config.yaml').read_text())
    parser = argparse.ArgumentParser(description='Run one simulated pick. No real arm is involved.')
    parser.add_argument('--x', type=float, default=0.25, help='metres in front of the arm')
    parser.add_argument('--y', type=float, default=0.05, help='metres to the left of the arm')
    parser.add_argument('--yaw', type=float, default=30, help='how far the cube is turned, in degrees')
    parser.add_argument('--size', type=float, default=config['object']['size'], help='cube side in metres')
    choice = parser.parse_args()
    config['object']['size'] = choice.size

    print('SIMULATION ONLY. The camera, colour and gripper settings are placeholders nobody has measured,')
    print('so a pick that works here says nothing yet about the real arm.\n')
    print(f'The cube is really at x {choice.x * 1000:.0f}, y {choice.y * 1000:.0f} mm, '
          f'turned {choice.yaw:.0f} degrees')

    OUTPUT.mkdir(exist_ok=True)
    for old in OUTPUT.glob('look_*.png'):
        old.unlink()
    arm, camera = Arm(config['arm']['limits']), Camera(config['camera'])
    robot = SimRobot(config, arm, camera, (choice.x, choice.y, choice.yaw))
    looks = []

    def save(image, cube, tip):
        looks.append(OUTPUT / f'look_{len(looks) + 1}.png')
        cv2.imwrite(str(looks[-1]), draw(image, cube, tip, camera, config['object'], config['floor_z']))

    result = Picker(robot, arm, camera, config, on_look=save).pick()
    print(f'\n{len(looks)} camera pictures saved in {OUTPUT}')
    if robot.hit_cube:
        print('Warning: a finger came down on the cube')
    return 0 if result.ok else 1


if __name__ == '__main__':
    raise SystemExit(main())
