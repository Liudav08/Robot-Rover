# Cube picker (simulation only)

Finds a [printed cube](../../../hardware/mechanical/prints/Pick-Cubes/) by its colour with the wrist camera, works out where it is on the floor, and picks it up. **It can't move the real arm yet:** the only robot it has is a pretend one.

## Try it

With [uv](https://docs.astral.sh/uv/) installed, from this folder:

```bash
uv venv --python 3.12 .venv && uv pip install -p .venv -r requirements.txt
.venv/bin/python demo.py --x 0.25 --y 0.05 --yaw 30
```

`x` is metres in front of the arm's base and `y` is metres to its left. The demo prints each step and saves what the camera saw in `output/`.

Run the tests, which take about half a minute:

```bash
.venv/bin/python -m unittest discover tests
```

## How it works

1. **Look down** from up to three places until the cube is in view.
2. **Work out its position.** The cube's size and the floor's height are known, so a cube of that size is moved and turned until its outline fits the green patch in the picture. No depth sensor is needed.
3. **Move above it and look again**, up to four times, until the answer stops changing. The camera rides on the arm, so this cancels most of the sideways error from flex and calibration.
4. **Plan the whole way down**, so the arm never stops halfway. If any part is out of reach, it doesn't start.
5. **Go down, close and lift.** The gripper closing too far means it missed, so it goes back up and starts again, up to three times.

| File | Does |
| --- | --- |
| `config.yaml` | Every setting. Unmeasured ones are marked PLACEHOLDER |
| `detect.py` | Finds the cube in a picture |
| `camera.py` | Converts between pixels and positions |
| `kinematics.py` | Converts between joint angles and the gripper's position, using the [dashboard's arm model](../dashboard/web/model/so101.urdf) |
| `pick.py` | The sequence above |
| `sim.py` | The pretend arm, camera and cube |

## What the simulation shows, and what it doesn't

It checks the geometry and the logic. It does not include forces, friction, slipping, real lighting, lens distortion, or the gripper blocking the camera's view. A pick that works here can still fail on the real arm.

How much error it can take in simulation:

| Error | Always worked | Started failing |
| --- | --- | --- |
| Every joint off by | 1° | 1.5° (56 of 64 picked, and the fingers sometimes touched the floor) |
| Camera position off by | 4 mm | 6 mm |
| Camera direction off by | 1° | 2° |

Height is the weak spot: the camera corrects sideways errors but not how high the gripper is.

With the arm standing on the floor, a cube closer than about 18 cm straight ahead of the base is out of reach, because the wrist can't bend far enough to hover above it. A lower `hover_height` and `lift_height` helps.

## Before it can move the real arm

1. Check with the [dashboard](../dashboard/README.md) that each real joint moves the same way as the 3D model.
2. Calibrate the wrist camera's lens, and measure where it sits on the gripper.
3. Set the colour range from real pictures. The arm's own parts must not be that colour.
4. Measure `floor_z`, and the gripper reading when it holds each cube.
5. Write a robot class with the same three methods as `SimRobot`, reusing the dashboard's safety checks: gradual moves, and stopping when a joint is blocked or a servo goes quiet. Neither exists here yet.
6. First runs: slow, nothing in the way, `grasp_height` raised a few centimetres, and someone ready to unplug the 12 V supply.
