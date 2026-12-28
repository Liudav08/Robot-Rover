## 2026-12-26

### Follower arm

- Assembled and calibrated the SO-101 follower arm.
- Moved the follower from a computer for the first time.
- Printed the modified [38 mm wrist camera mount](../../hardware/mechanical/prints/SO101-DEXCIN-38mm.stl) and fitted the camera. Its cable was missing, so the camera was not tested.

### Wiring

- Drew the [wiring diagram](../../hardware/electrical/schematics/wiring-diagram-discord.png).

### Software

- Set up the Raspberry Pi 5 with Ubuntu Server 24.04 and ROS 2 Jazzy.
- Added three ROS 2 nodes for the follower in [software/arm](../../software/arm/):
  - `arm_node.py` turns the motors off and publishes the joint positions, so the arm can be moved by hand.
  - `move_node.py` also moves the wrist roll to a requested angle, limited to about 45 degrees either side of centre.
  - `slider_arm.py` moves every joint from sliders. It checks for a 12 V supply, holds the arm still on startup, and moves a joint only after its slider reaches the joint's current position.
- Added the first rover model on the `feature/rover-description` branch, with two driven wheels, a caster and a drive controller for Gazebo. Its dimensions are placeholders until the chassis is designed.
