## 2026-12-27

### Robotic arms and camera

- Finished printing the leader arm parts.
- Finished assembling and calibrating the leader arm and confirmed it works.
- Found the cable for the follower's wrist camera, which was fitted on [December 26](2026-12-26-Follower-Arm-Build.md), and got the camera working.
- Built a teleoperation dashboard. It shows a 3D view of the arm, the camera feed, and the leader and follower angles for each joint, with speed settings and a stop button.
- Set up the follower arm to mirror the leader arm’s movements.

<img src="../media/2026-12-27/teleoperation.jpg" alt="SO-101 arm beside a laptop displaying the 3D arm model and follower camera feed" width="720">

*The teleoperation dashboard shows the arm position alongside the follower camera feed.*

<img src="../media/2026-12-27/leader-arm.jpg" alt="Assembled SO-101 leader arm with the hand grip and servo cables visible" width="420">

*Leader arm with the hand grip and servo cables installed.*

### Wiring and power

- Completed most of the rover wiring.
- Soldered leads to the power switch, emergency stop and fuse holders, then connected the relay, fuse box and lever connectors.
- Tested all power switches, relays and fuses.
- Checked that the emergency stop cuts power to the motors and arm. The load during the check was not recorded.
- The Pi is now powered from the 5 V regulator.
- Update: drive motors are 330 rpm.

<img src="../media/2026-12-27/power-wiring.jpg" alt="Rover wiring harness with the red stop button, relay, fuse holders and lever connectors on the workbench" width="480">

*Power wiring on the bench before installation in the chassis.*

### Chassis

- Measured parts for the chassis.
- Finished the rover body CAD in SolidWorks: split base plate, LiDAR tray, arm deck and electronics shelf. See the [CAD files](../../hardware/mechanical/cad/rover-body/) and [print files](../../hardware/mechanical/prints/Robot-Body/).
- Began printing base of chassis

### Software

- Added a simulated LiDAR to the rover model, and a Gazebo test world: a 6 m square room with two obstacles. Both are on the `feature/rover-description` branch, which is not merged yet.
- Checked commit `4ae3b98` of that branch in simulation without a display. It built, both controllers started, and the rover drove 1.05 m by its own odometry after about 5 s at 0.2 m/s. The simulated LiDAR published in Gazebo but is not connected to ROS yet.
