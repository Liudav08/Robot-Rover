# Interface proposal

The Pi and STM32G474 communicate over [USB CDC](../decisions/D05-host-communication.md). Agree on the wire format and timeout before coding both ends. These names describe the proposed ROS graph.

| Channel | Producer → consumer | Payload | Verification |
| --- | --- | --- | --- |
| /cmd_vel | Teleop or navigation → base bridge | Linear x in m/s, angular z in rad/s | Forward is positive x, left turn is positive z rotation |
| Drive command | Bridge → STM32G474 | Left and right target wheel rates in rad/s, sequence | Detect stale or invalid frames |
| Drive feedback | STM32G474 → bridge | Signed encoder counts, IMU yaw and acceleration, sample time, fault state | Forward motion increases both counts, left turn increases yaw |
| /odom | Odometry node → navigation | Pose and twist in odom frame | Compare against measured distance and heading |
| /scan | LiDAR driver → mapping | Ranges in metres, laser frame | Compare a fixed target with a tape measure |

## Decisions required

- Framing, byte order, checksum, update frequency and command expiry.
- Which process owns the odom to base_link transform and how sensor offsets are measured.
- Which command source has priority and how an operator explicitly re-enables motion after a fault.

Include a captured command and reply with the first working implementation.
