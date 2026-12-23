# System architecture

The proposed split keeps wheel control on the STM32G474. The Pi handles the LiDAR and camera streams, operator commands and future navigation stack.

```mermaid
flowchart TD
  Operator[Operator] --> Pi[Raspberry Pi 5 / ROS 2]
  Sensors[LiDAR and cameras] --> Pi
  Pi -->|Motion requests over USB CDC| MCU[STM32G474]
  MCU -->|Counts, heading and faults| Pi
  IMU[BNO085 IMU] --> MCU
  MCU --> Driver[Two DRV8871 drivers]
  Driver --> Motors[Left and right motors]
  Motors -->|Encoder feedback| MCU
  Pi --> Adapter[Bus servo adapter]
  Adapter --> Arm[SO-101 follower arm]
```

The arrows show information and control paths. Power distribution is tracked [separately](../../hardware/electrical/README.md).

The base bridge connects the STM32 link to ROS through `ros2_control`. The [leader arm](../decisions/D04-arm-configuration.md) is not on the rover, and the [arm lift](../decisions/D08-arm-lift.md) is not shown until it is designed.

## Integration boundaries

- Prove manual drive and loss-of-command behaviour before adding autonomous commands.
- Compare wheel odometry with a measured course. Record the surface and any wheel slip.
- Test manipulation with the base stationary before combining motion and reach.

See the [interface proposal](interfaces.md) before implementing either end of the Pi link.
