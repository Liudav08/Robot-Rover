# System architecture

The proposed split keeps wheel control on the STM32G474. The Pi handles the sensor streams, operator commands and future navigation stack.

```mermaid
flowchart TD
  Operator[Operator] --> Pi[Raspberry Pi 5 / ROS 2]
  Sensors[LiDAR, camera and IMU] --> Pi
  Pi -->|Motion requests| MCU[STM32G474]
  MCU -->|Counts and faults| Pi
  MCU --> Driver[Dual motor driver]
  Driver --> Motors[Left and right motors]
  Motors -->|Encoder feedback| MCU
  Pi --> Adapter[Bus servo adapter]
  Adapter --> Arm[SO-101 arm]
```

The arrows show information and control paths. Power distribution is tracked [separately](../../hardware/electrical/README.md).

## Integration boundaries

- Prove manual drive and loss-of-command behaviour before adding autonomous commands.
- Compare wheel odometry with a measured course. Record the surface and any track slip.
- Test manipulation with the base stationary before combining motion and reach.

See the [interface proposal](interfaces.md) before implementing either end of the Pi link.
