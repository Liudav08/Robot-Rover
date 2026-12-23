# Design decisions

| ID | Decision | Evidence needed |
| --- | --- | --- |
| [D01](D01-drivetrain.md) | Two driven wheels with a passive caster | Pending drivetrain and odometry testing |
| [D02](D02-motor-driver.md) | Two DRV8871 drivers | Pending stall current and thermal testing |
| [D03](D03-imu.md) | BNO085 on the STM32 over UART-RVC | Pending drift, noise and mounting checks |
| [D04](D04-arm-configuration.md) | One follower arm on the rover with a separate leader arm | Pending reach, tipping and peak current testing |
| [D05](D05-host-communication.md) | USB CDC selected | Pending latency, reliability and disconnect testing |
| [D06](D06-power-and-emergency-stop.md) | Single 3S pack with a relay emergency stop on the actuators | Pending schematic review and stop testing |
| [D07](D07-ros-middleware.md) | Cyclone DDS on every machine | Pending sensor topic rates over Wi-Fi |
| [D08](D08-arm-lift.md) | Arm lift, design deferred | Pending mechanical design and stability review |

For each resolved item create `DNN-short-title.md` here and link it from the table. Record the date, participants, alternatives, evidence, decision, consequences and what would trigger a review.
