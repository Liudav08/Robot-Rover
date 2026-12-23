# D03: IMU

## Decision

Use the Adafruit BNO085 breakout (product 4754), wired to the STM32G474 in UART-RVC mode.

## Rationale

- Sensor fusion runs on the IMU, so no filter is needed in firmware.
- UART-RVC streams yaw, pitch, roll and acceleration without any sensor configuration.
- The STM32 can timestamp heading together with the encoder counts.

## Alternatives considered

- MPU6050, which needs external fusion.

## Validation required

- Heading drift at rest and after repeated turns.
- Noise with the drive motors running.
- Mounting position and orientation relative to base_link.

## Consequences

UART-RVC does not report angular rate. If odometry fusion needs gyro data, the sensor has to move to another interface.

## Status

Selected, pending hardware validation.

## References

- [Adafruit BNO085 guide](https://learn.adafruit.com/adafruit-9-dof-orientation-imu-fusion-breakout-bno085)
