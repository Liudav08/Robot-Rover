# STM32G474 firmware

Target board: WeAct STM32G474CEU6, flashed with an ST-Link V2. It connects to the Pi over [USB CDC](../docs/decisions/D05-host-communication.md).

Planned responsibilities are encoder sampling, IMU reading, wheel speed control, driver output and command expiry. No flashable firmware is included yet.

## First implementation

1. Record the board revision, toolchain version and [pin assignments](../hardware/electrical/pinout.csv).
2. Capture signed counts for one full output revolution on each side. Record the decoding mode and gear ratio.
3. Test the [command parser](../docs/architecture/interfaces.md) with valid, malformed, repeated and expired frames.
4. Record the control period, output limits and behaviour on boot, reset and disconnect. Verify that restoring a link alone cannot restart motion.

Add reproducible build, flash and serial monitor commands with the first firmware commit. Keep board-specific constants together and label all units.
