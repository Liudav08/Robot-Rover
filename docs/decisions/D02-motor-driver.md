# D02: Motor Driver

## Decision

Use two Adafruit DRV8871 breakouts (product 3190), one per drive motor.

## Rationale

- The 6.5 to 45 V supply range covers a 3S pack.
- Two logic inputs per motor take PWM directly from the STM32G474.
- Built-in current limiting, about 2 A with the fitted 30 kΩ resistor and 3.6 A peak for the driver.
- One failed channel can be replaced on its own.

## Alternatives considered

- AT8236 board.
- Cytron dual driver.

## Validation required

- Motor stall current against the 2 A limit.
- Driver temperature under sustained load.
- Motor output stays off during STM32 boot and reset.

## Status

Selected, pending hardware validation.

## References

- [Adafruit DRV8871 guide](https://learn.adafruit.com/adafruit-drv8871-brushed-dc-motor-driver-breakout)
