# D06: Power Distribution and Emergency Stop

## Decision

Run the rover from one 3S LiPo. Split compute from the actuators after the main switch, and let the emergency stop cut the actuators only.

The emergency stop button switches the coil of a 12 V 40 A normally open relay. The relay contact carries the drive and arm current.

See the [power diagram](../../hardware/electrical/README.md).

## Rationale

- The button's contacts are not rated to break motor current on DC, so a relay carries the load.
- Pressing the button, or losing the coil supply, opens the relay.
- The Pi and STM32 stay powered after a stop and can record what happened.
- Each branch has its own fuse.

## Alternatives considered

- Emergency stop directly in the actuator supply.
- Emergency stop cutting the whole rover.

## Validation required

- The button removes drive and arm power under load.
- Releasing the button does not restart motion. Firmware must require an explicit re-enable.
- Pi supply voltage holds during drive and arm peaks.
- Main switch contact rating against measured current.

## Status

Selected, pending schematic review and hardware validation. The coil supply tap point and its protection are undecided.
