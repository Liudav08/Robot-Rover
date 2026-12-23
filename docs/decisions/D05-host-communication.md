# D05: Host Communication

## Decision

Use USB CDC for communication between the Raspberry Pi 5 and STM32G474CEU6. Keep UART as the backup link.

## Rationale

- No additional communication hardware required.
- Simplified wiring and Linux integration.
- Sufficient bandwidth for motor commands and encoder feedback.
- Reduced hardware complexity for the MVP.

## Alternatives considered

- UART, kept as the backup
- CAN bus

## Validation required

- Reliable USB enumeration.
- Communication latency and reliability.
- Safe motor stopping on command loss.
- Recovery following USB disconnection.

## Status

Selected, pending hardware validation. Packet format, update frequencies and safety timeout remain undecided.
