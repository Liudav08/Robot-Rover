# D04: Arm Configuration

## Decision

Mount one SO-101 follower arm on the rover. Build a separate SO-101 leader arm for teleoperation, which stays off the rover.

| Arm | Servos | Supply |
| --- | --- | --- |
| Follower | 6 × STS3215-C018, 12 V | Rover arm branch, or a 12 V 5 A wall supply on the bench |
| Leader | 1 × C001, 2 × C044, 3 × C046, 7.4 V type | 5 V 3 A wall supply |

Each arm has its own Waveshare Bus Servo Adapter (A), with the jumpers set to B for USB.

## Rationale

- One arm keeps weight, tipping risk and peak current down.
- 12 V servos run from the 3S pack without another regulator.
- The leader arm gives direct manual control and can record demonstrations.

## Alternatives considered

- Two arms on the rover.

## Validation required

- Reach and tipping margin at full extension.
- Peak arm current against the 5 A branch fuse and adapter limit.
- Follower adapter input stays inside its 9 to 12.6 V range.

## Status

Selected. As of 2026-12-27, the follower arm is built, calibrated, and tested; it works and can be controlled from the computer. The leader arm is being built and was expected to be finished today. The computer that hosts the leader arm is undecided. See [project update](../build-log/2026-12-27-Project-Update.md).
