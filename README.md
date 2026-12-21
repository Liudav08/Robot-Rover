# Robot Rover

A student-built mobile robot for indoor mapping, autonomous navigation and object pickup. The first milestone is a manually driven base that stops reliably when it loses commands.

**Status · Design and integration planning**

The component list and interfaces are proposals. No hardware tests have been recorded here yet.

## Start here

1. Review the [system diagram](docs/architecture/README.md) and [open design decisions](docs/decisions/README.md).
2. Check the [parts list](hardware/bom.csv) against the hardware on hand.
3. Pick a [milestone](docs/planning/README.md) and open an issue with an owner and a test.
4. Work through the [integration checklist](docs/assembly/README.md) and save a [test report](tests/results/TEMPLATE.md).

## Project map

| Work area | Where to start |
| --- | --- |
| Mechanical | [Chassis and arm](hardware/mechanical/README.md) · [CAD](hardware/mechanical/cad/README.md) · [Prints](hardware/mechanical/prints/README.md) |
| Electrical | [Power and wiring](hardware/electrical/README.md) · [Pin map](hardware/electrical/pinout.csv) · [Schematics](hardware/electrical/schematics/README.md) |
| Embedded | [ESP32-S3 motor control](firmware/README.md) |
| Software | [Raspberry Pi and ROS 2](software/README.md) · [Interface contract](docs/architecture/interfaces.md) |
| Validation | [Test plan](tests/README.md) · [Troubleshooting](docs/troubleshooting/README.md) |
| Team | [Contributing](CONTRIBUTING.md) · [Build log](docs/build-log/README.md) · [Media](docs/media/README.md) · [References](docs/references/README.md) |
