# Power and wiring review

One 3S LiPo supplies separate compute, drive and arm branches. This is a design record. The layout below is selected in [D06](../../docs/decisions/D06-power-and-emergency-stop.md) but has not been reviewed as a schematic or tested.

```mermaid
flowchart LR
  Battery[3S LiPo, XT60] --> Main[Main fuse 15 A] --> Switch[Main switch] --> Split[Splice]
  Split --> PiFuse[Fuse 5 A] --> Reg[P23C 5 V 5 A] --> Pi[Pi 5, STM32 and USB devices]
  Split --> Relay[Relay contact 40 A] --> Box[Fuse box]
  Box -->|5 A| Drive[Two DRV8871 drivers]
  Box -->|5 A| Arm[Follower arm adapter]
  Box --> Spare[Spare, reserved for lift]
  Stop[Emergency stop, NC contact] -.->|Coil supply| Relay
```

Fit a flyback diode (FR207) across the relay coil with its stripe on the positive side. Both fuse box inputs connect to the relay contact, so everything on the fuse box loses power on an emergency stop.

| Branch | Loads | Review before approving the schematic |
| --- | --- | --- |
| Drive | Two DRV8871 drivers and two gearmotors | Pack voltage range, stall current per channel, transient handling |
| Compute | Pi, cooler, USB peripherals, STM32 and IMU | Regulator input range, output under load, cable drop and backfeed paths |
| Arm | Bus servos and adapter | Six 12 V servos, simultaneous peak demand and isolation of actuator power |

For each branch record the source, voltage range, continuous and peak current, connector, conductor size, return path, protection and disconnect. Link supporting datasheets and measured values.

Keep the [pin map](pinout.csv) aligned with the [schematic](schematics/README.md) and firmware revision. Unassigned rows are unresolved.

Wiring started as of 2026-12-27. The implemented connections and verification results still need to be recorded; see the [project update](../../docs/build-log/2026-12-27-Project-Update.md).