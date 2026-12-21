# Power and wiring review

The candidate supply is a 3S LiPo with separate drive, compute and arm branches. This is a design record. Wiring and protection values are still open.

| Branch | Loads | Review before approving the schematic |
| --- | --- | --- |
| Drive | Dual driver and two gearmotors | Pack voltage range, stall current per channel, transient handling |
| Compute | Pi, cooler, USB peripherals and controller | Regulator input range, output under load, cable drop and backfeed paths |
| Arm | Bus servos and adapter | Exact servo variant, simultaneous peak demand and isolation of actuator power |

For each branch record the source, voltage range, continuous and peak current, connector, conductor size, return path, protection and disconnect. Link supporting datasheets and measured values.

Keep the [pin map](pinout.csv) aligned with the [schematic](schematics/README.md) and firmware revision. Unassigned rows are unresolved.
