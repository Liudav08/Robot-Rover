# Assembly and integration checklist

Record the build revision, operator and date in the [build log](../build-log/README.md). These are review checkpoints for the team. The final wiring diagram and operating procedure are pending.

- [ ] Match actual part numbers and board revisions to the BOM.
- [ ] Check the unpowered chassis for interference, loose mounts and cable strain.
- [ ] Review the schematic, pin map, supply limits, protection and emergency disconnect with a second teammate before applying power.
- [ ] Document the approved power-up and shutdown sequence for this revision.
- [ ] Verify compute and sensor communication with actuator power isolated.
- [ ] Review the test fixture, motion limits and independent stop method before drive testing.
- [ ] Complete T01–T03 before free driving. Log faults and repeat affected checks after fixes.
- [ ] Record sensor offsets and calibration before navigation trials.
- [ ] Review stability and arm travel separately before manipulation trials.

[Open the test plan](../../tests/README.md)
