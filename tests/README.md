# Verification plan

All formal tests are pending. Use the [integration checklist](../docs/assembly/README.md) and copy the [report template](results/TEMPLATE.md) for each run.

| ID | Test | Pass condition |
| --- | --- | --- |
| T01 | Review power measurements under the approved load cases | Each rail stays inside documented limits and the Pi does not reset |
| T02 | Compare each drive side with its command on a secured fixture | Correct side, direction and encoder sign for both directions |
| T03 | Interrupt commands on the fixture and restore the link | Output stops within the agreed timeout and stays disabled until re-enabled |
| T04 | Compare straight travel and a marked turn with odometry | Distance and heading errors meet the recorded tolerances |
| T05 | Compare scan data against a fixed target | Range error and update rate meet the recorded limits |
| T06 | Navigate a measured route under supervision | Stops within the goal boundary without contact or intervention |
| T07 | Pick and place a reference object | Releases in the target area without tipping or shifting the base |

Mark a test blocked if its limits, prerequisites or stop procedure are missing. Link failed runs to issues and keep the original report after a retest.

The follower arm was reported tested, working, computer-controlled and calibrated on 2026-12-27; test details were not recorded. This does not establish a result for T07. See the [project update](../docs/build-log/2026-12-27-Project-Update.md).