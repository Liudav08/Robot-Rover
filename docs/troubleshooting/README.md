# Troubleshooting

These are diagnostic starting points. Record confirmed fixes with the affected revision and a link to the retest.

| Symptom | First checks | Evidence |
| --- | --- | --- |
| Pi restarts during drive | Review supply logs and compare with actuator-disabled baseline | Rail measurements and timestamped system logs |
| Rover turns on a straight command | Compare left and right command signs, encoder counts and mechanical drag | T02 report |
| Map appears rotated or doubled | Check sensor frame orientation, timestamps and odometry scale | Frame diagram and T04–T05 results |
| Arm does not respond | Compare configured IDs, adapter port and servo variant with the build record | Device list and fault codes |

Suspend motion testing after unexpected movement or a stop failure. Track the cause and repeat T03 before resuming.
