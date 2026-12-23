# Design decisions

| ID | Open question | Evidence needed |
| --- | --- | --- |
| [D01](D01-drivetrain.md) | Two driven wheels with a passive caster | Pending drivetrain and odometry testing |
| D02 | AT8236 board or Cytron dual driver? | Exact board revision, voltage range, motor stall current and thermal limits |
| D03 | BNO085 or MPU6050? | Driver support, noise measurements and mounting clearance |
| D04 | One or two SO-101 arms? | Reach, tipping margin, peak current and total cost |
| [D05](D05-host-communication.md) | USB CDC selected | Pending latency, reliability and disconnect testing |

For each resolved item create `DNN-short-title.md` here and link it from the table. Record the date, participants, alternatives, evidence, decision, consequences and what would trigger a review.
