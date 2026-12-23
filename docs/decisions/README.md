# Design decisions

| ID | Open question | Evidence needed |
| --- | --- | --- |
| D01 | Tracks or wheels with a caster? | Turning current, slip, print time and mounting geometry |
| D02 | AT8236 board or Cytron dual driver? | Exact board revision, voltage range, motor stall current and thermal limits |
| D03 | BNO085 or MPU6050? | Driver support, noise measurements and mounting clearance |
| D04 | One or two SO-101 arms? | Reach, tipping margin, peak current and total cost |
| D05 | How will the Pi communicate with the STM32G474? | Device availability, measured latency and disconnect behaviour |

For each resolved item create `DNN-short-title.md` here and link it from the table. Record the date, participants, alternatives, evidence, decision, consequences and what would trigger a review.
