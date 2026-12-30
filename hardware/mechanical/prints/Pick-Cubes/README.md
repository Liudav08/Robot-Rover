# Pick-up cubes

**Proposal, not agreed or printed yet.** Cubes for the arm to find and pick up. They join together, and open so weight can be added.

![An opened cube with coins, two cubes sliding onto a key, a stack of three sizes, and a key](preview.png)

*Left to right: an opened 40 mm cube with coins and its lid, a 25 mm cube sliding onto a 30 mm one, all three stacked, and the joining key. The faces shown are the backs.*

| Cube | Lid and spacers | Space for coins | Fit in the gripper |
| --- | --- | --- | --- |
| 25 mm | dime | 17.6 mm deep | Good |
| **30 mm, start here** | dime | 22.6 mm deep | Best: the jaws are almost parallel at this width |
| 40 mm | quarter | 32.6 mm deep | Usable: the jaws open into a slight V |

The fit comes from the SO-101 computer model, not from the real gripper.

## Print these first

1. `fit-test.stl`: the back of a 25 mm cube, with three keys and three lids. More dents means a looser key or a tighter lid. Pick the key that slides with light finger pressure and the lid that stays in when shaken.
2. If the best ones aren't number 2, change `KEY_GAP` and `RIB` in [cubes.py](../../cad/pick-cubes/cubes.py) and run it again.
3. Then print one `cube-30mm.stl`, a `lid-dime.stl` and a `spacers-dime.stl`. For each joint, add one `joining-key.stl`.

Print everything the way up it loads. Nothing needs supports. Use a bright, matte colour that isn't on the arm, in the room or on the floor, because the first detector goes by colour. The detector's starting colour range is for green.

## Using them

- **Joining:** slide a key into the groove on top of one cube until it stops. Then slide the next cube onto it from the front. The fronts line up, whatever the sizes. To separate them, slide the top cube forward.
- **Adding weight:** stack Canadian dimes or quarters in the pocket and fill the rest with spacers (1, 2, 4 and 8 mm), so nothing can move. Then press the lid in. Lever it out with a small screwdriver at the notch.

## Why a sliding key and not pegs

Pegs hold a stack together by friction, so a cube could drop off when the arm lifts the one above. The key's wedge shape can't be pulled out upwards. It can only slide out from the back. The lid is on the back for the same reason: it carries none of the stack's weight.

Still to check on a real print: that the key's friction stops cubes sliding apart while the arm moves, and how much weight the arm can hold.

## Changing the design

Edit the numbers at the top of [cubes.py](../../cad/pick-cubes/cubes.py). With [uv](https://docs.astral.sh/uv/) installed, run `uv run cubes.py` from its folder. It replaces every STL here and the STEP files beside it. The first run downloads the CAD library, about 200 MB.
