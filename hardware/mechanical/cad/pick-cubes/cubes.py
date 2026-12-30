# /// script
# requires-python = ">=3.10,<3.14"
# dependencies = ["build123d==0.10.0"]
# ///
"""Makes the pick-up cubes. Run it with:  uv run cubes.py

Change a number below and run it again to replace every STL and STEP file.
All sizes are in millimetres. Parts are modelled the way they print, so +Z is up on the
printer and is the BACK of a cube in use. The dovetail grooves are on the top and bottom (+Y, -Y).
"""

from pathlib import Path

from build123d import (Align, Axis, Box, Compound, Cylinder, Polyline, Pos, Rot, chamfer,
                       export_step, export_stl, extrude, make_face)

HERE = Path(__file__).resolve().parent
PRINTS = HERE.parents[1] / 'prints' / 'Pick-Cubes'

# Cube side -> the coin its pocket fits
CUBES = {25: 'dime', 30: 'dime', 40: 'quarter'}
COINS = {'dime': 18.03, 'quarter': 23.88}    # Canadian coin diameters
COIN_GAP = 0.5            # pocket diameter minus coin diameter

EDGE = 0.6                # chamfer on the cube's outside edges
FRONT = 2.4               # thickness of the front face

# Sliding dovetail joint. The same on every cube, so any two sizes join
NECK, BASE, DEEP = 6.0, 9.0, 2.0    # width at the surface, width inside, depth
STOP = 3.0                # the groove ends this far from the front, so fronts line up
KEY_LENGTH = 20.0
KEY_GAP = 0.15            # gap on each side. Smaller is tighter
KEY_GAPS_TO_TEST = (0.10, 0.15, 0.20)

# Lid: a plug with four arms that sit in a recess, so it can't push in or turn
PLUG = 5.0                # how far the lid goes into the pocket
ARM_WIDTH, ARM_THICK, ARM_REACH = 4.8, 2.4, 3.8
LID_GAP = 0.15
RIB = 0.30                # ribs that crush slightly to hold the lid. Bigger is tighter
RIBS_TO_TEST = (0.25, 0.30, 0.40)

SPACERS = (1, 2, 4, 8)    # thicknesses that add up to anything from 1 to 15
THINNEST = 1.2            # stop if any wall comes out thinner than this

UP = (Align.CENTER, Align.CENTER, Align.MIN)


def pocket(coin):
    return COINS[coin] + COIN_GAP


def dovetail(gap=0.0):
    """Half of the joint's outline, with its narrow end on y=0 and going down to -DEEP."""
    neck, base, deep = NECK / 2 - gap, BASE / 2 - gap, DEEP - gap
    outline = Polyline((-neck, 0), (neck, 0), (base, -deep), (-base, -deep), close=True)
    return make_face(outline)


def arms(length, width, thick):
    bar = Box(2 * length, width, thick, align=UP)
    return Rot(0, 0, 45) * bar + Rot(0, 0, -45) * bar


def cut_back(body, side, coin):
    """Cut the pocket, lid recess and grooves into the back of a block whose back is at z=0."""
    radius = pocket(coin) / 2
    reach = radius + ARM_REACH
    body -= Pos(0, 0, -(ARM_THICK + 0.1)) * arms(reach + LID_GAP, ARM_WIDTH + 2 * LID_GAP, 10)
    # A slot under the end of one arm, to lever the lid out with a small screwdriver
    slot = Box(3.5, 2.5, 10, align=(Align.MIN, Align.CENTER, Align.MIN))
    body -= Rot(0, 0, 45) * Pos(reach - 2, 0, -(ARM_THICK + 1.6)) * slot
    wall = side / 2 - DEEP - radius
    corner = side / 2 - (reach + LID_GAP + ARM_WIDTH / 2 + LID_GAP) / 2 ** 0.5
    if min(wall, corner) < THINNEST:
        raise SystemExit(f'{side} mm cube: walls of {wall:.2f} and {corner:.2f} mm are too thin')
    return body


def grooves(side, length):
    cutter = extrude(dovetail(), length)
    top = Pos(0, side / 2, 0) * cutter
    return top + Rot(0, 0, 180) * top


def cube(side, coin):
    body = Box(side, side, side, align=UP)
    body = chamfer(body.edges(), EDGE)
    body -= Pos(0, 0, FRONT) * Cylinder(pocket(coin) / 2, side, align=UP)
    body -= Pos(0, 0, STOP) * grooves(side, side)
    return Pos(0, 0, side) * cut_back(Pos(0, 0, -side) * body, side, coin)


def lid(coin, rib=RIB):
    """Prints with its outside face on the bed."""
    radius = pocket(coin) / 2 - LID_GAP
    part = Cylinder(radius, PLUG, align=UP)
    part += arms(pocket(coin) / 2 + ARM_REACH, ARM_WIDTH, ARM_THICK)
    for turn in range(0, 360, 90):
        part += Rot(0, 0, turn) * Pos(radius + rib - 0.8, 0, 0) * Cylinder(0.8, PLUG - 0.6, align=UP)
    return part


def key(gap=KEY_GAP, marks=0):
    half = dovetail(gap)
    # The two halves meet at the surface of the cubes
    part = extrude(half, KEY_LENGTH) + Rot(0, 0, 180) * extrude(half, KEY_LENGTH)
    part = chamfer(part.edges().group_by(Axis.Z)[0] + part.edges().group_by(Axis.Z)[-1], 0.4)
    for i in range(marks):      # dents in the end, to tell the test keys apart
        part -= Pos(2.2 * (i - (marks - 1) / 2), 0, KEY_LENGTH - 0.6) * Cylinder(0.6, 1, align=UP)
    return part


def spacers(coin):
    size = COINS[coin] - 0.1
    return [Pos(i * (size + 4), 0, 0) * Cylinder(size / 2, thick, align=UP)
            for i, thick in enumerate(SPACERS)]


def fit_test():
    """The back 12 mm of the smallest cube, with keys and lids of three tightnesses."""
    side, coin = 25, 'dime'
    block = Pos(0, 0, -12) * Box(side, side, 12, align=UP)
    block -= Pos(0, 0, -12) * Cylinder(pocket(coin) / 2, 20, align=UP)
    block -= Pos(0, 0, -12) * grooves(side, 20)
    parts = [Pos(0, 0, 12) * cut_back(block, side, coin)]
    for i, (gap, rib) in enumerate(zip(KEY_GAPS_TO_TEST, RIBS_TO_TEST)):
        parts.append(Pos(24 + i * 14, 0, 0) * key(gap, marks=i + 1))
        dents = lid(coin, rib)
        for n in range(i + 1):
            dents -= Pos(3 * (n - i / 2), 0, PLUG - 0.8) * Cylinder(0.9, 2, align=UP)
        parts.append(Pos(i * 32, 34, 0) * dents)
    return parts


def main():
    PRINTS.mkdir(parents=True, exist_ok=True)
    made = {'joining-key': key(), 'fit-test': Compound(children=fit_test())}
    for side, coin in CUBES.items():
        made[f'cube-{side}mm'] = cube(side, coin)
    for coin in sorted(set(CUBES.values())):
        made[f'lid-{coin}'] = lid(coin)
        made[f'spacers-{coin}'] = Compound(children=spacers(coin))
    for name, part in made.items():
        if not part.is_valid:
            raise SystemExit(f'{name} is not a valid solid')
        export_stl(part, str(PRINTS / f'{name}.stl'), tolerance=0.02, angular_tolerance=0.2)
        if not name.startswith(('fit', 'spacers')):
            export_step(part, str(HERE / f'{name}.step'))
        size = part.bounding_box().size
        print(f'{name:16} {size.X:6.1f} x {size.Y:5.1f} x {size.Z:5.1f} mm  {part.volume / 1000:6.2f} cm3')


if __name__ == '__main__':
    main()
