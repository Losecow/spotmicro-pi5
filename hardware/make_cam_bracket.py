"""Camera Module 3 bracket for the printed SpotMicro head (F_cover). Glued behind the middle window.

Lens position differs from Camera Module 2: on Camera Module 3 the lens sits close to the ribbon edge.
Earlier prints: the first bracket snapped (thin pins), the next two had the pins off the board holes by about 2 mm.
This version moves the board and pins 2 mm toward the ribbon and keeps the window where it was.
The 14.25 mm lens offset was estimated from a photo of the previous fit.
Local frame (mm): u across the head, v up along the face, w through the bracket toward the body.
Run: python3 hardware/make_cam_bracket.py   (needs trimesh, manifold3d)
"""
from pathlib import Path

import trimesh
from trimesh.creation import box, cylinder, cone

W, H, T = 28.0, 42.0, 3.2
BOARD = (25.0, 24.0)
HOLE_DX, HOLE_DY = 21.0, 12.5
TOP_TO_HOLE = 2.0
LENS_SQ = 12.6   # Camera Module 3 lens housing is 10.8 x 10.8 mm square; 0.6 mm clearance each side
STAND_D, STAND_H = 5.0, 1.0
PIN_D, PIN_H, PIN_TIP = 1.8, 1.6, 0.5
FILLET_D, FILLET_H = 3.0, 0.6        # cone at the pin root (sits on the stand pad)
GAP = 0.4                            # board-to-rail clearance
RAIL_H = STAND_H + 1.2               # rail height above the plate face (pad + board thickness)

board_top_v = 14.5        # edge opposite the ribbon 
holes = [(sx * HOLE_DX / 2, board_top_v - TOP_TO_HOLE - r * HOLE_DY) for sx in (-1, 1) for r in (0, 1)]
lens_v = board_top_v - 14.25   # lens center is about 14.25 mm from the far edge; window stays at v = 0.25
bv0, bv1 = board_top_v - BOARD[1], board_top_v          # board v range


def at(m, x, y, z):
    m.apply_translation((x, y, z)); return m


def build():
    parts = [at(box(extents=(W, H, T)), 0, 0, T / 2)]
    for u, v in holes:
        parts.append(at(cylinder(radius=STAND_D / 2, height=STAND_H, sections=40), u, v, T + STAND_H / 2))
        z = T + STAND_H
        fil = cone(radius=FILLET_D / 2, height=FILLET_H * FILLET_D / (FILLET_D - PIN_D), sections=32)
        parts.append(at(fil, u, v, z))
        parts.append(at(cylinder(radius=PIN_D / 2, height=PIN_H, sections=32), u, v, z + PIN_H / 2))
        parts.append(at(cone(radius=PIN_D / 2, height=PIN_TIP, sections=32), u, v, z + PIN_H))
    # side rails: from the board edge + gap out to the bracket edge, along the board's height
    ri = BOARD[0] / 2 + GAP
    rw = W / 2 - ri
    rv0, rv1 = bv0 + 3.0, bv1 + GAP + 1.6             # leave the bottom 3 mm of the side open too
    for s in (-1, 1):
        parts.append(at(box(extents=(rw, rv1 - rv0, RAIL_H)), s * (ri + rw / 2), (rv0 + rv1) / 2, T + RAIL_H / 2))
    # top rail
    tv0 = bv1 + GAP
    parts.append(at(box(extents=(W, 1.6, RAIL_H)), 0, tv0 + 0.8, T + RAIL_H / 2))
    solid = trimesh.boolean.union(parts, engine="manifold")
    hole = at(box(extents=(LENS_SQ, LENS_SQ, 20)), 0, lens_v, 0)
    return trimesh.boolean.difference([solid, hole], engine="manifold")


if __name__ == "__main__":
    m = build()
    m.export(Path(__file__).with_name("cam_bracket.stl"))
    print("watertight", m.is_watertight, "extents", m.extents.round(2), "volume cm3", round(m.volume / 1000, 2))
    print("rail inner gap u", 2 * (BOARD[0] / 2 + GAP), "rail wall", W / 2 - BOARD[0] / 2 - GAP)
