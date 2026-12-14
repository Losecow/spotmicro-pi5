"""Camera Module 3 bracket for the already-printed SpotMicro head (F_cover).

The bracket lies flat on the back faces of the two pillars beside the head's
centre window (window 24.6 mm wide, pillar flanges 1.7 mm each), and is glued
there with a dab of hot glue. The camera board presses onto four thin pins on
the bracket's back, lens forward through a 14 mm hole. No screws.

Local frame (mm): u across the head (= body y), v up along the slanted face,
w through the bracket toward the body. w = 0 is the face touching the pillars.
"""
import numpy as np
import trimesh
from trimesh.creation import box, cylinder, cone

W, H, T = 28.0, 42.0, 2.4          # bracket: flange outer edge to edge, height along face, thickness
BOARD = (25.0, 24.0)               # Camera Module 3 board
HOLE_DX, HOLE_DY = 21.0, 12.5      # M2 hole spacing
TOP_TO_HOLE = 2.0                  # top hole row 2 mm below the board's top edge
LENS_HOLE = 14.0                   # through-hole for the lens block (generous)
STAND_D, STAND_H = 4.0, 1.0        # small pads so parts on the board's front clear the bracket
PIN_D, PIN_H, PIN_TIP = 1.6, 2.4, 0.5   # holes measured ~2.0 mm: board drops on, may rattle

# Board placed so the lens (about 9.5 mm below the top edge) sits at the bracket centre.
board_top_v = 9.5
holes = [(sx * HOLE_DX / 2, board_top_v - TOP_TO_HOLE - r * HOLE_DY) for sx in (-1, 1) for r in (0, 1)]
lens_v = board_top_v - 9.25        # between the two plausible lens heights (8.25 / 9.5 below top)


def build():
    parts = [box(extents=(W, H, T))]
    parts[0].apply_translation((0, 0, T / 2))
    for u, v in holes:
        s = cylinder(radius=STAND_D / 2, height=STAND_H, sections=32); s.apply_translation((u, v, T + STAND_H / 2)); parts.append(s)
        p = cylinder(radius=PIN_D / 2, height=PIN_H, sections=24); p.apply_translation((u, v, T + STAND_H + PIN_H / 2)); parts.append(p)
        c = cone(radius=PIN_D / 2, height=PIN_TIP, sections=24); c.apply_translation((u, v, T + STAND_H + PIN_H)); parts.append(c)
    solid = trimesh.boolean.union(parts, engine="manifold")
    hole = cylinder(radius=LENS_HOLE / 2, height=20, sections=64); hole.apply_translation((0, lens_v, 0))
    return trimesh.boolean.difference([solid, hole], engine="manifold")


if __name__ == "__main__":
    m = build()
    m.export("cam_bracket_local.stl")
    print("watertight", m.is_watertight, "extents", m.extents.round(2), "volume cm3", round(m.volume / 1000, 2))
    # board outline check: board must stay inside the bracket in u, holes inside board
    print("board v range", board_top_v - BOARD[1], board_top_v, "bracket v range", -H / 2, H / 2)
