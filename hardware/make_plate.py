"""Electronics plate v2 for SpotMicro + Raspberry Pi 5 + 2x PCA9685 + BNO055.

Coordinates are the body frame used by the 3D viewer (mm): x toward the tail
(head is -x), y to the robot's right, z up. The plate top is at z = -12.1.
The STL is exported flat for printing (plate bottom at z = 0, bosses up).
"""
import json
import numpy as np
import trimesh
from trimesh.creation import box, cylinder

T = 2.9                    # plate thickness (same as original)
Z0 = -15.0                 # plate bottom in body frame
X0, X1 = -62.0, 57.0       # ~5 mm gap to each shoulder frame for servo cables
Y0, Y1 = -58.5, 48.5       # same width as original: rests on the side-plate ledges
BOSS_H, BOSS_D = 5.0, 6.0
# Screwless: a plain locating pin on each boss, a little thinner than the board holes
# (Pi 5 holes are 2.7 mm). Boards just drop on and may rattle slightly.
PIN_H, PIN_TIP = 3.6, 0.8               # pin straight length, cone tip
PIN_D_PI, PIN_D_PCA = 2.3, 2.6          # Pi holes 2.7; PCA9685 holes measured just under 3.0

# ---- component placement (centre x, y, size along x, size along y, rotated?) ----
PI = dict(c=(-18.5, -24.0), size=(85, 56))            # ports face +x (tail)
PCA1 = dict(c=(-29.75, 21.7), size=(62.5, 25.4))      # PCA9685, head side
PCA2 = dict(c=(42.7, 10.25), size=(25.4, 62.5))       # PCA9685, tail side, turned 90 deg
IMU = dict(c=(14.15, 27.35), size=(20.3, 26.7))       # BNO055, turned 90 deg, taped

def holes_pi():
    cx, cy = PI["c"]; x0, y0 = cx - 42.5, cy - 28
    return [(x0 + 3.5 + dx, y0 + 3.5 + dy) for dx in (0, 58) for dy in (0, 49)]

def holes_pca(p, rotated):
    cx, cy = p["c"]; a, b = (9.5, 28.0) if rotated else (28.0, 9.5)
    return [(cx + sx * a, cy + sy * b) for sx in (-1, 1) for sy in (-1, 1)]

BOSSES = holes_pi() + holes_pca(PCA1, False) + holes_pca(PCA2, True)

# cable windows (x0, x1, y0, y1): UBEC/battery wires up to the boards
WINDOWS = [(28, 56, -52, -25),   # beside the Pi's USB end
           (3, 27, 4, 12)]       # between Pi and IMU, near PCA1 power terminal
# zip-tie slots for the two UBECs hanging under the plate (4 x 2 mm each).
# Straps run along x around each UBEC's ends, so nothing passes between UBEC and battery.
UBECS = [(0.0, -38.0), (8.0, 30.0)]        # UBEC centres (x, y); each 45 (x) x 20 (y)
SLOT_Y = {-38.0: (-43, -33), 30.0: (25, 33)}
SLOTS = []
for cx, cy in UBECS:
    for x in (cx - 22.5 - 1.8, cx + 22.5 + 1.8):
        for y in SLOT_Y[cy]:
            SLOTS.append((x, y))

# Side-plate channels (measured from the original side-plate STLs, body frame):
#   plate edges sit inside a C-channel; screw bosses fill the channel near the ends,
#   so the edge strips are notched there. Posts inside the channel stop the plate lifting.
CH_L = (-57.8, -53.3)        # left channel interior in y (wall inner face .. lip edge)
CH_R = (43.2, 48.5)          # right channel interior in y
CH_CLEAR = (-44.0, 40.5)     # x range where both channels are empty at plate height
NOTCH_EXTRA = 0.5
POSTS_X = (-30.0, 0.0, 30.0)
POST = {"L": ((-57.2, -54.4), 8.8), "R": ((44.2, 47.6), 9.3)}  # (y range, top z): 0.5 below each top lip


def build():
    plate = box(extents=(X1 - X0, Y1 - Y0, T))
    plate.apply_translation(((X0 + X1) / 2, (Y0 + Y1) / 2, Z0 + T / 2))
    parts = [plate]
    for k, (x, y) in enumerate(BOSSES):
        PIN_D = PIN_D_PI if k < 4 else PIN_D_PCA
        c = cylinder(radius=BOSS_D / 2, height=BOSS_H, sections=48)
        c.apply_translation((x, y, Z0 + T + BOSS_H / 2))
        parts.append(c)
        pin = cylinder(radius=PIN_D / 2, height=PIN_H, sections=32)
        pin.apply_translation((x, y, Z0 + T + BOSS_H + PIN_H / 2)); parts.append(pin)
        tip = trimesh.creation.cone(radius=PIN_D / 2, height=PIN_TIP, sections=32)
        tip.apply_translation((x, y, Z0 + T + BOSS_H + PIN_H)); parts.append(tip)
    # BNO055: no locating lip (board size not measured); it sits flat on double-sided tape
    for side, ((ya, yb), ztop) in POST.items():
        for x in POSTS_X:
            h = ztop - (Z0 + T)
            pbox = box(extents=(4.0, yb - ya, h)); pbox.apply_translation((x, (ya + yb) / 2, Z0 + T + h / 2)); parts.append(pbox)
    solid = trimesh.boolean.union(parts, engine="manifold")

    cuts = []
    for x0, x1, y0, y1 in WINDOWS:
        b = box(extents=(x1 - x0, y1 - y0, 40)); b.apply_translation(((x0 + x1) / 2, (y0 + y1) / 2, Z0)); cuts.append(b)
    # notch the edge strips where the side-plate bosses fill the channel
    for (ya, yb) in ((Y0 - 1, CH_L[1] + NOTCH_EXTRA), (CH_R[0] - NOTCH_EXTRA, Y1 + 1)):
        for (xa, xb) in ((X0 - 1, CH_CLEAR[0]), (CH_CLEAR[1], X1 + 1)):
            b = box(extents=(xb - xa, yb - ya, 40)); b.apply_translation(((xa + xb) / 2, (ya + yb) / 2, Z0)); cuts.append(b)
    for x, y in SLOTS:
        b = box(extents=(4, 2, 40)); b.apply_translation((x, y, Z0)); cuts.append(b)
    return trimesh.boolean.difference([solid] + cuts, engine="manifold")

if __name__ == "__main__":
    m = build()
    m.export("plate_v2_body_frame.stl")                 # for the viewer
    p = m.copy(); p.apply_translation((0, 0, -m.bounds[0][2])); p.export("plate_v2_pi5_2xpca9685_pins.stl")
    json.dump({"pi": PI, "pca1": PCA1, "pca2": PCA2, "imu": IMU, "bosses": BOSSES,
               "windows": WINDOWS, "slots": SLOTS, "ubecs": UBECS}, open("layout.json", "w"), indent=1)
    print("watertight", m.is_watertight, "extents", m.extents.round(2), "volume cm3", round(m.volume / 1000, 2))
