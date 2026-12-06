#!/usr/bin/env python3
"""Enclosure for the Synaptics TM-P3623 touchpad + Raspberry Pi Pico (USB-C).

Run:  ~/.venvs/encl/bin/python make_enclosure.py [--pad-w 105 --pad-d 73 --pad-t 3.0 --switch-h 1.0]
Writes enclosure-base.stl and enclosure-lid.stl next to this script.

Layout (X = width, Y = front->back, Z = up). All sizes in mm.
  front: pad pocket, pad top sits flush with the rim, hinged-free at the front
         edge so the switch under the front-centre can click against a pillar.
  back : electronics bay (Pico on M2 standoffs, space for the FPC breakout),
         closed by a drop-in lid. Cable slot through the divider wall.
"""
import argparse, os
import numpy as np
from manifold3d import Manifold

ap = argparse.ArgumentParser()
ap.add_argument("--pad-w", type=float, default=105.0)   # touchpad width  (measure it!)
ap.add_argument("--pad-d", type=float, default=73.0)    # touchpad depth  (measure it!)
ap.add_argument("--pad-t", type=float, default=3.0)     # touchpad thickness at the edge ledges
ap.add_argument("--switch-h", type=float, default=1.0)  # how far the click switch sticks out below the pad
ap.add_argument("--bay-d", type=float, default=44.0)    # inner depth of electronics bay
ap.add_argument("--height", type=float, default=24.0)   # overall height
a = ap.parse_args()

CL = 0.6            # clearance around the pad / parts
WALL = 2.6
FLOOR = 2.4
DIV = 3.0           # divider wall between pad pocket and bay
H = a.height
LEDGE = 3.0         # width of the ledge the pad rests on
PAD_W, PAD_D = a.pad_w + CL, a.pad_d + CL
PAD_Z = H - a.pad_t             # top of the ledges: pad top ends flush with the rim
BAY_D = a.bay_d
INNER_W = PAD_W
OUT_W = INNER_W + 2 * WALL
OUT_D = WALL + PAD_D + DIV + BAY_D + WALL
LID_REBATE = 2.0                # lid sits this deep below the rim


def box(x0, y0, z0, x1, y1, z1):
    return Manifold.cube((x1 - x0, y1 - y0, z1 - z0)).translate((x0, y0, z0))


def cyl(x, y, z0, z1, d, seg=48):
    return Manifold.cylinder(z1 - z0, d / 2, d / 2, seg).translate((x, y, z0))


# --- coordinates -------------------------------------------------------------
ix0, ix1 = WALL, WALL + INNER_W                 # inner X range
pad_y0 = WALL                                    # front of pad pocket
pad_y1 = WALL + PAD_D
div_y1 = pad_y1 + DIV
bay_y0, bay_y1 = div_y1, div_y1 + BAY_D
cx = OUT_W / 2

body = box(0, 0, 0, OUT_W, OUT_D, H)

# pad pocket (open top, full depth down to the floor so the FPC / switch have room)
body -= box(ix0, pad_y0, FLOOR, ix1, pad_y1, H + 1)
# electronics bay
body -= box(ix0, bay_y0, FLOOR, ix1, bay_y1, H + 1)

# ledges the pad rests on: along the rear edge (on top of the divider) and the rear
# 28 mm of each side. The front stays free so the pad can tilt for the click.
ledge_len = 28.0
# divider is the rear ledge; trim it down to PAD_Z
body -= box(ix0, pad_y1, PAD_Z, ix1, div_y1, H + 1)
# side ledges (solid blocks from the floor so they print without support)
for sx0, sx1 in ((ix0, ix0 + LEDGE), (ix1 - LEDGE, ix1)):
    body += box(sx0, pad_y1 - ledge_len, FLOOR - 0.01, sx1, pad_y1 + 0.01, PAD_Z)

# switch pillar under the front-centre of the pad (SW1 on the pad's underside)
sw_y = pad_y0 + 8.0
body += cyl(cx, sw_y, FLOOR - 0.01, PAD_Z - a.switch_h, 9.0)

# finger notch in the front wall for lifting the pad out
body -= box(cx - 9, 0 - 1, PAD_Z - 0.0, cx + 9, pad_y0 + 1, H + 1)

# cable slot through the divider (FPC comes out of the pad centre-top, underneath)
body -= box(cx - 9, pad_y1 - 0.5, FLOOR + 2.0, cx + 9, div_y1 + 0.5, PAD_Z - 1.0)

# lid rebate around the bay (lid sits flush-ish with the rim)
body -= box(ix0 - 1.2, bay_y0 - 1.0, H - LID_REBATE, ix1 + 1.2, bay_y1 + 1.2, H + 1)

# Pico on 4 standoffs, USB-C end towards the right wall.
# Pico: 51 x 21 mm, mounting holes 47 x 11.4 mm, 4.0 mm in from the short edges.
PICO_L, PICO_W = 51.0, 21.0
pico_x1 = ix1 - 2.0                              # board end 2 mm from the right wall
pico_x0 = pico_x1 - PICO_L
pico_yc = (bay_y0 + bay_y1) / 2
SO_H = 4.0
for hx in (pico_x0 + 4.8, pico_x1 - 4.8):
    for hy in (pico_yc - 5.7, pico_yc + 5.7):
        so = cyl(hx, hy, FLOOR - 0.01, FLOOR + SO_H, 5.0) - cyl(hx, hy, FLOOR + 0.8, FLOOR + SO_H + 1, 1.7)
        body += so

# USB-C opening in the right wall (cable plug + overmould ~ 14 x 9)
usb_z = FLOOR + SO_H + 1.6 + 1.7
body -= box(ix1 - 1, pico_yc - 7.5, usb_z - 4.5, OUT_W + 1, pico_yc + 7.5, usb_z + 4.5)

# 4 shallow recesses underneath for self-adhesive rubber feet (8 mm round)
for fx in (10, OUT_W - 10):
    for fy in (10, OUT_D - 10):
        body -= cyl(fx, fy, -0.01, 0.8, 8.2)

# --- lid --------------------------------------------------------------------
lid_x0, lid_x1 = ix0 - 1.2 + 0.25, ix1 + 1.2 - 0.25
lid_y0, lid_y1 = bay_y0 - 1.0 + 0.25, bay_y1 + 1.2 - 0.25
lid = box(lid_x0, lid_y0, 0, lid_x1, lid_y1, LID_REBATE - 0.1)
# thumb notch to lift it
lid -= cyl(cx, lid_y1 - 6, -0.01, LID_REBATE, 12.0)
# a few vent slots
for i in range(-3, 4):
    lid -= box(cx - 20 + i * 6, lid_y0 + 8, -0.01, cx - 20 + i * 6 + 2, lid_y1 - 14, LID_REBATE)


def save(m, path):
    mesh = m.to_mesh()
    v = np.asarray(mesh.vert_properties)[:, :3].astype(np.float32)
    t = np.asarray(mesh.tri_verts)
    tri = v[t]
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    ln = np.linalg.norm(n, axis=1, keepdims=True)
    n = np.where(ln > 0, n / np.where(ln > 0, ln, 1), 0).astype(np.float32)
    dt = np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    out = np.zeros(len(t), dtype=dt)
    out["n"], out["v"] = n, tri
    with open(path, "wb") as f:
        f.write(b"touchpad enclosure".ljust(80, b" "))
        f.write(np.uint32(len(t)).tobytes())
        f.write(out.tobytes())
    mn, mx = v.min(0), v.max(0)
    print(f"{os.path.basename(path)}: {len(t)} triangles, {mx[0]-mn[0]:.1f} x {mx[1]-mn[1]:.1f} x {mx[2]-mn[2]:.1f} mm, volume {m.volume():.0f} mm3, genus {m.genus()}")


here = os.path.dirname(os.path.abspath(__file__))
save(body, os.path.join(here, "enclosure-base.stl"))
save(lid, os.path.join(here, "enclosure-lid.stl"))
