#!/usr/bin/env python3
"""Slim wedge enclosure for the Synaptics TM-P3623 touchpad + Raspberry Pi Pico.

    pip install manifold3d numpy
    python3 make_enclosure.py [--pad-w 113.5 --pad-d 78.5 --pad-t 1.8 --angle 3.5]

Writes two parts next to this script:
  enclosure-base.stl   wedge-shaped tray, prints flat on its bottom, no supports
  enclosure-bezel.stl  top frame, exported face-down (prints flat on its top face)

Design
  * Wedge (Magic-Trackpad style): ~8 mm at the front, rising at --angle degrees.
  * The pad sits on a grid of support ribs under its whole area, so it can't flex.
    The rear 40 % of the ribs touch the pad; the front 60 % sit --travel mm lower,
    which leaves room for the click (the pad pivots at its clamped rear edge,
    like in a laptop) but stops it bending any further.
  * The click switch (SW1, a membrane switch, front-centre underneath) rests on a
    solid printed pillar with a flat top parallel to the pad, like the flat
    bracket under a laptop touchpad. No metal touches the switch. Raise or lower
    it with --click-gap (or a layer of tape on the pillar top).
  * Cut-outs under the pad for the controller chip, the FFC connector, and an FFC
    channel through the divider into the rear bay.
  * Rear bay holds a USB-C Pico clone (2 M2 screws at the far end, 2 locating pins at the USB end) and the FPC breakout board. The USB-C
    port is a plug-shaped slot in the right wall, centred on the Pico's connector;
    the wall is thinned to 1 mm there so the plug seats fully. The Pico's header pins must be trimmed to <= 2 mm or removed.
  * The bezel clamps the pad edges (lip overlap --lip mm) and is held by six
    six M3 x 6 mm screws from underneath into M3 heat-set inserts (heads sit flush in counterbores; small
    stick-on rubber feet go over them).

Default pad size comes from the pad's own HID descriptor (physical extents
112.4 x 77.4 mm sensing area); measure your board and pass --pad-w/--pad-d/--pad-t
if it differs.
"""
import argparse, math, os
import numpy as np
from manifold3d import Manifold, CrossSection, JoinType

ap = argparse.ArgumentParser()
ap.add_argument("--pad-w", type=float, default=115.0)   # pad PCB width (measured)
ap.add_argument("--pad-d", type=float, default=80.22)   # pad PCB depth front-to-back (measured)
ap.add_argument("--pad-t", type=float, default=1.66)    # pad thickness, top surface to PCB underside (measured)
ap.add_argument("--angle", type=float, default=3.5)     # wedge tilt, degrees
ap.add_argument("--travel", type=float, default=0.4)    # click travel allowed above the front ribs
ap.add_argument("--sw-x", type=float, default=57.6)    # SW1 centre from the pad's left edge (face up)
ap.add_argument("--sw-y", type=float, default=5.34)    # SW1 centre from the pad's front edge
ap.add_argument("--conn-x", type=float, default=52.0)  # ribbon connector from the pad's left edge
ap.add_argument("--conn-y", type=float, default=34.22) # ribbon connector from the pad's back edge
ap.add_argument("--sw-h", type=float, default=0.42)    # how far SW1 sticks out below the pad (2.08 - 1.66)
ap.add_argument("--click-gap", type=float, default=0.0) # gap between SW1 and its pillar at rest (+ = looser)
ap.add_argument("--usb-overhang", type=float, default=1.5)  # how far the Pico's USB-C sticks out past its board edge
# bezel heat-set insert holes; defaults = JLC3DP's "M3*5.8*0.56" threaded-insert spec
ap.add_argument("--insert-hole", type=float, default=3.8)   # hole diameter
ap.add_argument("--insert-depth", type=float, default=7.0)  # hole depth from the peg end
ap.add_argument("--insert-mouth", type=float, default=5.6)  # counterbore at the hole mouth (diameter; 0 = none)
ap.add_argument("--insert-mouth-depth", type=float, default=0.8)
ap.add_argument("--lip", type=float, default=1.8)       # how far the bezel overlaps the pad edge
a = ap.parse_args()

CL = 0.5            # clearance per side around the pad
RIM = 10.0          # side/front border (bezel bosses live in here)
RWALL = 2.2         # right wall beside the bay (thinned to PORT_WALL at the USB-C port)
PORT_WALL = 1.5   # >= 1.2 mm for resin printing; USB-C plugs still seat fully
DIV = 2.0           # divider between pad pocket and bay
BAY_D = 23.0        # bay inner depth (Pico is 21 wide)
REAR = 2.5          # rear wall
FLOOR = 1.6
UNDER = 6.0         # space under the pad PCB at the front (ribs fill it; tall enough for 7 mm insert holes)
TB = 2.2            # bezel thickness
CH_TOP = 1.4        # 45-degree chamfer on the bezel's top edges (outside and window)
CH_BOT = 0.4        # small chamfer on the bottom edges (shadow line where bezel meets base)
WCH_TOP, WCH_BOT = 1.0, 0.2   # window chamfers: keep a 1 mm tall edge on the lip (no knife edge)
CORNER_R = 7.0
TH = math.radians(a.angle)

PW, PD = a.pad_w + 2 * CL, a.pad_d + 2 * CL
W = PW + 2 * RIM
D = RIM + PD + DIV + BAY_D + REAR
ZF = FLOOR + UNDER + a.pad_t        # world height of the pad-top plane at the front edge

# "P frame": x across, y front->back, z = 0 is the pad-top plane (= bezel underside).
pad_x0, pad_y0 = RIM, RIM
pad_x1, pad_y1 = RIM + PW, RIM + PD
bay_y0, bay_y1 = pad_y1 + DIV, pad_y1 + DIV + BAY_D
CX = W / 2
BIG = 200.0


def T(m):
    """P frame -> world (tilt rear-up, lift to ZF)."""
    return m.rotate((math.degrees(TH), 0, 0)).translate((0, 0, ZF))


def box(x0, y0, z0, x1, y1, z1):
    return Manifold.cube((x1 - x0, y1 - y0, z1 - z0)).translate((x0, y0, z0))


def rrect(x0, y0, x1, y1, r):
    r = min(r, (x1 - x0) / 2 - 0.01, (y1 - y0) / 2 - 0.01)
    return CrossSection.square((x1 - x0 - 2 * r, y1 - y0 - 2 * r)).translate((x0 + r, y0 + r)).offset(r, JoinType.Round, circular_segments=48)


def slab(cs, z0, z1):
    return Manifold.extrude(cs, z1 - z0).translate((0, 0, z0))


def cyl(x, y, z0, z1, d, seg=64):
    return Manifold.cylinder(z1 - z0, d / 2, d / 2, seg).translate((x, y, z0))


def world_z(yp, zp=0.0):
    return ZF + yp * math.sin(TH) + zp * math.cos(TH)


# ---------------------------------------------------------------- base ------
# outer wedge: hull of the flat bottom outline and the tilted top outline
Dw = D * math.cos(TH)
bottom = Manifold.batch_hull([
    slab(rrect(0.8, 0.8, W - 0.8, Dw - 0.8, CORNER_R - 0.8), 0, 0.01),
    slab(rrect(0, 0, W, Dw, CORNER_R), 0.8, 0.81),
])
top = T(slab(rrect(0, 0, W, D, CORNER_R), -CH_BOT - 0.01, -CH_BOT) + slab(rrect(CH_BOT, CH_BOT, W - CH_BOT, D - CH_BOT, CORNER_R - CH_BOT), -0.01, 0))
base = Manifold.batch_hull([bottom, top])

above_floor = box(-BIG, -BIG, FLOOR, BIG, BIG, BIG)

# pad pocket + bay, walls perpendicular to the pad plane, floors flat on the desk
pocket = T(slab(rrect(pad_x0, pad_y0, pad_x1, pad_y1, 2.0), -BIG, 1))
bay = T(slab(rrect(pad_x0, bay_y0, W - RWALL, bay_y1, 3.0), -BIG, 1))
base -= (pocket + bay) ^ above_floor

# support ribs under the pad
RIB, PITCH = 1.6, 10.0   # 4 perimeters wide with a 0.4 mm nozzle
ribs = []
nx = int(PW // PITCH)
xs = [pad_x0 + (PW - (nx - 1) * PITCH) / 2 + i * PITCH for i in range(nx)]
ny = int(PD // PITCH)
ys = [pad_y0 + (PD - (ny - 1) * PITCH) / 2 + j * PITCH for j in range(ny)]
grid = Manifold()
for x in xs:
    grid += box(x - RIB / 2, pad_y0, -BIG, x + RIB / 2, pad_y1, 0)
for y in ys:
    grid += box(pad_x0, y - RIB / 2, -BIG, pad_x1, y + RIB / 2, 0)
# 2 mm ledge all round the pocket edge (under the area the bezel clamps)
grid += box(pad_x0, pad_y0, -BIG, pad_x1, pad_y1, 0) - box(pad_x0 + 2, pad_y0 + 2, -BIG - 1, pad_x1 - 2, pad_y1 - 2, 1)


def px(mm):      # mm from the pad's left edge -> x
    return pad_x0 + CL + mm


def py_back(mm):  # mm from the pad's back edge -> y
    return pad_y1 - CL - mm


# keep-outs: controller chip + ribbon connector zone (generous: the chip's exact spot wasn't
# measured), ribbon channel from the connector to the back, and a ring round the 4 mm click switch
keep = box(px(a.conn_x - 30), py_back(a.conn_y + 14), -BIG, px(a.conn_x + 32), py_back(14), 1)
keep += box(px(a.conn_x - 7), py_back(a.conn_y + 4), -BIG, px(a.conn_x + 7), pad_y1 + 1, 1)
sw_x, sw_y = px(a.sw_x), pad_y0 + CL + a.sw_y
keep += box(sw_x - 5.5, -BIG, -BIG, sw_x + 5.5, sw_y + 5.5, 1)   # square clear-out: clean rib ends, no slivers
grid -= keep

hinge_y = pad_y0 + 0.6 * PD
rear_zone = box(-BIG, hinge_y, -BIG, BIG, BIG, -a.pad_t)
front_zone = box(-BIG, -BIG, -BIG, BIG, hinge_y, -a.pad_t - a.travel)
base += T(grid ^ (rear_zone + front_zone)) ^ box(-BIG, -BIG, 0, BIG, BIG, BIG)

# click pillar under SW1: solid, 7 mm round, flat top parallel to the pad at the switch's
# height, so the membrane switch presses on smooth plastic (no screw, no hole)
pillar = T(cyl(sw_x, sw_y, -BIG, -a.pad_t - a.sw_h - a.click_gap, 7.0, 64)) ^ box(-BIG, -BIG, 0, BIG, BIG, BIG)
base += pillar

# FFC slot through the divider (below the pad plane)
base -= T(box(px(a.conn_x - 7), pad_y1 - 1, -BIG, px(a.conn_x + 7), bay_y0 + 1, -a.pad_t - 0.6)) ^ above_floor

# Pico: 51 x 21 mm, M2 holes 47 x 11.4 mm apart (2.0 mm in from the short edges),
# USB-C end towards the right wall
PICO_L, PICO_W, SO_H = 51.0, 21.0, 3.0
bay_wy0 = bay_y0 * math.cos(TH)
bay_wy1 = bay_y1 * math.cos(TH)
pico_yc = (bay_wy0 + bay_wy1) / 2
port_inner = W - PORT_WALL                       # inside face of the wall at the port
pico_x1 = port_inner - 0.2 - a.usb_overhang      # board end: connector mouth 0.2 mm off the wall
pico_x0 = pico_x1 - PICO_L
for hx in (pico_x0 + 2.0, pico_x1 - 2.0):
    for hy in (pico_yc - 5.7, pico_yc + 5.7):
        base += cyl(hx, hy, 0, FLOOR + SO_H, 5.5)
        base += Manifold.cylinder(1.2, 4.0, 2.75, 40).translate((hx, hy, FLOOR - 0.01))   # root fillet
        if hx < pico_x1 - 10:
            base -= cyl(hx, hy, FLOOR - 0.2, FLOOR + SO_H + 1, 1.7)   # far end: M2 self-tapping screw
        else:
            # USB end: a screw head here would hit the wide USB-C receptacle, so a locating pin
            # goes up through the hole instead (stops the board sliding when a cable is plugged in)
            top = FLOOR + SO_H
            base += cyl(hx, hy, top - 0.01, top + 1.4, 1.8)
            base += Manifold.cylinder(0.4, 0.9, 0.5, 32).translate((hx, hy, top + 1.39))   # lead-in tip
# USB-C receptacle: 8.94 x 3.26 mm, centred on the board, mid-height 1.6 mm above the board top
usb_z = FLOOR + SO_H + 1.0 + 3.18 / 2          # USB-C receptacle 9.10 x 3.18 mm on top of the board
# thin the wall to PORT_WALL just around the port so the plug seats fully
base -= box(W - RWALL - 0.5, pico_yc - 7.0, usb_z - 3.0, port_inner, pico_yc + 7.0, usb_z + 3.0)


def stadium(w, h):
    return CrossSection.square((w - h, h)).translate((-(w - h) / 2, -h / 2)).offset(0, JoinType.Round) + \
        CrossSection.circle(h / 2, 32).translate((-(w - h) / 2, 0)) + CrossSection.circle(h / 2, 32).translate(((w - h) / 2, 0))


# plug-shaped opening (9.4 x 3.8) with a 0.5 mm lead-in chamfer on the outside
port = Manifold.batch_hull([Manifold.extrude(stadium(9.4, 3.8), 0.01).translate((0, 0, -1)),
                            Manifold.extrude(stadium(9.4, 3.8), 0.01).translate((0, 0, PORT_WALL - 0.5)),
                            Manifold.extrude(stadium(10.4, 4.8), 0.01).translate((0, 0, PORT_WALL + 0.01))])
# extruded along +z: turn so +z points out of the right wall (+x), long side along y
base -= port.rotate((0, 0, 90)).rotate((0, 90, 0)).translate((port_inner, pico_yc, usb_z))

# bezel screws (M3 x 6 into M3 heat-set inserts, 7 mm deep holes): along both side walls + front centre (P frame coords).
# The bezel's pegs are fat (7.2 mm) so they can't snap off along the print layers;
# the screw reaches up through the base instead.
BOSS_D, SOCK_D = 7.2, 7.6   # 1.2 mm base walls round the sockets; 0.8 mm ring round the insert mouth
MAX_BOSS, GAP, MAT, HEAD = 6.0, 0.4, 1.6, 1.2   # M3 x 6 ultra-thin flat-head screws (6 mm head, 1 mm thick)
SKIN = 1.0          # bezel left above the top of each insert hole
screws = [(RIM / 2, pad_y0 + 10), (W - RIM / 2, pad_y0 + 10),
          (RIM / 2, pad_y1 - 4), (W - RIM / 2, pad_y1 - 4),
          (CX, RIM / 2), (RIM / 2, (bay_y0 + bay_y1) / 2)]
bosses = Manifold()
for sx, sy in screws:
    top = world_z(sy)
    blen = min(MAX_BOSS, top - HEAD - MAT - GAP)
    zp_sock = -(blen + GAP)
    base -= T(cyl(sx, sy, zp_sock, 1, SOCK_D))
    base -= T(cyl(sx, sy, -BIG, zp_sock + 0.1, 3.4))
    wy = sy * math.cos(TH) - zp_sock * math.sin(TH)
    cb_top = world_z(sy, zp_sock) - MAT
    base -= cyl(sx, wy, -1, cb_top, 6.4)                   # head counterbore (screw length stays 6 mm)
    peg = cyl(sx, sy, -blen, 0.01, BOSS_D)
    # M3 heat-set insert pressed in from the peg's end; stops SKIN under the bezel's top face
    peg -= cyl(sx, sy, -blen - 1, min(-blen + a.insert_depth, TB - SKIN), a.insert_hole)
    if a.insert_mouth > 0:
        peg -= cyl(sx, sy, -blen - 1, -blen + a.insert_mouth_depth, a.insert_mouth)
    bosses += peg

# ---------------------------------------------------------------- bezel -----
def ring(i, r=CORNER_R):
    return rrect(i, i, W - i, D - i, r - i)


bezel = Manifold.batch_hull([
    slab(ring(CH_BOT), 0, 0.01),
    slab(ring(0), CH_BOT, TB - CH_TOP),
    slab(ring(CH_TOP), TB - 0.01, TB),
])
L = a.lip


def win(g):   # pad window grown outward by g
    return rrect(pad_x0 + CL + L - g, pad_y0 + CL + L - g, pad_x1 - CL - L + g, pad_y1 - CL - L + g, 4.0 + g)


window = Manifold.batch_hull([slab(win(WCH_BOT), -1, 0), slab(win(0), WCH_BOT, TB - WCH_TOP), slab(win(WCH_TOP), TB, TB + 1)])
bezel -= window
bezel += bosses
bezel_assembled = T(bezel)


def save(m, path, flip=False):
    m = max(m.decompose(), key=lambda p: p.volume())   # drop zero-volume slivers
    if flip:
        m = m.rotate((180, 0, 0))
        bb = m.bounding_box()
        m = m.translate((0, -bb[1], -bb[2]))
    mesh = m.to_mesh()
    v = np.asarray(mesh.vert_properties)[:, :3].astype(np.float32)
    t = np.asarray(mesh.tri_verts)
    tri = v[t]
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    ln = np.linalg.norm(n, axis=1, keepdims=True)
    n = (n / np.where(ln > 0, ln, 1)).astype(np.float32)
    dt = np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    out = np.zeros(len(t), dtype=dt)
    out["n"], out["v"] = n, tri
    with open(path, "wb") as f:
        f.write(b"pico-usb-precision-touchpad enclosure".ljust(80, b" "))
        f.write(np.uint32(len(t)).tobytes())
        f.write(out.tobytes())
    mn, mx = v.min(0), v.max(0)
    print(f"{os.path.basename(path)}: {mx[0]-mn[0]:.1f} x {mx[1]-mn[1]:.1f} x {mx[2]-mn[2]:.1f} mm, "
          f"{m.volume()/1000:.1f} cm3, {len(t)} triangles, genus {m.genus()}")


if __name__ == "__main__":
    here = os.path.dirname(os.path.abspath(__file__))
    save(base, os.path.join(here, "enclosure-base.stl"))
    save(bezel, os.path.join(here, "enclosure-bezel.stl"), flip=True)
    print(f"front {world_z(0) + TB:.1f} mm tall, rear {world_z(D) + TB:.1f} mm; "
          f"overlap base/bezel = {(base ^ bezel_assembled).volume():.2f} mm3 (should be ~0)")
    if os.environ.get("ENCL_ASSEMBLY"):
        save(base + bezel_assembled, os.environ["ENCL_ASSEMBLY"])
