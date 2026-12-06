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
  * Rear bay holds a USB-C Pico clone, held by fixed lips at the USB end and a snap clip at the far end and the FPC breakout board. The USB-C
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
BAY_D = 26.4        # bay inner depth: Pico 21.3 + side clips 1.6 + 0.8 flex slot each side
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

# Pico (USB-C clone, 51.2 x 21.3 mm), USB-C end towards the right wall. No screws or pins:
# it sits on three cross rails, slides its USB end under two fixed lips, and the far end
# is pressed down past a snap clip. Side lugs and end stops keep it from moving.
PICO_L, PICO_W, SO_H, PCB_T = 51.2, 21.3, 3.0, 1.0
bay_wy0 = bay_y0 * math.cos(TH)
bay_wy1 = bay_y1 * math.cos(TH)
pico_yc = (bay_wy0 + bay_wy1) / 2
port_inner = W - PORT_WALL                       # inside face of the wall at the port
REC_D, REC_W, REC_H = 0.7, 13.0, 7.2             # outside recess for the cable's overmould (USB-C max 12.35 x 6.5)
# board end: the receptacle pokes 0.6 mm into the slot, its mouth 0.2 mm behind the recess floor
pico_x1 = W - REC_D - 0.2 - a.usb_overhang
pico_x0 = pico_x1 - PICO_L
zb = FLOOR + SO_H                                # underside of the Pico
zt = zb + PCB_T                                  # top of the Pico
HW = PICO_W / 2
SCL = 0.3                                        # side clearance
SIDE_PIN = 37.17      # side clips sit over Pico pins 15 (GP11) and 26 (GP20), unused by this project


def hook(u0, du, v0, v1, axis, ov, z0):
    """Snap hook reaching ov mm over the board. u0 = arm face (board edge + clearance),
    du = +1/-1 direction over the board along axis ('x' or 'y'); v0..v1 = span along the edge.
    Underside slopes 30 deg (pulls out with force), top slopes 45 deg (snaps in)."""
    def slab_at(u, za, zb_):
        ua, ub = sorted((u, u + 0.01 * du))
        return box(ua, v0, za, ub, v1, zb_) if axis == "x" else box(v0, ua, za, v1, ub, zb_)
    reach = 0.1 + ov
    lift = reach * math.tan(math.radians(30))
    return Manifold.batch_hull([slab_at(u0, z0, z0 + 0.6 + reach + lift),
                                slab_at(u0 + du * reach, z0 + lift, z0 + lift + 0.6)])


# cross rails under the middle of the board (clear of the castellated edge pads and the USB-C
# receptacle's legs), running wall to wall; their ends rise into side lugs that fill the gap to the walls
for rx in (pico_x0 + 3.0, (pico_x0 + pico_x1) / 2 - 4.0, pico_x1 - 10.0):
    base += box(rx - 1.5, pico_yc - 8.0, 0, rx + 1.5, pico_yc + 8.0, zb)
    base += box(rx - 1.5, -BIG, 0, rx + 1.5, BIG, zb - 0.6) ^ bay
    for sgn in (-1, 1):
        y0, y1 = sorted((pico_yc + sgn * (HW + SCL), pico_yc + sgn * 40))
        base += box(rx - 1.5, y0, 0, rx + 1.5, y1, zb + 0.6) ^ bay
# side snap clips: 1.6 mm arms beside the long edges, 0.4 mm hooks; 0.8 mm flex slot behind each
SCW, SCT, SOV = 4.0, 1.6, 0.4
sx = pico_x1 - SIDE_PIN
for sgn in (-1, 1):
    face = pico_yc + sgn * (HW + 0.1)
    y0, y1 = sorted((face, face + sgn * SCT))
    # tapered: 2.2 mm thick at the floor, 1.6 mm at the top (the flex slot narrows towards the root)
    yr0, yr1 = sorted((face, face + sgn * (SCT + 0.6)))
    base += Manifold.batch_hull([box(sx - SCW / 2, yr0, 0, sx + SCW / 2, yr1, FLOOR + 0.5),
                                box(sx - SCW / 2, y0, zt - 0.5, sx + SCW / 2, y1, zt + 1.6)])
    base += hook(face, -sgn, sx - 1.0, sx + 1.0, "y", SOV, zt)
# far end: snap clip, 10 mm wide, tapering from 2.6 mm at the floor to 1.4 mm at the top
CW, HOOK = 10.0, 0.5
fx = pico_x0 - 0.1
base += Manifold.batch_hull([box(fx - 2.6, pico_yc - CW / 2, 0, fx, pico_yc + CW / 2, FLOOR + 0.5),
                            box(fx - 1.4, pico_yc - CW / 2, zt - 0.5, fx, pico_yc + CW / 2, zt + 1.6)])
base += hook(fx, 1, pico_yc - CW / 2, pico_yc + CW / 2, "x", HOOK, zt)
# USB-C receptacle: 8.94 x 3.26 mm, centred on the board, mid-height 1.6 mm above the board top
usb_z = FLOOR + SO_H + 1.0 + 3.18 / 2          # USB-C receptacle 9.10 x 3.18 mm on top of the board
# thin the wall to PORT_WALL just around the port so the plug seats fully
base -= box(W - RWALL - 0.5, pico_yc - 7.0, usb_z - 3.0, port_inner, pico_yc + 7.0, usb_z + 3.0)
# USB end: two fixed lips either side of the receptacle (clear of the corner pads), hooking 0.8 mm
# over the board end; their bodies are also the end stop
for sgn in (-1, 1):
    ya, yb_ = pico_yc + sgn * 5.4, pico_yc + sgn * 8.0
    y0, y1 = min(ya, yb_), max(ya, yb_)
    base += box(pico_x1 + 0.1, y0, 0, port_inner + 0.01, y1, zt + 1.4)
    base += box(pico_x1 - 0.8, y0, zt + 0.15, pico_x1 + 0.2, y1, zt + 1.4)


def stadium(w, h):
    return CrossSection.square((w - h, h)).translate((-(w - h) / 2, -h / 2)).offset(0, JoinType.Round) + \
        CrossSection.circle(h / 2, 32).translate((-(w - h) / 2, 0)) + CrossSection.circle(h / 2, 32).translate(((w - h) / 2, 0))


# plug-shaped opening (9.4 x 3.8) through the wall, plus a 0.7 mm deep recess on the outside
# (13 x 7.2, 0.3 mm chamfer) so the cable's overmould can sit in it and the plug seats fully
port = Manifold.extrude(stadium(9.4, 3.8), PORT_WALL + 2).translate((0, 0, -1))
port += Manifold.batch_hull([Manifold.extrude(stadium(REC_W, REC_H), 0.01).translate((0, 0, PORT_WALL - REC_D)),
                             Manifold.extrude(stadium(REC_W, REC_H), 0.01).translate((0, 0, PORT_WALL - 0.3)),
                             Manifold.extrude(stadium(REC_W + 0.6, REC_H + 0.6), 0.01).translate((0, 0, PORT_WALL + 0.01))])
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
