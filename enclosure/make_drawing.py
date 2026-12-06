#!/usr/bin/env python3
"""Make pcbway-drawing.pdf: insert/thread spec drawing for ordering the enclosure
(e.g. PCBWay 3D printing with "threaded insert installation").

    python3 make_drawing.py [same options as make_enclosure.py]

All positions are read from make_enclosure.py, so the drawing always matches the STLs.
"""
import os, runpy, sys, math
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.patches import Circle, FancyBboxPatch, Rectangle

here = os.path.dirname(os.path.abspath(__file__))
g = runpy.run_path(os.path.join(here, "make_enclosure.py"), run_name="lib")
a, W, D, TB = g["a"], g["W"], g["D"], g["TB"]
screws = g["screws"]
INS_LEN, INS_HOLE, INS_DEPTH = 5.8, a.insert_hole, a.insert_depth   # JLC3DP M3*5.8 insert
MOUTH, MOUTH_D = a.insert_mouth, a.insert_mouth_depth


def outline(ax, w, d, r, **kw):
    ax.add_patch(FancyBboxPatch((r, r), w - 2 * r, d - 2 * r, boxstyle=f"round,pad={r}", fill=False, **kw))


def dim_h(ax, x0, x1, y, text, off=0):
    ax.annotate("", (x0, y), (x1, y), arrowprops=dict(arrowstyle="<->", lw=.6))
    ax.text((x0 + x1) / 2, y + 1.2 + off, text, ha="center", va="bottom", fontsize=6.5)


def dim_v(ax, y0, y1, x, text):
    ax.annotate("", (x, y0), (x, y1), arrowprops=dict(arrowstyle="<->", lw=.6))
    ax.text(x - 1.2, (y0 + y1) / 2, text, ha="right", va="center", rotation=90, fontsize=6.5)


def title_block(fig, title, sheet):
    fig.text(0.02, 0.975, title, fontsize=13, weight="bold", va="top")
    fig.text(0.98, 0.975, f"pico-usb-precision-touchpad enclosure  |  units: mm  |  sheet {sheet}/3",
             fontsize=8, ha="right", va="top")



def _tris(m):
    t = m.to_mesh(); v = np.asarray(t.vert_properties)[:, :3]; return v[np.asarray(t.tri_verts)]


def render(parts, el=28, az=-35, size=900):
    """Tiny z-buffer renderer -> RGB image, plus a projector for labelling points."""
    A, E = math.radians(az), math.radians(el)
    f = np.array([math.cos(E) * math.sin(A), -math.cos(E) * math.cos(A), math.sin(E)])
    r = np.cross([0, 0, 1], f); r /= np.linalg.norm(r); u = np.cross(f, r)
    P = lambda p: np.stack([p @ r, p @ u, p @ f], -1)
    allv = np.concatenate([_tris(m).reshape(-1, 3) for m, _ in parts]); pv = P(allv)
    lo, hi = pv[:, :2].min(0), pv[:, :2].max(0); sc = (size - 20) / max(hi - lo)
    H, Wd = int((hi[1] - lo[1]) * sc) + 20, int((hi[0] - lo[0]) * sc) + 20
    zb = np.full((H, Wd), -1e9); img = np.ones((H, Wd, 3))
    Lt = np.array([.4, -.3, .85]); Lt /= np.linalg.norm(Lt)
    for m, col in parts:
        T = _tris(m); n = np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0]); n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
        sh = 0.35 + 0.65 * np.clip(n @ Lt, 0, 1); c = np.array(matplotlib.colors.to_rgb(col))
        Q = P(T); Q[..., 0] = (Q[..., 0] - lo[0]) * sc + 10; Q[..., 1] = (hi[1] - Q[..., 1]) * sc + 10
        for k in range(len(Q)):
            q = Q[k]; x0, y0 = np.floor(q[:, :2].min(0)).astype(int); x1, y1 = np.ceil(q[:, :2].max(0)).astype(int)
            x0, y0, x1, y1 = max(x0, 0), max(y0, 0), min(x1, Wd - 1), min(y1, H - 1)
            if x1 < x0 or y1 < y0: continue
            xs, ys = np.meshgrid(np.arange(x0, x1 + 1) + .5, np.arange(y0, y1 + 1) + .5)
            (ax_, ay, az_), (bx, by, bz), (cx, cy, cz) = q; d = (by - cy) * (ax_ - cx) + (cx - bx) * (ay - cy)
            if abs(d) < 1e-12: continue
            w1 = ((by - cy) * (xs - cx) + (cx - bx) * (ys - cy)) / d; w2 = ((cy - ay) * (xs - cx) + (ax_ - cx) * (ys - cy)) / d; w3 = 1 - w1 - w2
            msk = (w1 >= -1e-6) & (w2 >= -1e-6) & (w3 >= -1e-6); z = w1 * az_ + w2 * bz + w3 * cz
            sub = zb[y0:y1 + 1, x0:x1 + 1]; upd = msk & (z > sub); sub[upd] = z[upd]; img[y0:y1 + 1, x0:x1 + 1][upd] = sh[k] * c
    proj = lambda p: ((np.asarray(p) @ r - lo[0]) * sc + 10, (hi[1] - np.asarray(p) @ u) * sc + 10)
    return img, proj


inserts = []
for i, (sx, sy) in enumerate(screws, 1):
    blen = min(g["MAX_BOSS"], g["world_z"](sy) - g["HEAD"] - g["MAT"] - g["GAP"])
    depth = min(-blen + INS_DEPTH, TB - g["SKIN"]) + blen
    inserts.append((f"T{i}", sx, sy, blen, depth))

out = os.path.join(here, "pcbway-drawing.pdf")
with PdfPages(out) as pdf:
    # ------------------------------------------------------------------ sheet 1: bezel
    fig = plt.figure(figsize=(11.69, 8.27))
    title_block(fig, "enclosure-bezel.stl: heat-set insert locations", 1)
    ax = fig.add_axes([0.04, 0.08, 0.58, 0.82])
    outline(ax, W, D, g["CORNER_R"], lw=1)
    pad_x0, pad_y0, pad_x1, pad_y1, CL, L = g["pad_x0"], g["pad_y0"], g["pad_x1"], g["pad_y1"], g["CL"], g["L"]
    ax.add_patch(FancyBboxPatch((pad_x0 + CL + L + 4, pad_y0 + CL + L + 4), (pad_x1 - pad_x0) - 2 * (CL + L) - 8,
                                (pad_y1 - pad_y0) - 2 * (CL + L) - 8, boxstyle="round,pad=4", fill=False, lw=.8))
    ax.text((pad_x0 + pad_x1) / 2, (pad_y0 + pad_y1) / 2, "touchpad window\n(through)", ha="center", va="center", fontsize=8, color="#555")
    for name, sx, sy, blen, depth in inserts:
        ax.add_patch(Circle((sx, sy), g["BOSS_D"] / 2, fill=False, ls="--", lw=.7))
        ax.add_patch(Circle((sx, sy), INS_HOLE / 2, color="#c33"))
        ax.text(sx + (5 if sx < W / 2 else -5), sy + 3.5, name, fontsize=9, weight="bold", color="#c33",
                ha="left" if sx < W / 2 else "right")
    ax.plot(0, 0, "k+", ms=12)
    ax.text(1, -4.5, "DATUM (0,0): front-left corner", fontsize=7)
    dim_h(ax, 0, W, D + 4, f"{W:.1f}")
    dim_v(ax, 0, D, -5, f"{D:.1f}")
    ax.text(W / 2, -9, "FRONT (edge nearest T5)", ha="center", fontsize=8, weight="bold")
    ax.set_xlim(-14, W + 6); ax.set_ylim(-13, D + 10); ax.set_aspect("equal"); ax.axis("off")
    ax.set_title("View: looking DOWN on the top (show) face. Insert pegs are on the underside (dashed).", fontsize=8)

    tx = fig.add_axes([0.64, 0.08, 0.34, 0.82]); tx.axis("off")
    rows = [["ID", "X", "Y", "Peg len", "Hole depth"]] + \
           [[n, f"{x:.2f}", f"{y:.2f}", f"{b:.2f}", f"{d:.2f}"] for n, x, y, b, d in inserts]
    tb = tx.table(cellText=rows, loc="upper center", cellLoc="center", colWidths=[.12, .2, .2, .22, .26])
    tb.auto_set_font_size(False); tb.set_fontsize(8); tb.scale(1, 1.4)
    notes = f"""INSERTS (6 places, T1-T6)
- Type: brass heat-set (hot-melt knurled) insert
  M3 x {INS_LEN:g} mm (JLC3DP "M3*5.8*0.56").
- Pre-printed hole: dia {INS_HOLE:.1f} mm, depth per table,
  with a dia {MOUTH:.1f} x {MOUTH_D:.1f} mm counterbore at the
  mouth, in the end of each peg, axis
  perpendicular to the bezel plate.
- Install from the peg end, flush with the peg end
  (0 to -0.2 mm). Must not bulge the top face.
- X/Y are hole centres from the datum, measured
  on the top face plane.

PART
- Material: Black Resin.
- Top (show) face should be the clean side.
- Top face: cosmetic, no marks, no supports.
- Chamfers 1.4 x 45 deg (outer + window, top),
  0.4 x 45 deg (bottom edges) - as modelled.
- General tolerance +/-0.2 mm unless stated.

Bezel thickness {TB:.1f} mm; overall {W:.1f} x {D:.1f} mm."""
    tx.text(0, 0.55, notes, fontsize=8, va="top", family="monospace")
    pdf.savefig(fig); plt.close(fig)

    # ------------------------------------------------------------------ sheet 2: base
    fig = plt.figure(figsize=(11.69, 8.27))
    title_block(fig, "enclosure-base.stl: holes, Pico clips, USB port (NO inserts)", 2)
    ax = fig.add_axes([0.04, 0.08, 0.58, 0.82])
    Dw = D * math.cos(g["TH"])
    outline(ax, W, Dw, g["CORNER_R"], lw=1)
    rows = [["ID", "X", "Y", "Feature"]]
    for i, (name, sx, sy, blen, depth) in enumerate(inserts):
        zp = -(blen + g["GAP"])
        wy = sy * math.cos(g["TH"]) - zp * math.sin(g["TH"])
        ax.add_patch(Circle((sx, wy), 3.2, fill=False, lw=.8)); ax.add_patch(Circle((sx, wy), 1.7, color="#36c"))
        ax.text(sx + (5 if sx < W / 2 else -5), wy + 3, f"C{i+1}", fontsize=9, color="#36c", weight="bold",
                ha="left" if sx < W / 2 else "right")
        rows.append([f"C{i+1}", f"{sx:.2f}", f"{wy:.2f}", "3.4 thru, c'bore 6.4 x 1.2 (from bottom)"])
    px0, px1, yc, HW = g["pico_x0"], g["pico_x1"], g["pico_yc"], g["PICO_W"] / 2
    ax.add_patch(Rectangle((px0, yc - HW), px1 - px0, 2 * HW, fill=False, ls="--", lw=.7, color="#393"))
    ax.text((px0 + px1) / 2, yc, "Pico 51.2 x 21.3\n(clips, no screws)", ha="center", va="center", fontsize=6, color="#393")
    sxc = px1 - g["SIDE_PIN"]
    clips = [("K1", px0 - 1.0, yc, "far-end snap clip, 10 w, 0.5 hook"),
             ("K2", sxc, yc - HW - 1.0, "side snap clip, 4 w, 0.4 hook, pin 15"),
             ("K3", sxc, yc + HW + 1.0, "side snap clip, 4 w, 0.4 hook, pin 26"),
             ("L1", px1 + 0.8, yc - 6.7, "fixed lip, 0.8 over board end"),
             ("L2", px1 + 0.8, yc + 6.7, "fixed lip, 0.8 over board end")]
    for name, cx, cy, what in clips:
        ax.add_patch(Circle((cx, cy), 1.2, color="#393"))
        ax.text(cx, cy + (3.5 if cy >= yc else -5.5), name, fontsize=8, color="#393", weight="bold", ha="center")
        rows.append([name, f"{cx:.2f}", f"{cy:.2f}", what])
    rows.append(["U1", f"{W:.2f}", f"{yc:.2f}", "USB-C slot 9.4x3.8, recess 13x7.2x0.7"])
    ax.text(W - 2, yc, "U1", ha="right", va="center", fontsize=8, weight="bold")
    ax.plot(0, 0, "k+", ms=12); ax.text(1, -4.5, "DATUM (0,0): front-left corner", fontsize=7)
    dim_h(ax, 0, W, Dw + 4, f"{W:.1f}"); dim_v(ax, 0, Dw, -5, f"{Dw:.1f}")
    ax.text(W / 2, -9, "FRONT (low end of the wedge)", ha="center", fontsize=8, weight="bold")
    ax.set_xlim(-14, W + 6); ax.set_ylim(-13, Dw + 10); ax.set_aspect("equal"); ax.axis("off")
    ax.set_title("View: looking DOWN into the base (plan). Positions on the desk plane.", fontsize=8)
    tx = fig.add_axes([0.64, 0.08, 0.34, 0.82]); tx.axis("off")
    tb = tx.table(cellText=rows, loc="upper center", cellLoc="left", colWidths=[.1, .14, .14, .62])
    tb.auto_set_font_size(False); tb.set_fontsize(7); tb.scale(1, 1.3)
    tx.text(0, 0.42, """NOTES
- NO inserts and NO tapping in this part.
  All holes are modelled in the STL; print as-is.
- C1-C6: clearance for M3 screws into the bezel
  inserts. Counterbore on the BOTTOM face.
- K1-K3, L1-L2: Pico snap clips and lips, all
  modelled; print as-is. Keep the clip hooks
  intact (no support marks on hook undersides).
- U1: USB-C slot with 0.7 mm outside recess;
  0.8 mm wall left round the slot.
- Material: Grey Resin. Tolerance +/-0.2 mm.""", fontsize=8, va="top", family="monospace")
    pdf.savefig(fig); plt.close(fig)

    # ------------------------------------------------------------------ sheet 3: assembly
    from manifold3d import Manifold
    fig = plt.figure(figsize=(11.69, 8.27))
    title_block(fig, "Assembly (exploded) and parts list", 3)
    LIFT, DROP = 55.0, -30.0
    base, bez = g["base"], g["bezel_assembled"].translate((0, 0, LIFT))
    Tm = g["T"]
    ins = Manifold(); scr = Manifold()
    for name, sx, sy, blen, depth in inserts:
        ins += Tm(g["cyl"](sx, sy, -blen - 0.01 + 0, -blen + INS_LEN, 4.2)).translate((0, 0, LIFT - 9))
        zp = -(blen + g["GAP"]); wy = sy * math.cos(g["TH"]) - zp * math.sin(g["TH"])
        scr += g["cyl"](sx, wy, DROP - 1.0, DROP, 6.0) + g["cyl"](sx, wy, DROP, DROP + 4.0, 3.0)
    pico = g["box"](g["pico_x0"], g["pico_yc"] - g["PICO_W"] / 2, 0, g["pico_x1"], g["pico_yc"] + g["PICO_W"] / 2, 1.0).translate((0, 0, g["FLOOR"] + g["SO_H"] + 18))
    img, proj = render([(base, "#9aa0a8"), (bez, "#2e2f33"), (ins, "#d4a017"), (scr, "#333333"), (pico, "#2e8b57")])
    ax = fig.add_axes([0.02, 0.06, 0.6, 0.86]); ax.imshow(img); ax.axis("off")
    n0, sx0, sy0, b0, _ = inserts[2]
    labels = [(1, (W / 2, D / 2 + 20, g["world_z"](D / 2) - 2), "base"),
              (2, (W / 2, D - 3, g["world_z"](D) + LIFT + 1), "bezel"),
              (3, (sx0, sy0, LIFT - 9 + g["world_z"](sy0) - 3), "insert"),
              (4, (inserts[0][1], inserts[0][2], DROP - 1), "screw"),
              (5, ((g["pico_x0"] + g["pico_x1"]) / 2, g["pico_yc"], g["FLOOR"] + g["SO_H"] + 19), "Pico")]
    for num, pt, _ in labels:
        x, y = proj(pt)
        ax.annotate(str(num), (x, y), (x - 60, y - 60), fontsize=10, weight="bold", ha="center", va="center",
                    bbox=dict(boxstyle="circle", fc="white", ec="k"), arrowprops=dict(arrowstyle="-", lw=.7))
    tx = fig.add_axes([0.63, 0.06, 0.36, 0.86]); tx.axis("off")
    bom = [["#", "Part", "Qty", "Supplied by"],
           ["1", "enclosure-base.stl (printed)", "1", "printer"],
           ["2", "enclosure-bezel.stl (printed)", "1", "printer"],
           ["3", "Heat-set insert M3 x 5.8", "6", "printer installs"],
           ["4", "Screw M3 x 6 ultra-thin flat head", "6", "customer"],
           ["5", "USB-C Pico clone 51.2x21.3 + touchpad", "-", "customer"]]
    tb = tx.table(cellText=bom, loc="upper center", cellLoc="left", colWidths=[.06, .55, .1, .29])
    tb.auto_set_font_size(False); tb.set_fontsize(7.5); tb.scale(1, 1.4)
    tx.text(0, 0.68, """ASSEMBLY REQUIRED FROM THE PRINTER
- Install the 6 inserts (3) into the bezel (2) at
  T1-T6 per sheet 1, flush with the peg ends.
- Nothing else. Ship parts 1 and 2 unassembled.

CUSTOMER ASSEMBLY (for reference)
1. Slide the Pico (5) USB end under lips L1-L2
   (USB-C into slot U1), press the far end down
   until K1-K3 click. Pull firmly to remove.
2. Lay the touchpad face up in the pocket, ribbon
   through the slot to the breakout board.
3. Place the bezel (2) on top: pegs into the
   sockets in the base.
4. Turn over; fit 6 x M3 x 6 screws (4) from the
   bottom through C1-C6 into the inserts.
   Snug only - do not over-tighten.""", fontsize=8, va="top", family="monospace")
    pdf.savefig(fig); plt.close(fig)
print(out)
