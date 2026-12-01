#!/usr/bin/env python3
"""
Thermal wand enclosure — MLX90640 (110°) + LilyGO T-Beam v1.2 (AXP2101) + 4.0" ST7796 SPI TFT (MSP4021)
Parametric. Edit the PARAMETERS block, then:  python3 thermal_wand.py   -> STLs in ./stl/

Coordinates: X = width, Y = length (0 = handle bottom, display at top),
             Z = 0 at the front face (screen side), back is negative Z.
Parts:
  front_shell.stl   print face-down (screen side on bed)
  back_shell.stl    print back-down
  sensor_pod.stl    print front-face-down
  pod_retainer.stl  flat
  button_cap.stl    x3, flange-down
Hardware: 4x M2.5x8 (display corners) + 2x M2.5x8 (handle tail), button/pan head <=5.0 mm dia;
          4x M2.5x5 countersunk (sensor pod), 2x M2x6 (pod retainer).
Requires: pip install manifold3d trimesh numpy
"""
import math, os
import numpy as np
import manifold3d as mf
import trimesh

M = mf.Manifold
SEG = 48

# ============================ PARAMETERS (mm) ============================
W = 2.2                      # wall thickness everywhere

# --- 4.0" MSP4021 module (lcdwiki drawing) ---
DISP_W, DISP_L = 61.9, 108.0      # measured PCB outline (portrait: W along X, L along Y)
DISP_CLR = 0.6                    # pocket clearance per side
VA_W, VA_L = 56.88, 85.22         # touch visible area -> window (centered on PCB)
STACK_FRONT = 4.05                # PCB front -> touch-panel top (5.65 total - 1.6 PCB)
PCB_T = 1.6
RTP_GAP = 0.2                     # bezel never presses on the resistive touch panel
HOLE_DX, HOLE_INSET_Y = 55.0 / 2, (108.0 - 101.5) / 2   # measured hole c-c 55 x 101.5
GLASS_MARGIN = 4.6                # MEASURE: PCB short edge -> glass edge (both ends)
FLAT_BACK = True                  # head back flush with handle back (prints without supports)
HEAD_BACK_DEPTH = 14.0            # used only if FLAT_BACK=False (min: header 8.35 + wires)

# --- T-Beam v1.2 AXP2101 ---
TB_W, TB_L = 33.0, 100.0          # measured
TB_FRONT_CLR = 4.5                # tallest front part (tact switches / LoRa can)
TB_BACK = 23.9                    # board back -> far side of 18650 (measured total depth ~30 = 4.5 + 1.6 + 23.9)
TB_BACK_CLR = 0.8
TB_SIDE_CLR = 2.2                 # board edge -> inner wall (room for button caps)
TAIL = 9.0                        # handle length below board (screw bosses)
JUNCTION_GAP = 8.0                # board top edge -> display PCB bottom edge (wire run)
# features on the LEFT edge (viewed from the front), distance from board TOP end (MEASURE)
USB_Y, USB_W, USB_H = 48.5, 11.0, 7.0   # approx (from photo); cutout is oversized
BUTTONS = {"PWR": TB_L - 42.5, "IO38": TB_L - 33.0, "RST": TB_L - 23.5}   # measured: 23.5 from bottom end, 9.5 pitch
BTN_Z_ABOVE_BOARD = 1.75          # plunger centre height above board front
BTN_PROTRUDE = 1.0                # plunger tip past board edge

# --- MLX90640 breakout (defaults = Adafruit 4469 size) ---
BRK_W, BRK_H, BRK_T = 26.0, 26.0, 1.6    # SparkFun Qwiic MLX90640 (measured 26.02)
CAN_H = 4.5                       # PCB -> top of TO-39 cap (MEASURE)
CAN_HOLE_D = 9.6
POD_PLUG, POD_FLANGE, POD_FLANGE_T = 30.0, 44.0, 3.0
POD_FROM_TOP = 23.5               # pod centre below display PCB top edge
FOV_FLARE_HALF = 60.0             # flare half-angle (sensor needs 55)

# --- shape ---
R_FRONT, R_BACK_HEAD, R_BACK_HANDLE = 3.0, 4.0, 9.0
# =========================================================================

# ---------------- derived stack-up ----------------
Z_FRONT_IN = -W
Z_RTP = Z_FRONT_IN - RTP_GAP
Z_PCBF = Z_RTP - STACK_FRONT
Z_PCBB = Z_PCBF - PCB_T
Z_TBF = -W - TB_FRONT_CLR
Z_TBB = Z_TBF - PCB_T
HAND_ZB_IN = Z_TBB - TB_BACK - TB_BACK_CLR
HAND_ZB = HAND_ZB_IN - W
HEAD_ZB_IN = HAND_ZB_IN if FLAT_BACK else Z_PCBB - HEAD_BACK_DEPTH
HEAD_ZB = HEAD_ZB_IN - W
ZS = (Z_PCBB + Z_TBB) / 2          # shell split plane

TB_Y0 = W + TAIL
TB_Y1 = TB_Y0 + TB_L
D_Y0 = TB_Y1 + JUNCTION_GAP
D_Y1 = D_Y0 + DISP_L
D_YC = (D_Y0 + D_Y1) / 2
HEAD_X_IN = DISP_W / 2 + DISP_CLR
HEAD_Y0, HEAD_Y1 = D_Y0 - DISP_CLR - W, D_Y1 + DISP_CLR + W
HAND_X_IN = TB_W / 2 + TB_SIDE_CLR
HAND_Y1 = D_Y0 + 3.0
TRANS_Y = D_Y0 + 16.0              # where the handle bulge has blended into the head
POD_X, POD_Y = 0.0, D_Y1 - POD_FROM_TOP


def box(x0, x1, y0, y1, z0, z1):
    return M.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0])


def cyl_z(x, y, z0, z1, d, d2=None, seg=SEG):
    r2 = (d2 if d2 is not None else d) / 2
    return M.cylinder(z1 - z0, d / 2, r2, seg).translate([x, y, z0])


def cyl_x(x0, x1, y, z, d):
    return M.cylinder(x1 - x0, d / 2, d / 2, SEG).rotate([0, 90, 0]).translate([x0, y, z])


def rbox(x0, x1, y0, y1, zb, zf, rf, rb):
    """box with rounded edges: front corner radius rf, back corner radius rb"""
    pts = []
    for (r, zc) in ((rf, zf - rf), (rb, zb + rb)):
        r = max(r, 0.15)
        for x in (x0 + r, x1 - r):
            for y in (y0 + r, y1 - r):
                pts.append(M.sphere(r, 24).translate([x, y, zc]))
    return M.batch_hull(pts)


def head(i):
    return rbox(-HEAD_X_IN - W + i, HEAD_X_IN + W - i, HEAD_Y0 + i, HEAD_Y1 - i,
                HEAD_ZB + i, -i, R_FRONT - i, R_BACK_HEAD - i)


def handle(i):
    return rbox(-HAND_X_IN - W + i, HAND_X_IN + W - i, i, HAND_Y1 - i,
                HAND_ZB + i, -i, R_FRONT - i, R_BACK_HANDLE - i)


def body(i):
    h, g = head(i), handle(i)
    big = 500
    yb = HAND_Y1 - R_BACK_HANDLE - 1          # below the handle's top-end rounding
    s1 = g ^ box(-big, big, yb - 1, yb, -big, big)
    s2 = h ^ box(-big, big, TRANS_Y, TRANS_Y + 1, -big, big)
    return h + g + M.batch_hull([s1, s2])


def band(z0, z1):
    return box(-500, 500, -500, 500, z0, z1)


def front_half():
    return box(-500, 500, -500, 500, ZS, 50)


def back_half():
    return box(-500, 500, -500, 500, -100, ZS)


def build():
    outer, cavity = body(0), body(W)
    shell = outer - cavity

    # ---------- shared cutouts ----------
    usb_c = TB_Y1 - USB_Y
    usb_z = Z_TBF + 1.3
    usb = box(-HAND_X_IN - W - 3, -HAND_X_IN + 0.5, usb_c - USB_W / 2, usb_c + USB_W / 2,
              usb_z - USB_H / 2, usb_z + USB_H / 2)

    # ---------- FRONT SHELL ----------
    front = shell ^ front_half()
    tongue = (body(1.1) - body(W)) ^ band(ZS - 2.0, ZS)
    front = front + tongue

    # display support ribs (on PCB margins, outside the glass)
    rib_d = GLASS_MARGIN - 0.1
    ribs = (box(-HEAD_X_IN, HEAD_X_IN, D_Y1 - rib_d, D_Y1 + DISP_CLR + 0.01, Z_PCBF, Z_FRONT_IN + 0.01) +
            box(-HEAD_X_IN, HEAD_X_IN, D_Y0 - DISP_CLR - 0.01, D_Y0 + rib_d, Z_PCBF, Z_FRONT_IN + 0.01))
    front = front + ribs

    # T-Beam corner caps: press board front at corners + fence to locate it in X/Y
    for sx in (-1, 1):
        for (ye, sy) in ((TB_Y0, -1), (TB_Y1, 1)):
            xe = sx * TB_W / 2
            xa, xb = sorted((xe - sx * 3.0, sx * HAND_X_IN))
            ya, yb = sorted((ye - sy * 3.0, ye + sy * 1.5))
            pad = box(xa, xb, ya, yb, Z_TBF, Z_FRONT_IN + 0.01)
            fx = box(*sorted((xe + sx * 0.3, sx * HAND_X_IN)), ya, yb, Z_TBB + 0.3, Z_TBF + 0.01)
            fy = box(xa, xb, *sorted((ye + sy * 0.3, ye + sy * 1.5)), Z_TBB + 0.3, Z_TBF + 0.01)
            front = front + pad + fx + fy

    # handle tail screw bosses (front half)
    boss_y = W + TAIL / 2
    for sx in (-1, 1):
        front = front + cyl_z(sx * 10, boss_y, ZS, Z_FRONT_IN + 0.01, 7)

    # window with 45° chamfer
    win_in = box(-VA_W / 2, VA_W / 2, D_YC - VA_L / 2, D_YC + VA_L / 2, Z_FRONT_IN - 0.5, Z_FRONT_IN)
    win_out = box(-VA_W / 2 - W, VA_W / 2 + W, D_YC - VA_L / 2 - W, D_YC + VA_L / 2 + W, 0, 0.5)
    front = front - M.batch_hull([win_in, win_out])

    # screw pilots: display corners (into ribs) and tail bosses
    for sx in (-1, 1):
        for y in (D_Y0 + HOLE_INSET_Y, D_Y1 - HOLE_INSET_Y):
            front = front - cyl_z(sx * HOLE_DX, y, Z_PCBF - 0.1, Z_PCBF + 4.5, 2.1)
        front = front - cyl_z(sx * 10, boss_y, ZS - 0.1, ZS + 5.5, 2.1)

    # button holes and USB
    btn_z = Z_TBF + BTN_Z_ABOVE_BOARD
    for name, yt in BUTTONS.items():
        front = front - cyl_x(-HAND_X_IN - W - 3, -HAND_X_IN + 0.1, TB_Y1 - yt, btn_z, 4.0)
    front = front - usb
    front = front ^ outer

    # ---------- BACK SHELL ----------
    back = shell ^ back_half()
    groove = body(0.95) ^ band(ZS - 2.2, ZS + 0.01)
    back = back - groove
    feats = M()
    # display clamp posts (also screw towers)
    for sx in (-1, 1):
        for y in (D_Y0 + HOLE_INSET_Y, D_Y1 - HOLE_INSET_Y):
            feats = feats + cyl_z(sx * HOLE_DX, y, HAND_ZB - 5, Z_PCBB, 7.6)
    # T-Beam back posts (corners, outside the 18650 holder)
    for sx in (-1, 1):
        for y in (TB_Y0 + 2.5, TB_Y1 - 2.5):
            feats = feats + cyl_z(sx * (TB_W / 2 - 2.5), y, HAND_ZB - 5, Z_TBB, 3.6)
    # tail bosses (back half)
    for sx in (-1, 1):
        feats = feats + cyl_z(sx * 10, boss_y, HAND_ZB - 5, ZS, 8)
    feats = feats ^ body(0.5)
    feats = feats - ((body(0.9) - body(W + 0.15)) ^ band(ZS - 2.3, ZS + 0.5))  # keep tongue path clear
    back = back + feats

    # screw clearance + counterbores (screw head seat 3 mm below the clamped part)
    for sx in (-1, 1):
        for y in (D_Y0 + HOLE_INSET_Y, D_Y1 - HOLE_INSET_Y):
            back = back - cyl_z(sx * HOLE_DX, y, -100, Z_PCBB - 3.0, 5.2)
            back = back - cyl_z(sx * HOLE_DX, y, -100, Z_PCBB + 0.5, 2.9)
        back = back - cyl_z(sx * 10, boss_y, -100, ZS - 3.0, 5.2)
        back = back - cyl_z(sx * 10, boss_y, -100, ZS + 0.5, 2.9)

    # sensor pod window + countersunk mount holes
    hp = POD_PLUG / 2 + 0.2
    back = back - box(POD_X - hp, POD_X + hp, POD_Y - hp, POD_Y + hp, HEAD_ZB - 1, HEAD_ZB_IN + 0.01)
    ph = POD_FLANGE / 2 - 2.5
    for dx in (-ph, ph):
        for dy in (-ph, ph):
            back = back - cyl_z(POD_X + dx, POD_Y + dy, HEAD_ZB - 1, HEAD_ZB_IN + 0.1, 2.8)
            back = back - cyl_z(POD_X + dx, POD_Y + dy, HEAD_ZB - 0.01, HEAD_ZB + 1.4, 5.4, 2.6)

    # vents in head top wall (behind display, backlight heat)
    for x in (-18, 0, 18):
        back = back - box(x - 5, x + 5, HEAD_Y1 - W - 1, HEAD_Y1 + 1, HEAD_ZB_IN + 2, ZS - 3)
    back = back - usb
    back = back ^ outer

    return outer, front, back


def build_pod():
    """Sensor pod. Z=0 is the outside face (flush with the back of the head)."""
    plate = W
    thin = 1.2                                   # plate thickness over the breakout
    recess = 0.3                                 # TO-39 top sits 0.3 below the outer face
    z_pcb = recess + CAN_H                       # breakout PCB (sensor side) from face
    z_top = z_pcb + BRK_T                        # breakout back
    cw, ch = BRK_W + 0.6, BRK_H + 0.6
    ow, oh = cw + 3.2, ch + 3.2
    f = POD_FLANGE / 2
    pod = (box(-POD_PLUG / 2, POD_PLUG / 2, -POD_PLUG / 2, POD_PLUG / 2, 0, plate) +
           box(-f, f, -f, f, plate, plate + POD_FLANGE_T) +
           box(-ow / 2, ow / 2, -oh / 2, oh / 2, plate, z_top))
    boss_y = oh / 2 + 2.5
    for sy in (-1, 1):
        pod = pod + cyl_z(0, sy * boss_y, plate, z_top, 6)
    pod = pod - box(-cw / 2, cw / 2, -ch / 2, ch / 2, thin, 50)
    # cable slots on both short ends
    # cable/connector slots on all four sides (Qwiic top/bottom, solder pads on one side)
    for rot in (0, 90):
        sl = (box(-ow / 2 - 1, -cw / 2 + 0.01, -5.0, 5.0, plate, 50) +
              box(cw / 2 - 0.01, ow / 2 + 1, -5.0, 5.0, plate, 50))
        pod = pod - sl.rotate([0, 0, rot])
    # sensor hole with FOV flare
    r = CAN_HOLE_D / 2
    flare_r = r + thin * math.tan(math.radians(FOV_FLARE_HALF))
    pod = pod - cyl_z(0, 0, -0.1, thin + 0.1, CAN_HOLE_D)
    pod = pod - cyl_z(0, 0, -0.01, thin, 2 * flare_r, CAN_HOLE_D)
    # mounting pilots (M2.5 self-tap) and retainer pilots (M2)
    ph = POD_FLANGE / 2 - 2.5
    for dx in (-ph, ph):
        for dy in (-ph, ph):
            pod = pod - cyl_z(dx, dy, plate - 0.1, plate + POD_FLANGE_T + 0.1, 2.1)
    for sy in (-1, 1):
        pod = pod - cyl_z(0, sy * boss_y, plate + 0.5, z_top + 0.1, 1.7)
    # retainer bar
    L = 2 * boss_y + 7
    ret = box(-3.5, 3.5, -L / 2, L / 2, 0, 2.0)
    for sy in (-1, 1):
        ret = ret - cyl_z(0, sy * boss_y, -0.1, 2.1, 2.3)
    return pod, ret, z_top


def build_button():
    gap = TB_SIDE_CLR - BTN_PROTRUDE               # inner wall -> plunger tip
    shaft = W + 1.0
    flange_t = 0.8
    nub = max(gap - flange_t - 0.1, 0.2)
    b = cyl_z(0, 0, 0, shaft, 3.6)
    b = b + box(-3.5, 3.5, -2.2, 2.2, shaft, shaft + flange_t)
    b = b + cyl_z(0, 0, shaft + flange_t, shaft + flange_t + nub, 2.0)
    return b


def to_trimesh(m):
    comps = [c for c in m.decompose() if c.volume() > 1.0]   # drop zero-volume slivers
    m = M.batch_boolean(comps, mf.OpType.Add) if len(comps) > 1 else comps[0]
    mesh = m.to_mesh()
    v = np.asarray(mesh.vert_properties)[:, :3]
    f = np.asarray(mesh.tri_verts)
    t = trimesh.Trimesh(v, f, process=False)
    t.merge_vertices()
    return t


def main():
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "stl")
    os.makedirs(out, exist_ok=True)
    outer, front, back = build()
    pod, ret, _ = build_pod()
    btn = build_button()
    # orient for printing
    parts = {
        "front_shell": front.rotate([0, 180, 0]),          # screen face on the bed (rotate, NOT mirror)
        "back_shell": back.translate([0, 0, -HAND_ZB]),    # back on the bed (approx; rounded)
        "sensor_pod": pod,
        "pod_retainer": ret,
        "button_cap": btn,
    }
    for name, m in parts.items():
        t = to_trimesh(m)
        bb = t.bounds
        t.apply_translation([0, 0, -bb[0][2]])
        t.export(os.path.join(out, name + ".stl"))
        print(f"{name:13s} watertight={t.is_watertight} vol={t.volume/1000:6.1f} cm3 "
              f"size={np.round(bb[1]-bb[0],1)} tris={len(t.faces)}")
    print(f"overall: {np.round(np.array(outer.bounding_box()[3:])-np.array(outer.bounding_box()[:3]),1)} mm")
    print(f"split Z={ZS:.2f}, head thick={-HEAD_ZB:.1f}, handle thick={-HAND_ZB:.1f}")


if __name__ == "__main__":
    main()
