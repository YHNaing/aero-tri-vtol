"""Parametric Build123d (OpenCASCADE B-Rep) structural Regular PETG parts for the
ROC VTOL Y3 RTF O4 (1200 mm) UAV — engineered to 100% exact manufacturer COTS tolerances:
  - 01a / 01b: Fits exact 40.00 x 20.00 x 40.50 mm DSSERVO DS3235MG (28.00 mm bottom-to-flange,
               49.50 x 10.00 mm M3 lug holes, u_seat = +9.00 mm) + opposite coaxial M4x10 hinge ear
  - 02:        Symmetric 50.00 mm inner-span Motor Hinge U-Cradle fitting Ø20.00 mm 25T disc horn
               (14.00 mm PCD 4x M3) & SunnySky X2216 (16.00 x 19.00 mm 4x M3 stator base)
  - 05:        Open-Arch Rear Y3 Motor Mount fitting SunnySky X2216 (16.00 x 19.00 mm 4x M3)
  - 06:        313 mm V-Tail Hub with integrated TowerPro MG90S pockets (23.30 x 12.60 x 16.80 mm,
               exact 27.50 mm M2 hole spacing)
  - 08a:       Panoramic Front + Ground-Viewing Nose Hood fitting exact DJI O4 Air Unit Pro Camera
               (25.55 x 20.00 x 23.30 mm, 16.00 mm vertical M2 spacing @ 7.50 mm from rear face)
               + VTX (33.50 x 33.50 x 13.00 mm, 25.50 x 25.50 mm M2 pattern)
  - ISO 4762 / ISO 4032 counterbores & captured hex-nut recesses on every split-clamp joint.
"""

from __future__ import annotations

import math
import build123d as bd
import numpy as np
from shapely.geometry import Polygon as ShpPolygon

from aerotri_1200_config import (
    AeroTri1200Config,
    CFG,
    fuselage_yz_ring,
    wing_section_xz_at_y,
)


def place_on_print_bed(solid: bd.Shape, rot: tuple[float, float, float] = (0.0, 0.0, 0.0)) -> bd.Shape:
    s = bd.Rot(*rot) * solid if any(abs(a) > 1e-6 for a in rot) else solid
    bb = s.bounding_box()
    cx = 0.5 * (bb.min.X + bb.max.X)
    cy = 0.5 * (bb.min.Y + bb.max.Y)
    return bd.Pos(-cx, -cy, -bb.min.Z) * s


def _make_wing_face_at_y(y_mm: float, cfg: AeroTri1200Config = CFG) -> bd.Face:
    pts = wing_section_xz_at_y(abs(y_mm), cfg, n_half=40)
    pts2d = [(float(x), float(z)) for x, z in pts]
    pl = bd.Plane(origin=(0.0, y_mm, 0.0), x_dir=(1.0, 0.0, 0.0), z_dir=(0.0, -1.0, 0.0))
    return pl * bd.make_face(bd.Wire([bd.Spline(pts2d, periodic=False), bd.Line(pts2d[-1], pts2d[0])]))


def _common_wing_inset_face_at_y(
    y_signed: float,
    y_abs_a: float,
    y_abs_b: float,
    inset_mm: float,
    cfg: AeroTri1200Config = CFG,
) -> bd.Face:
    """Build a straight-Y-compatible airfoil face from Polygon(section(y_a)) ∩ Polygon(section(y_b))
    buffered inward by `inset_mm` so straight-Y telescoping spigots & slots stay 100% inside the swept wing."""
    pa = ShpPolygon(wing_section_xz_at_y(abs(y_abs_a), cfg, n_half=52))
    pb = ShpPolygon(wing_section_xz_at_y(abs(y_abs_b), cfg, n_half=52))
    p_com = pa.intersection(pb).buffer(-inset_mm, join_style="round", resolution=10)
    if p_com.geom_type == "MultiPolygon":
        p_com = max(p_com.geoms, key=lambda g: g.area)
    arr = np.asarray(p_com.exterior.coords[:-1], dtype=np.float64)
    area2 = float(np.sum(arr[:, 0] * np.roll(arr[:, 1], -1) - np.roll(arr[:, 0], -1) * arr[:, 1]))
    if area2 < 0.0:
        arr = arr[::-1].copy()
    n = len(arr)
    xmax = float(arr[:, 0].max())
    best_k, best_sc = 0, -1e9
    for k in range(n):
        pa_k, pb_k = arr[k], arr[(k + 1) % n]
        if 0.5 * (pa_k[0] + pb_k[0]) > xmax - 5.0 and pb_k[1] > pa_k[1]:
            sc = 0.5 * (pa_k[0] + pb_k[0]) * 100.0 + (pb_k[1] - pa_k[1])
            if sc > best_sc:
                best_sc, best_k = sc, (k + 1) % n
    arr = np.roll(arr, -best_k, axis=0)

    diffs = np.diff(arr, axis=0)
    ds = np.hypot(diffs[:, 0], diffs[:, 1])
    xm = 0.5 * (arr[:-1, 0] + arr[1:, 0])
    xmin = float(arr[:, 0].min())
    xnorm = (xm - xmin) / max(1.0, xmax - xmin)
    weight = ds * (1.0 + 2.8 * np.exp(-9.0 * xnorm))
    cum = np.concatenate([[0.0], np.cumsum(weight)])
    targets = np.linspace(0.0, cum[-1], 40, endpoint=True)
    u = np.interp(targets, cum, arr[:, 0])
    v = np.interp(targets, cum, arr[:, 1])
    u[0], v[0] = float(arr[0, 0]), float(arr[0, 1])
    u[-1], v[-1] = float(arr[-1, 0]), float(arr[-1, 1])
    pts2d = [(float(u[i]), float(v[i])) for i in range(40)]
    pl = bd.Plane(origin=(0.0, y_signed, 0.0), x_dir=(1.0, 0.0, 0.0), z_dir=(0.0, -1.0, 0.0))
    return pl * bd.make_face(bd.Wire([bd.Spline(pts2d, periodic=False), bd.Line(pts2d[-1], pts2d[0])]))


def _nonperiodic_yz_face(x_mm: float, yz_pts: np.ndarray, inset_mm: float = 0.0) -> bd.Face:
    arr = np.asarray(yz_pts, dtype=np.float64)
    if inset_mm > 1e-5:
        poly = ShpPolygon(arr).buffer(-inset_mm, join_style="round", resolution=10)
        if poly.geom_type == "MultiPolygon":
            poly = max(poly.geoms, key=lambda g: g.area)
        arr = np.asarray(poly.exterior.coords[:-1], dtype=np.float64)
    ctr = arr.mean(axis=0)
    ang = np.arctan2(arr[:, 1] - ctr[1], arr[:, 0] - ctr[0])
    order = np.argsort(ang)
    arr_s, ang_s = arr[order], ang[order]
    ang_ext = np.concatenate([ang_s - 2 * math.pi, ang_s, ang_s + 2 * math.pi])
    u_ext, v_ext = np.tile(arr_s[:, 0], 3), np.tile(arr_s[:, 1], 3)

    t_top = np.linspace(0.0, math.pi, 19)
    t_bot = np.linspace(-math.pi, 0.0, 19)
    top_pts = [(float(np.interp(t, ang_ext, u_ext)), float(np.interp(t, ang_ext, v_ext))) for t in t_top]
    bot_pts = [(float(np.interp(t, ang_ext, u_ext)), float(np.interp(t, ang_ext, v_ext))) for t in t_bot]
    bot_pts[0] = top_pts[-1]
    bot_pts[-1] = top_pts[0]

    pl = bd.Plane(origin=(x_mm, 0.0, 0.0), x_dir=(0.0, 1.0, 0.0), z_dir=(1.0, 0.0, 0.0))
    return pl * bd.make_face(bd.Wire([bd.Spline(top_pts, periodic=False), bd.Spline(bot_pts, periodic=False)]))


def _m3_clamp_port_along_y(
    x: float,
    y_center: float,
    z: float,
    half_width: float,
    head_on_pos_y: bool = True,
) -> list[bd.Shape]:
    """ISO 4762 M3 SHCS (head Ø5.50 x 3.00 mm => Ø6.10 mm counterbore) + ISO 4032 M3 Hex Nut
    (5.50 mm AF => 5.70 mm AF / R_circ 3.29 mm captured hex pocket)."""
    bore = bd.Pos(x, y_center, z) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(1.62, 2.0 * half_width + 12.0)
    sgn = 1.0 if head_on_pos_y else -1.0
    cbore = bd.Pos(x, y_center + sgn * (half_width + 2.0), z) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(3.05, 7.2)
    nut_y = y_center - sgn * (half_width - 2.6)
    nut_pl = bd.Plane(origin=(x, nut_y, z), x_dir=(1.0, 0.0, 0.0), z_dir=(0.0, -sgn, 0.0))
    hex_nut = bd.extrude(nut_pl * bd.RegularPolygon(radius=3.29, side_count=6), amount=7.0)
    return [bore, cbore, hex_nut]


def build_front_tilt_saddle(side: int = 1, cfg: AeroTri1200Config = CFG) -> tuple[bd.Shape, bd.Shape]:
    """PARTS 01a & 01b: Exact DS3235MG (40.0 x 20.0 x 40.5 mm) Pocket + Coaxial M4 Hinge Mount.

    Exact u-axis layout (centered on 12x12 mm boom u=0 so U-cradle inner cheeks sit symmetrically at u = +-25.00 mm!):
      - Flange seating face: u_seat = +9.00 mm
      - DS3235MG lower body cavity (40.50 x 20.40 mm, 28.50 mm deep for 28.00 mm datasheet bottom-to-flange):
        spans u = -19.50 .. +9.00 mm!
      - Inboard M4 hinge ear: spans u = -24.80 .. -19.50 mm (5.30 mm wall with 3.50 mm deep 7.20 mm AF captured M4 nut!)
      - 4x M3 servo flange pilot bores at exact 49.50 x 10.00 mm DS3235MG datasheet spacing!
    """
    zb = cfg.front_boom_z_mm
    xp = cfg.front_rotor_x_mm
    zp = cfg.front_tilt_pivot_z_mm
    bsq = cfg.front_boom_clamp_mm
    x_srv_ctr = xp + cfg.ds3235_shaft_offset_x_mm  # -68.00 mm
    x_clamp_ctr = xp + 49.5                        # -28.50 mm
    u_seat = cfg.ds3235_seat_u_mm                  # +9.00 mm
    u_back_in = u_seat - (cfg.ds3235_bottom_to_tab_mm + 0.50)  # -19.50 mm
    u_hinge_out = -24.80                           # 0.20 mm clearance inside u = -25.00 mm U-cradle cheek!
    clamp_hw = 0.5 * (bsq + 9.2)

    # Housing spans X = x_srv_ctr +- 28.3 (56.6 mm full flat face for 54.50 mm DS3235MG flange), u = -19.50 .. +9.00, Z = zp +- 12.5
    u_h_len = u_seat - u_back_in  # 28.50 mm
    u_h_mid = 0.5 * (u_seat + u_back_in)  # -5.25 mm
    housing_main = bd.Pos(x_srv_ctr, u_h_mid, zp) * bd.Box(56.6, u_h_len, 25.0)
    hinge_ear_t = u_back_in - u_hinge_out  # 5.30 mm
    hinge_ear_cyl = (
        bd.Pos(xp, 0.5 * (u_back_in + u_hinge_out), zp)
        * bd.Rot(90.0, 0.0, 0.0)
        * bd.Cylinder(radius=11.5, height=hinge_ear_t)
    )

    boom_clamp = bd.Pos(x_clamp_ctr, 0.0, zb - 2.2) * bd.Box(38.0, 2.0 * clamp_hw, bsq + 13.0)
    # Gusset outboard face ends at u = -3.0 + 12.0 = +9.00 mm (flush with u_seat = +9.00 mm — zero flange collision!)
    bridge_gusset = (
        bd.Pos(xp + 36.5, -3.0, 0.5 * (zb + zp))
        * bd.Box(25.0, 24.0, abs(zp - zb) + 10.0)
    )

    body_r = housing_main + hinge_ear_cyl + boom_clamp + bridge_gusset

    # Exact 40.50 x 20.40 mm pocket (+0.25 mm per-side clearance for 40.00 x 20.00 mm DS3235MG case), u = -19.50 .. +12.0 mm
    servo_body_cav = bd.Pos(x_srv_ctr, 0.5 * (u_back_in + u_seat + 3.0), zp) * bd.Box(
        cfg.ds3235_body_l_mm + 0.50, (u_seat + 3.0) - u_back_in, cfg.ds3235_body_w_mm + 0.40
    )
    # Continuous DS3235MG Servo-Wire Exit Tunnel (aft pocket wall -> open front of 12x12 boom & under-boom ESC tray)
    wire_slot = (
        bd.Pos(x_srv_ctr + 22.5, u_back_in + 6.5, zp - 6.0) * bd.Box(11.0, 11.0, 7.5)
        + bd.Pos(x_srv_ctr + 22.5, -5.5, 0.5 * (zb - 6.0 + zp - 4.0)) * bd.Box(7.5, 7.0, (zp - 4.0) - (zb - 6.0))
    )
    # Recessed Front Brushless Motor 3-Phase Wire Guide Groove down aft/inboard bridge gusset to under-boom 30A ESC
    motor_wire_groove = bd.Pos(xp + 40.0, -14.2, 0.5 * (zb - 11.0 + zp + 13.0)) * bd.Box(28.0, 5.2, (zp + 13.0) - (zb - 11.0))
    # Molded Longitudinal DS3235MG Servo-Wire Conduit through inboard boom-clamp cheek (u = -8.7, Z = -9.7)
    servo_clamp_tunnel = (
        bd.Pos(x_clamp_ctr, -8.7, -9.7) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(1.85, 44.0)
        + bd.Pos(x_srv_ctr + 21.0, -8.7, 0.5 * (-10.5 + zp - 3.0)) * bd.Box(8.5, 5.0, (zp - 3.0) - (-10.5))
    )

    # Exact 49.50 x 10.00 mm DS3235MG M3 lug pilot ports (Ø2.50 mm M3 self-tap, 13.0 mm deep from u_seat = +9.00 mm!)
    hx = 0.5 * cfg.ds3235_hole_x_pitch_mm  # 24.75 mm
    hz = 0.5 * cfg.ds3235_hole_z_pitch_mm  #  5.00 mm
    lug_holes = []
    for lx in (x_srv_ctr - hx, x_srv_ctr + hx):
        for lz in (zp - hz, zp + hz):
            lug_holes.append(bd.Pos(lx, u_seat - 6.0, lz) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(1.25, 13.0))

    # Coaxial M4 Hinge Bore (Ø4.15 mm) + Captured ISO 10511 M4 Nyloc Nut Pocket (7.00 mm AF => 7.20 mm AF / R=4.16 mm)
    m4_bore = bd.Pos(xp, 0.5 * (u_back_in + u_hinge_out), zp) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(2.08, 12.0)
    hex_pl = bd.Plane(origin=(xp, u_back_in + 0.1, zp), x_dir=(1.0, 0.0, 0.0), z_dir=(0.0, -1.0, 0.0))
    m4_hex_nut_pocket = bd.extrude(hex_pl * bd.RegularPolygon(radius=4.16, side_count=6), amount=3.6)

    boom_pocket = bd.Pos(x_clamp_ctr + 1.25, 0.0, zb) * bd.Box(40.5, bsq, bsq)
    clamp_slit = bd.Pos(x_clamp_ctr + 1.0, 0.0, zb - 8.5) * bd.Box(40.0, 1.4, 14.0)
    clamp_ports = (
        _m3_clamp_port_along_y(x_clamp_ctr - 9.0, 0.0, zb - 9.2, clamp_hw, head_on_pos_y=True)
        + _m3_clamp_port_along_y(x_clamp_ctr + 9.0, 0.0, zb - 9.2, clamp_hw, head_on_pos_y=True)
    )

    local_r = body_r - (
        servo_body_cav
        + wire_slot
        + motor_wire_groove
        + servo_clamp_tunnel
        + m4_bore
        + m4_hex_nut_pocket
        + boom_pocket
        + clamp_slit
        + bd.Compound(lug_holes + clamp_ports)
    )

    assy_r = bd.Pos(0.0, cfg.nacelle_y_mm, 0.0) * local_r
    assy = assy_r if side > 0 else bd.mirror(assy_r, about=bd.Plane.XZ)
    rot_x = -90.0 if side > 0 else 90.0
    prt = place_on_print_bed(assy, rot=(rot_x, 0.0, 0.0))
    return assy, prt


def build_front_motor_clevis(
    side: int = 1,
    tilt_forward_deg: float = 0.0,
    cfg: AeroTri1200Config = CFG,
) -> tuple[bd.Shape, bd.Shape]:
    """PART 02: Symmetric 50.00 mm Inner-Span Motor Hinge U-Cradle (x2).

    Fits:
      - Outboard cheek (u = +25.00..+29.50 mm): Exact Ø20.00 mm 25T CNC Aluminum Disc Horn (Ø20.30 x 1.55 mm pilot,
        4x M3 holes on exact 14.00 mm PCD, center Ø7.00 mm M3 spline screw access)
      - Inboard cheek (u = -29.50..-25.00 mm): Coaxial M4x10 ISO 4762 hinge bolt + ISO 7089 Ø9.00 mm washer recess
      - Top deck: Exact SunnySky X2216 stator base (Ø27.70 mm OD, 16.00 x 19.00 mm 4x M3 pattern, Ø8.4 mm circlip recess)!
    """
    y0 = side * cfg.nacelle_y_mm
    xp = cfg.front_rotor_x_mm
    zp = cfg.front_tilt_pivot_z_mm

    inner_half_y = cfg.cradle_inner_half_y_mm  # 25.00 mm
    cheek_t = cfg.cradle_cheek_t_mm            #  4.50 mm
    deck_z = 23.5
    total_w = 2.0 * (inner_half_y + cheek_t)   # 59.00 mm

    cheeks = []
    for sgn in (-1.0, 1.0):
        yc = sgn * (inner_half_y + 0.5 * cheek_t)
        hub = bd.Pos(0.0, yc, 0.0) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(radius=12.5, height=cheek_t)
        arm = bd.Pos(0.0, yc, 0.5 * deck_z) * bd.Box(19.0, cheek_t, deck_z)
        gusset = bd.Pos(0.0, yc - sgn * 3.0, deck_z - 3.0) * bd.Box(14.0, 4.0, 6.0)
        cheeks.append(hub + arm + gusset)

    top_deck = bd.Pos(0.0, 0.0, deck_z + 2.5) * bd.Box(34.0, total_w, 5.0)
    local_body = cheeks[0] + cheeks[1] + top_deck

    # Exact Ø20.00 mm 25T Round Disc Horn Pilot (Ø20.30 mm x 1.55 mm deep from inner cheek face u = +25.00 mm)
    horn_recess = bd.Pos(0.0, inner_half_y + 0.725, 0.0) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(10.15, 1.65)
    spline_access = bd.Pos(0.0, inner_half_y + 2.25, 0.0) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(3.5, 10.0)
    horn_m3_bolts = []
    for ang_deg in (45.0, 135.0, 225.0, 315.0):
        ar = math.radians(ang_deg)
        horn_m3_bolts.append(
            bd.Pos(7.0 * math.cos(ar), inner_half_y + 2.25, 7.0 * math.sin(ar))
            * bd.Rot(90.0, 0.0, 0.0)
            * bd.Cylinder(radius=1.60, height=10.0)
        )

    m4_hinge_bore = bd.Pos(0.0, -(inner_half_y + 2.25), 0.0) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(2.08, 10.0)
    m4_washer_seat = bd.Pos(0.0, -(inner_half_y + cheek_t - 0.4), 0.0) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(4.65, 1.2)

    # Exact SunnySky X2216 16.00 x 19.00 mm 4x M3 Mounting Holes + Ø8.4 mm Shaft/Circlip Recess
    hx_m = 0.5 * cfg.motor_bolt_pitch_x_mm  # 8.00 mm
    hy_m = 0.5 * cfg.motor_bolt_pitch_y_mm  # 9.50 mm
    motor_center = bd.Pos(0.0, 0.0, deck_z + 2.5) * bd.Cylinder(radius=4.2, height=10.0)
    deck_cuts = []
    for dx in (-hx_m, hx_m):
        deck_cuts.append(bd.Pos(dx, 0.0, deck_z + 2.5) * bd.Cylinder(radius=1.60, height=10.0))
    for dy in (-hy_m, hy_m):
        deck_cuts.append(bd.Pos(0.0, dy, deck_z + 2.5) * bd.Cylinder(radius=1.60, height=10.0))
    for ang in (45.0, 135.0, 225.0, 315.0):
        rad = math.radians(ang)
        deck_cuts.append(bd.Pos(9.2 * math.cos(rad), 9.2 * math.sin(rad), deck_z + 2.5) * bd.Cylinder(radius=2.0, height=10.0))
    # 4-Corner Symmetric Motor 3-Phase Wire Exit Guide Notches on top deck (100% handedness-independent for x2 cradles!)
    for sx_n in (-15.5, 15.5):
        for sy_n in (-11.5, 11.5):
            deck_cuts.append(bd.Pos(sx_n, sy_n, deck_z + 2.5) * bd.Box(6.0, 8.0, 8.0))

    local_cradle = local_body - (
        horn_recess + spline_access + m4_hinge_bore + m4_washer_seat + motor_center + bd.Compound(horn_m3_bolts + deck_cuts)
    )

    prt = place_on_print_bed(local_cradle, rot=(180.0, 0.0, 0.0))
    oriented_cradle = local_cradle if side > 0 else (bd.Rot(0.0, 0.0, 180.0) * local_cradle)
    assy = bd.Pos(xp, y0, zp) * bd.Rot(0.0, -tilt_forward_deg, 0.0) * oriented_cradle
    return assy, prt


def build_nacelle_spar_boom_gear_clamp(
    side: int = 1,
    cfg: AeroTri1200Config = CFG,
) -> tuple[bd.Shape, bd.Shape]:
    """PARTS 03 & 04: Swept-Wing Nacelle Spar/Boom/Skid Clamp with Interlocking Pipe Spigots & Receiving Slots:
      - Outboard face (|Y| = 221.0 -> 226.5 mm, joining W2): +5.50 mm extra-length stepped-down smaller-profile
        airfoil spigot collar (0.85..1.95 mm inset) + 3x +5.50 mm reduced-OD tubular pipe spigots (Spar OD 13.9,
        Wire Conduit OD 7.8, Rear Pin OD 7.8 mm) that telescope into W2's 5.80 mm deep receiving slots!
      - Inboard face (|Y| = 189.0 .. 194.8 mm, joining W1): 5.80 mm deep airfoil perimeter receiving slot
        (0.65..2.15 mm inset) + 3x 5.80 mm deep counterbored circular pipe socket slots receiving W1's spigots!
    """
    y_in_abs = cfg.clamp_y_start_mm   # 189.0 mm
    y_out_abs = cfg.clamp_y_end_mm    # 221.0 mm
    y_in = side * y_in_abs
    y_out = side * y_out_abs
    y_min, y_max = min(y_in, y_out), max(y_in, y_out)
    yc = 0.5 * (y_min + y_max)

    airfoil_block = bd.loft([_make_wing_face_at_y(y_min, cfg), _make_wing_face_at_y(y_max, cfg)], ruled=True)

    # Outboard (+5.50 mm extra length: |Y| = 221.0 .. 226.5 mm) Male Airfoil Spigot Collar + 3 Reduced-OD Pipe Spigots
    lip_len = 5.50
    y_spig_0 = side * (y_out_abs - 0.6)
    y_spig_1 = side * (y_out_abs + lip_len)
    y_spig_mid = 0.5 * (y_spig_0 + y_spig_1)
    spig_h = abs(y_spig_1 - y_spig_0)
    spig_outer = bd.loft(
        [
            _common_wing_inset_face_at_y(min(y_spig_0, y_spig_1), y_out_abs, y_out_abs + 6.4, 0.90, cfg),
            _common_wing_inset_face_at_y(max(y_spig_0, y_spig_1), y_out_abs, y_out_abs + 6.4, 0.96, cfg),
        ],
        ruled=True,
    )
    spig_inner_cut = bd.loft(
        [
            _common_wing_inset_face_at_y(min(y_spig_0, y_spig_1) - 0.3, y_out_abs, y_out_abs + 6.4, 1.90, cfg),
            _common_wing_inset_face_at_y(max(y_spig_0, y_spig_1) + 0.3, y_out_abs, y_out_abs + 6.4, 1.90, cfg),
        ],
        ruled=True,
    )
    airfoil_male_spigot = spig_outer - spig_inner_cut

    pipe_spig_spar = bd.Pos(cfg.spar_x_mm, y_spig_mid, cfg.spar_z_mm) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(6.95, spig_h)
    pipe_spig_wire = bd.Pos(cfg.wire_conduit_x_mm, y_spig_mid, cfg.wire_conduit_z_mm) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(3.90, spig_h)
    pipe_spig_pin = bd.Pos(cfg.rear_pin_x_mm, y_spig_mid, cfg.rear_pin_z_mm) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(3.90, spig_h)

    bsq = cfg.front_boom_clamp_mm
    boom_hw = 0.5 * (bsq + 9.6)
    boom_housing = bd.Pos(83.0, yc, cfg.front_boom_z_mm - 1.0) * bd.Box(102.0, 2.0 * boom_hw, bsq + 15.0)
    # Inboard Side-Cheek Wire-Conduit Fairing Boss + Riser Housing (riser at |Y| = 197.2 mm: clear of CF05 @ 199.0 & W1 spigot @ 194.5!)
    y_wduct = yc - side * 8.7
    y_wriser = yc - side * 7.8
    esc_wire_boss = (
        bd.Pos(76.5, y_wduct, -10.5) * bd.Box(89.0, 10.2, 8.8)
        + bd.Pos(cfg.wire_conduit_x_mm, 0.5 * (y_wduct + y_wriser), -6.0) * bd.Box(10.8, 11.0, 12.0)
    )

    gear_pylon = bd.Pos(cfg.spar_x_mm, yc, -32.0) * bd.Cylinder(radius=0.5 * cfg.gear_strut_clamp_mm + 4.4, height=25.0)
    gear_clamp_ear = bd.Pos(cfg.spar_x_mm + 7.0, yc, -34.0) * bd.Box(13.0, 15.6, 17.0)
    gear_fairing = bd.Pos(cfg.spar_x_mm + 5.0, yc, -28.0) * bd.Box(22.0, 15.6, 19.0)

    body = (
        airfoil_block
        + airfoil_male_spigot
        + pipe_spig_spar
        + pipe_spig_wire
        + pipe_spig_pin
        + boom_housing
        + esc_wire_boss
        + gear_pylon
        + gear_clamp_ear
        + gear_fairing
    )

    # Through-bores spanning full clamp + outboard spigots
    spar_bore = bd.Pos(cfg.spar_x_mm, yc, cfg.spar_z_mm) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(0.5 * cfg.spar_clamp_bore_mm, 54.0)
    spar_spig_slip = bd.Pos(cfg.spar_x_mm, side * (y_out_abs + 3.0), cfg.spar_z_mm) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(0.5 * cfg.spar_slip_bore_mm, 7.0)
    pin_bore = bd.Pos(cfg.rear_pin_x_mm, yc, cfg.rear_pin_z_mm) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(0.5 * cfg.rear_pin_clamp_bore_mm, 54.0)
    pin_spig_slip = bd.Pos(cfg.rear_pin_x_mm, side * (y_out_abs + 3.0), cfg.rear_pin_z_mm) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(0.5 * cfg.rear_pin_slip_bore_mm, 7.0)
    wire_bore = bd.Pos(cfg.wire_conduit_x_mm, yc, cfg.wire_conduit_z_mm) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(3.10, 54.0)
    # Continuous Internal Front-Pod Wire Tunnel (X = 32..116, Z = -10.5, under CF01 spar) + Riser Chimney at y_wriser into wire_bore!
    pod_wire_horiz = bd.Pos(75.0, y_wduct, -10.5) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(2.75, 90.0)
    pod_wire_jog = bd.Pos(cfg.wire_conduit_x_mm, 0.5 * (y_wduct + y_wriser), -10.5) * bd.Box(6.0, 7.8, 5.6)
    pod_wire_riser = bd.Pos(cfg.wire_conduit_x_mm, y_wriser, -6.0) * bd.Cylinder(2.85, 10.5)

    # Inboard (|Y| = 189.0 .. 194.8 mm, 5.80 mm deep) Female Airfoil Perimeter Slot + 3 Pipe Socket Slots (receives W1!)
    slot_d = 5.80
    y_sl_a = side * (y_in_abs - 0.3)
    y_sl_b = side * (y_in_abs + slot_d)
    y_sl_mid = 0.5 * (y_sl_a + y_sl_b)
    sl_h = abs(y_sl_b - y_sl_a)
    inboard_slot_outer = bd.loft(
        [
            _common_wing_inset_face_at_y(min(y_sl_a, y_sl_b), y_in_abs, y_in_abs + 6.4, 0.62, cfg),
            _common_wing_inset_face_at_y(max(y_sl_a, y_sl_b), y_in_abs, y_in_abs + 6.4, 0.62, cfg),
        ],
        ruled=True,
    )
    inboard_slot_inner = bd.loft(
        [
            _common_wing_inset_face_at_y(min(y_sl_a, y_sl_b) - 0.3, y_in_abs, y_in_abs + 6.4, 2.18, cfg),
            _common_wing_inset_face_at_y(max(y_sl_a, y_sl_b) + 0.3, y_in_abs, y_in_abs + 6.4, 2.18, cfg),
        ],
        ruled=True,
    )
    inboard_airfoil_slot = inboard_slot_outer - inboard_slot_inner
    inboard_spar_slot = bd.Pos(cfg.spar_x_mm, y_sl_mid, cfg.spar_z_mm) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(7.15, sl_h)
    inboard_wire_slot = bd.Pos(cfg.wire_conduit_x_mm, y_sl_mid, cfg.wire_conduit_z_mm) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(4.10, sl_h)
    inboard_pin_slot = bd.Pos(cfg.rear_pin_x_mm, y_sl_mid, cfg.rear_pin_z_mm) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(4.10, sl_h)

    boom_bore = bd.Pos(80.0, yc, cfg.front_boom_z_mm) * bd.Box(107.0, bsq, bsq)
    boom_slit = bd.Pos(83.0, yc, cfg.front_boom_z_mm - 8.5) * bd.Box(102.0, 1.4, 14.0)

    gear_bore = bd.Pos(cfg.spar_x_mm, yc, -33.0) * bd.Cylinder(0.5 * cfg.gear_strut_clamp_mm, 23.0)
    gear_slit = bd.Pos(cfg.spar_x_mm + 7.0, yc, -33.0) * bd.Box(14.0, 1.4, 23.0)

    spar_lock_screw = bd.Pos(cfg.spar_x_mm, yc, 9.0) * bd.Cylinder(1.25, 10.0)
    spar_lock_cbore = bd.Pos(cfg.spar_x_mm, yc, 13.5) * bd.Cylinder(2.9, 5.0)

    # Contained internal weight-relief blind cavity (strictly inside thick mid-chord, never pierces airfoil skin!)
    nose_pocket = bd.Pos(64.0, yc, 1.5) * bd.Box(18.0, 16.0, 5.0)

    head_pos = side > 0
    clamp_ports = (
        _m3_clamp_port_along_y(54.0, yc, cfg.front_boom_z_mm - 9.0, boom_hw, head_on_pos_y=head_pos)
        + _m3_clamp_port_along_y(116.0, yc, cfg.front_boom_z_mm - 9.0, boom_hw, head_on_pos_y=head_pos)
        + _m3_clamp_port_along_y(cfg.spar_x_mm + 8.0, yc, -35.0, 7.8, head_on_pos_y=head_pos)
    )

    assy = body - (
        spar_bore
        + spar_spig_slip
        + pin_bore
        + pin_spig_slip
        + wire_bore
        + pod_wire_horiz
        + pod_wire_jog
        + pod_wire_riser
        + inboard_airfoil_slot
        + inboard_spar_slot
        + inboard_wire_slot
        + inboard_pin_slot
        + boom_bore
        + boom_slit
        + gear_bore
        + gear_slit
        + spar_lock_screw
        + spar_lock_cbore
        + nose_pocket
        + bd.Compound(clamp_ports)
    )
    rot_x = -90.0 if side > 0 else 90.0
    prt = place_on_print_bed(assy, rot=(rot_x, 0.0, 0.0))
    return assy, prt


def build_rear_motor_mount(cfg: AeroTri1200Config = CFG) -> tuple[bd.Shape, bd.Shape]:
    """PART 05: Open-Arch Wrench-Accessible Rear Y3 Motor Mount for SunnySky X2216 (Ø27.7 mm, 16.0 x 19.0 mm M3)."""
    xr = cfg.rear_rotor_x_mm
    zt = cfg.tail_boom_z_mm
    tsq = cfg.tail_boom_clamp_mm
    z_deck_top = cfg.rear_motor_deck_z_mm
    deck_t = 5.5
    z_deck_bot = z_deck_top - deck_t
    clamp_len = 46.0
    clamp_hw = 0.5 * (tsq + 9.0)

    clamp_body = bd.Pos(xr, 0.0, zt - 2.1) * bd.Box(clamp_len, 2.0 * clamp_hw, tsq + 12.6)

    leg_h = z_deck_bot - (zt + 0.5 * tsq) + 3.0
    leg_zc = 0.5 * ((zt + 0.5 * tsq - 1.5) + (z_deck_bot + 1.5))
    leg_fwd = bd.Pos(xr - 16.5, 0.0, leg_zc) * bd.Box(6.0, 23.2, leg_h)
    leg_aft = bd.Pos(xr + 16.5, 0.0, leg_zc) * bd.Box(6.0, 23.2, leg_h)

    deck_box = bd.Pos(xr, 0.0, z_deck_bot + 0.5 * deck_t) * bd.Box(39.0, 32.0, deck_t)
    deck_cyl = bd.Pos(xr, 0.0, z_deck_bot + 0.5 * deck_t) * bd.Cylinder(22.5, deck_t)
    motor_deck = deck_box & deck_cyl

    body = clamp_body + leg_fwd + leg_aft + motor_deck

    boom_bore = bd.Pos(xr, 0.0, zt) * bd.Box(clamp_len + 4.0, tsq, tsq)
    clamp_slit = bd.Pos(xr, 0.0, zt - 9.0) * bd.Box(clamp_len + 4.0, 1.4, 14.0)
    shaft_pocket = bd.Pos(xr, 0.0, z_deck_bot + 0.5 * deck_t) * bd.Cylinder(4.2, deck_t + 4.0)

    hx_m = 0.5 * cfg.motor_bolt_pitch_x_mm  # 8.00 mm
    hy_m = 0.5 * cfg.motor_bolt_pitch_y_mm  # 9.50 mm
    driver_grooves = [
        bd.Pos(xr, -hy_m, zt - 2.0) * bd.Cylinder(3.3, 28.0),
        bd.Pos(xr,  hy_m, zt - 2.0) * bd.Cylinder(3.3, 28.0),
    ]

    motor_holes = []
    for dx in (-hx_m, hx_m):
        motor_holes.append(bd.Pos(xr + dx, 0.0, z_deck_bot + 0.5 * deck_t) * bd.Cylinder(1.60, deck_t + 4.0))
    for dy in (-hy_m, hy_m):
        motor_holes.append(bd.Pos(xr, dy, z_deck_bot + 0.5 * deck_t) * bd.Cylinder(1.60, deck_t + 4.0))
    for ang in (45.0, 135.0, 225.0, 315.0):
        rad = math.radians(ang)
        motor_holes.append(
            bd.Pos(xr + 9.2 * math.cos(rad), 9.2 * math.sin(rad), z_deck_bot + 0.5 * deck_t)
            * bd.Cylinder(2.0, deck_t + 4.0)
        )

    clamp_ports = (
        _m3_clamp_port_along_y(xr - 14.5, 0.0, zt - 9.2, clamp_hw, head_on_pos_y=True)
        + _m3_clamp_port_along_y(xr + 14.5, 0.0, zt - 9.2, clamp_hw, head_on_pos_y=True)
    )

    assy = body - (
        boom_bore
        + clamp_slit
        + shaft_pocket
        # Molded Rear SunnySky X2216 3-Phase Motor Wire Guide Channel down front deck edge & front pedestal leg to Rear 30A ESC
        + (bd.Pos(xr - 18.0, 0.0, 0.5 * (zt + 3.5 + z_deck_top + 1.5)) * bd.Box(5.8, 6.2, (z_deck_top + 1.5) - (zt + 3.5)))
        + bd.Compound(driver_grooves + motor_holes + clamp_ports)
    )
    prt = place_on_print_bed(assy, rot=(0.0, 90.0, 0.0))
    return assy, prt


def build_vtail_110deg_hub(cfg: AeroTri1200Config = CFG) -> tuple[bd.Shape, bd.Shape]:
    """PART 06: 313 mm V-Tail Boom Hub + Integrated TowerPro MG90S Cradles (22.8 x 12.2 mm, 16.5 mm depth, 27.5 mm M2)."""
    x_fwd = cfg.vtail_hub_fwd_x_mm
    x_vt = cfg.vtail_le_x_mm
    x_aft = 680.0
    hub_len = x_aft - x_fwd
    xc = 0.5 * (x_fwd + x_aft)
    zt = cfg.tail_boom_z_mm
    tsq = cfg.tail_boom_clamp_mm
    clamp_hw = 0.5 * (tsq + 8.6)

    clamp_box = (
        bd.Pos(xc, 0.0, zt + 2.0) * bd.Box(hub_len, 2.0 * clamp_hw, tsq + 12.6)
        + bd.Pos(xc, 0.0, zt - 4.2) * bd.Box(hub_len - 1.0, 24.8, 7.2)
    )

    xs = cfg.vtail_servo_x_mm
    ys_seat = cfg.vtail_servo_seat_y_mm  # 25.00 mm (16.80 mm pocket depth reaches +-8.20 mm!)
    cradle_len = 40.0
    cradle_xc = x_fwd + 0.5 * cradle_len
    servo_cradles = bd.Pos(cradle_xc, 0.0, zt) * bd.Box(cradle_len, 2.0 * ys_seat, 16.6)

    x_vt_mid = 638.0
    skid = bd.Pos(x_vt_mid + 6.0, 0.0, zt - 34.0) * bd.Rot(0.0, 16.0, 0.0) * bd.Box(46.0, 8.0, 62.0)
    skid_pad = bd.Pos(x_vt_mid + 15.0, 0.0, zt - 64.0) * bd.Box(28.0, 12.0, 5.0)

    stubs, spar_holes, spar_set_screws = [], [], []
    dih = cfg.vtail_dihedral_deg
    yr = cfg.vtail_root_y_mm
    zr = zt + cfg.vtail_root_z_offset_mm
    for sgn in (-1.0, 1.0):
        rx = -sgn * (90.0 - dih)
        stubs.append(
            bd.Pos(x_vt + 34.0, sgn * yr, zr)
            * bd.Rot(rx, 0.0, 0.0)
            * bd.Pos(0.0, 0.0, 10.0)
            * bd.Box(56.0, 8.0, 22.0)
        )
        spar_holes.append(
            bd.Pos(x_vt + 32.0, sgn * yr, zr)
            * bd.Rot(rx, 0.0, 0.0)
            * bd.Pos(0.0, 0.0, 10.0)
            * bd.Cylinder(radius=2.12, height=28.0)
        )
        spar_set_screws.append(
            bd.Pos(x_vt + 32.0, sgn * yr, zr)
            * bd.Rot(rx, 0.0, 0.0)
            * bd.Pos(0.0, 0.0, 13.0)
            * bd.Rot(90.0, 0.0, 0.0)
            * bd.Cylinder(radius=1.05, height=12.0)
        )

    body = clamp_box + servo_cradles + skid + skid_pad + stubs[0] + stubs[1]

    # Exact TowerPro MG90S Pocket: 23.30 x 12.60 x 16.80 mm + Unobstructed Drop-In Wire Relief & Internal Hollow-Boom Conduit!
    mg90s_cuts = [
        # Internal Rear Wire Turnaround Plenum (X = 674.2..677.8 mm) connecting left/right wire ducts into hollow 12x12 ID of CF04 boom!
        bd.Pos(676.0, 0.0, zt - 2.0) * bd.Box(3.8, 22.0, 9.0),
    ]
    half_pitch = 0.5 * cfg.mg90s_hole_pitch_mm  # 13.75 mm
    pocket_d = cfg.mg90s_bottom_to_tab_mm + 0.30  # 16.80 mm
    for sgn in (-1.0, 1.0):
        mg90s_cuts.append(
            bd.Pos(xs, sgn * (ys_seat - 0.5 * pocket_d + 0.1), zt)
            * bd.Box(cfg.mg90s_body_l_mm + 0.50, pocket_d + 0.2, cfg.mg90s_body_w_mm + 0.40)
        )
        # Drop-in aft-lower wire relief slot (below Z = zt M2 screw!) + full-length internal side wire conduit (X = 555..677 mm)!
        mg90s_cuts.append(bd.Pos(xs + 12.2, sgn * (ys_seat - 7.5), zt - 4.3) * bd.Box(7.0, 16.5, 3.6))
        mg90s_cuts.append(bd.Pos(0.5 * (x_fwd - 1.0 + 677.0), sgn * 9.3, zt - 4.3) * bd.Box(677.0 - (x_fwd - 1.0), 3.4, 3.6))
        for dx_h in (-half_pitch, half_pitch):
            mg90s_cuts.append(
                bd.Pos(xs + dx_h, sgn * (ys_seat - 5.5), zt)
                * bd.Rot(90.0, 0.0, 0.0)
                * bd.Cylinder(radius=0.90, height=12.0)
            )

    boom_bore = bd.Pos(xc - 2.0, 0.0, zt) * bd.Box(hub_len - 2.0, tsq, tsq)
    slit = bd.Pos(xc - 8.0, 0.0, zt + 9.0) * bd.Box(98.0, 1.4, 14.0)
    ballast_hole = bd.Pos(x_vt_mid + 14.0, 0.0, zt - 48.0) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(4.2, 14.0)

    clamp_ports = (
        _m3_clamp_port_along_y(x_fwd + 18.0, 0.0, zt + 9.2, clamp_hw, head_on_pos_y=True)
        + _m3_clamp_port_along_y(x_vt + 48.0, 0.0, zt + 9.2, clamp_hw, head_on_pos_y=True)
    )

    assy = body - (
        boom_bore
        + slit
        + ballast_hole
        + bd.Compound(mg90s_cuts + clamp_ports + spar_holes + spar_set_screws)
    )
    prt = place_on_print_bed(assy, rot=(0.0, -90.0, 0.0))
    return assy, prt


def build_landing_gear_foot(side: int = 1, cfg: AeroTri1200Config = CFG) -> tuple[bd.Shape, bd.Shape]:
    y0 = side * cfg.nacelle_y_mm
    x0 = cfg.spar_x_mm
    z_ground = cfg.skid_bottom_z_mm

    socket = bd.Pos(x0, y0, z_ground + 16.0) * bd.Cylinder(0.5 * cfg.gear_strut_clamp_mm + 3.2, 24.0)
    clamp_ear = bd.Pos(x0 - 6.8, y0, z_ground + 19.5) * bd.Box(11.0, 14.4, 15.0)
    skid_pad = bd.Pos(x0 + 2.0, y0, z_ground + 2.5) * bd.Box(54.0, 16.5, 5.0)
    skid_arch = (
        bd.Pos(x0 + 2.0, y0, z_ground + 5.0)
        * bd.Rot(90.0, 0.0, 0.0)
        * bd.Cylinder(radius=14.0, height=14.5)
    ) & (bd.Pos(x0 + 2.0, y0, z_ground + 12.0) * bd.Box(50.0, 16.5, 14.0))

    body = socket + clamp_ear + skid_pad + skid_arch

    strut_hole = bd.Pos(x0, y0, z_ground + 19.0) * bd.Cylinder(0.5 * cfg.gear_strut_clamp_mm, 22.0)
    clamp_slit = bd.Pos(x0 - 7.5, y0, z_ground + 19.5) * bd.Box(13.0, 1.3, 18.0)
    shock_window = bd.Pos(x0 + 10.5, y0, z_ground + 6.5) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(2.6, 22.0)
    clamp_ports = _m3_clamp_port_along_y(x0 - 7.5, y0, z_ground + 20.0, 7.2, head_on_pos_y=(side > 0))

    assy = body - (strut_hole + clamp_slit + shock_window + bd.Compound(clamp_ports))
    prt = place_on_print_bed(assy, rot=(0.0, 0.0, 0.0))
    return assy, prt


def build_dji_o4_ready_nose_hood(cfg: AeroTri1200Config = CFG) -> tuple[bd.Shape, bd.Shape]:
    """PART 08a: Panoramic Front + Ground-Viewing Nose Hood for Exact DJI O4 Air Unit Pro.

    Exact DJI O4 Air Unit Pro CAD Interfaces:
      - Camera (25.55 x 20.00 x 23.30 mm): 20.30 mm inner slot width (+0.15 mm/side slip fit),
        2x M2 side mounting holes spaced 16.00 mm VERTICALLY positioned 7.50 mm forward of the
        rear face of the camera housing (plus 0-deg level-horizon upper M2 port & Ø5.2 mm ISO 4762
        M2 exterior screwdriver counterbores!)
      - VTX (33.50 x 33.50 x 13.00 mm): Exact 25.50 x 25.50 mm (& 20.00 x 20.00 mm) M2 screw ports
        with underside Ø4.40 mm M2 head counterbores!
    """
    x0 = cfg.fuse_x_o4_nose_mm
    x1 = cfg.fuse_x_nose_mm
    x_lip = x1 + cfg.joint_lip_len_mm

    xs_main = [x0, -188.0, -168.0, x1]
    outer_main = bd.loft([_nonperiodic_yz_face(x, fuselage_yz_ring(x, 72, cfg), 0.0) for x in xs_main], ruled=False)

    yz_x1 = fuselage_yz_ring(x1, 72, cfg)
    collar_outer = bd.loft(
        [
            _nonperiodic_yz_face(x1 - 0.5, yz_x1, 1.35),
            _nonperiodic_yz_face(x_lip, yz_x1, 1.35),
        ],
        ruled=True,
    )
    outer = outer_main + collar_outer

    cav_main = bd.loft(
        [
            _nonperiodic_yz_face(x0 + 2.4, fuselage_yz_ring(x0 + 2.4, 72, cfg), 2.0),
            _nonperiodic_yz_face(-185.0, fuselage_yz_ring(-185.0, 72, cfg), 2.0),
            _nonperiodic_yz_face(-165.0, fuselage_yz_ring(-165.0, 72, cfg), 2.0),
            _nonperiodic_yz_face(x1 - 1.0, yz_x1, 2.0),
        ],
        ruled=False,
    )
    cav_collar = bd.loft(
        [
            _nonperiodic_yz_face(x1 - 1.4, yz_x1, 3.1),
            _nonperiodic_yz_face(x_lip + 0.5, yz_x1, 3.1),
        ],
        ruled=True,
    )
    shell = outer - (cav_main + cav_collar)

    clip_body = bd.loft(
        [_nonperiodic_yz_face(x, fuselage_yz_ring(x, 72, cfg), 0.7) for x in xs_main],
        ruled=False,
    )
    clip_collar = bd.loft(
        [
            _nonperiodic_yz_face(x1 - 0.2, yz_x1, 1.60),
            _nonperiodic_yz_face(x_lip, yz_x1, 1.60),
        ],
        ruled=True,
    )
    clip_all = clip_body + clip_collar
    cam_cheek_l = bd.Pos(-186.5, -11.65, -18.0) * bd.Box(26.0, 3.0, 56.0)
    cam_cheek_r = bd.Pos(-186.5,  11.65, -18.0) * bd.Box(26.0, 3.0, 56.0)
    vtx_len = x_lip - (-174.5)
    vtx_xc = 0.5 * (-174.5 + x_lip)
    vtx_shelf = bd.Pos(vtx_xc, 0.0, cfg.o4_vtx_deck_top_z_mm - 1.6) * bd.Box(vtx_len, 78.0, 3.2)
    nut_boss_l = bd.Pos(x1 + 3.0, -35.0, -20.0) * bd.Box(6.0, 12.0, 10.0)
    nut_boss_r = bd.Pos(x1 + 3.0,  35.0, -20.0) * bd.Box(6.0, 12.0, 10.0)
    internals = (cam_cheek_l + cam_cheek_r + vtx_shelf + nut_boss_l + nut_boss_r) & clip_all

    # Exact DJI O4 Air Unit Pro Camera M2 Hole Positions:
    # Spaced 16.00 mm apart vertically (z_loc = +-8.00 mm) at 7.50 mm from back of 25.55 mm camera (x_loc = 0.00 mm)!
    xref = cfg.o4_cam_ref_x_mm  # -186.50 mm
    zref = cfg.o4_cam_ref_z_mm  # -21.50 mm
    pr = math.radians(cfg.o4_cam_pitch_down_deg)  # 24.0 deg; Rot(0, -24, 0) => X = xref - z_loc*sin(pr), Z = zref + z_loc*cos(pr)
    x_m2_up = xref - 8.00 * math.sin(pr)
    z_m2_up = zref + 8.00 * math.cos(pr)
    x_m2_lo = xref + 8.00 * math.sin(pr)
    z_m2_lo = zref - 8.00 * math.cos(pr)
    # Optional 0-deg level-horizon upper M2 port (16.00 mm straight above lower M2 pivot hole)
    x_m2_0deg = x_m2_lo
    z_m2_0deg = z_m2_lo + 16.00

    xvtx = cfg.o4_vtx_center_x_mm
    zvtx = cfg.o4_vtx_deck_top_z_mm

    cuts = [
        # 1. Panoramic Front + Full Downward Ground-Viewing Camera Aperture (20.30 mm exact width for 20.00 mm O4 Pro!)
        bd.Pos(-196.0, 0.0, -28.5) * bd.Box(26.0, 20.30, 43.0),
        bd.Pos(-187.5, 0.0, -38.5) * bd.Box(26.5, 20.30, 23.0),
        bd.Pos(-203.0, -14.5, -24.0) * bd.Rot(0.0, 0.0,  34.0) * bd.Box(12.0, 10.0, 34.0),
        bd.Pos(-203.0,  14.5, -24.0) * bd.Rot(0.0, 0.0, -34.0) * bd.Box(12.0, 10.0, 34.0),
        # 2. Exact 16.00 mm Vertical M2 Camera Side Screw Ports + Ø5.2 mm Exterior Screwdriver Counterbores!
        bd.Pos(x_m2_up, 0.0, z_m2_up) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(1.08, 36.0),
        bd.Pos(x_m2_lo, 0.0, z_m2_lo) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(1.08, 36.0),
        bd.Pos(x_m2_0deg, 0.0, z_m2_0deg) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(1.08, 36.0),
        bd.Pos(x_m2_up, -24.0, z_m2_up) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(2.6, 21.5),
        bd.Pos(x_m2_up,  24.0, z_m2_up) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(2.6, 21.5),
        bd.Pos(x_m2_lo, -24.0, z_m2_lo) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(2.6, 21.5),
        bd.Pos(x_m2_lo,  24.0, z_m2_lo) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(2.6, 21.5),
        # 3. VTX Airflow Window, Cheek NACA Intakes, Top Louvers & +28-deg Aft-Swept 110mm Antenna Ports
        bd.Pos(xvtx, 0.0, zvtx - 1.6) * bd.Box(15.0, 15.0, 8.0),
        bd.Pos(-168.0, -30.0, -19.0) * bd.Rot(0.0, 0.0,  18.0) * bd.Box(16.0, 14.0, 5.5),
        bd.Pos(-168.0,  30.0, -19.0) * bd.Rot(0.0, 0.0, -18.0) * bd.Box(16.0, 14.0, 5.5),
        bd.Pos(-160.0, -8.5, 4.0) * bd.Box(15.0, 4.4, 14.0),
        bd.Pos(-160.0,  8.5, 4.0) * bd.Box(15.0, 4.4, 14.0),
        bd.Pos(-151.0, -15.5, -2.0) * bd.Rot(0.0, 28.0, 0.0) * bd.Cylinder(2.2, 24.0),
        bd.Pos(-151.0,  15.5, -2.0) * bd.Rot(0.0, 28.0, 0.0) * bd.Cylinder(2.2, 24.0),
        # 4. Side M3 Hood-to-Fuselage Lock Screw Ports + Captured ISO 4032 M3 Hex-Nut Pockets (5.50 mm AF => R=3.29)
        bd.Pos(x1 + 3.0, 0.0, -20.0) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(1.62, 92.0),
        bd.extrude(
            bd.Plane(origin=(x1 + 3.0, -32.0, -20.0), x_dir=(1.0, 0.0, 0.0), z_dir=(0.0, 1.0, 0.0))
            * bd.RegularPolygon(radius=3.29, side_count=6),
            amount=4.5,
        ),
        bd.extrude(
            bd.Plane(origin=(x1 + 3.0,  32.0, -20.0), x_dir=(1.0, 0.0, 0.0), z_dir=(0.0, -1.0, 0.0))
            * bd.RegularPolygon(radius=3.29, side_count=6),
            amount=4.5,
        ),
    ]
    for half_p in (10.0, 12.75):
        for sx in (-1.0, 1.0):
            for sy in (-1.0, 1.0):
                hx, hy = xvtx + sx * half_p, sy * half_p
                cuts.append(bd.Pos(hx, hy, zvtx - 1.6) * bd.Cylinder(1.08, 8.0))
                cuts.append(bd.Pos(hx, hy, zvtx - 5.2) * bd.Cylinder(2.15, 4.4))

    assy = (shell + internals) - bd.Compound(cuts)
    prt = place_on_print_bed(assy, rot=(0.0, 90.0, 0.0))
    return assy, prt
