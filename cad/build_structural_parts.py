"""Parametric Build123d (OpenCASCADE B-Rep) structural Regular PETG parts for the
ROC VTOL Y3 RTF O4 (1200 mm) UAV — engineered to 100% exact manufacturer COTS tolerances:
  - 01a / 01b: Sleek Streamlined Inline Front Tilt Nacelle Boom housing exact KST X12-508 V8.0
               HV Hardened-Steel-Gear CNC-Aluminum Digital Servo (23.00 x 12.00 x 27.50 mm,
               16.40 mm bottom-to-flange, 28.00 mm 2x M2 pitch) + coaxial Ø3.00 mm stainless hinge
               pin + enclosed lower belly 30A 6S ESC & hidden internal wire raceway
  - 02:        Slim 40.40 mm U-Shaped Motor Tilt Yoke with recessed vertical teardrop single-arm
               servo-horn slot, coaxial Ø3.00 mm stainless hinge-pin bearing, & SunnySky X2216 V3 deck
  - 03 / 04:   Sculpted Airfoil Leading-Edge Nacelle C-Cuff, Main-Spar & Conformal Skid Clamp
  - 05:        Open-Arch Rear Y3 Motor Mount fitting SunnySky X2216 (16.00 x 19.00 mm 4x M3)
  - 06:        313 mm V-Tail Hub with integrated TowerPro MG90S / KST X12-508 Cradles
  - 08a:       Panoramic Front + Ground-Viewing Nose Hood fitting exact DJI O4 Air Unit Pro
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
    wing_or_winglet_section_xz_at_y,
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
    k_le = int(np.argmin([pt[0] for pt in pts2d]))
    pl = bd.Plane(origin=(0.0, y_mm, 0.0), x_dir=(1.0, 0.0, 0.0), z_dir=(0.0, -1.0, 0.0))
    if 2 <= k_le <= len(pts2d) - 3:
        wire = bd.Wire([bd.Spline(pts2d[: k_le + 1], periodic=False), bd.Spline(pts2d[k_le:], periodic=False), bd.Line(pts2d[-1], pts2d[0])])
    else:
        wire = bd.Wire([bd.Spline(pts2d, periodic=False), bd.Line(pts2d[-1], pts2d[0])])
    return pl * bd.make_face(wire)


def _common_wing_inset_face_at_y(
    y_signed: float,
    y_abs_a: float,
    y_abs_b: float,
    inset_mm: float,
    cfg: AeroTri1200Config = CFG,
) -> bd.Face:
    """Build a straight-Y-compatible airfoil face from Polygon(section(y_a)) ∩ Polygon(section(y_b))
    buffered inward by `inset_mm` so straight-Y telescoping spigots & slots stay 100% inside the swept wing."""
    pa = ShpPolygon(wing_or_winglet_section_xz_at_y(abs(y_abs_a), cfg, n_half=52))
    pb = ShpPolygon(wing_or_winglet_section_xz_at_y(abs(y_abs_b), cfg, n_half=52))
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
    k_le = int(np.argmin([pt[0] for pt in pts2d]))
    pl = bd.Plane(origin=(0.0, y_signed, 0.0), x_dir=(1.0, 0.0, 0.0), z_dir=(0.0, -1.0, 0.0))
    if 2 <= k_le <= len(pts2d) - 3:
        wire = bd.Wire([bd.Spline(pts2d[: k_le + 1], periodic=False), bd.Spline(pts2d[k_le:], periodic=False), bd.Line(pts2d[-1], pts2d[0])])
    else:
        wire = bd.Wire([bd.Spline(pts2d, periodic=False), bd.Line(pts2d[-1], pts2d[0])])
    return pl * bd.make_face(wire)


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
    outer_reach_mm: float = 7.2,
) -> list[bd.Shape]:
    """ISO 4762 M3 SHCS (head Ø5.50 x 3.00 mm => Ø6.10 mm counterbore) + ISO 4032 M3 Hex Nut
    (5.50 mm AF => 5.70 mm AF / R_circ 3.29 mm captured hex pocket)."""
    bore = bd.Pos(x, y_center, z) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(1.62, 2.0 * half_width + 2.0 * outer_reach_mm)
    sgn = 1.0 if head_on_pos_y else -1.0
    cbore = bd.Pos(x, y_center + sgn * (half_width - 1.60 + 0.5 * outer_reach_mm), z) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(3.05, outer_reach_mm)
    nut_y = y_center - sgn * (half_width - 2.60)
    nut_pl = bd.Plane(origin=(x, nut_y, z), x_dir=(1.0, 0.0, 0.0), z_dir=(0.0, -sgn, 0.0))
    hex_nut = bd.extrude(nut_pl * bd.RegularPolygon(radius=3.29, side_count=6), amount=outer_reach_mm)
    return [bore, cbore, hex_nut]


def _nacelle_profile_solid(
    x0: float,
    x1: float,
    inset_mm: float = 0.0,
    cfg: AeroTri1200Config = CFG,
) -> bd.Shape:
    """Extrude the sleek two-tier nacelle boom profile (30.4 x 16.6 mm filleted upper rectangular box
    + 21.6 mm rounded lower belly raceway keel) along X in [x0, x1], centered on local Y = 0."""
    dx = x1 - x0
    pl = bd.Plane(origin=(x0, 0.0, 0.0), x_dir=(0.0, 1.0, 0.0), z_dir=(1.0, 0.0, 0.0))
    w_box = cfg.nacelle_box_w_mm - 2.0 * inset_mm
    z_top = cfg.nacelle_box_z_top_mm - inset_mm
    z_bot_box = cfg.nacelle_box_z_bot_mm + inset_mm
    r_box = max(0.45, 1.65 - 0.5 * inset_mm)
    upper_face = pl * (bd.Pos(0.0, 0.5 * (z_bot_box + z_top)) * bd.RectangleRounded(w_box, z_top - z_bot_box, r_box))

    w_keel = cfg.nacelle_keel_w_mm - 2.0 * inset_mm
    z_bot_keel = cfg.nacelle_keel_z_bot_mm + inset_mm
    z_top_keel = -1.00 - inset_mm
    r_keel = max(0.80, 3.80 - 0.5 * inset_mm)
    keel_face = pl * (bd.Pos(0.0, 0.5 * (z_bot_keel + z_top_keel)) * bd.RectangleRounded(w_keel, z_top_keel - z_bot_keel, r_keel))
    return bd.extrude(upper_face, amount=dx) + bd.extrude(keel_face, amount=dx)


def _teardrop_xy_face(z_mm: float, x_nose_ctr: float, y_ctr: float, r_nose: float, x_tail: float, r_tail: float) -> bd.Face:
    """Build a low-drag symmetrical teardrop / airfoil planform face on plane Z = z_mm."""
    pl = bd.Plane(origin=(0.0, 0.0, z_mm), x_dir=(1.0, 0.0, 0.0), z_dir=(0.0, 0.0, 1.0))
    c_nose = bd.Pos(x_nose_ctr, y_ctr) * bd.Circle(r_nose)
    c_tail = bd.Pos(x_tail, y_ctr) * bd.Circle(r_tail)
    dx = max(1e-3, x_tail - x_nose_ctr)
    sin_a = max(-0.95, min(0.95, (r_nose - r_tail) / dx))
    cos_a = math.sqrt(max(1e-6, 1.0 - sin_a * sin_a))
    p_n_top = (x_nose_ctr + r_nose * sin_a, y_ctr + r_nose * cos_a)
    p_n_bot = (x_nose_ctr + r_nose * sin_a, y_ctr - r_nose * cos_a)
    p_t_top = (x_tail + r_tail * sin_a, y_ctr + r_tail * cos_a)
    p_t_bot = (x_tail + r_tail * sin_a, y_ctr - r_tail * cos_a)
    web = bd.make_face(bd.Polygon(p_n_bot, p_t_bot, p_t_top, p_n_top, align=None))
    return pl * (c_nose + c_tail + web)


def _naca_sym_xy_face(
    z_mm: float,
    x_le: float,
    chord_mm: float,
    t_ratio: float = 0.12,
    te_thick_mm: float = 1.15,
    y_ctr: float = 0.0,
) -> bd.Face:
    """Exact NACA 00xx symmetric airfoil section on horizontal plane Z = z_mm (e.g. t_ratio=0.12 -> NACA 0012)."""
    from aerotri_1200_config import naca4_blunt_coords

    pts = naca4_blunt_coords(chord_mm=chord_mm, m=0.0, p=0.4, t=t_ratio, te_thick_mm=te_thick_mm, n_half=32)
    p2 = [(float(p[0] + x_le), float(p[1] + y_ctr)) for p in pts]
    k_le = int(np.argmin([pt[0] for pt in p2]))
    pl = bd.Plane(origin=(0.0, 0.0, z_mm), x_dir=(1.0, 0.0, 0.0), z_dir=(0.0, 0.0, 1.0))
    wire = bd.Wire(
        [
            bd.Spline(p2[: k_le + 1], periodic=False),
            bd.Spline(p2[k_le:], periodic=False),
            bd.Line(p2[-1], p2[0]),
        ]
    )
    return pl * bd.make_face(wire)


def _rounded_rect_yz_face(x_mm: float, yc: float, width: float, z_bot: float, z_top: float, radius: float) -> bd.Face:
    pl = bd.Plane(origin=(x_mm, yc, 0.0), x_dir=(0.0, 1.0, 0.0), z_dir=(1.0, 0.0, 0.0))
    h = z_top - z_bot
    r_safe = min(radius, 0.45 * min(width, h))
    return pl * (bd.Pos(0.0, 0.5 * (z_bot + z_top)) * bd.RectangleRounded(width, h, r_safe))


def _vtail_naca_local_face(s_mm: float, inset_mm: float = 0.0, cfg: AeroTri1200Config = CFG) -> bd.Face:
    """Exact NACA 00105 V-tail airfoil face at local span station s_mm (inset inward by inset_mm)."""
    from aerotri_1200_config import naca4_blunt_coords

    span = cfg.vtail_slant_span_mm
    u = max(0.0, min(1.0, s_mm / span))
    c = cfg.vtail_root_chord_mm + u * (cfg.vtail_tip_chord_mm - cfg.vtail_root_chord_mm)
    pts = naca4_blunt_coords(c, 0.0, 0.4, 0.105, 1.00, 48)
    pts[:, 0] += cfg.vtail_le_sweep_mm * u
    if inset_mm > 1e-5:
        poly = ShpPolygon(pts).buffer(-inset_mm, join_style="round", resolution=10)
        if poly.geom_type == "MultiPolygon":
            poly = max(poly.geoms, key=lambda g: g.area)
        pts = np.asarray(poly.exterior.coords[:-1], dtype=np.float64)
    area2 = float(np.sum(pts[:, 0] * np.roll(pts[:, 1], -1) - np.roll(pts[:, 0], -1) * pts[:, 1]))
    if area2 < 0.0:
        pts = pts[::-1].copy()
    xmax = float(pts[:, 0].max())
    best_k, best_sc = 0, -1e9
    for k in range(len(pts)):
        pa_k, pb_k = pts[k], pts[(k + 1) % len(pts)]
        if 0.5 * (pa_k[0] + pb_k[0]) > xmax - 5.0 and pb_k[1] > pa_k[1]:
            sc = 0.5 * (pa_k[0] + pb_k[0]) * 100.0 + (pb_k[1] - pa_k[1])
            if sc > best_sc:
                best_sc, best_k = sc, (k + 1) % len(pts)
    pts = np.roll(pts, -best_k, axis=0)
    diffs = np.diff(pts, axis=0)
    ds = np.hypot(diffs[:, 0], diffs[:, 1])
    cum = np.concatenate([[0.0], np.cumsum(ds)])
    targets = np.linspace(0.0, cum[-1], 40, endpoint=True)
    px = np.interp(targets, cum, pts[:, 0])
    py = np.interp(targets, cum, pts[:, 1])
    px[0], py[0] = float(pts[0, 0]), float(pts[0, 1])
    px[-1], py[-1] = float(pts[-1, 0]), float(pts[-1, 1])
    p2 = [(float(px[i]), float(py[i])) for i in range(40)]
    k_le = int(np.argmin([pt[0] for pt in p2]))
    pl = bd.Plane(origin=(0.0, 0.0, s_mm), x_dir=(1.0, 0.0, 0.0), z_dir=(0.0, 0.0, 1.0))
    if 2 <= k_le <= len(p2) - 3:
        wire = bd.Wire([bd.Spline(p2[: k_le + 1], periodic=False), bd.Spline(p2[k_le:], periodic=False), bd.Line(p2[-1], p2[0])])
    else:
        wire = bd.Wire([bd.Spline(p2, periodic=False), bd.Line(p2[-1], p2[0])])
    return pl * bd.make_face(wire)


def _vtail_common_spigot_face(
    s_mm: float,
    s_a: float,
    s_b: float,
    inset_mm: float,
    cfg: AeroTri1200Config = CFG,
) -> bd.Face:
    """Prismatic straight-s NACA 00105 spigot/slot face built from Polygon(fin(s_a)) ∩ Polygon(fin(s_b))
    buffered inward by inset_mm so V-tail fins slide straight along the Ø4 mm CF07 joiner spar with 0.000 mm^3 interference."""
    from aerotri_1200_config import naca4_blunt_coords

    span = cfg.vtail_slant_span_mm
    polys = []
    for s_ref in (s_a, s_b):
        u = max(0.0, min(1.0, s_ref / span))
        c = cfg.vtail_root_chord_mm + u * (cfg.vtail_tip_chord_mm - cfg.vtail_root_chord_mm)
        pts_r = naca4_blunt_coords(c, 0.0, 0.4, 0.105, 1.00, 48)
        pts_r[:, 0] += cfg.vtail_le_sweep_mm * u
        polys.append(ShpPolygon(pts_r))
    p_com = polys[0].intersection(polys[1]).buffer(-inset_mm, join_style="round", resolution=10)
    if p_com.geom_type == "MultiPolygon":
        p_com = max(p_com.geoms, key=lambda g: g.area)
    pts = np.asarray(p_com.exterior.coords[:-1], dtype=np.float64)
    area2 = float(np.sum(pts[:, 0] * np.roll(pts[:, 1], -1) - np.roll(pts[:, 0], -1) * pts[:, 1]))
    if area2 < 0.0:
        pts = pts[::-1].copy()
    xmax = float(pts[:, 0].max())
    best_k, best_sc = 0, -1e9
    for k in range(len(pts)):
        pa_k, pb_k = pts[k], pts[(k + 1) % len(pts)]
        if 0.5 * (pa_k[0] + pb_k[0]) > xmax - 5.0 and pb_k[1] > pa_k[1]:
            sc = 0.5 * (pa_k[0] + pb_k[0]) * 100.0 + (pb_k[1] - pa_k[1])
            if sc > best_sc:
                best_sc, best_k = sc, (k + 1) % len(pts)
    pts = np.roll(pts, -best_k, axis=0)
    diffs = np.diff(pts, axis=0)
    ds = np.hypot(diffs[:, 0], diffs[:, 1])
    cum = np.concatenate([[0.0], np.cumsum(ds)])
    targets = np.linspace(0.0, cum[-1], 40, endpoint=True)
    px = np.interp(targets, cum, pts[:, 0])
    py = np.interp(targets, cum, pts[:, 1])
    px[0], py[0] = float(pts[0, 0]), float(pts[0, 1])
    px[-1], py[-1] = float(pts[-1, 0]), float(pts[-1, 1])
    p2 = [(float(px[i]), float(py[i])) for i in range(40)]
    k_le = int(np.argmin([pt[0] for pt in p2]))
    pl = bd.Plane(origin=(0.0, 0.0, s_mm), x_dir=(1.0, 0.0, 0.0), z_dir=(0.0, 0.0, 1.0))
    if 2 <= k_le <= len(p2) - 3:
        wire = bd.Wire([bd.Spline(p2[: k_le + 1], periodic=False), bd.Spline(p2[k_le:], periodic=False), bd.Line(p2[-1], p2[0])])
    else:
        wire = bd.Wire([bd.Spline(p2, periodic=False), bd.Line(p2[-1], p2[0])])
    return pl * bd.make_face(wire)


def build_round_cf04_tail_boom(cfg: AeroTri1200Config = CFG) -> bd.Shape:
    """CF-04: Hollow Round OD 16 x ID 14 x 498 mm (<=500 mm stock) 3K Carbon-Fibre Tail Boom with 3x Ø2.70 mm 0-deg anti-rotation pin holes."""
    ltb = cfg.tail_boom_x_aft_mm - cfg.tail_boom_x_fwd_mm
    xtbc = 0.5 * (cfg.tail_boom_x_fwd_mm + cfg.tail_boom_x_aft_mm)
    zt = cfg.tail_boom_z_mm
    r_out = 0.5 * cfg.tail_boom_od_mm
    r_in = 0.5 * cfg.tail_boom_id_mm
    tube = bd.Pos(xtbc, 0.0, zt) * bd.Rot(0.0, 90.0, 0.0) * (bd.Cylinder(r_out, ltb) - bd.Cylinder(r_in, ltb + 2.0))
    z_pin = zt + cfg.tail_boom_pin_z_offset_mm
    pin_holes = [
        bd.Pos(x_pin, 0.0, z_pin) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(1.38, 22.0)
        for x_pin in (124.0, cfg.rear_rotor_x_mm, cfg.vtail_le_x_mm + 32.0)
    ]
    return tube - bd.Compound(pin_holes)


def build_round_cf05_front_boom(side: int = 1, cfg: AeroTri1200Config = CFG) -> bd.Shape:
    """CF-05: Hollow Round OD 12 x ID 10 x 104 mm 3K Carbon-Fibre Front Spine with 2x Ø3.25 mm underside anti-rotation pin holes."""
    lfb = cfg.front_boom_x_aft_mm - cfg.front_boom_x_fwd_mm
    xfbc = 0.5 * (cfg.front_boom_x_fwd_mm + cfg.front_boom_x_aft_mm)
    x_lock_fwd = cfg.front_boom_x_fwd_mm + 3.50
    y0 = side * cfg.nacelle_y_mm
    zb = cfg.front_boom_z_mm
    r_out = 0.5 * cfg.front_boom_od_mm
    r_in = 0.5 * cfg.front_boom_id_mm
    tube = bd.Pos(xfbc, y0, zb) * bd.Rot(0.0, 90.0, 0.0) * (bd.Cylinder(r_out, lfb) - bd.Cylinder(r_in, lfb + 2.0))
    lock_holes = [
        bd.Pos(x_lock_fwd, y0, zb - r_out) * bd.Cylinder(1.65, 6.0),
        bd.Pos(52.0, y0 + side * 2.80, zb - r_out + 0.8) * bd.Cylinder(1.65, 6.5),
    ]
    return tube - bd.Compound(lock_holes)


def build_front_tilt_saddle(side: int = 1, cfg: AeroTri1200Config = CFG) -> tuple[bd.Shape, bd.Shape]:
    """PARTS 01a & 01b: Sleek Streamlined Inline Front Tilt-Motor Boom Housing (L / R).

    100% clean, unbroken, screw-free & hole-free upper boom deck (Z = +10.60 mm, sitting cleanly below
    the +12.1..+12.5 mm wing crest so 03/04 ramps up smoothly into the Clark-Y airfoil with zero step!):
      - Inline KST X12-508 V8.0 (23.00 x 12.00 x 27.50 mm, 16.40 mm bottom-to-flange, 28.00 mm 2x M2 pitch)
      - Opposite coaxial Ø3.00 mm hardened stainless steel hinge-pin socket
      - Enclosed lower belly 30A 6S ESC bay & hidden internal wire raceway + recessed underside M3 lock screw!
      - Aft +5.50 mm stepped male spigot collar (X = +26.50..+32.00 mm) mating flush into 03/04's wing cuff!
    """
    xp = cfg.front_rotor_x_mm           # -40.00 mm (compact 50.9 mm exposed overhang!)
    zp = cfg.front_tilt_pivot_z_mm      #  +2.40 mm
    zb = cfg.front_boom_z_mm            #  +2.40 mm (coaxial level OD 12x10 CF05 round carbon spine!)
    bsq = cfg.front_boom_clamp_mm       #  12.18 mm
    x_nose = cfg.nacelle_nose_x_mm      # -52.50 mm
    x_joint = cfg.nacelle_joint_x_mm    # +26.50 mm (right at the wing leading-edge cuff mouth!)
    x_spig = x_joint + 5.50             # +32.00 mm

    main_hull = _nacelle_profile_solid(x_nose, x_joint, inset_mm=0.0, cfg=cfg)
    aft_spigot = _nacelle_profile_solid(x_joint - 0.80, x_spig, inset_mm=1.00, cfg=cfg) - _nacelle_profile_solid(
        x_joint, x_spig + 0.50, inset_mm=2.05, cfg=cfg
    )
    raw_outer = main_hull + aft_spigot

    # Smooth curved boat-tail front chin on the lower belly raceway (Z < -6.00 mm)
    chin_r = 6.20
    x_chin_c = x_nose + 14.00
    chin_box_cut = bd.Pos(0.5 * ((x_nose - 2.0) + x_chin_c), 0.0, -9.10) * bd.Box(x_chin_c - (x_nose - 2.0), 36.0, 6.20)
    chin_cyl_keep = bd.Pos(x_chin_c, 0.0, -6.00) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(radius=chin_r, height=36.0)
    chin_trim = chin_box_cut - chin_cyl_keep
    body_r = raw_outer - chin_trim

    # 1. Exact KST X12-508 V8.0 (23.00 x 12.00 x 27.50 mm, 16.40 mm bottom-to-flange, 28.00 mm M2 pitch) Inline Nose Pocket
    x_srv = xp + cfg.kst_x12_shaft_offset_x_mm     # -34.25 mm
    u_top = cfg.kst_x12_top_u_mm                   # +15.00 mm
    u_bot = u_top - cfg.kst_x12_body_h_mm          # -12.50 mm
    u_seat = u_bot + cfg.kst_x12_bottom_to_tab_mm  # +3.90 mm
    u_pocket_in = u_bot - 0.22                     # -12.72 mm (leaves 2.48 mm solid coaxial pin wall u = -15.20..-12.72!)

    servo_body_cav = bd.Pos(x_srv, 0.5 * (u_pocket_in + 16.00), zp) * bd.Box(
        cfg.kst_x12_body_l_mm + 0.50, 16.00 - u_pocket_in, cfg.kst_x12_body_w_mm + 0.40
    )
    servo_tab_cav = bd.Pos(x_srv, 0.5 * (u_seat + 16.00), zp) * bd.Box(
        cfg.kst_x12_tab_span_mm + 0.50, 16.00 - u_seat, cfg.kst_x12_body_w_mm + 0.40
    )
    hp_kst = 0.5 * cfg.kst_x12_hole_pitch_mm  # 14.00 mm
    kst_m2_holes = [
        bd.Pos(x_srv - hp_kst, u_seat - 5.20, zp) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(0.88, 11.20),
        bd.Pos(x_srv + hp_kst, u_seat - 5.20, zp) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(0.88, 11.20),
    ]
    pl_front = bd.Plane(origin=(x_nose - 0.50, 0.0, 0.0), x_dir=(0.0, 1.0, 0.0), z_dir=(1.0, 0.0, 0.0))
    front_window = bd.extrude(pl_front * (bd.Pos(1.20, zp) * bd.RectangleRounded(13.20, 9.20, 1.20)), amount=7.50)

    # Opposite Coaxial Ø3.00 mm Hardened Stainless Steel Hinge-Pin Socket (u = -15.50 .. -12.95 mm, 2.25 mm blind seat)
    coax_pin_socket = bd.Pos(xp, -14.225, zp) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(1.525, 2.55)

    # 2. Central Level Round Ø12.18 mm CF05 Carbon Boom Tunnel (X = x_cf05_0 .. x_spig + 1.0, centered at u = 0, Z = +2.40 mm)
    x_cf05_0 = cfg.front_boom_x_fwd_mm - 0.30
    cf05_len = (x_spig + 1.0) - x_cf05_0
    cf05_xc = 0.5 * (x_cf05_0 + x_spig + 1.0)
    cf05_tunnel = bd.Pos(cf05_xc, 0.0, zb) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(0.5 * bsq, cf05_len)

    # 3. Sealed Enclosed Lower Belly 3-Phase Motor & Tilt-Servo Wire Raceway (ESCs relocated inside 09_F2 fuselage!)
    x_lock_fwd = cfg.front_boom_x_fwd_mm + 3.50  # -13.00 mm
    x_esc_bay0 = x_lock_fwd + 3.40               #  -9.60 mm (0.35 mm aft of M3 counterbore rim!)
    x_esc_bay1 = x_joint - 0.15                  # +26.35 mm
    belly_wire_raceway = bd.Pos(0.5 * (x_esc_bay0 + x_esc_bay1), -3.50, -7.80) * bd.Box(x_esc_bay1 - x_esc_bay0, 8.20, 6.10)
    # Forward wire channel (u = -4.60 mm) bypassing central underside M3 lock-screw pillar at x_lock_fwd!
    x_ch0 = xp + 3.00
    x_ch1 = x_esc_bay0 + 1.50
    fwd_wire_ch_l = bd.Pos(0.5 * (x_ch0 + x_ch1), -4.60, -7.80) * bd.Box(x_ch1 - x_ch0, 6.00, 6.10)
    fwd_wire_plenum = bd.Pos(xp + 12.00, 0.0, -7.80) * bd.Box(15.0, 15.20, 6.10)
    aft_wire_spig_ch = bd.Pos(0.5 * (x_joint - 2.6 + x_spig + 1.0), -3.20, -8.80) * bd.Box((x_spig + 1.0) - (x_joint - 2.6), 5.60, 4.00)

    servo_wire_drop = bd.Pos(x_srv + 10.8, -5.10, -4.20) * bd.Box(5.6, 6.4, 5.6)
    # Concealed inboard-underside & front-belly motor 3-phase wire entry ports (100% hidden below Z = -6.00 mm overhang!)
    x_mw = xp + 14.00
    motor_wire_entry_bot = bd.Pos(x_mw, 0.0, -11.00) * bd.Box(8.5, 6.6, 4.8)
    motor_wire_entry_inb = bd.Pos(x_mw, -8.50, -8.40) * bd.Box(7.0, 9.0, 4.6)

    # Recessed Flush UNDERSIDE M3x6 CF05 Anti-Rotation Retention Screw Port at x_lock_fwd (head recessed inside Z = -12.20 belly!)
    cf05_lock_bore = bd.Pos(x_lock_fwd, 0.0, -5.50) * bd.Cylinder(1.58, 9.0)
    cf05_lock_cbore = bd.Pos(x_lock_fwd, 0.0, -10.60) * bd.Cylinder(3.05, 4.2)

    local_r = body_r - (
        servo_body_cav
        + servo_tab_cav
        + front_window
        + coax_pin_socket
        + cf05_tunnel
        + belly_wire_raceway
        + fwd_wire_ch_l
        + fwd_wire_plenum
        + aft_wire_spig_ch
        + servo_wire_drop
        + motor_wire_entry_bot
        + motor_wire_entry_inb
        + cf05_lock_bore
        + cf05_lock_cbore
        + bd.Compound(kst_m2_holes)
    )

    assy_r = bd.Pos(0.0, cfg.nacelle_y_mm, 0.0) * local_r
    assy = assy_r if side > 0 else bd.mirror(assy_r, about=bd.Plane.XZ)
    prt = place_on_print_bed(assy, rot=(180.0, 0.0, 0.0))
    return assy, prt


def build_front_motor_clevis(
    side: int = 1,
    tilt_forward_deg: float = 0.0,
    cfg: AeroTri1200Config = CFG,
) -> tuple[bd.Shape, bd.Shape]:
    """PART 02: Slim Sleek 40.40 mm U-Shaped Motor Tilt Yoke (x2 universal print).

    Matches reference CAD:
      - Slim 3.80 mm vertical arms (32.80 mm inner span, 40.40 mm outer width) with R = 9.00 mm rounded pivot ends
      - Drive arm (+Y_loc): Recessed vertical tapered teardrop pocket capturing the KST X12-508 single-arm 25T horn flush!
      - Idler arm (-Y_loc): Coaxial Ø3.20 mm bearing bore riding on the Ø3.00 mm hardened stainless steel hinge pin!
      - Flat 25.00 x 40.40 x 4.20 mm top motor bridge at Z_loc = +24.30..+28.50 mm fitting SunnySky X2216 V3 (16x19 mm M3)!
    """
    y0 = side * cfg.nacelle_y_mm
    xp = cfg.front_rotor_x_mm
    zp = cfg.front_tilt_pivot_z_mm

    inner_half_y = cfg.cradle_inner_half_y_mm  # 16.40 mm
    cheek_t = cfg.cradle_cheek_t_mm            #  3.80 mm
    deck_z = 24.30
    deck_t = 4.20                              # Top motor deck at Z_loc = +28.50 mm exact!
    total_w = 2.0 * (inner_half_y + cheek_t)   # 40.40 mm

    cheeks = []
    for sgn in (-1.0, 1.0):
        yc = sgn * (inner_half_y + 0.5 * cheek_t)
        hub = bd.Pos(0.0, yc, 0.0) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(radius=9.00, height=cheek_t)
        arm = bd.Pos(0.0, yc, 0.5 * (deck_z + 2.0)) * bd.Box(18.00, cheek_t, deck_z + 2.0)
        gusset = bd.Pos(0.0, yc - sgn * 1.4, deck_z - 1.1) * bd.Box(16.0, 2.2, 2.4)
        cheeks.append(hub + arm + gusset)

    top_deck = bd.Pos(0.0, 0.0, deck_z) * bd.extrude(bd.RectangleRounded(25.00, total_w, 2.00), amount=deck_t)
    local_body = cheeks[0] + cheeks[1] + top_deck

    # Drive Arm (+Y_loc = +16.40..+20.20 mm): Inner spline clearance + Outer Tapered Teardrop Single-Arm Servo Horn Slot!
    spline_hub_bore = bd.Pos(0.0, inner_half_y + 0.80, 0.0) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(4.15, 2.00)
    spline_m2_bore = bd.Pos(0.0, inner_half_y + 1.90, 0.0) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(1.18, 5.00)
    pl_horn = bd.Plane(origin=(0.0, inner_half_y + 1.55, 0.0), x_dir=(1.0, 0.0, 0.0), z_dir=(0.0, -1.0, 0.0))
    horn_slot_2d = (
        bd.Circle(4.20)
        + (bd.Pos(0.0, 14.80) * bd.Circle(2.45))
        + bd.make_face(bd.Polygon((-4.20, 0.0), (-2.45, 14.80), (2.45, 14.80), (4.20, 0.0), align=None))
    )
    horn_teardrop_recess = bd.extrude(pl_horn * horn_slot_2d, amount=-2.80)

    # Idler Arm (-Y_loc = -20.20..-16.40 mm): Coaxial Ø3.20 mm Stainless Steel Hinge-Pin Bearing Bore
    coax_pin_bore = bd.Pos(0.0, -(inner_half_y + 0.5 * cheek_t), 0.0) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(1.60, cheek_t + 2.0)

    # Exact SunnySky X2216 16.00 x 19.00 mm 4x M3 Mounting Holes + Ø8.4 mm Shaft/Circlip Recess + Fore/Aft Symmetric Wire Slots
    hx_m = 0.5 * cfg.motor_bolt_pitch_x_mm  # 8.00 mm
    hy_m = 0.5 * cfg.motor_bolt_pitch_y_mm  # 9.50 mm
    zc_d = deck_z + 0.5 * deck_t
    motor_center = bd.Pos(0.0, 0.0, zc_d) * bd.Cylinder(radius=4.20, height=deck_t + 2.0)
    deck_cuts = [
        bd.Pos(-hx_m, 0.0, zc_d) * bd.Cylinder(radius=1.60, height=deck_t + 2.0),
        bd.Pos( hx_m, 0.0, zc_d) * bd.Cylinder(radius=1.60, height=deck_t + 2.0),
        bd.Pos(0.0, -hy_m, zc_d) * bd.Cylinder(radius=1.60, height=deck_t + 2.0),
        bd.Pos(0.0,  hy_m, zc_d) * bd.Cylinder(radius=1.60, height=deck_t + 2.0),
        bd.Pos(-11.4, 0.0, zc_d) * bd.Box(3.4, 5.6, deck_t + 2.0),
        bd.Pos( 11.4, 0.0, zc_d) * bd.Box(3.4, 5.6, deck_t + 2.0),
    ]

    local_cradle = local_body - (
        spline_hub_bore + spline_m2_bore + horn_teardrop_recess + coax_pin_bore + motor_center + bd.Compound(deck_cuts)
    )

    prt = place_on_print_bed(local_cradle, rot=(180.0, 0.0, 0.0))
    oriented_cradle = local_cradle if side > 0 else (bd.Rot(0.0, 0.0, 180.0) * local_cradle)
    assy = bd.Pos(xp, y0, zp) * bd.Rot(0.0, -tilt_forward_deg, 0.0) * oriented_cradle
    return assy, prt


def build_nacelle_spar_boom_gear_clamp(
    side: int = 1,
    cfg: AeroTri1200Config = CFG,
) -> tuple[bd.Shape, bd.Shape]:
    """PARTS 03 & 04: Sculpted Airfoil Leading-Edge Nacelle C-Cuff, Main-Spar & Conformal Skid Clamp:
      - Forward face (X = +18.00 mm): Flush sculpted airfoil-to-boom leading-edge C-cuff with 5.80 mm deep
        double-walled female receiving socket mating 01a/01b's sleek rectangular + belly spigot, plus internal
        12x12 mm CF05 carbon boom socket (X = +18.0..+87.8 mm, Z = +6.0 mm) & enclosed under-spar wire duct!
      - Outboard face (|Y| = 221.0 -> 226.5 mm): +5.50 mm stepped male airfoil collar + 3x reduced-OD pipe spigots!
      - Inboard face (|Y| = 189.0 .. 194.8 mm): 5.80 mm deep female airfoil receiving slot + 3x pipe sockets!
    """
    y_in_abs = cfg.clamp_y_start_mm   # 189.0 mm
    y_out_abs = cfg.clamp_y_end_mm    # 221.0 mm (width = 32.00 mm exact — flush with 32.00 mm sleek nacelle boom!)
    y_in = side * y_in_abs
    y_out = side * y_out_abs
    y_min, y_max = min(y_in, y_out), max(y_in, y_out)
    yc = 0.5 * (y_min + y_max)

    airfoil_block = bd.loft([_make_wing_face_at_y(y_min, cfg), _make_wing_face_at_y(y_max, cfg)], ruled=True)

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

    # Class-A Smooth 4-Station NURBS Wing-to-Boom Blending Fairing (X = +26.50 .. +78.00 mm):
    #   - Starts at exact 30.40 x 16.60 mm boom profile (0.80 mm inset inside |Y|=189..221 mm so W1/W2 edges stay 100% pure Clark-Y!)
    #   - Smoothly ramps Z_top from +10.60 mm up along an S-curve and tucks completely underneath the +11.9..+12.4 mm Clark-Y crest!
    x_j = cfg.nacelle_joint_x_mm  # +26.50 mm
    cuff_upper_blend = bd.loft(
        [
            _rounded_rect_yz_face(x_j, yc, cfg.nacelle_box_w_mm, cfg.nacelle_box_z_bot_mm, cfg.nacelle_box_z_top_mm, 1.65),
            _rounded_rect_yz_face(41.0, yc, 30.80, -6.20, 11.05, 2.80),
            _rounded_rect_yz_face(58.0, yc, 30.40, -6.50, 11.68, 4.50),
            _rounded_rect_yz_face(78.0, yc, 26.80, -6.50, 11.25, 5.20),
        ],
        ruled=False,
    )
    cuff_belly_blend = bd.loft(
        [
            _rounded_rect_yz_face(x_j, yc, cfg.nacelle_keel_w_mm, cfg.nacelle_keel_z_bot_mm, -1.00, 3.80),
            _rounded_rect_yz_face(54.0, yc, 21.60, -12.10, -1.00, 4.00),
            _rounded_rect_yz_face(90.0, yc, 20.60, -11.95, -1.00, 4.20),
            _rounded_rect_yz_face(122.0, yc, 16.00, -8.20, -1.00, 3.60),
        ],
        ruled=False,
    )

    # Streamlined Symmetrical Teardrop Landing-Gear Strut Fairing (zero rectangular box faces!)
    gear_strut_fairing = bd.extrude(
        _teardrop_xy_face(-43.5, cfg.spar_x_mm, yc, 8.20, cfg.spar_x_mm + 16.5, 3.20),
        amount=38.0,
    )

    body = (
        airfoil_block
        + airfoil_male_spigot
        + pipe_spig_spar
        + pipe_spig_wire
        + pipe_spig_pin
        + cuff_upper_blend
        + cuff_belly_blend
        + gear_strut_fairing
    )

    spar_bore = bd.Pos(cfg.spar_x_mm, yc, cfg.spar_z_mm) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(0.5 * cfg.spar_clamp_bore_mm, 54.0)
    spar_spig_slip = bd.Pos(cfg.spar_x_mm, side * (y_out_abs + 3.0), cfg.spar_z_mm) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(0.5 * cfg.spar_slip_bore_mm, 7.0)
    pin_bore = bd.Pos(cfg.rear_pin_x_mm, yc, cfg.rear_pin_z_mm) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(0.5 * cfg.rear_pin_clamp_bore_mm, 54.0)
    pin_spig_slip = bd.Pos(cfg.rear_pin_x_mm, side * (y_out_abs + 3.0), cfg.rear_pin_z_mm) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(0.5 * cfg.rear_pin_slip_bore_mm, 7.0)
    wire_bore = bd.Pos(cfg.wire_conduit_x_mm, yc, cfg.wire_conduit_z_mm) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(3.10, 54.0)

    fwd_slot_outer = bd.Pos(0.0, yc, 0.0) * _nacelle_profile_solid(x_j - 0.40, x_j + 5.80, inset_mm=0.75, cfg=cfg)
    fwd_slot_inner = bd.Pos(0.0, yc, 0.0) * _nacelle_profile_solid(x_j - 0.80, x_j + 6.20, inset_mm=2.35, cfg=cfg)
    fwd_boom_slot = fwd_slot_outer - fwd_slot_inner

    bsq = cfg.front_boom_clamp_mm
    boom_len = 87.80 - (x_j - 0.60)
    boom_xc = 0.5 * ((x_j - 0.60) + 87.80)
    boom_bore = bd.Pos(boom_xc, yc, cfg.front_boom_z_mm) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(0.5 * bsq, boom_len)
    # Recessed Flush UNDERSIDE M3x6 CF05 Anti-Rotation Lock Pin Screw at (X = 52.0, u = +2.80 mm) — smooth upper wing skin!
    boom_lock_screw = bd.Pos(52.0, yc + side * 2.80, -5.20) * bd.Cylinder(1.58, 11.0)
    boom_lock_cbore = bd.Pos(52.0, yc + side * 2.80, -10.80) * bd.Cylinder(3.10, 4.2)

    # Continuous Enclosed Inboard-Belly Wire Tunnel (u = -3.20 mm, Z = -8.80 mm, passing cleanly under CF01 spar!) + Internal Riser!
    y_wduct = yc - side * 3.20
    y_wriser = yc - side * 7.80
    pod_wire_horiz = bd.Pos(0.5 * ((x_j - 0.8) + 118.5), y_wduct, -8.75) * bd.Box(118.5 - (x_j - 0.8), 5.60, 4.10)
    pod_wire_jog = bd.Pos(cfg.wire_conduit_x_mm, 0.5 * (y_wduct + y_wriser), -8.75) * bd.Box(6.4, 10.2, 4.10)
    pod_wire_riser = bd.Pos(cfg.wire_conduit_x_mm, y_wriser, -5.15) * bd.Cylinder(2.75, 9.30)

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

    gear_bore = bd.Pos(cfg.spar_x_mm, yc, -33.0) * bd.Cylinder(0.5 * cfg.gear_strut_clamp_mm, 23.0)
    gear_slit = bd.Pos(cfg.spar_x_mm + 7.0, yc, -33.0) * bd.Box(14.0, 1.4, 23.0)

    # Hidden aft-pylon M2.5 spar set-screw (zero hole on upper wing skin!)
    spar_lock_screw = bd.Pos(cfg.spar_x_mm + 7.5, yc, 0.0) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(1.25, 10.0)
    spar_lock_cbore = bd.Pos(cfg.spar_x_mm + 11.5, yc, 0.0) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(2.50, 3.0)

    head_pos = side > 0
    clamp_ports = _m3_clamp_port_along_y(cfg.spar_x_mm + 8.0, yc, -35.0, 7.8, head_on_pos_y=head_pos)

    assy = body - (
        spar_bore
        + spar_spig_slip
        + pin_bore
        + pin_spig_slip
        + wire_bore
        + fwd_boom_slot
        + boom_bore
        + boom_lock_screw
        + boom_lock_cbore
        + pod_wire_horiz
        + pod_wire_jog
        + pod_wire_riser
        + inboard_airfoil_slot
        + inboard_spar_slot
        + inboard_wire_slot
        + inboard_pin_slot
        + gear_bore
        + gear_slit
        + spar_lock_screw
        + spar_lock_cbore
        + bd.Compound(clamp_ports)
    )
    rot_x = -90.0 if side > 0 else 90.0
    prt = place_on_print_bed(assy, rot=(rot_x, 0.0, 0.0))
    return assy, prt


def build_rear_motor_mount(cfg: AeroTri1200Config = CFG) -> tuple[bd.Shape, bd.Shape]:
    """PART 05: Open-Arch Wrench-Accessible Rear Y3 Motor Mount for SunnySky X2216 on Round Ø16 mm CF-04 Tail Boom
    with Horizontal M2.5 0-deg Anti-Rotation Cross-Pin."""
    xr = cfg.rear_rotor_x_mm
    zt = cfg.tail_boom_z_mm
    tsq = cfg.tail_boom_clamp_mm  # 16.20 mm round slip/clamp bore
    z_deck_top = cfg.rear_motor_deck_z_mm
    deck_t = 5.5
    z_deck_bot = z_deck_top - deck_t
    clamp_len = 46.0
    clamp_hw = 0.5 * (tsq + 9.0)  # 12.60 mm (25.20 mm width)

    clamp_body = bd.Pos(xr, 0.0, zt - 2.3) * bd.Box(clamp_len, 2.0 * clamp_hw, tsq + 12.8)

    leg_h = z_deck_bot - (zt + 0.5 * tsq) + 3.0
    leg_zc = 0.5 * ((zt + 0.5 * tsq - 1.5) + (z_deck_bot + 1.5))
    leg_fwd = bd.Pos(xr - 16.5, 0.0, leg_zc) * bd.Box(6.0, 2.0 * clamp_hw, leg_h)
    leg_aft = bd.Pos(xr + 16.5, 0.0, leg_zc) * bd.Box(6.0, 2.0 * clamp_hw, leg_h)

    deck_box = bd.Pos(xr, 0.0, z_deck_bot + 0.5 * deck_t) * bd.Box(39.0, 32.0, deck_t)
    deck_cyl = bd.Pos(xr, 0.0, z_deck_bot + 0.5 * deck_t) * bd.Cylinder(22.5, deck_t)
    motor_deck = deck_box & deck_cyl

    body = clamp_body + leg_fwd + leg_aft + motor_deck

    boom_bore = bd.Pos(xr, 0.0, zt) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(0.5 * tsq, clamp_len + 4.0)
    clamp_slit = bd.Pos(xr, 0.0, zt - 9.8) * bd.Box(clamp_len + 4.0, 1.4, 14.0)
    shaft_pocket = bd.Pos(xr, 0.0, z_deck_bot + 0.5 * deck_t) * bd.Cylinder(4.2, deck_t + 4.0)

    hx_m = 0.5 * cfg.motor_bolt_pitch_x_mm  # 8.00 mm
    hy_m = 0.5 * cfg.motor_bolt_pitch_y_mm  # 9.50 mm
    driver_grooves = [
        bd.Pos(xr, -hy_m, zt - 1.5) * bd.Cylinder(3.3, 28.0),
        bd.Pos(xr,  hy_m, zt - 1.5) * bd.Cylinder(3.3, 28.0),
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
        _m3_clamp_port_along_y(xr - 14.5, 0.0, zt - 10.2, clamp_hw, head_on_pos_y=True)
        + _m3_clamp_port_along_y(xr + 14.5, 0.0, zt - 10.2, clamp_hw, head_on_pos_y=True)
    )
    # Horizontal M2.5 0-deg anti-rotation cross-pin port at (X = xr, Z = zt + 3.00 = -12.50 mm)
    z_ar = zt + cfg.tail_boom_pin_z_offset_mm
    anti_rot_pin = [
        bd.Pos(xr, 0.0, z_ar) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(1.35, 2.0 * clamp_hw + 6.0),
        bd.Pos(xr, clamp_hw + 0.5, z_ar) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(2.50, 4.2),
        bd.Pos(xr, -(clamp_hw + 0.5), z_ar) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(2.65, 4.2),
    ]

    assy = body - (
        boom_bore
        + clamp_slit
        + shaft_pocket
        # Molded Rear SunnySky X2216 3-Phase Motor Wire Guide Channel down front deck edge & front pedestal leg to Rear 30A ESC
        + (bd.Pos(xr - 19.5, 0.0, 0.5 * (zt + 4.5 + z_deck_top + 1.5)) * bd.Box(9.5, 6.2, (z_deck_top + 1.5) - (zt + 4.5)))
        + bd.Compound(driver_grooves + motor_holes + clamp_ports + anti_rot_pin)
    )
    prt = place_on_print_bed(assy, rot=(0.0, 90.0, 0.0))
    return assy, prt


def build_vtail_110deg_hub(cfg: AeroTri1200Config = CFG) -> tuple[bd.Shape, bd.Shape]:
    """PART 06: Low-Drag Streamlined Teardrop 313 mm V-Tail Hub, Swept Servo Fairings, Slotted NACA Airfoil Fin Roots & Swept Ventral Fin.

    Eliminates all bluff rectangular bricks and protruding box stubs:
      - 6-station NURBS ogive-to-tailcone central pod (X = 538.0..708.0 mm) tapering to a crisp R = 2.8 mm tailcone tip!
      - 42-deg swept leading-edge + 28-deg boat-tail aerodynamic MG90S servo fairings (sealed front — zero front scoop holes!)
      - True NACA 00105 airfoil root saddles + +5.20 mm stepped male NACA airfoil spigots & Ø6.8 mm tubular spar spigots
        telescoping cleanly inside 22/23_VTail_Fin's 5.55 mm deep female NACA airfoil slots (zero protruding box corners!)
      - Swept NACA-profiled aerodynamic ventral stabilizer fin / tail skid (PrintZ = 170.0 mm <= 185.0 mm)!
    """
    x_vt = cfg.vtail_le_x_mm            # 524.0 mm (parametric shift dx_vt = x_vt - 600.0 = -76.0 mm!)
    dx_vt = x_vt - 600.0
    zt = cfg.tail_boom_z_mm             # -15.5 mm
    tsq = cfg.tail_boom_clamp_mm        #  16.20 mm round bore for Ø16x14 mm CF-04 boom!
    xs = cfg.vtail_servo_x_mm           # 500.0 mm
    ys_seat = cfg.vtail_servo_seat_y_mm #  26.20 mm (1.30 mm inner wall to Ø16.20 mm round bore!)
    clamp_hw = 12.20                    #  24.40 mm width at underside M3 clamp bolts

    x_nose_hub = 538.0 + dx_vt
    x_tail_hub = 710.0 + dx_vt
    s_split = 3.00  # Flush NACA 00105 fin-root split plane (s = +3.00 mm, keeping Ø16 CF04 & sleek dorsal spine 100% enclosed!)

    # 1. Multi-Stage Smooth Slit-Free/Screw-Free Dorsal Pod & Aft Tailcone (cylindrical ogive collar!)
    f_p0 = _rounded_rect_yz_face(x_nose_hub,        0.0, 19.4, zt - 9.8,  zt + 9.4, 7.6)
    f_p1 = _rounded_rect_yz_face(543.5 + dx_vt,     0.0, 22.0, zt - 13.0, zt + 9.4, 6.2)
    f_p2 = _rounded_rect_yz_face(550.0 + dx_vt,     0.0, 2.0 * clamp_hw, zt - 14.8, zt + 9.3, 6.2)
    f_p3 = _rounded_rect_yz_face(604.0 + dx_vt,     0.0, 23.8, zt - 14.8, zt + 8.5, 7.4)
    f_p4 = _rounded_rect_yz_face(628.0 + dx_vt,     0.0, 23.6, zt - 11.2, zt + 8.5, 7.4)
    f_p5 = _rounded_rect_yz_face(676.5 + dx_vt,     0.0, 23.6, zt - 9.6,  zt + 8.5, 7.4)
    f_p6 = _rounded_rect_yz_face(689.0 + dx_vt,     0.0, 16.6, zt - 7.4,  zt + 7.4, 5.8)
    f_p7 = _rounded_rect_yz_face(700.5 + dx_vt,     0.0, 10.6, zt - 4.8,  zt + 5.6, 4.4)
    f_p8 = _rounded_rect_yz_face(x_tail_hub,        0.0,  5.8, zt - 2.4,  zt + 4.0, 2.6)
    central_pod = (
        bd.loft([f_p0, f_p1, f_p2], ruled=False)
        + bd.loft([f_p2, f_p3, f_p4, f_p5], ruled=True)
        + bd.loft([f_p5, f_p6, f_p7, f_p8], ruled=False)
    )

    # 2. Swept Aerodynamic MG90S Servo Blister Fairings (42-deg swept LE, tapered boat-tail ahead of fin LE!)
    def _servo_blister_xy(inset_z: float) -> list[tuple[float, float]]:
        yw = ys_seat - inset_z
        return [
            (541.0 + dx_vt + 1.2 * inset_z, -8.4),
            (559.5 + dx_vt, -yw),
            (592.2 + dx_vt, -yw),
            (599.8 + dx_vt - 0.8 * inset_z, -8.4),
            (599.8 + dx_vt - 0.8 * inset_z,  8.4),
            (592.2 + dx_vt,  yw),
            (559.5 + dx_vt,  yw),
            (541.0 + dx_vt + 1.2 * inset_z,  8.4),
        ]

    f_sv_0 = (bd.Plane(origin=(0.0, 0.0, zt - 8.2), x_dir=(1.0, 0.0, 0.0), z_dir=(0.0, 0.0, 1.0))) * bd.make_face(
        bd.Polygon(*_servo_blister_xy(1.3), align=None)
    )
    f_sv_1 = (bd.Plane(origin=(0.0, 0.0, zt - 6.7), x_dir=(1.0, 0.0, 0.0), z_dir=(0.0, 0.0, 1.0))) * bd.make_face(
        bd.Polygon(*_servo_blister_xy(0.0), align=None)
    )
    f_sv_2 = (bd.Plane(origin=(0.0, 0.0, zt + 6.7), x_dir=(1.0, 0.0, 0.0), z_dir=(0.0, 0.0, 1.0))) * bd.make_face(
        bd.Polygon(*_servo_blister_xy(0.0), align=None)
    )
    f_sv_3 = (bd.Plane(origin=(0.0, 0.0, zt + 8.0), x_dir=(1.0, 0.0, 0.0), z_dir=(0.0, 0.0, 1.0))) * bd.make_face(
        bd.Polygon(*_servo_blister_xy(1.4), align=None)
    )
    servo_fairing = (
        bd.loft([f_sv_0, f_sv_1], ruled=True)
        + bd.loft([f_sv_1, f_sv_2], ruled=True)
        + bd.loft([f_sv_2, f_sv_3], ruled=True)
    )

    # 3. True NACA 0012 Symmetric Airfoil Ventral Fin + Sleek Integrated Teardrop Ground-Contact Skid Tip!
    vf_s0 = _naca_sym_xy_face(zt - 4.5,  612.0 + dx_vt, 77.0, t_ratio=0.140, te_thick_mm=1.20)
    vf_s1 = _naca_sym_xy_face(zt - 13.5, 618.0 + dx_vt, 68.0, t_ratio=0.120, te_thick_mm=1.15)
    vf_s2 = _naca_sym_xy_face(zt - 35.0, 630.5 + dx_vt, 52.0, t_ratio=0.120, te_thick_mm=1.10)
    vf_s3 = _naca_sym_xy_face(zt - 54.5, 641.5 + dx_vt, 38.5, t_ratio=0.120, te_thick_mm=1.10)
    naca0012_fin = bd.loft([vf_s0, vf_s1, vf_s2, vf_s3], ruled=False)

    # Sleek NACA Teardrop Ground-Contact Skid Bumper Tip (Z = zt - 67.0 .. zt - 54.5 mm = -82.5 .. -70.0 mm)
    sk_s0 = _naca_sym_xy_face(zt - 54.5, 641.5 + dx_vt, 38.5, t_ratio=0.120, te_thick_mm=1.10)
    sk_s1 = _naca_sym_xy_face(zt - 58.5, 642.2 + dx_vt, 40.8, t_ratio=0.205, te_thick_mm=1.50)
    sk_s2 = _naca_sym_xy_face(zt - 62.2, 643.0 + dx_vt, 42.0, t_ratio=0.245, te_thick_mm=1.80)
    sk_s3 = _naca_sym_xy_face(zt - 65.2, 645.2 + dx_vt, 38.3, t_ratio=0.235, te_thick_mm=1.70)
    sk_s4 = _naca_sym_xy_face(zt - 67.0, 648.5 + dx_vt, 31.5, t_ratio=0.200, te_thick_mm=1.50)
    teardrop_skid_tip = bd.loft([sk_s0, sk_s1, sk_s2, sk_s3, sk_s4], ruled=False)
    ventral_fin = naca0012_fin + teardrop_skid_tip

    # 4. Sculpted NACA 00105 Airfoil Root Collars (s = -7.5..+2.96 mm) + +5.20 mm Prismatic Male NACA Airfoil & Spar Pipe Spigots!
    dih = cfg.vtail_dihedral_deg
    yr = cfg.vtail_root_y_mm
    zr = zt + cfg.vtail_root_z_offset_mm
    rx_r = -(90.0 - dih)
    tf_vt_r = bd.Pos(x_vt, yr, zr) * bd.Rot(rx_r, 0.0, 0.0)
    # Flush root saddle (s = -7.5 .. s_split - 0.04 mm, exact 0.00 mm NACA 00105 outer profile emerging smoothly from central_pod!)
    collar_saddle = bd.loft(
        [
            _vtail_naca_local_face(-7.5, 0.0, cfg),
            _vtail_naca_local_face(0.0, 0.0, cfg),
            _vtail_naca_local_face(s_split - 0.04, 0.0, cfg),
        ],
        ruled=True,
    )
    # Prismatic male NACA 00105 airfoil spigot (s = 2.20 .. 8.20 mm, inset 0.92..1.88 mm -> 0.000 mm^3 hit with fin's 0.62..2.15 slot!)
    spig_out = bd.loft(
        [
            _vtail_common_spigot_face(s_split - 0.80, s_split, s_split + 5.80, 0.92, cfg),
            _vtail_common_spigot_face(s_split + 5.20, s_split, s_split + 5.80, 0.98, cfg),
        ],
        ruled=True,
    )
    spig_in = bd.loft(
        [
            _vtail_common_spigot_face(s_split - 1.10, s_split, s_split + 5.80, 1.88, cfg),
            _vtail_common_spigot_face(s_split + 5.50, s_split, s_split + 5.80, 1.88, cfg),
        ],
        ruled=True,
    )
    naca_spigot = spig_out - spig_in
    # Reduced-OD tubular spar pipe spigot (OD 6.80 mm / r = 3.40 mm, s = 2.00 .. 8.20 mm) around Ø4 mm CF07 joiner spar!
    spar_pipe_spigot = bd.Pos(32.0, 0.0, s_split + 2.10) * bd.Cylinder(radius=3.40, height=6.20)
    rc_r = tf_vt_r * (collar_saddle + naca_spigot + spar_pipe_spigot)
    rc_l = bd.mirror(rc_r, about=bd.Plane.XZ)
    root_collars = [rc_l, rc_r]
    sh_r = tf_vt_r * (bd.Pos(32.0, 0.0, 1.00) * bd.Cylinder(radius=2.12, height=23.0))
    spar_holes = [bd.mirror(sh_r, about=bd.Plane.XZ), sh_r]

    body = central_pod + servo_fairing + ventral_fin + root_collars[0] + root_collars[1]

    # Exact TowerPro MG90S Pocket: 23.30 x 12.60 x 16.80 mm + Aft-Only Internal Wire Conduit (sealed front nose — zero front holes!)
    x_plenum = 676.0 + dx_vt
    x_duct0 = 584.0 + dx_vt
    x_duct1 = 677.0 + dx_vt
    mg90s_cuts = [
        bd.Pos(x_plenum, 0.0, zt - 2.5) * bd.Box(3.8, 22.6, 9.5),
    ]
    half_pitch = 0.5 * cfg.mg90s_hole_pitch_mm  # 13.75 mm
    pocket_d = cfg.mg90s_bottom_to_tab_mm + 0.30  # 16.80 mm
    for sgn in (-1.0, 1.0):
        mg90s_cuts.append(
            bd.Pos(xs, sgn * (ys_seat - 0.5 * pocket_d + 0.1), zt)
            * bd.Box(cfg.mg90s_body_l_mm + 0.50, pocket_d + 0.2, cfg.mg90s_body_w_mm + 0.40)
        )
        # Drop-in aft-lower wire relief slot + AFT-ONLY internal side wire conduit (never pierces front nose!)
        mg90s_cuts.append(bd.Pos(xs + 12.2, sgn * (ys_seat - 8.3), zt - 4.3) * bd.Box(7.0, 16.8, 3.6))
        mg90s_cuts.append(bd.Pos(0.5 * (x_duct0 + x_duct1), sgn * 9.75, zt - 4.3) * bd.Box(x_duct1 - x_duct0, 2.8, 3.6))
        for dx_h in (-half_pitch, half_pitch):
            mg90s_cuts.append(
                bd.Pos(xs + dx_h, sgn * (ys_seat - 5.5), zt)
                * bd.Rot(90.0, 0.0, 0.0)
                * bd.Cylinder(radius=0.90, height=12.0)
            )

    # Round Ø16.20 mm CF04 tail boom blind socket + Concealed UNDERSIDE clamp slit, M3 bolts & M2.5 anti-rotation pin!
    x_b0 = 537.0 + dx_vt
    x_b1 = cfg.tail_boom_x_aft_mm + 0.6
    boom_bore = bd.Pos(0.5 * (x_b0 + x_b1), 0.0, zt) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(0.5 * tsq, x_b1 - x_b0)
    x_sl0, x_sl1 = 540.0 + dx_vt, 614.0 + dx_vt
    slit = bd.Pos(0.5 * (x_sl0 + x_sl1), 0.0, zt - 11.5) * bd.Box(x_sl1 - x_sl0, 1.3, 14.0)

    # Concealed UNDERSIDE M3 clamp bolts + M2.5 0-deg anti-rotation pin!
    z_ar_vh = zt + cfg.tail_boom_pin_z_offset_mm
    x_ar_vh = x_vt + 32.0
    clamp_ports = (
        _m3_clamp_port_along_y(550.0 + dx_vt, 0.0, zt - 10.5, clamp_hw, head_on_pos_y=True)
        + _m3_clamp_port_along_y(604.0 + dx_vt, 0.0, zt - 10.5, clamp_hw, head_on_pos_y=True)
        + [
            bd.Pos(x_ar_vh, 0.0, z_ar_vh) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(1.35, 30.0),
            bd.Pos(x_ar_vh, 12.1, z_ar_vh) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(2.50, 4.4),
            bd.Pos(x_ar_vh, -12.1, z_ar_vh) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(2.65, 4.4),
        ]
    )

    assy = body - (
        boom_bore
        + slit
        + bd.Compound(mg90s_cuts + clamp_ports + spar_holes)
    )
    prt = place_on_print_bed(assy, rot=(0.0, -90.0, 0.0))
    return assy, prt


def build_landing_gear_foot(side: int = 1, cfg: AeroTri1200Config = CFG) -> tuple[bd.Shape, bd.Shape]:
    """PART 07: Streamlined Teardrop Airfoil Conformal Landing Skid Foot (true teardrop skid runner + airfoil strut!)."""
    y0 = side * cfg.nacelle_y_mm
    x0 = cfg.spar_x_mm
    z_ground = cfg.skid_bottom_z_mm

    strut_fairing = bd.extrude(
        _teardrop_xy_face(z_ground + 4.0, x0 - 6.8, y0, 7.2, x0 + 6.5, 4.8),
        amount=24.0,
    )
    skid_pad = bd.loft(
        [
            _teardrop_xy_face(z_ground,       x0 - 11.5, y0, 7.2, x0 + 21.0, 3.8),
            _teardrop_xy_face(z_ground + 2.6, x0 - 13.0, y0, 8.4, x0 + 23.5, 4.2),
            _teardrop_xy_face(z_ground + 5.4, x0 - 11.5, y0, 7.8, x0 + 21.5, 3.8),
        ],
        ruled=False,
    )
    skid_arch = bd.loft(
        [
            _teardrop_xy_face(z_ground + 5.0,  x0 - 9.0, y0, 7.4, x0 + 17.5, 3.6),
            _teardrop_xy_face(z_ground + 14.5, x0 - 6.8, y0, 7.0, x0 + 9.5,  4.4),
        ],
        ruled=True,
    )

    body = strut_fairing + skid_pad + skid_arch

    strut_hole = bd.Pos(x0, y0, z_ground + 19.0) * bd.Cylinder(0.5 * cfg.gear_strut_clamp_mm, 22.0)
    clamp_slit = bd.Pos(x0 - 7.5, y0, z_ground + 19.5) * bd.Box(13.0, 1.3, 18.0)
    shock_window = bd.Pos(x0 + 8.8, y0, z_ground + 6.5) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(2.3, 22.0)
    clamp_ports = _m3_clamp_port_along_y(x0 - 6.8, y0, z_ground + 20.0, 7.2, head_on_pos_y=(side > 0))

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
    x_lip = x1 + 5.50

    xs_main = [x0, -188.0, -168.0, x1]
    outer_main = bd.loft([_nonperiodic_yz_face(x, fuselage_yz_ring(x, 72, cfg), 0.0) for x in xs_main], ruled=False)

    yz_x1 = fuselage_yz_ring(x1, 72, cfg)
    collar_outer = bd.loft(
        [
            _nonperiodic_yz_face(x1 - 0.8, yz_x1, 1.32),
            _nonperiodic_yz_face(x_lip, yz_x1, 1.38),
        ],
        ruled=True,
    )
    # 2x Reduced-OD Tubular Alignment Pipe Spigots (Y = +-26.5, Z = -31.6, OD 7.20 / ID 4.60 mm, +5.50 mm projection into F1!)
    pipe_spigots_08a = (
        bd.Pos(0.5 * ((x1 - 5.0) + x1), -26.5, -31.6) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(4.50, 5.0)
        + bd.Pos(0.5 * ((x1 - 5.0) + x1),  26.5, -31.6) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(4.50, 5.0)
        + bd.Pos(0.5 * ((x1 - 0.8) + (x1 + 5.5)), -26.5, -31.6) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(3.60, 6.3)
        + bd.Pos(0.5 * ((x1 - 0.8) + (x1 + 5.5)),  26.5, -31.6) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(3.60, 6.3)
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
            _nonperiodic_yz_face(x1 - 1.4, yz_x1, 2.48),
            _nonperiodic_yz_face(x_lip + 0.5, yz_x1, 2.48),
        ],
        ruled=True,
    )
    shell = (outer - (cav_main + cav_collar)) + pipe_spigots_08a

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
    vtx_fwd_len = (x1 - 0.6) - (-174.5)
    vtx_fwd_xc = 0.5 * (-174.5 + (x1 - 0.6))
    vtx_aft_len = x_lip - (x1 - 1.2)
    vtx_aft_xc = 0.5 * ((x1 - 1.2) + x_lip)
    vtx_shelf = (
        bd.Pos(vtx_fwd_xc, 0.0, cfg.o4_vtx_deck_top_z_mm - 1.6) * bd.Box(vtx_fwd_len, 78.0, 3.2)
        + bd.Pos(vtx_aft_xc, 0.0, cfg.o4_vtx_deck_top_z_mm - 1.6) * bd.Box(vtx_aft_len, 33.6, 3.2)
    )
    nut_boss_l = bd.Pos(x1 + 2.75, -35.0, -20.0) * bd.Box(5.5, 12.0, 10.0)
    nut_boss_r = bd.Pos(x1 + 2.75,  35.0, -20.0) * bd.Box(5.5, 12.0, 10.0)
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
        bd.Pos(-151.0, -15.5, -6.0) * bd.Rot(0.0, 28.0, 0.0) * bd.Cylinder(2.50, 38.0),
        bd.Pos(-151.0,  15.5, -6.0) * bd.Rot(0.0, 28.0, 0.0) * bd.Cylinder(2.50, 38.0),
        # 4. Side M3 Hood-to-Fuselage Lock Screw Ports + Captured ISO 4032 M3 Hex-Nut Pockets + 2x Alignment Pipe Through-Bores
        bd.Pos(0.5 * ((x1 - 6.0) + (x1 + 6.5)), -26.5, -31.6) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(2.30, 12.5),
        bd.Pos(0.5 * ((x1 - 6.0) + (x1 + 6.5)),  26.5, -31.6) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(2.30, 12.5),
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
