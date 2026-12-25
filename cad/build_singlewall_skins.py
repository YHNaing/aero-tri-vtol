"""Parametric 0.42 mm single-wall Regular PETG airframe skin parts for the
ROC VTOL Y3 RTF O4 (1200 mm) UAV — updated with open-underside MG90S drop-in servo bays +
27.50 mm M2 screw-port pillars on W2, control-horn M2 screw bosses on Ailerons & Ruddervators,
and M3 bulkhead/canopy retention screw ports on Fuselage F1/F2/F3/F4.
"""

from __future__ import annotations

import math
import numpy as np
import manifold3d as m3d
import trimesh
from shapely.geometry import Polygon as ShpPolygon

from aerotri_1200_config import (
    AeroTri1200Config,
    CFG,
    aileron_hinge_xz_at_y,
    fuselage_yz_ring,
    naca4_blunt_coords,
    wing_chord_at_y,
    wing_le_x_at_y,
    wing_section_xz_at_y,
)


def _clean_2d_ring(coords: np.ndarray) -> np.ndarray:
    pts = np.asarray(coords, dtype=np.float64)
    if len(pts) > 2 and np.linalg.norm(pts[0] - pts[-1]) < 1e-6:
        pts = pts[:-1]
    x, y = pts[:, 0], pts[:, 1]
    area2 = float(np.sum(x * np.roll(y, -1) - np.roll(x, -1) * y))
    if area2 < 0.0:
        pts = pts[::-1].copy()
    return pts


def _resample_ring(pts: np.ndarray, n_pts: int) -> np.ndarray:
    pts = _clean_2d_ring(pts)
    scores = pts[:, 0] + 1e-3 * pts[:, 1]
    idx0 = int(np.argmax(scores))
    pts = np.roll(pts, -idx0, axis=0)
    closed = np.vstack([pts, pts[0]])
    diffs = np.diff(closed, axis=0)
    seg_len = np.hypot(diffs[:, 0], diffs[:, 1])
    cum = np.concatenate([[0.0], np.cumsum(seg_len)])
    targets = np.linspace(0.0, cum[-1], n_pts, endpoint=False)
    u = np.interp(targets, cum, closed[:, 0])
    v = np.interp(targets, cum, closed[:, 1])
    return np.column_stack([u, v])


def _inset_2d_ring(pts: np.ndarray, delta_mm: float, n_pts: int) -> np.ndarray:
    poly = ShpPolygon(_clean_2d_ring(pts)).buffer(-delta_mm, join_style="round", resolution=12)
    if poly.is_empty:
        raise ValueError(f"Inset of {delta_mm} mm collapsed polygon")
    if poly.geom_type == "MultiPolygon":
        poly = max(poly.geoms, key=lambda g: g.area)
    coords = np.asarray(poly.exterior.coords[:-1], dtype=np.float64)
    return _resample_ring(coords, n_pts)


def _earclip_indices_2d(pts2: np.ndarray) -> list[tuple[int, int, int]]:
    n = len(pts2)
    area2 = float(np.sum(pts2[:, 0] * np.roll(pts2[:, 1], -1) - np.roll(pts2[:, 0], -1) * pts2[:, 1]))
    idxs = list(range(n)) if area2 >= 0.0 else list(range(n - 1, -1, -1))
    tris: list[tuple[int, int, int]] = []

    def cross2(a: np.ndarray, b: np.ndarray, c: np.ndarray) -> float:
        return float((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]))

    def pt_in_tri(p: np.ndarray, a: np.ndarray, b: np.ndarray, c: np.ndarray) -> bool:
        return (cross2(a, b, p) >= -1e-9) and (cross2(b, c, p) >= -1e-9) and (cross2(c, a, p) >= -1e-9)

    guard = 0
    while len(idxs) > 3 and guard < n * n + 20:
        guard += 1
        m = len(idxs)
        ear_found = False
        for k in range(m):
            i_prev, i_curr, i_next = idxs[(k - 1) % m], idxs[k], idxs[(k + 1) % m]
            a, b, c = pts2[i_prev], pts2[i_curr], pts2[i_next]
            if cross2(a, b, c) <= 1e-10:
                continue
            if any(pt_in_tri(pts2[idxs[j]], a, b, c) for j in range(m) if idxs[j] not in (i_prev, i_curr, i_next)):
                continue
            tris.append((i_prev, i_curr, i_next))
            idxs.pop(k)
            ear_found = True
            break
        if not ear_found:
            tris.append((idxs[0], idxs[1], idxs[2]))
            idxs.pop(1)
    if len(idxs) == 3:
        tris.append((idxs[0], idxs[1], idxs[2]))
    return tris


def loft_3d_sections(sections_xyz: list[np.ndarray]) -> m3d.Manifold:
    k_sec = len(sections_xyz)
    if k_sec < 2:
        raise ValueError("Need at least 2 sections to loft")
    n_pts = len(sections_xyz[0])
    for s in sections_xyz:
        if len(s) != n_pts:
            raise ValueError("All loft sections must share vertex count N")

    c0 = np.mean(sections_xyz[0], axis=0)
    c1 = np.mean(sections_xyz[-1], axis=0)
    spine = c1 - c0
    p0 = sections_xyz[0]
    n_vec = np.sum(np.cross(p0 - c0, np.roll(p0, -1, axis=0) - c0), axis=0)
    flip = float(np.dot(n_vec, spine)) < 0.0

    verts_list = [np.asarray(s, dtype=np.float64) for s in sections_xyz]
    side_faces = []
    for k in range(k_sec - 1):
        base0, base1 = k * n_pts, (k + 1) * n_pts
        for i in range(n_pts):
            inext = (i + 1) % n_pts
            a, b, c, d = base0 + i, base0 + inext, base1 + inext, base1 + i
            if not flip:
                side_faces.append([a, b, c])
                side_faces.append([a, c, d])
            else:
                side_faces.append([a, c, b])
                side_faces.append([a, d, c])

    def cap_triangles(sec3d: np.ndarray, base_idx: int, outward_away_from_spine: bool) -> list[list[int]]:
        ctr = np.mean(sec3d, axis=0)
        rel = sec3d - ctr
        _, _, vh = np.linalg.svd(rel, full_matrices=False)
        u_ax, v_ax = vh[0], vh[1]
        if np.dot(np.cross(u_ax, v_ax), spine) < 0:
            v_ax = -v_ax
        pts2 = np.column_stack([rel @ u_ax, rel @ v_ax])
        raw_tris = _earclip_indices_2d(pts2)
        desired_n = spine if outward_away_from_spine else -spine
        out = []
        for l0, l1, l2 in raw_tris:
            i0, i1, i2 = l0 + base_idx, l1 + base_idx, l2 + base_idx
            tn = np.cross(sec3d[l1] - sec3d[l0], sec3d[l2] - sec3d[l0])
            out.append([i0, i1, i2] if float(np.dot(tn, desired_n)) >= 0.0 else [i0, i2, i1])
        return out

    cap0 = cap_triangles(verts_list[0], 0, outward_away_from_spine=False)
    cap1 = cap_triangles(verts_list[-1], (k_sec - 1) * n_pts, outward_away_from_spine=True)

    all_verts = np.vstack(verts_list).astype(np.float32)
    all_faces = np.asarray(cap0 + side_faces + cap1, dtype=np.uint32)
    mesh = m3d.Mesh(vert_properties=all_verts, tri_verts=all_faces)
    mesh.merge()
    mf = m3d.Manifold(mesh)
    if mf.status() != m3d.Error.NoError or mf.volume() <= 0.0:
        raise RuntimeError(f"Manifold loft failed: status={mf.status()}, vol={mf.volume()}")
    return mf


def _cyl_along_y(x: float, z: float, y0: float, y1: float, radius: float, n_circ: int = 48) -> m3d.Manifold:
    ymin, ymax = min(y0, y1), max(y0, y1)
    return m3d.Manifold.cylinder(ymax - ymin, radius, radius, n_circ).rotate([-90.0, 0.0, 0.0]).translate([x, ymin, z])


def _cyl_along_x(y: float, z: float, x0: float, x1: float, radius: float, n_circ: int = 48) -> m3d.Manifold:
    xmin, xmax = min(x0, x1), max(x0, x1)
    return m3d.Manifold.cylinder(xmax - xmin, radius, radius, n_circ).rotate([0.0, 90.0, 0.0]).translate([xmin, y, z])


def _cyl_along_z(x: float, y: float, z0: float, z1: float, radius: float, n_circ: int = 32) -> m3d.Manifold:
    zmin, zmax = min(z0, z1), max(z0, z1)
    return m3d.Manifold.cylinder(zmax - zmin, radius, radius, n_circ).translate([x, y, zmin])


def _box_centered(cx: float, cy: float, cz: float, sx: float, sy: float, sz: float) -> m3d.Manifold:
    return m3d.Manifold.cube([sx, sy, sz], center=True).translate([cx, cy, cz])


def manifold_to_trimesh(mf: m3d.Manifold) -> trimesh.Trimesh:
    mesh = mf.to_mesh()
    verts = np.asarray(mesh.vert_properties[:, :3], dtype=np.float64)
    faces = np.asarray(mesh.tri_verts, dtype=np.int64)
    return trimesh.Trimesh(vertices=verts, faces=faces, process=True)


def orient_manifold_for_print(
    mf: m3d.Manifold,
    rot_xyz: tuple[float, float, float] = (0.0, 0.0, 0.0),
) -> m3d.Manifold:
    out = mf.rotate(list(rot_xyz)) if any(abs(a) > 1e-6 for a in rot_xyz) else mf
    mesh = out.to_mesh()
    v = mesh.vert_properties[:, :3]
    xmin, ymin, zmin = v.min(axis=0)
    xmax, ymax, _ = v.max(axis=0)
    return out.translate([-0.5 * (xmin + xmax), -0.5 * (ymin + ymax), -float(zmin)])


# ---------------------------------------------------------------------------
# 1. Single-Wall Ribbed Swept-Wing Segments (W1, W2 w/ MG90S Bay, W3), Winglets & Ailerons
# ---------------------------------------------------------------------------

def _wing_ring_3d(
    y_mm: float,
    inset_mm: float = 0.0,
    n_pts: int = 96,
    cfg: AeroTri1200Config = CFG,
) -> np.ndarray:
    pts2 = wing_section_xz_at_y(abs(y_mm), cfg, n_half=52)
    ring2 = _inset_2d_ring(pts2, inset_mm, n_pts) if inset_mm > 1e-5 else _resample_ring(pts2, n_pts)
    return np.hstack([ring2[:, 0:1], np.full((len(ring2), 1), float(y_mm)), ring2[:, 1:2]])


def _common_wing_ring_3d(
    y_signed: float,
    y_abs_a: float,
    y_abs_b: float,
    inset_mm: float,
    n_pts: int = 88,
    cfg: AeroTri1200Config = CFG,
) -> np.ndarray:
    """Common intersection of swept wing sections at `y_abs_a` and `y_abs_b`, inset by `inset_mm`
    and placed on plane `Y = y_signed` for straight-Y telescoping spigots and receiving slots."""
    pa = ShpPolygon(_clean_2d_ring(wing_section_xz_at_y(abs(y_abs_a), cfg, n_half=52)))
    pb = ShpPolygon(_clean_2d_ring(wing_section_xz_at_y(abs(y_abs_b), cfg, n_half=52)))
    p_com = pa.intersection(pb).buffer(-inset_mm, join_style="round", resolution=10)
    if p_com.geom_type == "MultiPolygon":
        p_com = max(p_com.geoms, key=lambda g: g.area)
    ring2 = _resample_ring(np.asarray(p_com.exterior.coords[:-1], dtype=np.float64), n_pts)
    return np.hstack([ring2[:, 0:1], np.full((len(ring2), 1), float(y_signed)), ring2[:, 1:2]])


def _wing_annular_collar_mf(
    y0_signed: float,
    y1_signed: float,
    y_abs_a: float,
    y_abs_b: float,
    inset_outer: float,
    inset_inner: float,
    tip_taper: float = 0.0,
    n_pts: int = 88,
    cfg: AeroTri1200Config = CFG,
) -> m3d.Manifold:
    s_out_0 = _common_wing_ring_3d(y0_signed, y_abs_a, y_abs_b, inset_outer, n_pts, cfg)
    s_out_1 = _common_wing_ring_3d(y1_signed, y_abs_a, y_abs_b, inset_outer + tip_taper, n_pts, cfg)
    dy = y1_signed - y0_signed
    eps = 0.25 if dy >= 0 else -0.25
    s_in_0 = _common_wing_ring_3d(y0_signed - eps, y_abs_a, y_abs_b, inset_inner, n_pts, cfg)
    s_in_1 = _common_wing_ring_3d(y1_signed + eps, y_abs_a, y_abs_b, inset_inner, n_pts, cfg)
    return loft_3d_sections([s_out_0, s_out_1]) - loft_3d_sections([s_in_0, s_in_1])


def build_wing_panel_segment(
    y_start_abs: float,
    y_end_abs: float,
    side: int = 1,
    has_spar: bool = True,
    spar_blind_end_abs: float | None = None,
    has_rear_pin: bool = False,
    pin_blind_end_abs: float | None = None,
    has_wire_conduit: bool = True,
    aileron_bay_range: tuple[float, float] | None = None,
    has_servo_pocket: bool = False,
    cfg: AeroTri1200Config = CFG,
) -> tuple[m3d.Manifold, m3d.Manifold]:
    ys = np.linspace(y_start_abs, y_end_abs, 9)
    outer = loft_3d_sections([_wing_ring_3d(side * y, inset_mm=0.0, n_pts=96, cfg=cfg) for y in ys])

    cove_cut = None
    cove_wall = None
    if aileron_bay_range is not None:
        ay0 = max(y_start_abs, aileron_bay_range[0])
        ay1 = min(y_end_abs, aileron_bay_range[1])
        if ay1 > ay0 + 0.5:
            c_frac = 1.0 - cfg.aileron_chord_frac - 0.015
            x_c0 = wing_le_x_at_y(ay0, cfg) + c_frac * wing_chord_at_y(ay0, cfg)
            x_c1 = wing_le_x_at_y(ay1, cfg) + c_frac * wing_chord_at_y(ay1, cfg)
            ymin_c, ymax_c = min(side * ay0, side * ay1), max(side * ay0, side * ay1)
            eps0 = -1.0 if abs(ay0 - y_start_abs) < 0.2 else 0.0
            eps1 = 1.0 if abs(ay1 - y_end_abs) < 0.2 else 0.0
            if side > 0:
                ymin_c += eps0
                ymax_c += eps1
            else:
                ymin_c -= eps1
                ymax_c -= eps0
            xm_cut = 0.5 * (x_c0 + x_c1) + 45.0
            ang_c = math.degrees(math.atan2(x_c1 - x_c0, ay1 - ay0)) * side
            cove_cut = (
                m3d.Manifold.cube([90.0, abs(ymax_c - ymin_c), 60.0], center=True)
                .rotate([0.0, 0.0, -ang_c])
                .translate([xm_cut, 0.5 * (ymin_c + ymax_c), 0.0])
            )
            cove_wall = (
                m3d.Manifold.cube([0.85, abs(ymax_c - ymin_c) + 1.2, 50.0], center=True)
                .rotate([0.0, 0.0, -ang_c])
                .translate([0.5 * (x_c0 + x_c1) - 0.22, 0.5 * (ymin_c + ymax_c), 0.0])
            )

    seg_len = y_end_abs - y_start_abs
    w = cfg.skin_wall_mm
    flange_w = 2.2
    y_stations = [
        (y_start_abs - 0.2, flange_w),
        (y_start_abs + 0.65, flange_w),
        (y_start_abs + 0.65 + (flange_w - w), w),
        (y_end_abs - 0.65 - (flange_w - w), w),
        (y_end_abs - 0.65, flange_w),
        (y_end_abs + 0.2, flange_w),
    ]
    cav_pieces = []
    for idx in range(len(y_stations) - 1):
        ya, da = y_stations[idx]
        yb, db = y_stations[idx + 1]
        s0 = _wing_ring_3d(side * max(y_start_abs, min(y_end_abs, ya)), inset_mm=da, n_pts=88, cfg=cfg)
        s1 = _wing_ring_3d(side * max(y_start_abs, min(y_end_abs, yb)), inset_mm=db, n_pts=88, cfg=cfg)
        s0[:, 1] = side * ya
        s1[:, 1] = side * yb
        cav_pieces.append(loft_3d_sections([s0, s1]))
    shell = outer - m3d.Manifold.batch_boolean(cav_pieces, m3d.OpType.Add)

    internals = []
    web_fracs = [0.16, 0.58, 0.70] if has_servo_pocket else ([0.16, 0.42, 0.58, 0.70] if aileron_bay_range else [0.16, 0.42, 0.58, 0.80])
    for frac in web_fracs:
        x0 = wing_le_x_at_y(y_start_abs, cfg) + frac * wing_chord_at_y(y_start_abs, cfg)
        x1 = wing_le_x_at_y(y_end_abs, cfg) + frac * wing_chord_at_y(y_end_abs, cfg)
        ang = math.degrees(math.atan2(x1 - x0, seg_len)) * side
        internals.append(
            m3d.Manifold.cube([cfg.rib_thickness_mm, seg_len + 1.0, 54.0], center=True)
            .rotate([0.0, 0.0, -ang])
            .translate([0.5 * (x0 + x1), side * 0.5 * (y_start_abs + y_end_abs), 0.0])
        )

    n_intervals = max(2, round(seg_len / cfg.rib_target_pitch_mm))
    for k in range(1, n_intervals):
        yr = y_start_abs + (k / n_intervals) * seg_len
        if has_servo_pocket and abs(yr - cfg.wing_servo_y_mm) < 22.0:
            continue
        if aileron_bay_range is not None and abs(yr - aileron_bay_range[0]) < 4.0:
            continue
        r_lo = _wing_ring_3d(side * (yr - 1.75), inset_mm=w * 0.50, n_pts=72, cfg=cfg)
        r_mid = _wing_ring_3d(side * yr, inset_mm=w * 0.50, n_pts=72, cfg=cfg)
        r_hi = _wing_ring_3d(side * (yr + 1.75), inset_mm=w * 0.50, n_pts=72, cfg=cfg)
        h_lo = _wing_ring_3d(side * (yr - 1.60), inset_mm=w * 0.42, n_pts=72, cfg=cfg)
        h_mid = _wing_ring_3d(side * yr, inset_mm=2.2, n_pts=72, cfg=cfg)
        h_hi = _wing_ring_3d(side * (yr + 1.60), inset_mm=w * 0.42, n_pts=72, cfg=cfg)
        internals.append(loft_3d_sections([r_lo, r_mid, r_hi]) - loft_3d_sections([h_lo, h_mid, h_hi]))

    if cove_wall is not None:
        internals.append(cove_wall)

    bores = []
    extra_spigots = []
    slot_cuts = []
    sleeve_t = 0.58
    lip_len = 5.50
    slot_d = 5.80
    outboard_is_male = abs(y_end_abs - cfg.w3_y_end_mm) > 1.0  # W1 (189) & W2 (396) Male Spigot outboard; W3 (535) Female Slot!

    # Inboard (y_start_abs) Female Airfoil Perimeter Receiving Slot + Inner Backing Wall (receives F2 / 03-04 / W2 spigots!)
    internals.append(
        _wing_annular_collar_mf(side * y_start_abs, side * (y_start_abs + slot_d + 0.9), y_start_abs, y_start_abs + 6.4, 0.50, 3.00, 0.0, 84, cfg)
    )
    slot_cuts.append(
        _wing_annular_collar_mf(side * (y_start_abs - 0.3), side * (y_start_abs + slot_d), y_start_abs, y_start_abs + 6.4, 0.62, 2.18, 0.0, 84, cfg)
    )

    if outboard_is_male:
        # Outboard (+5.50 mm extra length: y_end_abs .. y_end_abs + 5.50) Male Airfoil Stepped Spigot Collar!
        extra_spigots.append(
            _wing_annular_collar_mf(side * (y_end_abs - 0.6), side * (y_end_abs + lip_len), y_end_abs, y_end_abs + 6.4, 0.90, 1.90, 0.06, 84, cfg)
        )
    else:
        # W3 outboard tip (Y = 535.0 mm): 4.80 mm deep Female Airfoil Receiving Slot receiving W4 Winglet's inboard spigot!
        internals.append(
            _wing_annular_collar_mf(side * (y_end_abs - 5.6), side * y_end_abs, y_end_abs - 6.0, y_end_abs, 0.50, 2.95, 0.0, 84, cfg)
        )
        slot_cuts.append(
            _wing_annular_collar_mf(side * (y_end_abs - 4.8), side * (y_end_abs + 0.3), y_end_abs - 6.0, y_end_abs, 0.62, 2.18, 0.0, 84, cfg)
        )

    if has_spar:
        y_sp_end = min(y_end_abs, spar_blind_end_abs) if spar_blind_end_abs else y_end_abs
        if y_sp_end > y_start_abs:
            ext_end = y_sp_end + (1.5 if spar_blind_end_abs else 0.0)
            internals.append(
                _cyl_along_y(cfg.spar_x_mm, cfg.spar_z_mm, side * y_start_abs, side * min(y_end_abs, ext_end), 0.5 * cfg.spar_slip_bore_mm + sleeve_t)
            )
            internals.append(
                _cyl_along_y(cfg.spar_x_mm, cfg.spar_z_mm, side * y_start_abs, side * (y_start_abs + slot_d + 1.0), 7.95)
            )
            slot_cuts.append(
                _cyl_along_y(cfg.spar_x_mm, cfg.spar_z_mm, side * (y_start_abs - 0.5), side * (y_start_abs + slot_d), 7.15)
            )
            sp_bore_end = y_sp_end + (0.0 if spar_blind_end_abs else (lip_len + 1.0 if outboard_is_male else 1.0))
            if (not spar_blind_end_abs) and outboard_is_male:
                extra_spigots.append(
                    _cyl_along_y(cfg.spar_x_mm, cfg.spar_z_mm, side * (y_end_abs - 0.8), side * (y_end_abs + lip_len), 6.95)
                )
            bores.append(
                _cyl_along_y(cfg.spar_x_mm, cfg.spar_z_mm, side * (y_start_abs - 1.0), side * sp_bore_end, 0.5 * cfg.spar_slip_bore_mm)
            )

    if has_rear_pin:
        y_pn_end = min(y_end_abs, pin_blind_end_abs) if pin_blind_end_abs else y_end_abs
        if y_pn_end > y_start_abs:
            ext_end = y_pn_end + (1.5 if pin_blind_end_abs else 0.0)
            internals.append(
                _cyl_along_y(cfg.rear_pin_x_mm, cfg.rear_pin_z_mm, side * y_start_abs, side * min(y_end_abs, ext_end), 0.5 * cfg.rear_pin_slip_bore_mm + sleeve_t)
            )
            internals.append(
                _cyl_along_y(cfg.rear_pin_x_mm, cfg.rear_pin_z_mm, side * y_start_abs, side * (y_start_abs + slot_d + 1.0), 4.90)
            )
            slot_cuts.append(
                _cyl_along_y(cfg.rear_pin_x_mm, cfg.rear_pin_z_mm, side * (y_start_abs - 0.5), side * (y_start_abs + slot_d), 4.10)
            )
            pn_bore_end = y_pn_end + (0.0 if pin_blind_end_abs else (lip_len + 1.0 if outboard_is_male else 1.0))
            if (not pin_blind_end_abs) and outboard_is_male:
                extra_spigots.append(
                    _cyl_along_y(cfg.rear_pin_x_mm, cfg.rear_pin_z_mm, side * (y_end_abs - 0.8), side * (y_end_abs + lip_len), 3.90)
                )
            bores.append(
                _cyl_along_y(cfg.rear_pin_x_mm, cfg.rear_pin_z_mm, side * (y_start_abs - 1.0), side * pn_bore_end, 0.5 * cfg.rear_pin_slip_bore_mm)
            )

    if has_wire_conduit:
        y_w_end = min(y_end_abs, 240.5)
        if y_w_end > y_start_abs:
            internals.append(_cyl_along_y(cfg.wire_conduit_x_mm, cfg.wire_conduit_z_mm, side * y_start_abs, side * y_w_end, 3.85))
            internals.append(
                _cyl_along_y(cfg.wire_conduit_x_mm, cfg.wire_conduit_z_mm, side * y_start_abs, side * (y_start_abs + slot_d + 1.0), 4.95)
            )
            slot_cuts.append(
                _cyl_along_y(cfg.wire_conduit_x_mm, cfg.wire_conduit_z_mm, side * (y_start_abs - 0.5), side * (y_start_abs + slot_d), 4.10)
            )
            w_outboard_through = y_end_abs < 240.0
            if w_outboard_through and outboard_is_male:
                extra_spigots.append(
                    _cyl_along_y(cfg.wire_conduit_x_mm, cfg.wire_conduit_z_mm, side * (y_end_abs - 0.8), side * (y_end_abs + lip_len), 3.90)
                )
            w_bore_end = (y_end_abs + lip_len + 1.0) if (w_outboard_through and outboard_is_male) else (y_w_end + 0.5)
            bores.append(_cyl_along_y(cfg.wire_conduit_x_mm, cfg.wire_conduit_z_mm, side * (y_start_abs - 1.0), side * w_bore_end, 3.10))

    # Open-Underside Drop-In Exact TowerPro MG90S Bay (22.80 x 12.20 mm, 16.50 mm depth, 27.50 mm M2 pitch)
    # + Full-Depth Forward-Side Drop-In Servo-Wire Channel curving around inboard M2 pillar into internal wire conduit!
    if has_servo_pocket:
        sy_c = side * cfg.wing_servo_y_mm
        sx_c = cfg.wing_servo_x_mm
        z_seat = cfg.wing_servo_seat_z_mm  # -9.00 mm
        hp = 0.5 * cfg.mg90s_hole_pitch_mm  # 13.75 mm (27.50 mm exact!)
        pocket_d = cfg.mg90s_bottom_to_tab_mm + 0.30  # 16.80 mm
        # Sealed internal MG90S housing + forward wire-channel wall + solid M2 screw-port pillars
        internals.append(_box_centered(sx_c - 1.6, sy_c - side * 1.0, -1.0, 19.2, 39.2, 20.0))
        # Open-underside forward-side servo-wire drop-in channel (X = 108.2 mm, |Y| = 240.0..278.0 mm) + Pitot rib bore + lateral entry!
        bores.append(_box_centered(sx_c - 7.8, side * 259.0, 0.5 * (-20.0 + 2.2), 3.6, 38.4, 22.2))
        bores.append(_cyl_along_y(sx_c - 7.8, -0.5, side * 274.0, side * 336.0, 1.8, 20))
        bores.append(_box_centered(sx_c - 3.8, side * 240.8, -1.2, 11.2, 3.4, 5.8))
        # 1. Open underside ear recess (33.20 mm spanwise x 13.00 mm chordwise for 32.20 x 12.20 mm tabs)
        bores.append(_box_centered(sx_c, sy_c, 0.5 * (-20.0 + z_seat), 13.00, 33.20, z_seat - (-20.0)))
        # 2. Inner MG90S lower-case pocket (23.30 mm spanwise x 12.60 mm chordwise x 16.80 mm depth above z_seat)
        bores.append(_box_centered(sx_c, sy_c, 0.5 * (-20.0 + z_seat + pocket_d), cfg.mg90s_body_w_mm + 0.40, cfg.mg90s_body_l_mm + 0.50, (z_seat + pocket_d) - (-20.0)))
        # 3. 2x Precision Vertical M2 Screw Ports (Ø1.80 mm, 8.5 mm solid thread engagement below Z = -0.50 mm!)
        for dy_h in (-hp, hp):
            bores.append(_cyl_along_z(sx_c, sy_c + dy_h, -20.0, z_seat + 8.5, 0.90, 28))

    assy = shell + (m3d.Manifold.batch_boolean(internals, m3d.OpType.Add) ^ outer)
    if extra_spigots:
        assy = assy + m3d.Manifold.batch_boolean(extra_spigots, m3d.OpType.Add)
    if cove_cut is not None:
        assy = assy - cove_cut
    all_cuts = bores + slot_cuts
    if all_cuts:
        assy = assy - m3d.Manifold.batch_boolean(all_cuts, m3d.OpType.Add)

    rot_x = -90.0 if side > 0 else 90.0
    prt = orient_manifold_for_print(assy, rot_xyz=(rot_x, 0.0, 0.0))
    return assy, prt


def build_blended_winglet(side: int = 1, cfg: AeroTri1200Config = CFG) -> tuple[m3d.Manifold, m3d.Manifold]:
    y0 = cfg.w3_y_end_mm
    dy_tot = cfg.winglet_span_y_mm
    dz_tot = cfg.winglet_rise_z_mm
    c0 = wing_chord_at_y(y0, cfg)
    c_tip = cfg.winglet_tip_chord_mm
    x_le0 = wing_le_x_at_y(y0, cfg)

    root_ref = wing_section_xz_at_y(y0, cfg, n_half=44)
    z_shift0 = float(np.mean(root_ref[:, 1]) - np.mean(naca4_blunt_coords(
        c0, cfg.airfoil_camber_m, cfg.airfoil_camber_p, cfg.airfoil_thickness_t, cfg.te_blunt_thickness_mm, 44
    )[:, 1]))

    n_sec = 10
    n_pts = 84
    outer_secs, inner_secs = [], []
    for k in range(n_sec):
        u = k / (n_sec - 1)
        y_abs = y0 + u * dy_tot
        z_off = dz_tot * (0.68 * u + 0.32 * (u**1.6))
        x_off = cfg.winglet_sweep_x_mm * (u**1.25)
        chord = c0 + (c_tip - c0) * (u**1.1)
        roll_deg = 32.0 * (u**1.2)

        base2 = naca4_blunt_coords(
            chord_mm=chord,
            m=cfg.airfoil_camber_m * (1.0 - 0.7 * u),
            p=cfg.airfoil_camber_p,
            t=cfg.airfoil_thickness_t * (1.0 - 0.18 * u),
            te_thick_mm=cfg.te_blunt_thickness_mm,
            n_half=44,
        )
        ring_out2 = _resample_ring(base2, n_pts)
        inset_d = 2.8 if k == 0 else (1.6 if k == n_sec - 1 else cfg.skin_wall_mm)
        ring_in2 = _inset_2d_ring(base2, inset_d, n_pts)

        def to_3d(r2: np.ndarray) -> np.ndarray:
            rr = math.radians(roll_deg)
            x3 = x_le0 + x_off + r2[:, 0]
            y_loc = y_abs - r2[:, 1] * math.sin(rr) * 0.35
            z_loc = z_shift0 + z_off + r2[:, 1] * math.cos(rr)
            return np.column_stack([x3, side * y_loc, z_loc])

        outer_secs.append(to_3d(ring_out2))
        if k < n_sec - 1:
            inner_secs.append(to_3d(ring_in2))

    inner_secs[0][:, 1] -= side * 0.15
    outer = loft_3d_sections(outer_secs)
    cavity = loft_3d_sections(inner_secs)
    shell = outer - cavity

    x_w0 = x_le0 + 0.42 * c0
    x_w1 = x_le0 + cfg.winglet_sweep_x_mm + 0.42 * c_tip
    ang = math.degrees(math.atan2(x_w1 - x_w0, dy_tot)) * side
    web = (
        m3d.Manifold.cube([cfg.rib_thickness_mm, dy_tot + 6.0, dz_tot + 40.0], center=True)
        .rotate([0.0, 0.0, -ang])
        .translate([0.5 * (x_w0 + x_w1), side * (y0 + 0.5 * dy_tot), 0.5 * dz_tot])
    )
    assy = shell + (web ^ outer)
    wl_spigot = _wing_annular_collar_mf(
        side * (y0 + 0.6), side * (y0 - 4.50), y0 - 6.0, y0, 0.90, 1.90, 0.06, 84, cfg
    )
    assy = assy + wl_spigot
    rot_x = -90.0 if side > 0 else 90.0
    prt = orient_manifold_for_print(assy, rot_xyz=(rot_x, 0.0, 0.0))
    return assy, prt


def build_aileron_segment(
    y_start_abs: float,
    y_end_abs: float,
    side: int = 1,
    has_control_horn_slot: bool = True,
    cfg: AeroTri1200Config = CFG,
) -> tuple[m3d.Manifold, m3d.Manifold]:
    """PARTS 20-23: Beveled Aileron Segments with Horn Slot + 2x M2 Control-Horn Screw Ports."""
    n_pts = 72

    def ail_ring(y_abs: float, inset_mm: float = 0.0) -> np.ndarray:
        pts2 = wing_section_xz_at_y(y_abs, cfg, n_half=52)
        chord = wing_chord_at_y(y_abs, cfg)
        x_le = wing_le_x_at_y(y_abs, cfg)
        _, z_hinge = aileron_hinge_xz_at_y(y_abs, cfg)
        x_cut = x_le + (1.0 - cfg.aileron_chord_frac) * chord
        bevel_clip = ShpPolygon(
            [
                (x_cut - 2.0, z_hinge),
                (x_cut + 2.4, z_hinge + 25.0),
                (x_le + chord + 10.0, z_hinge + 25.0),
                (x_le + chord + 10.0, z_hinge - 25.0),
                (x_cut + 2.4, z_hinge - 25.0),
            ]
        )
        poly = ShpPolygon(_clean_2d_ring(pts2)).intersection(bevel_clip)
        if poly.geom_type == "MultiPolygon":
            poly = max(poly.geoms, key=lambda g: g.area)
        raw2 = np.asarray(poly.exterior.coords[:-1], dtype=np.float64)
        r2 = _inset_2d_ring(raw2, inset_mm, n_pts) if inset_mm > 1e-5 else _resample_ring(raw2, n_pts)
        return np.column_stack([r2[:, 0], np.full(n_pts, side * y_abs), r2[:, 1]])

    ys = np.linspace(y_start_abs, y_end_abs, 6)
    outer = loft_3d_sections([ail_ring(y, 0.0) for y in ys])
    cav = loft_3d_sections([ail_ring(y_start_abs + 0.85, cfg.skin_wall_mm), ail_ring(y_end_abs - 0.85, cfg.skin_wall_mm)])
    shell = outer - cav

    x_h0, z_h0 = aileron_hinge_xz_at_y(y_start_abs, cfg)
    x_h1, z_h1 = aileron_hinge_xz_at_y(y_end_abs, cfg)
    seg_len = y_end_abs - y_start_abs
    ang_h = math.degrees(math.atan2(x_h1 - x_h0, seg_len)) * side
    pitch_x = math.degrees(math.atan2(z_h1 - z_h0, seg_len)) * side
    ym = side * 0.5 * (y_start_abs + y_end_abs)
    xm_h, zm_h = 0.5 * (x_h0 + x_h1), 0.5 * (z_h0 + z_h1)

    pin_sleeve = (
        m3d.Manifold.cylinder(seg_len, 0.5 * cfg.hinge_pin_bore_mm + 0.65, 0.5 * cfg.hinge_pin_bore_mm + 0.65, 36)
        .rotate([-90.0 * side, 0.0, 0.0])
        .translate([0.0, -0.5 * side * seg_len, 0.0])
        .rotate([pitch_x, 0.0, -ang_h])
        .translate([xm_h, ym, zm_h])
    )
    pin_bore = (
        m3d.Manifold.cylinder(seg_len + 4.0, 0.5 * cfg.hinge_pin_bore_mm, 0.5 * cfg.hinge_pin_bore_mm, 36)
        .rotate([-90.0 * side, 0.0, 0.0])
        .translate([0.0, -0.5 * side * (seg_len + 4.0), 0.0])
        .rotate([pitch_x, 0.0, -ang_h])
        .translate([xm_h, ym, zm_h])
    )
    web = (
        m3d.Manifold.cube([cfg.rib_thickness_mm, seg_len, 24.0], center=True)
        .rotate([0.0, 0.0, -ang_h])
        .translate([xm_h + 13.0, ym, zm_h])
    )

    internals = [pin_sleeve, web]
    if has_control_horn_slot:
        yh = side * (y_start_abs + 18.0)
        xh_horn, zh_horn = aileron_hinge_xz_at_y(y_start_abs + 18.0, cfg)
        internals.append(_box_centered(xh_horn + 10.0, yh, zh_horn - 1.5, 19.0, 8.6, 12.0))

    assy = (shell + (m3d.Manifold.batch_boolean(internals, m3d.OpType.Add) ^ outer)) - pin_bore
    if has_control_horn_slot:
        yh = side * (y_start_abs + 18.0)
        xh_horn, zh_horn = aileron_hinge_xz_at_y(y_start_abs + 18.0, cfg)
        assy = (
            assy
            - _box_centered(xh_horn + 10.0, yh, zh_horn - 3.5, 14.0, 1.6, 8.0)
            - _cyl_along_z(xh_horn + 6.0, yh + side * 2.5, zh_horn - 12.0, zh_horn + 2.0, 0.925, 24)
            - _cyl_along_z(xh_horn + 14.0, yh + side * 2.5, zh_horn - 12.0, zh_horn + 2.0, 0.925, 24)
        )

    rot_x = -90.0 if side > 0 else 90.0
    prt = orient_manifold_for_print(assy, rot_xyz=(rot_x, 0.0, 0.0))
    return assy, prt


# ---------------------------------------------------------------------------
# 2. 313.0 mm Span V-Tail Fins & Ruddervators
# ---------------------------------------------------------------------------

def _vtail_local_ring_3d(
    s_mm: float,
    inset_mm: float = 0.0,
    clip_mode: str = "fin",
    n_pts: int = 84,
    cfg: AeroTri1200Config = CFG,
) -> np.ndarray:
    u = max(0.0, min(1.0, s_mm / cfg.vtail_slant_span_mm))
    chord = cfg.vtail_root_chord_mm + u * (cfg.vtail_tip_chord_mm - cfg.vtail_root_chord_mm)
    x_le = cfg.vtail_le_sweep_mm * u
    pts2 = naca4_blunt_coords(chord_mm=chord, m=0.0, p=0.4, t=0.105, te_thick_mm=1.00, n_half=46)
    pts2[:, 0] += x_le

    if clip_mode == "ruddervator":
        x_h = x_le + (1.0 - cfg.vtail_ruddervator_frac) * chord
        bevel = ShpPolygon(
            [(x_h - 1.8, 0.0), (x_h + 2.0, 20.0), (x_le + chord + 5.0, 20.0), (x_le + chord + 5.0, -20.0), (x_h + 2.0, -20.0)]
        )
        poly = ShpPolygon(_clean_2d_ring(pts2)).intersection(bevel)
        pts2 = np.asarray(poly.exterior.coords[:-1], dtype=np.float64)

    r2 = _inset_2d_ring(pts2, inset_mm, n_pts) if inset_mm > 1e-5 else _resample_ring(pts2, n_pts)
    return np.column_stack([r2[:, 0], r2[:, 1], np.full(n_pts, s_mm)])


def _transform_vtail_to_aircraft(local_mf: m3d.Manifold, side: int, cfg: AeroTri1200Config = CFG) -> m3d.Manifold:
    rx = -side * (90.0 - cfg.vtail_dihedral_deg)
    return local_mf.rotate([rx, 0.0, 0.0]).translate(
        [cfg.vtail_le_x_mm, side * cfg.vtail_root_y_mm, cfg.tail_boom_z_mm + cfg.vtail_root_z_offset_mm]
    )


def build_vtail_fin(side: int = 1, cfg: AeroTri1200Config = CFG) -> tuple[m3d.Manifold, m3d.Manifold]:
    span = cfg.vtail_slant_span_mm
    swp = cfg.vtail_le_sweep_mm
    ss = np.linspace(0.0, span, 9)
    outer = loft_3d_sections([_vtail_local_ring_3d(s, 0.0, "fin", 84, cfg) for s in ss])
    cav = loft_3d_sections(
        [
            _vtail_local_ring_3d(-0.2, 2.4, "fin", 84, cfg),
            _vtail_local_ring_3d(1.0, 2.4, "fin", 84, cfg),
            _vtail_local_ring_3d(3.4, cfg.skin_wall_mm, "fin", 84, cfg),
            _vtail_local_ring_3d(span - 1.2, cfg.skin_wall_mm, "fin", 84, cfg),
        ]
    )
    shell = outer - cav

    s_c0, s_c1 = 14.0, 167.0
    len_c = s_c1 - s_c0
    zc_m = 0.5 * (s_c0 + s_c1)
    x_c0 = swp * (s_c0 / span) + 0.68 * (cfg.vtail_root_chord_mm + (s_c0 / span) * (cfg.vtail_tip_chord_mm - cfg.vtail_root_chord_mm))
    x_c1 = swp * (s_c1 / span) + 0.68 * (cfg.vtail_root_chord_mm + (s_c1 / span) * (cfg.vtail_tip_chord_mm - cfg.vtail_root_chord_mm))
    ang_c = math.degrees(math.atan2(x_c1 - x_c0, len_c))
    cove_cut = (
        m3d.Manifold.cube([64.0, 30.0, len_c], center=True)
        .rotate([0.0, ang_c, 0.0])
        .translate([0.5 * (x_c0 + x_c1) + 32.0, 0.0, zc_m])
    )
    cove_wall = (
        m3d.Manifold.cube([0.75, 24.0, len_c + 2.0], center=True)
        .rotate([0.0, ang_c, 0.0])
        .translate([0.5 * (x_c0 + x_c1) - 0.25, 0.0, zc_m])
    )

    internals = [cove_wall]
    for frac in (0.20, 0.48):
        xw0 = frac * cfg.vtail_root_chord_mm
        xw1 = swp + frac * cfg.vtail_tip_chord_mm
        ang_w = math.degrees(math.atan2(xw1 - xw0, span))
        internals.append(
            m3d.Manifold.cube([cfg.rib_thickness_mm, 24.0, span], center=True)
            .rotate([0.0, ang_w, 0.0])
            .translate([0.5 * (xw0 + xw1), 0.0, 0.5 * span])
        )

    spar_sleeve = m3d.Manifold.cylinder(96.0, 2.15 + 0.65, 2.15 + 0.65, 36).translate([32.0, 0.0, 0.0])
    spar_bore = m3d.Manifold.cylinder(95.0, 2.15, 2.15, 36).translate([32.0, 0.0, -0.5])
    internals.append(spar_sleeve)

    local_fin = (shell + (m3d.Manifold.batch_boolean(internals, m3d.OpType.Add) ^ outer)) - cove_cut - spar_bore
    prt = orient_manifold_for_print(local_fin, rot_xyz=(0.0, 0.0, 0.0))
    assy = _transform_vtail_to_aircraft(local_fin, side, cfg)
    return assy, prt


def build_vtail_ruddervator(side: int = 1, cfg: AeroTri1200Config = CFG) -> tuple[m3d.Manifold, m3d.Manifold]:
    """PARTS 26 & 27: V-Tail Ruddervator with Horn Slot + 2x M2 Control-Horn Screw Ports."""
    s0, s1 = 15.0, 166.0
    slen = s1 - s0
    span = cfg.vtail_slant_span_mm
    swp = cfg.vtail_le_sweep_mm
    ss = np.linspace(s0, s1, 6)
    outer = loft_3d_sections([_vtail_local_ring_3d(s, 0.0, "ruddervator", 64, cfg) for s in ss])
    cav = loft_3d_sections(
        [
            _vtail_local_ring_3d(s0 + 0.85, cfg.skin_wall_mm, "ruddervator", 64, cfg),
            _vtail_local_ring_3d(s1 - 0.85, cfg.skin_wall_mm, "ruddervator", 64, cfg),
        ]
    )
    shell = outer - cav

    xh0 = swp * (s0 / span) + 0.715 * (cfg.vtail_root_chord_mm + (s0 / span) * (cfg.vtail_tip_chord_mm - cfg.vtail_root_chord_mm))
    xh1 = swp * (s1 / span) + 0.715 * (cfg.vtail_root_chord_mm + (s1 / span) * (cfg.vtail_tip_chord_mm - cfg.vtail_root_chord_mm))
    ang_h = math.degrees(math.atan2(xh1 - xh0, slen))
    xm, zm = 0.5 * (xh0 + xh1), 0.5 * (s0 + s1)

    pin_sleeve = (
        m3d.Manifold.cylinder(slen, 0.5 * cfg.hinge_pin_bore_mm + 0.60, 0.5 * cfg.hinge_pin_bore_mm + 0.60, 32)
        .translate([0.0, 0.0, -0.5 * slen])
        .rotate([0.0, ang_h, 0.0])
        .translate([xm, 0.0, zm])
    )
    pin_bore = (
        m3d.Manifold.cylinder(slen + 4.0, 0.5 * cfg.hinge_pin_bore_mm, 0.5 * cfg.hinge_pin_bore_mm, 32)
        .translate([0.0, 0.0, -0.5 * (slen + 4.0)])
        .rotate([0.0, ang_h, 0.0])
        .translate([xm, 0.0, zm])
    )
    # Note: outboard face on Right V-tail fin (+1) is +Y_local; on Left fin (-1) is -Y_local!
    horn_boss = _box_centered(xh0 + 8.0, 0.0, s0 + 14.0, 16.0, 9.0, 8.6)
    horn_slot = _box_centered(xh0 + 8.0, side * 2.5, s0 + 14.0, 12.0, 6.0, 1.5)
    m2_h1 = _cyl_along_y(xh0 + 5.0, s0 + 14.0 + 2.2, -6.0, 6.0, 0.925, 24)
    m2_h2 = _cyl_along_y(xh0 + 11.0, s0 + 14.0 + 2.2, -6.0, 6.0, 0.925, 24)

    local_rv = (shell + ((pin_sleeve + horn_boss) ^ outer)) - pin_bore - horn_slot - m2_h1 - m2_h2
    prt = orient_manifold_for_print(local_rv, rot_xyz=(0.0, 0.0, 0.0))
    assy = _transform_vtail_to_aircraft(local_rv, side, cfg)
    return assy, prt


# ---------------------------------------------------------------------------
# 3. Single-Wall Ribbed ROC Fuselage (F1, F2, F3, F4) with M3 Bulkhead & Canopy Screw Ports
# ---------------------------------------------------------------------------

def _fuselage_ring_3d(x_mm: float, inset_mm: float = 0.0, n_pts: int = 88, cfg: AeroTri1200Config = CFG) -> np.ndarray:
    pts2 = fuselage_yz_ring(x_mm, n_pts=n_pts, cfg=cfg)
    pts2 = _inset_2d_ring(pts2, inset_mm, n_pts) if inset_mm > 1e-5 else _resample_ring(pts2, n_pts)
    return np.column_stack([np.full(len(pts2), float(x_mm)), pts2[:, 0], pts2[:, 1]])


def build_fuselage_f1_nose_dome(cfg: AeroTri1200Config = CFG) -> tuple[m3d.Manifold, m3d.Manifold]:
    """PART 08b: Forward 6S Battery Bay (X = -145..+4 mm => 149.0 mm tall!) with M3 Hood & Bulkhead Ports."""
    x0, x1 = cfg.fuse_x_nose_mm, cfg.fuse_x_f1_f2_mm
    xs = np.linspace(x0, x1, 12)
    outer = loft_3d_sections([_fuselage_ring_3d(x, 0.0, 88, cfg) for x in xs])

    cav_secs = [
        _fuselage_ring_3d(x0 - 0.2, 1.15, 88, cfg),
        _fuselage_ring_3d(x0 + 6.4, 1.15, 88, cfg),
        _fuselage_ring_3d(x0 + 8.8, 0.48, 88, cfg),
        _fuselage_ring_3d(-85.0, 0.48, 88, cfg),
        _fuselage_ring_3d(-38.0, 0.48, 88, cfg),
        _fuselage_ring_3d(x1 - 3.6, 0.48, 88, cfg),
        _fuselage_ring_3d(x1 - 0.85, 4.2, 88, cfg),
        _fuselage_ring_3d(x1 + 0.2, 4.2, 88, cfg),
    ]
    shell = outer - loft_3d_sections(cav_secs)

    cx0, cx1 = cfg.canopy_x_fwd_mm, cfg.canopy_x_aft_mm
    cx_mid, clen = 0.5 * (cx0 + cx1), cx1 - cx0
    internals = [
        _box_centered(0.5 * ((x0 + 7.0) + (x1 - 1.0)), 0.0, -46.0, (x1 - 1.0) - (x0 + 7.0), 74.0, 1.2),
        _box_centered(0.5 * ((x0 + 7.0) + (x1 - 2.0)), -23.5, -42.0, (x1 - 2.0) - (x0 + 7.0), 1.2, 8.0),
        _box_centered(0.5 * ((x0 + 7.0) + (x1 - 2.0)),  23.5, -42.0, (x1 - 2.0) - (x0 + 7.0), 1.2, 8.0),
        _box_centered(cx_mid, -24.5, 8.0, clen + 6.0, 2.2, 14.0),
        _box_centered(cx_mid,  24.5, 8.0, clen + 6.0, 2.2, 14.0),
        # Aft M3 Canopy Retention Boss (at X = -2.0 mm) + 3x M3 Bulkhead Screw Bosses at X = +4.0 mm!
        _box_centered(-1.5, 0.0, 10.5, 5.0, 14.0, 7.0),
        _box_centered(x1 - 4.0, -42.0, -22.0, 8.0, 8.0, 8.0),
        _box_centered(x1 - 4.0,  42.0, -22.0, 8.0, 8.0, 8.0),
        _box_centered(x1 - 4.0,   0.0, -52.0, 8.0, 10.0, 8.0),
    ]
    cuts = [
        _box_centered(cx_mid, 0.0, 12.0, clen, 47.0, 20.0),
        _cyl_along_y(x0 + 3.0, -20.0, -50.0, 50.0, 1.625, 24),
        _cyl_along_z(-2.0, 0.0, 4.0, 20.0, 1.30, 24),
        _cyl_along_x(-42.0, -22.0, x1 - 9.0, x1 + 1.0, 1.625, 24),
        _cyl_along_x( 42.0, -22.0, x1 - 9.0, x1 + 1.0, 1.625, 24),
        _cyl_along_x(  0.0, -52.0, x1 - 9.0, x1 + 1.0, 1.625, 24),
    ]

    assy = (shell + (m3d.Manifold.batch_boolean(internals, m3d.OpType.Add) ^ outer)) - m3d.Manifold.batch_boolean(cuts, m3d.OpType.Add)
    f1_aft_spigot = (
        (
            loft_3d_sections([_fuselage_ring_3d(x1 - 0.6, 0.90, 88, cfg), _fuselage_ring_3d(x1 + 5.5, 0.96, 88, cfg)])
            - loft_3d_sections([_fuselage_ring_3d(x1 - 0.9, 1.90, 88, cfg), _fuselage_ring_3d(x1 + 5.8, 1.90, 88, cfg)])
        )
        ^ _box_centered(x1 + 2.5, 0.0, -34.0, 16.0, 120.0, 60.0)
    )
    assy = assy + f1_aft_spigot
    prt = orient_manifold_for_print(assy, rot_xyz=(0.0, -90.0, 0.0))
    return assy, prt


def build_fuselage_f2_center_bay(cfg: AeroTri1200Config = CFG) -> tuple[m3d.Manifold, m3d.Manifold]:
    """PART 09: Center Swept-Wing Root & H7 FC Bay (X = +4..+182 mm) with M3 Bulkhead & 30.5x30.5 FC Screw Ports."""
    x0, x1 = cfg.fuse_x_f1_f2_mm, cfg.fuse_x_f2_f3_mm
    xs = np.linspace(x0, x1, 10)
    fuse_outer = loft_3d_sections([_fuselage_ring_3d(x, 0.0, 88, cfg) for x in xs])

    wing_root_outer = loft_3d_sections(
        [
            _wing_ring_3d(-cfg.fuse_half_width_mm, 0.0, n_pts=88, cfg=cfg),
            _wing_ring_3d(0.0, 0.0, n_pts=88, cfg=cfg),
            _wing_ring_3d(cfg.fuse_half_width_mm, 0.0, n_pts=88, cfg=cfg),
        ]
    )
    wing_root_cav = loft_3d_sections(
        [
            _wing_ring_3d(-(cfg.fuse_half_width_mm - 0.85), 0.55, n_pts=88, cfg=cfg),
            _wing_ring_3d(0.0, 0.55, n_pts=88, cfg=cfg),
            _wing_ring_3d(cfg.fuse_half_width_mm - 0.85, 0.55, n_pts=88, cfg=cfg),
        ]
    )
    clip_x = _box_centered(0.5 * (x0 + x1), 0.0, 0.0, x1 - x0, 130.0, 140.0)
    clip_cav_x = _box_centered(0.5 * (x0 + x1), 0.0, 0.0, x1 - x0 - 1.7, 130.0, 140.0)
    outer = fuse_outer + (wing_root_outer ^ clip_x)

    cav_secs = [
        _fuselage_ring_3d(x0 - 0.2, 4.2, 88, cfg),
        _fuselage_ring_3d(x0 + 0.85, 4.2, 88, cfg),
        _fuselage_ring_3d(x0 + 3.5, 0.48, 88, cfg),
        _fuselage_ring_3d(100.0, 0.48, 88, cfg),
        _fuselage_ring_3d(x1 - 3.5, 0.48, 88, cfg),
        _fuselage_ring_3d(x1 - 0.85, 4.2, 88, cfg),
        _fuselage_ring_3d(x1 + 0.2, 4.2, 88, cfg),
    ]
    shell = outer - loft_3d_sections(cav_secs) - (wing_root_cav ^ clip_cav_x)

    tsq = cfg.tail_boom_clamp_mm
    tb_len = x1 - cfg.tail_boom_x_fwd_mm
    tb_xc = 0.5 * (cfg.tail_boom_x_fwd_mm + x1)
    internals = [
        _box_centered(0.5 * ((x0 + 7.0) + (x1 - 7.0)), 0.0, -46.0, (x1 - 7.0) - (x0 + 7.0), 68.0, 1.4),
        _cyl_along_y(cfg.spar_x_mm, cfg.spar_z_mm, -47.0, 47.0, 0.5 * cfg.spar_slip_bore_mm + 1.6),
        _box_centered(cfg.spar_x_mm, -28.0, -23.0, 14.0, 2.0, 46.0),
        _box_centered(cfg.spar_x_mm,  28.0, -23.0, 14.0, 2.0, 46.0),
        _cyl_along_y(cfg.rear_pin_x_mm, cfg.rear_pin_z_mm, -47.0, 47.0, 0.5 * cfg.rear_pin_slip_bore_mm + 1.3),
        _cyl_along_y(cfg.wire_conduit_x_mm, cfg.wire_conduit_z_mm, -47.0, 47.0, 3.6 + 0.8),
        _box_centered(tb_xc - 1.0, 0.0, cfg.tail_boom_z_mm, tb_len + 2.0, tsq + 3.4, tsq + 3.4),
        # M3 Bulkhead Screw Bosses at X = x0 (+4.0) and X = x1 (+182.0)
        _box_centered(x0 + 4.5, -42.0, -22.0, 9.0, 8.0, 8.0),
        _box_centered(x0 + 4.5,  42.0, -22.0, 9.0, 8.0, 8.0),
        _box_centered(x0 + 4.5,   0.0, -52.0, 9.0, 10.0, 8.0),
        _box_centered(x1 - 4.5, -40.0, -22.0, 9.0, 8.0, 8.0),
        _box_centered(x1 - 4.5,  40.0, -22.0, 9.0, 8.0, 8.0),
        _box_centered(x1 - 4.5,   0.0, -50.0, 9.0, 10.0, 8.0),
    ]
    cuts = [
        _cyl_along_y(cfg.spar_x_mm, cfg.spar_z_mm, -54.0, 54.0, 0.5 * cfg.spar_slip_bore_mm),
        _cyl_along_y(cfg.rear_pin_x_mm, cfg.rear_pin_z_mm, -54.0, 54.0, 0.5 * cfg.rear_pin_slip_bore_mm),
        _cyl_along_y(cfg.wire_conduit_x_mm, cfg.wire_conduit_z_mm, -54.0, 54.0, 3.6),
        _box_centered(tb_xc, 0.0, cfg.tail_boom_z_mm, tb_len + 6.0, tsq, tsq),
        _box_centered(44.0, -47.0, -18.0, 26.0, 10.0, 4.8),
        _box_centered(44.0,  47.0, -18.0, 26.0, 10.0, 4.8),
        # M3 self-tapping bulkhead screw ports (Ø2.5 mm tap bores)
        _cyl_along_x(-42.0, -22.0, x0 - 1.0, x0 + 9.0, 1.30, 24),
        _cyl_along_x( 42.0, -22.0, x0 - 1.0, x0 + 9.0, 1.30, 24),
        _cyl_along_x(  0.0, -52.0, x0 - 1.0, x0 + 9.0, 1.30, 24),
        _cyl_along_x(-40.0, -22.0, x1 - 9.0, x1 + 1.0, 1.30, 24),
        _cyl_along_x( 40.0, -22.0, x1 - 9.0, x1 + 1.0, 1.30, 24),
        _cyl_along_x(  0.0, -50.0, x1 - 9.0, x1 + 1.0, 1.30, 24),
    ]
    # 4x M3 (30.50 x 30.50 mm exact Matek H743-WING pattern) standoff bosses & screw ports at X = +63.0 mm!
    for sx in (-15.25, 15.25):
        for sy in (-15.25, 15.25):
            internals.append(_cyl_along_z(63.0 + sx, sy, -47.0, -43.1, 3.0, 24))
            cuts.append(_cyl_along_z(63.0 + sx, sy, -48.0, -42.5, 1.25, 24))

    assy = (shell + (m3d.Manifold.batch_boolean(internals, m3d.OpType.Add) ^ outer)) - m3d.Manifold.batch_boolean(cuts, m3d.OpType.Add)
    f2_fwd_slot_back = (
        loft_3d_sections([_fuselage_ring_3d(x0, 0.50, 88, cfg), _fuselage_ring_3d(x0 + 6.8, 0.50, 88, cfg)])
        - loft_3d_sections([_fuselage_ring_3d(x0 - 0.3, 3.10, 88, cfg), _fuselage_ring_3d(x0 + 7.1, 3.10, 88, cfg)])
    ) ^ _box_centered(x0 + 3.5, 0.0, -34.0, 16.0, 120.0, 60.0)
    f2_fwd_slot_cut = (
        loft_3d_sections([_fuselage_ring_3d(x0 - 0.3, 0.62, 88, cfg), _fuselage_ring_3d(x0 + 5.8, 0.62, 88, cfg)])
        - loft_3d_sections([_fuselage_ring_3d(x0 - 0.6, 2.18, 88, cfg), _fuselage_ring_3d(x0 + 6.1, 2.18, 88, cfg)])
    ) ^ _box_centered(x0 + 3.0, 0.0, -34.0, 16.0, 120.0, 60.0)

    # Straight-X aft female socket & slot built on fuselage_yz_ring(x1) so F3's straight-X spigot telescopes with 0.000 mm^3 interference!
    yz_x1_f2 = fuselage_yz_ring(x1, 88, cfg)
    def _f2_x1_ring(x_pos: float, ins: float) -> np.ndarray:
        return np.column_stack([np.full(88, x_pos), _inset_2d_ring(yz_x1_f2, ins, 88)])

    f2_aft_slot_back = (
        loft_3d_sections([_f2_x1_ring(x1 - 6.8, 0.50), _f2_x1_ring(x1, 0.50)])
        - loft_3d_sections([_f2_x1_ring(x1 - 7.1, 3.10), _f2_x1_ring(x1 + 0.3, 3.10)])
    ) ^ _box_centered(x1 - 3.5, 0.0, -38.0, 16.0, 120.0, 60.0)
    f2_aft_slot_cut = (
        loft_3d_sections([_f2_x1_ring(x1 - 5.8, 0.62), _f2_x1_ring(x1 + 0.3, 0.62)])
        - loft_3d_sections([_f2_x1_ring(x1 - 6.1, 2.18), _f2_x1_ring(x1 + 0.6, 2.18)])
    ) ^ _box_centered(x1 - 3.0, 0.0, -38.0, 16.0, 120.0, 60.0)

    yw = cfg.fuse_half_width_mm
    f2_wing_spigots = []
    f2_wing_bores = [
        _cyl_along_y(cfg.spar_x_mm, cfg.spar_z_mm, -(yw + 7.0), yw + 7.0, 0.5 * cfg.spar_slip_bore_mm),
        _cyl_along_y(cfg.rear_pin_x_mm, cfg.rear_pin_z_mm, -(yw + 7.0), yw + 7.0, 0.5 * cfg.rear_pin_slip_bore_mm),
        _cyl_along_y(cfg.wire_conduit_x_mm, cfg.wire_conduit_z_mm, -(yw + 7.0), yw + 7.0, 3.10),
    ]
    for sgn in (-1, 1):
        f2_wing_spigots.append(
            _wing_annular_collar_mf(sgn * (yw - 0.6), sgn * (yw + 5.50), yw, yw + 6.4, 0.90, 1.90, 0.06, 84, cfg)
            ^ _box_centered(0.5 * (x0 + x1), sgn * (yw + 2.5), 0.0, x1 - x0 - 1.6, 16.0, 120.0)
        )
        f2_wing_spigots.append(_cyl_along_y(cfg.spar_x_mm, cfg.spar_z_mm, sgn * (yw - 0.8), sgn * (yw + 5.50), 6.95))
        f2_wing_spigots.append(_cyl_along_y(cfg.rear_pin_x_mm, cfg.rear_pin_z_mm, sgn * (yw - 0.8), sgn * (yw + 5.50), 3.90))
        f2_wing_spigots.append(_cyl_along_y(cfg.wire_conduit_x_mm, cfg.wire_conduit_z_mm, sgn * (yw - 0.8), sgn * (yw + 5.50), 3.90))

    assy = (
        ((assy + ((f2_fwd_slot_back + f2_aft_slot_back) ^ outer)) - f2_fwd_slot_cut - f2_aft_slot_cut - m3d.Manifold.batch_boolean(cuts, m3d.OpType.Add))
        + m3d.Manifold.batch_boolean(f2_wing_spigots, m3d.OpType.Add)
    ) - m3d.Manifold.batch_boolean(f2_wing_bores, m3d.OpType.Add)
    prt = orient_manifold_for_print(assy, rot_xyz=(0.0, 90.0, 0.0))
    return assy, prt


def build_fuselage_f3_aft_tailcone(cfg: AeroTri1200Config = CFG) -> tuple[m3d.Manifold, m3d.Manifold]:
    """PART 10: ROC Aft Tailcone + MTF-01P OptFlow Window + 3x M3 Front Bulkhead Screw Ports."""
    x0, x1 = cfg.fuse_x_f2_f3_mm, cfg.fuse_x_tail_mm
    xs = np.linspace(x0, x1, 11)
    fuse_outer = loft_3d_sections([_fuselage_ring_3d(x, 0.0, 88, cfg) for x in xs])

    wing_te = loft_3d_sections(
        [
            _wing_ring_3d(-cfg.fuse_half_width_mm, 0.0, n_pts=88, cfg=cfg),
            _wing_ring_3d(0.0, 0.0, n_pts=88, cfg=cfg),
            _wing_ring_3d(cfg.fuse_half_width_mm, 0.0, n_pts=88, cfg=cfg),
        ]
    ) ^ _box_centered(0.5 * (x0 + x1), 0.0, 0.0, x1 - x0, 130.0, 140.0)
    outer = fuse_outer + wing_te

    cav_secs = [
        _fuselage_ring_3d(x0 - 0.2, 4.2, 88, cfg),
        _fuselage_ring_3d(x0 + 1.0, 4.2, 88, cfg),
        _fuselage_ring_3d(x0 + 4.5, cfg.skin_wall_mm, 88, cfg),
    ] + [_fuselage_ring_3d(x, cfg.skin_wall_mm, 88, cfg) for x in np.linspace(x0 + 16.0, x1 - 5.0, 6)] + [
        _fuselage_ring_3d(x1 - 1.0, 2.5, 88, cfg),
        _fuselage_ring_3d(x1 + 0.2, 2.5, 88, cfg),
    ]
    shell = outer - loft_3d_sections(cav_secs)

    tsq = cfg.tail_boom_clamp_mm
    xc = 0.5 * (x0 + x1)
    internals = [
        _box_centered(xc, 0.0, cfg.tail_boom_z_mm, x1 - x0, tsq + 2.8, tsq + 2.8),
        # Rear Under-Boom ESC Wire Conduit Collar at Tailcone Exit (X = 286..322 mm, Z = -25.2 mm)
        _box_centered(x1 - 18.0, 0.0, cfg.tail_boom_z_mm - 9.6, 36.0, 9.6, 6.6),
        _box_centered(xc, 0.0, 2.0, x1 - x0, 0.48, 38.0),
        # Internal MicoAir MTF-01P (33.20 x 20.80 x 16.80 mm) belly shelf at Z_top = -42.0 mm!
        _box_centered(224.0, 0.0, -46.5, 37.0, 25.0, 9.0),
        _box_centered(x0 + 4.5, -40.0, -22.0, 9.0, 8.0, 8.0),
        _box_centered(x0 + 4.5,  40.0, -22.0, 9.0, 8.0, 8.0),
        _box_centered(x0 + 4.5,   0.0, -50.0, 9.0, 10.0, 8.0),
    ]
    cuts = [
        _box_centered(xc, 0.0, cfg.tail_boom_z_mm, x1 - x0 + 4.0, tsq, tsq),
        # Rear ESC Power/Signal Wire Entry Port below 14x14 tail boom at X = 322.0 mm!
        _box_centered(x1 - 18.0, 0.0, cfg.tail_boom_z_mm - 9.8, 42.0, 5.8, 4.0),
        # Optical-flow & LiDAR lens aperture (20.4 x 10.0 mm) + 4x M2 ports on exact 24.30 x 12.00 mm MTF-01P pitch!
        _box_centered(224.0, 0.0, -47.0, 20.4, 10.0, 14.0),
        _cyl_along_x(-40.0, -22.0, x0 - 1.0, x0 + 9.0, 1.625, 24),
        _cyl_along_x( 40.0, -22.0, x0 - 1.0, x0 + 9.0, 1.625, 24),
        _cyl_along_x(  0.0, -50.0, x0 - 1.0, x0 + 9.0, 1.625, 24),
    ] + [
        _cyl_along_z(224.0 + sx, sy, -51.0, -41.5, 0.90, 24)
        for sx in (-12.15, 12.15)
        for sy in (-6.00, 6.00)
    ]

    assy = (shell + (m3d.Manifold.batch_boolean(internals, m3d.OpType.Add) ^ outer)) - m3d.Manifold.batch_boolean(cuts, m3d.OpType.Add)
    yz_x0_f3 = fuselage_yz_ring(x0, 88, cfg)
    r_f3_0 = np.column_stack([np.full(88, x0 + 0.6), _inset_2d_ring(yz_x0_f3, 0.90, 88)])
    r_f3_1 = np.column_stack([np.full(88, x0 - 5.5), _inset_2d_ring(yz_x0_f3, 0.96, 88)])
    r_f3_i0 = np.column_stack([np.full(88, x0 + 0.9), _inset_2d_ring(yz_x0_f3, 1.90, 88)])
    r_f3_i1 = np.column_stack([np.full(88, x0 - 5.8), _inset_2d_ring(yz_x0_f3, 1.90, 88)])
    f3_fwd_spigot = (loft_3d_sections([r_f3_1, r_f3_0]) - loft_3d_sections([r_f3_i1, r_f3_i0])) ^ _box_centered(x0 - 2.5, 0.0, -38.0, 16.0, 120.0, 60.0)
    assy = (assy + f3_fwd_spigot) - m3d.Manifold.batch_boolean(cuts, m3d.OpType.Add)
    prt = orient_manifold_for_print(assy, rot_xyz=(0.0, 90.0, 0.0))
    return assy, prt


def build_fuselage_f4_canopy_hatch(cfg: AeroTri1200Config = CFG) -> tuple[m3d.Manifold, m3d.Manifold]:
    """PART 11: Quick-Access 6S Battery Canopy + Recessed 20.5x20.5 mm Matek M10Q-5883 GPS Pocket + Aft M3 Port."""
    x0, x1 = cfg.canopy_x_fwd_mm, cfg.canopy_x_aft_mm
    xs = np.linspace(x0, x1, 9)
    outer_full = loft_3d_sections([_fuselage_ring_3d(x, 0.0, 88, cfg) for x in xs])
    inner_full = loft_3d_sections([_fuselage_ring_3d(x, 0.95, 88, cfg) for x in xs])

    gps_bezel = _box_centered(-26.0, 0.0, 12.6, 25.0, 25.0, 6.0)
    gps_recess = _box_centered(-26.0, 0.0, 16.0, 20.50, 20.50, 9.20)  # Floor at Z = +11.40 mm!
    gps_wire_hole = _cyl_along_z(-26.0, 0.0, 8.0, 13.0, 2.50, 24)
    canopy_clip = _box_centered(0.5 * (x0 + x1), 0.0, 12.0, x1 - x0 - 0.4, 46.4, 20.0)

    dome = (((outer_full + gps_bezel) ^ canopy_clip) - inner_full + gps_bezel) - gps_recess - gps_wire_hole
    tongue_fwd = _box_centered(x0 - 2.2, 0.0, 9.2, 5.0, 18.0, 1.8)
    tongue_aft = _box_centered(x1 + 2.2, 0.0, 12.2, 5.4, 18.0, 2.2) - _cyl_along_z(-2.0, 0.0, 8.0, 16.0, 1.625, 24)

    assy = dome + tongue_fwd + tongue_aft
    prt = orient_manifold_for_print(assy, rot_xyz=(0.0, 90.0, 0.0))
    return assy, prt
