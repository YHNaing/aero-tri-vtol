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
    aileron_hinge_line_xz_at_y,
    aileron_hinge_xz_at_y,
    fuselage_yz_ring,
    naca4_blunt_coords,
    wing_chord_at_y,
    wing_le_x_at_y,
    wing_or_winglet_section_xz_at_y,
    wing_section_xz_at_y,
    winglet_section_xz_at_u,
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


def _cyl_between_3d_mf(
    p0: tuple[float, float, float],
    p1: tuple[float, float, float],
    radius: float,
    n_circ: int = 32,
) -> m3d.Manifold:
    a = np.asarray(p0, dtype=np.float64)
    b = np.asarray(p1, dtype=np.float64)
    axis = b - a
    length = float(np.linalg.norm(axis))
    if length < 1e-6:
        raise ValueError("Zero-length 3D cylinder")
    w = axis / length
    ref = np.array([0.0, 0.0, 1.0]) if abs(w[2]) < 0.9 else np.array([1.0, 0.0, 0.0])
    u = np.cross(ref, w)
    u /= np.linalg.norm(u)
    v = np.cross(w, u)
    ang = np.linspace(0.0, 2.0 * math.pi, n_circ, endpoint=False)[:, None]
    circle = radius * (np.cos(ang) * u[None, :] + np.sin(ang) * v[None, :])
    return loft_3d_sections([a[None, :] + circle, b[None, :] + circle])


def _prism_xy_mf(pts_xy: list[tuple[float, float]], z0: float, z1: float) -> m3d.Manifold:
    xy = _clean_2d_ring(np.asarray(pts_xy, dtype=np.float64))
    s0 = np.column_stack([xy[:, 0], xy[:, 1], np.full(len(xy), float(z0))])
    s1 = np.column_stack([xy[:, 0], xy[:, 1], np.full(len(xy), float(z1))])
    return loft_3d_sections([s0, s1])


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
    pa = ShpPolygon(_clean_2d_ring(wing_or_winglet_section_xz_at_y(abs(y_abs_a), cfg, n_half=52)))
    pb = ShpPolygon(_clean_2d_ring(wing_or_winglet_section_xz_at_y(abs(y_abs_b), cfg, n_half=52)))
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
    cove_end_internals: list[m3d.Manifold] = []
    knuckle_lugs: list[m3d.Manifold] = []
    hinge_bores: list[m3d.Manifold] = []
    bay_y0 = aileron_bay_range[0] - cfg.aileron_cove_gap_y_mm if aileron_bay_range is not None else -1.0
    bay_y1 = aileron_bay_range[1] + cfg.aileron_cove_gap_y_mm if aileron_bay_range is not None else -1.0
    if aileron_bay_range is not None:
        ay0 = max(y_start_abs, bay_y0)
        ay1 = min(y_end_abs, bay_y1)
        if ay1 > ay0 + 0.5:
            c_frac = 1.0 - cfg.aileron_chord_frac - 0.015
            x_c0 = wing_le_x_at_y(ay0, cfg) + c_frac * wing_chord_at_y(ay0, cfg)
            x_c1 = wing_le_x_at_y(ay1, cfg) + c_frac * wing_chord_at_y(ay1, cfg)
            ay0_ext = ay0 - (8.0 if abs(ay0 - y_start_abs) < 0.2 else 0.0)
            ay1_ext = ay1 + (8.0 if abs(ay1 - y_end_abs) < 0.2 else 0.0)
            xe0 = x_c0 - (0.25 if abs(ay0 - y_start_abs) < 0.2 else 0.0)
            xe1 = x_c1 - (0.25 if abs(ay1 - y_end_abs) < 0.2 else 0.0)
            cove_cut = _prism_xy_mf(
                [
                    (xe0, side * ay0_ext),
                    (xe0 + 95.0, side * ay0_ext),
                    (xe1 + 95.0, side * ay1_ext),
                    (xe1, side * ay1_ext),
                ],
                -30.0,
                30.0,
            )
            yw0 = max(y_start_abs + 0.2, ay0 - 0.4)
            yw1 = min(y_end_abs - 0.2, ay1 + 0.4)
            slope_x = (x_c1 - x_c0) / (ay1 - ay0)
            xw0 = x_c0 + slope_x * (yw0 - ay0)
            xw1 = x_c0 + slope_x * (yw1 - ay0)
            cove_wall = _prism_xy_mf(
                [
                    (xw0 - 0.85, side * yw0),
                    (xw0 + 0.15, side * yw0),
                    (xw1 + 0.15, side * yw1),
                    (xw1 - 0.85, side * yw1),
                ],
                -25.0,
                25.0,
            )

            # 1. SOLID FLAT INBOARD CLOSING END-WALL + Ø2.20 mm Hinge-Rod Bearing Socket (zero open hole!)
            if ay0 > y_start_abs + 1.0:
                cove_end_internals.append(_box_centered(x_c0 + 25.0, side * (ay0 - 2.25), 0.0, 62.0, 5.20, 50.0))
                xh_a, zh_a = aileron_hinge_line_xz_at_y(ay0 - 7.8, cfg)
                xh_b, zh_b = aileron_hinge_line_xz_at_y(ay0 + 0.4, cfg)
                cove_end_internals.append(_cyl_between_3d_mf((xh_a, side * (ay0 - 7.8), zh_a), (xh_b, side * (ay0 + 0.4), zh_b), 2.25, 28))
                xb0, zb0 = aileron_hinge_line_xz_at_y(ay0 - 6.6, cfg)
                xb1, zb1 = aileron_hinge_line_xz_at_y(ay0 + 2.0, cfg)
                hinge_bores.append(_cyl_between_3d_mf((xb0, side * (ay0 - 6.6), zb0), (xb1, side * (ay0 + 2.0), zb1), 0.5 * cfg.hinge_pin_bore_mm, 28))

            # 2. SOLID FLAT OUTBOARD CLOSING END-WALL + Ø2.20 mm Hinge-Rod Bearing Socket (zero open hole!)
            if ay1 < y_end_abs - 1.0:
                cove_end_internals.append(_box_centered(x_c1 + 25.0, side * (ay1 + 2.25), 0.0, 62.0, 5.20, 50.0))
                xh_a, zh_a = aileron_hinge_line_xz_at_y(ay1 - 0.4, cfg)
                xh_b, zh_b = aileron_hinge_line_xz_at_y(ay1 + 7.8, cfg)
                cove_end_internals.append(_cyl_between_3d_mf((xh_a, side * (ay1 - 0.4), zh_a), (xh_b, side * (ay1 + 7.8), zh_b), 2.25, 28))
                xb0, zb0 = aileron_hinge_line_xz_at_y(ay1 - 2.0, cfg)
                xb1, zb1 = aileron_hinge_line_xz_at_y(ay1 + 6.6, cfg)
                hinge_bores.append(_cyl_between_3d_mf((xb0, side * (ay1 - 2.0), zb0), (xb1, side * (ay1 + 6.6), zb1), 0.5 * cfg.hinge_pin_bore_mm, 28))

            # 3. Mid-Span Molded Hinge-Rod Support Knuckles along the Cove Wall!
            for yk in (cfg.aileron_knuckle_y1_mm, cfg.aileron_knuckle_y2_mm):
                if max(y_start_abs + 4.0, ay0 + 4.0) < yk < min(y_end_abs - 4.0, ay1 - 4.0):
                    xc_k = wing_le_x_at_y(yk, cfg) + c_frac * wing_chord_at_y(yk, cfg)
                    xh_k, zh_k = aileron_hinge_line_xz_at_y(yk, cfg)
                    xk0, zk0 = aileron_hinge_line_xz_at_y(yk - 1.70, cfg)
                    xk1, zk1 = aileron_hinge_line_xz_at_y(yk + 1.70, cfg)
                    lug_cyl = _cyl_between_3d_mf((xk0, side * (yk - 1.70), zk0), (xk1, side * (yk + 1.70), zk1), 2.15, 28)
                    lug_arm = _box_centered(0.5 * (xc_k - 1.4 + xh_k), side * yk, zh_k, xh_k - (xc_k - 1.4), 3.40, 4.10)
                    knuckle_lugs.append((lug_cyl + lug_arm) ^ outer)
                    xb0, zb0 = aileron_hinge_line_xz_at_y(yk - 3.0, cfg)
                    xb1, zb1 = aileron_hinge_line_xz_at_y(yk + 3.0, cfg)
                    hinge_bores.append(_cyl_between_3d_mf((xb0, side * (yk - 3.0), zb0), (xb1, side * (yk + 3.0), zb1), 0.5 * cfg.hinge_pin_bore_mm, 28))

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
        if has_servo_pocket and abs(yr - cfg.wing_servo_y_mm) < 26.0:
            continue
        if aileron_bay_range is not None and (abs(yr - bay_y0) < 5.5 or abs(yr - bay_y1) < 5.5):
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
    internals.extend(cove_end_internals)
    # Seal W2 outboard (396 mm) & W3 inboard socket-backing (402.3 mm) end bulkheads so panel ends have flat solid walls (no open triangular holes!)
    if abs(y_end_abs - cfg.w2_y_end_mm) < 0.5:
        internals.append(_box_centered(135.0, side * (y_end_abs - 0.75), 0.0, 210.0, 1.50, 50.0))
    if abs(y_start_abs - cfg.w3_y_start_mm) < 0.5:
        internals.append(_box_centered(135.0, side * (y_start_abs + 6.45), 0.0, 210.0, 1.50, 50.0))

    bores = []
    extra_spigots = []
    slot_cuts = []
    sleeve_t = 0.58
    is_w3_tip = abs(y_end_abs - cfg.w3_y_end_mm) <= 1.0
    lip_len = 4.80 if is_w3_tip else 5.50
    slot_d = 5.80
    outboard_is_male = True  # W1 (189), W2 (396), AND W3 (535 -> W4 Winglet!) all have outboard Male Spigots!

    # Inboard (y_start_abs) Female Airfoil Perimeter Receiving Slot + Inner Backing Wall (receives F2 / 03-04 / W2 spigots!)
    internals.append(
        _wing_annular_collar_mf(side * y_start_abs, side * (y_start_abs + slot_d + 0.9), y_start_abs, y_start_abs + 6.4, 0.50, 3.00, 0.0, 84, cfg)
    )
    slot_cuts.append(
        _wing_annular_collar_mf(side * (y_start_abs - 0.3), side * (y_start_abs + slot_d), y_start_abs, y_start_abs + 6.4, 0.62, 2.18, 0.0, 84, cfg)
    )

    # Outboard (+5.50 mm on W1/W2, +4.80 mm on W3 -> W4) Male Airfoil Stepped Spigot Collar!
    tip_span_ref = 5.8 if is_w3_tip else 6.4
    extra_spigots.append(
        _wing_annular_collar_mf(side * (y_end_abs - 0.6), side * (y_end_abs + lip_len), y_end_abs, y_end_abs + tip_span_ref, 0.92, 1.88, 0.06, 84, cfg)
    )
    if is_w3_tip:
        # W3 outboard tip (Y = 535 mm): Flat closing bulkhead + Tubular Alignment Pipe Spigot (OD 7.60 / ID 5.20 mm) plugging into W4 Winglet!
        internals.append(_box_centered(140.0, side * (y_end_abs - 0.75), 0.0, 160.0, 1.50, 40.0))
        internals.append(_cyl_along_y(cfg.winglet_pipe_x_mm, cfg.winglet_pipe_z_mm, side * (y_end_abs - 10.0), side * y_end_abs, 4.60))
        extra_spigots.append(_cyl_along_y(cfg.winglet_pipe_x_mm, cfg.winglet_pipe_z_mm, side * (y_end_abs - 0.8), side * (y_end_abs + lip_len), 3.80))
        bores.append(_cyl_along_y(cfg.winglet_pipe_x_mm, cfg.winglet_pipe_z_mm, side * (y_end_abs - 11.0), side * (y_end_abs + lip_len + 1.0), 2.60))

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
            if pin_blind_end_abs is not None:
                internals.append(_box_centered(cfg.rear_pin_x_mm, side * (pin_blind_end_abs - 1.2), 0.0, 26.0, 1.40, 22.0))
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
        y_w_end = min(y_end_abs, cfg.wing_servo_y_mm - 22.0)
        if y_w_end > y_start_abs:
            internals.append(_cyl_along_y(cfg.wire_conduit_x_mm, cfg.wire_conduit_z_mm, side * y_start_abs, side * y_w_end, 3.85))
            internals.append(
                _cyl_along_y(cfg.wire_conduit_x_mm, cfg.wire_conduit_z_mm, side * y_start_abs, side * (y_start_abs + slot_d + 1.0), 4.95)
            )
            slot_cuts.append(
                _cyl_along_y(cfg.wire_conduit_x_mm, cfg.wire_conduit_z_mm, side * (y_start_abs - 0.5), side * (y_start_abs + slot_d), 4.10)
            )
            w_outboard_through = y_end_abs < (cfg.wing_servo_y_mm - 25.0)
            if w_outboard_through and outboard_is_male:
                extra_spigots.append(
                    _cyl_along_y(cfg.wire_conduit_x_mm, cfg.wire_conduit_z_mm, side * (y_end_abs - 0.8), side * (y_end_abs + lip_len), 3.90)
                )
            w_bore_end = (y_end_abs + lip_len + 1.0) if (w_outboard_through and outboard_is_male) else (y_w_end + 1.0)
            bores.append(_cyl_along_y(cfg.wire_conduit_x_mm, cfg.wire_conduit_z_mm, side * (y_start_abs - 1.0), side * w_bore_end, 3.10))

    # Port Inboard Wing W1_L (Y = -75.50 mm, midway between fuselage & front prop slipstream): ASPD-4525 Pitot & I2C ports!
    if (side < 0) and (abs(y_start_abs - cfg.w1_y_start_mm) < 1.0):
        yp_abs = abs(cfg.pitot_y_mm)
        xle_p = wing_le_x_at_y(yp_abs, cfg)
        bores.append(_cyl_along_x(-yp_abs, 0.80, xle_p - 4.0, xle_p + 16.0, 3.20, 28))
        bores.append(_box_centered(xle_p + 34.0, -yp_abs, 0.0, 21.2, 21.2, 5.60))
        bores.append(_cyl_along_x(-yp_abs, 8.20, 84.0, 107.0, 1.65, 24))
        bores.append(_cyl_along_x(-yp_abs, -0.35, 104.0, 116.5, 2.05, 24))

    # Open-Underside Drop-In Exact TowerPro MG90S Bay (centered to drive exact 50% middle of 1-piece aileron at |Y| = 383.00 mm!)
    # + Full-Height 8.60 x 9.35 mm Wire Pass-Through Holes directly through BOTH M2 Support Walls into the internal wing wire pipe!
    if has_servo_pocket:
        ys_abs = cfg.wing_servo_y_mm
        sy_c = side * ys_abs
        sx_c = cfg.wing_servo_x_mm
        z_seat = cfg.wing_servo_seat_z_mm  # -9.20 mm
        hp = 0.5 * cfg.mg90s_hole_pitch_mm  # 13.75 mm (27.50 mm exact!)
        pocket_d = cfg.mg90s_bottom_to_tab_mm + 0.30  # 16.80 mm (ceiling Z = +7.60 mm)
        # Sealed internal MG90S housing + enclosed internal wire-bypass manifold + solid M2 support pillars
        internals.append(_box_centered(sx_c - 2.4, side * (ys_abs - 1.2), -1.0, 20.8, 49.6, 22.0))
        # 1. Open underside ear recess (33.20 mm spanwise x 13.00 mm chordwise for 32.20 x 12.20 mm tabs — crisp clean outer opening!)
        bores.append(_box_centered(sx_c, sy_c, 0.5 * (-20.0 + z_seat), 13.00, 33.20, z_seat - (-20.0)))
        # 2. Inner MG90S lower-case pocket (23.30 mm spanwise x 12.60 mm chordwise x 16.80 mm depth above z_seat)
        bores.append(_box_centered(sx_c, sy_c, 0.5 * (-20.0 + z_seat + pocket_d), cfg.mg90s_body_w_mm + 0.40, cfg.mg90s_body_l_mm + 0.50, (z_seat + pocket_d) - (-20.0)))
        # 3. Direct Wire Pass-Through Holes (8.60 mm wide x 9.35 mm tall, Z = -2.025..+7.325 mm) through BOTH Inboard & Outboard M2 Supports!
        bores.append(_box_centered(sx_c, side * (ys_abs - 17.0), 2.65, 8.60, 13.00, 9.35))
        bores.append(_box_centered(sx_c, side * (ys_abs - 21.7), -0.60, 7.70, 5.00, 8.10))
        bores.append(_box_centered(sx_c, side * (ys_abs + 16.0), 2.60, 8.50, 11.00, 9.25))
        # Enclosed internal wire turnaround & return duct (non-coplanar staggered bounds, 1.15 mm solid wall to pocket!)
        bores.append(_box_centered(112.1, side * (ys_abs + 19.2), 1.70, 15.60, 3.80, 6.90))
        bores.append(_box_centered(106.6, side * (ys_abs - 1.2), 1.65, 3.90, 43.80, 6.40))
        bores.append(_box_centered(112.0, side * (ys_abs - 21.1), 1.45, 14.20, 4.20, 6.40))
        # 4. 2x Precision Vertical M2 Screw Ports (Ø1.80 mm, 6.40 mm blind thread depth in 7.18 mm solid support bridges!)
        for dy_h in (-hp, hp):
            bores.append(_cyl_along_z(sx_c, sy_c + dy_h, -20.0, z_seat + 6.40, 0.90, 28))

    bores.extend(hinge_bores)
    assy = shell + (m3d.Manifold.batch_boolean(internals, m3d.OpType.Add) ^ outer)
    if extra_spigots:
        assy = assy + m3d.Manifold.batch_boolean(extra_spigots, m3d.OpType.Add)
    if cove_cut is not None:
        assy = assy - cove_cut
    if knuckle_lugs:
        assy = assy + m3d.Manifold.batch_boolean(knuckle_lugs, m3d.OpType.Add)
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

    n_pts = 88
    u_out = [0.0, 0.05, 0.11, 0.22, 0.36, 0.52, 0.68, 0.84, 1.0]
    outer_secs = []
    for u in u_out:
        y_abs = y0 + u * dy_tot
        r2 = _resample_ring(winglet_section_xz_at_u(u, cfg, n_half=48), n_pts)
        outer_secs.append(np.column_stack([r2[:, 0], np.full(n_pts, side * y_abs), r2[:, 1]]))
    outer = loft_3d_sections(outer_secs)

    # Hollow single-wall cavity starts at u = 0.105 (Y_abs = 541.8 mm, cleanly outboard of the 5.15 mm deep female receiving slot!)
    u_cav = [0.105, 0.24, 0.42, 0.62, 0.82, 0.98]
    inner_secs = []
    for k, u in enumerate(u_cav):
        y_abs = y0 + u * dy_tot
        ins = 1.4 if k == len(u_cav) - 1 else cfg.skin_wall_mm
        r2 = _inset_2d_ring(winglet_section_xz_at_u(u, cfg, n_half=48), ins, n_pts)
        inner_secs.append(np.column_stack([r2[:, 0], np.full(n_pts, side * y_abs), r2[:, 1]]))
    cavity = loft_3d_sections(inner_secs)
    shell = outer - cavity

    x_w0 = x_le0 + 0.42 * c0
    x_w1 = x_le0 + cfg.winglet_sweep_x_mm + 0.42 * c_tip
    ang = math.degrees(math.atan2(x_w1 - x_w0, dy_tot)) * side
    web = (
        m3d.Manifold.cube([cfg.rib_thickness_mm, dy_tot - 2.0, dz_tot + 40.0], center=True)
        .rotate([0.0, 0.0, -ang])
        .translate([0.5 * (x_w0 + x_w1), side * (y0 + 0.5 * dy_tot), 0.5 * dz_tot])
    )
    assy = shell + (web ^ outer)

    # Inboard (Y = 535.0 mm) 5.15 mm Deep Female Airfoil Perimeter Receiving Slot + Counterbored Circular Pipe Socket (ID 8.00 mm)!
    wl_airfoil_slot = _wing_annular_collar_mf(
        side * (y0 - 0.3), side * (y0 + 5.15), y0, y0 + 5.8, 0.62, 2.18, 0.0, 84, cfg
    )
    wl_pipe_slot = _cyl_along_y(cfg.winglet_pipe_x_mm, cfg.winglet_pipe_z_mm, side * (y0 - 0.5), side * (y0 + 5.15), 4.00)
    wl_pipe_bore = _cyl_along_y(cfg.winglet_pipe_x_mm, cfg.winglet_pipe_z_mm, side * (y0 - 0.5), side * (y0 + 6.00), 2.60)
    assy = assy - wl_airfoil_slot - wl_pipe_slot - wl_pipe_bore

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
    knuckle_cuts = []
    for yk in (cfg.aileron_knuckle_y1_mm, cfg.aileron_knuckle_y2_mm):
        if y_start_abs + 4.0 < yk < y_end_abs - 4.0:
            xh_k, zh_k = aileron_hinge_line_xz_at_y(yk, cfg)
            internals.append(_box_centered(xh_k + 0.8, side * yk, zh_k, 11.0, 7.20, 16.0))
            knuckle_cuts.append(_box_centered(xh_k - 1.2, side * yk, zh_k, 7.60, 4.80, 16.0))

    y_horn_abs = 0.5 * (y_start_abs + y_end_abs)
    if has_control_horn_slot:
        yh = side * y_horn_abs
        xh_horn, zh_horn = aileron_hinge_line_xz_at_y(y_horn_abs, cfg)
        internals.append(_box_centered(xh_horn + 8.0, yh, zh_horn - 1.5, 19.0, 9.2, 14.0))

    assy = (shell + (m3d.Manifold.batch_boolean(internals, m3d.OpType.Add) ^ outer)) - pin_bore
    if knuckle_cuts:
        assy = assy - m3d.Manifold.batch_boolean(knuckle_cuts, m3d.OpType.Add)
    if has_control_horn_slot:
        yh = side * y_horn_abs
        xh_horn, zh_horn = aileron_hinge_line_xz_at_y(y_horn_abs, cfg)
        assy = (
            assy
            - _box_centered(xh_horn + 8.0, yh, zh_horn - 3.5, 14.0, 1.6, 8.0)
            - _box_centered(xh_horn + 8.0, yh + side * 2.0, zh_horn - 7.45, 14.0, 5.6, 8.0)
            - _cyl_along_z(xh_horn + 4.0, yh + side * 2.5, zh_horn - 12.0, zh_horn + 2.0, 0.925, 24)
            - _cyl_along_z(xh_horn + 12.0, yh + side * 2.5, zh_horn - 12.0, zh_horn + 2.0, 0.925, 24)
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
    s_root = 3.00  # Flush root datum plane mating with 06_VTail_Hub's sculpted NACA 00105 root saddle!
    ss = np.linspace(s_root, span, 9)
    outer = loft_3d_sections([_vtail_local_ring_3d(s, 0.0, "fin", 84, cfg) for s in ss])
    cav = loft_3d_sections(
        [
            _vtail_local_ring_3d(s_root - 0.2, 2.95, "fin", 84, cfg),
            _vtail_local_ring_3d(s_root + 6.6, 2.95, "fin", 84, cfg),
            _vtail_local_ring_3d(s_root + 7.8, cfg.skin_wall_mm, "fin", 84, cfg),
            _vtail_local_ring_3d(span - 1.2, cfg.skin_wall_mm, "fin", 84, cfg),
        ]
    )
    shell = outer - cav

    # Prismatic 5.55 mm deep female NACA 00105 root receiving slot built from fin(s_root) ∩ fin(s_root + 5.80)
    polys_vt = []
    for s_ref in (s_root, s_root + 5.80):
        u_r = s_ref / span
        c_r = cfg.vtail_root_chord_mm + u_r * (cfg.vtail_tip_chord_mm - cfg.vtail_root_chord_mm)
        p_r = naca4_blunt_coords(chord_mm=c_r, m=0.0, p=0.4, t=0.105, te_thick_mm=1.00, n_half=46)
        p_r[:, 0] += swp * u_r
        polys_vt.append(ShpPolygon(_clean_2d_ring(p_r)))
    com_vt_2d = np.asarray(polys_vt[0].intersection(polys_vt[1]).exterior.coords[:-1], dtype=np.float64)

    def _vt_slot_ring(s_pos: float, ins: float) -> np.ndarray:
        r2 = _inset_2d_ring(com_vt_2d, ins, 84)
        return np.column_stack([r2[:, 0], r2[:, 1], np.full(84, s_pos)])

    root_slot_mf = loft_3d_sections(
        [_vt_slot_ring(s_root - 0.4, 0.62), _vt_slot_ring(s_root + 5.55, 0.62)]
    ) - loft_3d_sections(
        [_vt_slot_ring(s_root - 0.8, 2.15), _vt_slot_ring(s_root + 5.90, 2.15)]
    )
    root_pipe_socket_mf = m3d.Manifold.cylinder(6.10, 3.65, 3.65, 36).translate([32.0, 0.0, s_root - 0.50])

    s_c0, s_c1 = 14.0, 167.0
    len_c = s_c1 - s_c0
    zc_m = 0.5 * (s_c0 + s_c1)
    x_c0 = swp * (s_c0 / span) + 0.68 * (cfg.vtail_root_chord_mm + (s_c0 / span) * (cfg.vtail_tip_chord_mm - cfg.vtail_root_chord_mm))
    x_c1 = swp * (s_c1 / span) + 0.68 * (cfg.vtail_root_chord_mm + (s_c1 / span) * (cfg.vtail_tip_chord_mm - cfg.vtail_root_chord_mm))
    ang_c = math.degrees(math.atan2(x_c1 - x_c0, len_c))
    # Pure Z-end-aligned swept cove prism + solid flat closing end-walls & Ø2.20 mm ruddervator hinge-pin sockets!
    cove_s0 = np.array([[x_c0, -16.0, s_c0], [x_c0 + 68.0, -16.0, s_c0], [x_c0 + 68.0, 16.0, s_c0], [x_c0, 16.0, s_c0]])
    cove_s1 = np.array([[x_c1, -16.0, s_c1], [x_c1 + 68.0, -16.0, s_c1], [x_c1 + 68.0, 16.0, s_c1], [x_c1, 16.0, s_c1]])
    cove_cut = loft_3d_sections([cove_s0, cove_s1])
    cove_wall = (
        m3d.Manifold.cube([0.80, 24.0, len_c + 2.0], center=True)
        .rotate([0.0, ang_c, 0.0])
        .translate([0.5 * (x_c0 + x_c1) - 0.25, 0.0, zc_m])
    )
    end_wall_root = _box_centered(x_c0 + 20.0, 0.0, s_c0 - 2.1, 52.0, 24.0, 4.8)
    end_wall_tip = _box_centered(x_c1 + 20.0, 0.0, s_c1 + 2.1, 52.0, 24.0, 4.8)
    xh_rv0 = swp * (15.0 / span) + 0.715 * (cfg.vtail_root_chord_mm + (15.0 / span) * (cfg.vtail_tip_chord_mm - cfg.vtail_root_chord_mm))
    xh_rv1 = swp * (166.0 / span) + 0.715 * (cfg.vtail_root_chord_mm + (166.0 / span) * (cfg.vtail_tip_chord_mm - cfg.vtail_root_chord_mm))
    rv_slp = (xh_rv1 - xh_rv0) / (166.0 - 15.0)
    rv_p0 = (xh_rv0 + rv_slp * (8.5 - 15.0), 0.0, 8.5)
    rv_p1 = (xh_rv0 + rv_slp * (172.5 - 15.0), 0.0, 172.5)
    rv_pin_boss = _cyl_between_3d_mf(rv_p0, rv_p1, 2.05, 28)
    rv_pin_bore = _cyl_between_3d_mf(
        (xh_rv0 + rv_slp * (9.2 - 15.0), 0.0, 9.2),
        (xh_rv0 + rv_slp * (171.8 - 15.0), 0.0, 171.8),
        0.5 * cfg.hinge_pin_bore_mm,
        28,
    )

    internals = [cove_wall, end_wall_root, end_wall_tip, rv_pin_boss]
    for frac in (0.20, 0.48):
        xw0 = frac * cfg.vtail_root_chord_mm
        xw1 = swp + frac * cfg.vtail_tip_chord_mm
        ang_w = math.degrees(math.atan2(xw1 - xw0, span))
        internals.append(
            m3d.Manifold.cube([cfg.rib_thickness_mm, 24.0, span], center=True)
            .rotate([0.0, ang_w, 0.0])
            .translate([0.5 * (xw0 + xw1), 0.0, 0.5 * span])
        )

    spar_sleeve = (
        m3d.Manifold.cylinder(96.0 - s_root, 2.15 + 0.65, 2.15 + 0.65, 36).translate([32.0, 0.0, s_root])
        + m3d.Manifold.cylinder(6.60, 4.60, 4.60, 36).translate([32.0, 0.0, s_root])
    )
    spar_bore = m3d.Manifold.cylinder(95.0, 2.15, 2.15, 36).translate([32.0, 0.0, -0.5])
    internals.append(spar_sleeve)

    local_fin = (
        (shell + (m3d.Manifold.batch_boolean(internals, m3d.OpType.Add) ^ outer))
        - cove_cut
        - spar_bore
        - rv_pin_bore
        - root_slot_mf
        - root_pipe_socket_mf
    )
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
    """PART 08b: Forward 6S Battery Bay (X = -145..+4 mm) with 360-deg Double-Wall Nose Receiving Slot + Dual Pipe Spigots/Sockets!"""
    x0, x1 = cfg.fuse_x_nose_mm, cfg.fuse_x_f1_f2_mm
    xs = np.linspace(x0, x1, 12)
    outer = loft_3d_sections([_fuselage_ring_3d(x, 0.0, 88, cfg) for x in xs])

    yz_x0 = fuselage_yz_ring(x0, 88, cfg)
    def _f1_x0_ring(x_pos: float, ins: float) -> np.ndarray:
        return np.column_stack([np.full(88, x_pos), _inset_2d_ring(yz_x0, ins, 88)])

    cav_secs = [
        _f1_x0_ring(x0 - 0.2, 4.10),
        _f1_x0_ring(x0 + 7.2, 4.10),
        _fuselage_ring_3d(x0 + 9.2, 0.48, 88, cfg),
        _fuselage_ring_3d(-85.0, 0.48, 88, cfg),
        _fuselage_ring_3d(-38.0, 0.48, 88, cfg),
        _fuselage_ring_3d(x1 - 3.6, 0.48, 88, cfg),
        _fuselage_ring_3d(x1 - 0.85, 4.2, 88, cfg),
        _fuselage_ring_3d(x1 + 0.2, 4.2, 88, cfg),
    ]
    shell = outer - loft_3d_sections(cav_secs)

    f1_fwd_slot = loft_3d_sections([_f1_x0_ring(x0 - 0.4, 1.05), _f1_x0_ring(x0 + 6.3, 1.05)]) - loft_3d_sections(
        [_f1_x0_ring(x0 - 0.8, 2.75), _f1_x0_ring(x0 + 6.7, 2.75)]
    )

    cx0, cx1 = cfg.canopy_x_fwd_mm, cfg.canopy_x_aft_mm
    cx_mid, clen = 0.5 * (cx0 + cx1), cx1 - cx0
    internals = [
        _box_centered(0.5 * ((x0 + 7.2) + (x1 - 1.2)), 0.0, -46.0, (x1 - 1.2) - (x0 + 7.2), 74.0, 1.2),
        _box_centered(0.5 * ((x0 + 7.2) + (x1 - 2.0)), -23.5, -42.0, (x1 - 2.0) - (x0 + 7.2), 1.2, 8.0),
        _box_centered(0.5 * ((x0 + 7.2) + (x1 - 2.0)),  23.5, -42.0, (x1 - 2.0) - (x0 + 7.2), 1.2, 8.0),
        _box_centered(cx_mid, -24.5, 8.0, clen + 6.0, 2.2, 14.0),
        _box_centered(cx_mid,  24.5, 8.0, clen + 6.0, 2.2, 14.0),
        # Front 2x Pipe-Socket Bosses (Y = +-26.5, Z = -31.6) + radial webs + Aft 2x Pipe-Spigot Anchor Sleeves (Y = +-34.5, Z = -40.5)!
        _cyl_along_x(-26.5, -31.6, x0, x0 + 7.2, 4.90),
        _cyl_along_x( 26.5, -31.6, x0, x0 + 7.2, 4.90),
        _box_centered(x0 + 3.6, -32.2, -31.6, 7.2, 9.0, 3.6),
        _box_centered(x0 + 3.6,  32.2, -31.6, 7.2, 9.0, 3.6),
        _cyl_along_x(-34.5, -40.5, x1 - 6.5, x1, 4.60),
        _cyl_along_x( 34.5, -40.5, x1 - 6.5, x1, 4.60),
        _box_centered(x1 - 3.8, -39.5, -40.5, 5.4, 12.0, 3.6),
        _box_centered(x1 - 3.8,  39.5, -40.5, 5.4, 12.0, 3.6),
        _box_centered(x1 - 3.8, -34.5, -45.0, 5.4, 3.6, 10.0),
        _box_centered(x1 - 3.8,  34.5, -45.0, 5.4, 3.6, 10.0),
        # Aft M3 Canopy Retention Boss (at X = -2.0 mm, Z_top = +11.35 mm, spanning rail-to-rail) + 3x M3 Bulkhead Screw Bosses!
        _box_centered(-1.5, 0.0, 8.85, 5.0, 52.0, 5.0),
        _box_centered(x1 - 4.0, -42.0, -22.0, 8.0, 8.0, 8.0),
        _box_centered(x1 - 4.0,  42.0, -22.0, 8.0, 8.0, 8.0),
        _box_centered(x1 - 4.0,   0.0, -52.0, 8.0, 10.0, 8.0),
    ]
    ant_r1 = _cyl_between_3d_mf((-151.0, -15.5, -6.0), (-151.0 + 40.0 * math.sin(math.radians(28.0)), -15.5, -6.0 + 40.0 * math.cos(math.radians(28.0))), 2.50, 20)
    ant_r2 = _cyl_between_3d_mf((-151.0,  15.5, -6.0), (-151.0 + 40.0 * math.sin(math.radians(28.0)),  15.5, -6.0 + 40.0 * math.cos(math.radians(28.0))), 2.50, 20)
    cuts = [
        f1_fwd_slot,
        _box_centered(x0 + 3.1, -32.8, -20.0, 6.8, 10.6, 11.2),
        _box_centered(x0 + 3.1,  32.8, -20.0, 6.8, 10.6, 11.2),
        ant_r1,
        ant_r2,
        _cyl_along_x(-26.5, -31.6, x0 - 0.4, x0 + 5.85, 3.80),
        _cyl_along_x( 26.5, -31.6, x0 - 0.4, x0 + 5.85, 3.80),
        _cyl_along_x(-26.5, -31.6, x0 - 0.6, x0 + 7.8, 2.30),
        _cyl_along_x( 26.5, -31.6, x0 - 0.6, x0 + 7.8, 2.30),
        _box_centered(cx_mid, 0.0, 12.0, clen, 47.0, 20.0),
        _box_centered(-1.5, 0.0, 14.40, 5.8, 18.6, 6.0),
        _cyl_along_y(x0 + 3.0, -20.0, -50.0, 50.0, 1.625, 24),
        _cyl_along_z(-2.0, 0.0, 4.0, 20.0, 1.30, 24),
        _cyl_along_x(-42.0, -22.0, x1 - 9.0, x1 + 1.0, 1.625, 24),
        _cyl_along_x( 42.0, -22.0, x1 - 9.0, x1 + 1.0, 1.625, 24),
        _cyl_along_x(  0.0, -52.0, x1 - 9.0, x1 + 1.0, 1.625, 24),
    ]

    assy = (shell + (m3d.Manifold.batch_boolean(internals, m3d.OpType.Add) ^ outer)) - m3d.Manifold.batch_boolean(cuts, m3d.OpType.Add)
    f1_aft_spigot = loft_3d_sections([_fuselage_ring_3d(x1 - 1.2, 0.90, 88, cfg), _fuselage_ring_3d(x1 + 5.5, 0.96, 88, cfg)]) - loft_3d_sections(
        [_fuselage_ring_3d(x1 - 1.5, 1.90, 88, cfg), _fuselage_ring_3d(x1 + 5.8, 1.90, 88, cfg)]
    )
    f1_aft_pipes = _cyl_along_x(-34.5, -40.5, x1 - 0.8, x1 + 5.5, 3.60) + _cyl_along_x(34.5, -40.5, x1 - 0.8, x1 + 5.5, 3.60)
    f1_aft_bores = _cyl_along_x(-34.5, -40.5, x1 - 7.0, x1 + 6.5, 2.30) + _cyl_along_x(34.5, -40.5, x1 - 7.0, x1 + 6.5, 2.30)
    assy = (assy + f1_aft_spigot + f1_aft_pipes) - f1_aft_bores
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
    # Heavy-duty Ø21.2 mm (2.5 mm wall) CF-04 boom cradle + solid X=96..99.7mm front thrust-stop under main spar
    # + continuous dorsal spine web + 2x full-width lateral shear bulkheads (X=128 & X=152) + X=164 M3 split-clamp block!
    x_tb_stop = cfg.spar_x_mm
    internals = [
        _box_centered(0.5 * ((x0 + 7.0) + (x1 - 7.0)), 0.0, -46.0, (x1 - 7.0) - (x0 + 7.0), 72.0, 1.4),
        _cyl_along_y(cfg.spar_x_mm, cfg.spar_z_mm, -47.8, 47.8, 0.5 * cfg.spar_slip_bore_mm + 1.6),
        _box_centered(cfg.spar_x_mm, -26.0, -23.0, 12.0, 2.0, 45.0),
        _box_centered(cfg.spar_x_mm,  26.0, -23.0, 12.0, 2.0, 45.0),
        _cyl_along_y(cfg.rear_pin_x_mm, cfg.rear_pin_z_mm, -47.8, 47.8, 0.5 * cfg.rear_pin_slip_bore_mm + 1.3),
        _cyl_along_y(cfg.wire_conduit_x_mm, cfg.wire_conduit_z_mm, -47.8, -37.5, 3.6 + 0.8),
        _cyl_along_y(cfg.wire_conduit_x_mm, cfg.wire_conduit_z_mm,  37.5,  47.8, 3.6 + 0.8),
        _cyl_along_x(0.0, cfg.tail_boom_z_mm, x_tb_stop, x1, 0.5 * tsq + 2.5),
        _box_centered(0.5 * (x_tb_stop + x1 - 0.8), 0.0, 2.0, (x1 - 0.8) - x_tb_stop, 2.80, 20.0),
        _box_centered(128.0, 0.0, cfg.tail_boom_z_mm, 3.20, 92.0, 14.0),
        _box_centered(cfg.rear_pin_x_mm, 0.0, -11.5, 3.40, 92.0, 17.0),
        _box_centered(164.0, 0.0, -19.5, 14.0, 22.8, 21.0),
        _cyl_along_y(124.0, cfg.tail_boom_z_mm + cfg.tail_boom_pin_z_offset_mm, -11.5, 11.5, 3.20, 24),
        # Front & Aft Counterbored Pipe-Socket Bosses + radial hull/floor webs + M3 Bulkhead Screw Bosses
        _cyl_along_x(-34.5, -40.5, x0, x0 + 7.0, 4.90),
        _cyl_along_x( 34.5, -40.5, x0, x0 + 7.0, 4.90),
        _box_centered(x0 + 3.8, -39.5, -40.5, 6.8, 12.0, 3.6),
        _box_centered(x0 + 3.8,  39.5, -40.5, 6.8, 12.0, 3.6),
        _box_centered(x0 + 3.8, -34.5, -45.0, 6.8, 3.6, 10.0),
        _box_centered(x0 + 3.8,  34.5, -45.0, 6.8, 3.6, 10.0),
        _cyl_along_x(-31.5, -39.0, x1 - 7.0, x1, 4.90),
        _cyl_along_x( 31.5, -39.0, x1 - 7.0, x1, 4.90),
        _box_centered(x1 - 3.8, -36.5, -39.0, 6.8, 12.0, 3.6),
        _box_centered(x1 - 3.8,  36.5, -39.0, 6.8, 12.0, 3.6),
        _box_centered(x1 - 3.8, -31.5, -43.5, 6.8, 3.6, 10.0),
        _box_centered(x1 - 3.8,  31.5, -43.5, 6.8, 3.6, 10.0),
        _box_centered(x0 + 4.5, -42.0, -22.0, 9.0, 8.0, 8.0),
        _box_centered(x0 + 4.5,  42.0, -22.0, 9.0, 8.0, 8.0),
        _box_centered(x0 + 4.5,   0.0, -52.0, 9.0, 10.0, 8.0),
        _box_centered(x1 - 4.5, -40.0, -22.0, 9.0, 8.0, 8.0),
        _box_centered(x1 - 4.5,  40.0, -22.0, 9.0, 8.0, 8.0),
        _box_centered(x1 - 4.5,   0.0, -50.0, 9.0, 10.0, 8.0),
    ]
    cuts = [
        _cyl_along_y(cfg.spar_x_mm, cfg.spar_z_mm, -54.0, 54.0, 0.5 * cfg.spar_slip_bore_mm),
        _box_centered(cfg.spar_x_mm, -26.0, -17.5, 15.0, 6.0, 12.0),
        _box_centered(cfg.spar_x_mm,  26.0, -17.5, 15.0, 6.0, 12.0),
        _cyl_along_y(cfg.rear_pin_x_mm, cfg.rear_pin_z_mm, -54.0, 54.0, 0.5 * cfg.rear_pin_slip_bore_mm),
        _cyl_along_y(cfg.wire_conduit_x_mm, cfg.wire_conduit_z_mm, -54.0, 54.0, 3.6),
        _cyl_along_x(0.0, cfg.tail_boom_z_mm, cfg.tail_boom_x_fwd_mm - 0.3, x1 + 3.0, 0.5 * tsq),
        _cyl_along_x(0.0, -17.0, x_tb_stop - 2.0, cfg.tail_boom_x_fwd_mm + 2.0, 5.20, 28),
        _box_centered(164.0, 0.0, -23.5, 14.6, 1.30, 15.0),
        _cyl_along_y(164.0, -25.8, -16.0, 16.0, 1.62, 24),
        _cyl_along_y(164.0, -25.8, 9.8, 17.0, 3.05, 24),
        _cyl_along_y(164.0, -25.8, -17.0, -8.8, 3.29, 6),
        _cyl_along_y(124.0, cfg.tail_boom_z_mm + cfg.tail_boom_pin_z_offset_mm, -14.0, 14.0, 1.35, 24),
        _box_centered(44.0, -47.0, -18.0, 26.0, 10.0, 4.8),
        _box_centered(44.0,  47.0, -18.0, 26.0, 10.0, 4.8),
        # Front & Aft Counterbored Circular Pipe Sockets (ID 7.60 x 5.85 mm + ID 4.60 mm bores) + M3 bulkhead screw ports
        _cyl_along_x(-34.5, -40.5, x0 - 0.4, x0 + 5.85, 3.80),
        _cyl_along_x( 34.5, -40.5, x0 - 0.4, x0 + 5.85, 3.80),
        _cyl_along_x(-34.5, -40.5, x0 - 0.6, x0 + 7.6, 2.30),
        _cyl_along_x( 34.5, -40.5, x0 - 0.6, x0 + 7.6, 2.30),
        _cyl_along_x(-31.5, -39.0, x1 - 5.85, x1 + 0.4, 3.80),
        _cyl_along_x( 31.5, -39.0, x1 - 5.85, x1 + 0.4, 3.80),
        _cyl_along_x(-31.5, -39.0, x1 - 7.6, x1 + 0.6, 2.30),
        _cyl_along_x( 31.5, -39.0, x1 - 7.6, x1 + 0.6, 2.30),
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
    # Molded 3-Bay Fuselage 30A 6S ESC Retaining Cradle Rails (Y = -19.5, 0.0, +19.5 mm @ X = +119.5..+148.5 mm)!
    for y_rail in (-27.65, -11.35, -8.15, 8.15, 11.35, 27.65):
        internals.append(_box_centered(134.0, y_rail, -44.0, 29.0, 1.20, 3.00))

    assy = (shell + (m3d.Manifold.batch_boolean(internals, m3d.OpType.Add) ^ outer)) - m3d.Manifold.batch_boolean(cuts, m3d.OpType.Add)
    f2_fwd_slot_back = loft_3d_sections([_fuselage_ring_3d(x0, 0.50, 88, cfg), _fuselage_ring_3d(x0 + 6.8, 0.50, 88, cfg)]) - loft_3d_sections(
        [_fuselage_ring_3d(x0 - 0.3, 3.10, 88, cfg), _fuselage_ring_3d(x0 + 7.1, 3.10, 88, cfg)]
    )
    f2_fwd_slot_cut = loft_3d_sections([_fuselage_ring_3d(x0 - 0.3, 0.62, 88, cfg), _fuselage_ring_3d(x0 + 5.8, 0.62, 88, cfg)]) - loft_3d_sections(
        [_fuselage_ring_3d(x0 - 0.6, 2.18, 88, cfg), _fuselage_ring_3d(x0 + 6.1, 2.18, 88, cfg)]
    )

    # Full 360-deg Straight-X aft female socket & slot built on fuselage_yz_ring(x1)!
    yz_x1_f2 = fuselage_yz_ring(x1, 88, cfg)
    def _f2_x1_ring(x_pos: float, ins: float) -> np.ndarray:
        return np.column_stack([np.full(88, x_pos), _inset_2d_ring(yz_x1_f2, ins, 88)])

    f2_aft_slot_back = loft_3d_sections([_f2_x1_ring(x1 - 6.8, 0.50), _f2_x1_ring(x1, 0.50)]) - loft_3d_sections(
        [_f2_x1_ring(x1 - 7.1, 3.10), _f2_x1_ring(x1 + 0.3, 3.10)]
    )
    f2_aft_slot_cut = loft_3d_sections([_f2_x1_ring(x1 - 5.8, 0.62), _f2_x1_ring(x1 + 0.3, 0.62)]) - loft_3d_sections(
        [_f2_x1_ring(x1 - 6.1, 2.18), _f2_x1_ring(x1 + 0.6, 2.18)]
    )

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
        # Heavy-duty 2.5mm-wall CF-04 boom cradle + 4-way cruciform dorsal & lateral webs + 2x twin-leg support frames + 2-bolt M3 aft pinch block!
        _cyl_along_x(0.0, cfg.tail_boom_z_mm, x0, x1, 0.5 * tsq + 2.5),
        _box_centered(xc, 0.0, -1.0, x1 - x0 - 0.4, 2.40, 22.0),
        _box_centered(xc, 0.0, cfg.tail_boom_z_mm, x1 - x0 - 0.4, 82.0, 2.40),
        _box_centered(199.0, 0.0, -4.0, 2.40, 78.0, 24.0),
        _box_centered(199.0, -9.20, -32.0, 4.0, 2.40, 26.0),
        _box_centered(199.0,  9.20, -32.0, 4.0, 2.40, 26.0),
        _box_centered(252.0, 0.0, -4.0, 2.40, 62.0, 22.0),
        _box_centered(252.0, -9.20, -30.0, 4.0, 2.40, 24.0),
        _box_centered(252.0,  9.20, -30.0, 4.0, 2.40, 24.0),
        _box_centered(280.0, 0.0, -8.5, 44.0, 46.0, 18.0),
        # Rear Under-Boom ESC Wire Conduit Collar at Tailcone Exit (X = 286..322 mm, Z = -26.0 mm)
        _box_centered(x1 - 18.0, 0.0, cfg.tail_boom_z_mm - 10.4, 36.0, 9.6, 7.2),
        # Internal MicoAir MTF-01P (33.20 x 20.80 x 16.80 mm) belly shelf at Z_top = -42.0 mm + Front 2x Pipe Anchor Sleeves + webs!
        _cyl_along_x(-31.5, -39.0, x0, x0 + 6.5, 4.50),
        _cyl_along_x( 31.5, -39.0, x0, x0 + 6.5, 4.50),
        _box_centered(x0 + 3.8, -36.5, -39.0, 5.4, 12.0, 3.6),
        _box_centered(x0 + 3.8,  36.5, -39.0, 5.4, 12.0, 3.6),
        _box_centered(x0 + 3.8, -31.5, -43.5, 5.4, 3.6, 10.0),
        _box_centered(x0 + 3.8,  31.5, -43.5, 5.4, 3.6, 10.0),
        _box_centered(224.0, 0.0, -46.5, 37.0, 25.0, 9.0),
        _box_centered(x0 + 4.5, -40.0, -22.0, 9.0, 8.0, 8.0),
        _box_centered(x0 + 4.5,  40.0, -22.0, 9.0, 8.0, 8.0),
        _box_centered(x0 + 4.5,   0.0, -50.0, 9.0, 10.0, 8.0),
    ]
    cuts = [
        _cyl_along_x(0.0, cfg.tail_boom_z_mm, x0 - 2.0, x1 + 2.0, 0.5 * tsq),
        # Aft Dorsal Pinch-Clamp Slit (X = 260..322.5 mm) + 2x Exterior-Accessible M3 Split-Clamp Ports (X = 268 & 292 mm)!
        _box_centered(291.5, 0.0, -2.5, 63.0, 1.25, 12.0),
        _cyl_along_y(268.0, -4.20, -24.0, 24.0, 1.62, 24),
        _cyl_along_y(268.0, -4.20, 8.90, 24.0, 3.05, 24),
        _cyl_along_y(268.0, -4.20, -24.0, -7.90, 3.29, 6),
        _cyl_along_y(292.0, -5.20, -22.0, 22.0, 1.62, 24),
        _cyl_along_y(292.0, -5.20, 8.60, 22.0, 3.05, 24),
        _cyl_along_y(292.0, -5.20, -22.0, -7.60, 3.29, 6),
        # Rear ESC Power/Signal Wire Entry Port below Ø16 mm round tail boom at X = 322.0 mm!
        _box_centered(x1 - 18.0, 0.0, cfg.tail_boom_z_mm - 10.6, 42.0, 5.8, 4.0),
        # Optical-flow & LiDAR lens aperture (20.4 x 10.0 mm) + 4x M2 ports + 2x Front Pipe Through-Bores!
        _cyl_along_x(-31.5, -39.0, x0 - 6.5, x0 + 7.0, 2.30),
        _cyl_along_x( 31.5, -39.0, x0 - 6.5, x0 + 7.0, 2.30),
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
    r_f3_0 = np.column_stack([np.full(88, x0 + 1.2), _inset_2d_ring(yz_x0_f3, 0.90, 88)])
    r_f3_1 = np.column_stack([np.full(88, x0 - 5.5), _inset_2d_ring(yz_x0_f3, 0.96, 88)])
    r_f3_i0 = np.column_stack([np.full(88, x0 + 1.5), _inset_2d_ring(yz_x0_f3, 1.90, 88)])
    r_f3_i1 = np.column_stack([np.full(88, x0 - 5.8), _inset_2d_ring(yz_x0_f3, 1.90, 88)])
    f3_fwd_spigot = loft_3d_sections([r_f3_1, r_f3_0]) - loft_3d_sections([r_f3_i1, r_f3_i0])
    f3_fwd_pipes = _cyl_along_x(-31.5, -39.0, x0 - 5.5, x0 + 0.8, 3.60) + _cyl_along_x(31.5, -39.0, x0 - 5.5, x0 + 0.8, 3.60)
    assy = (assy + f3_fwd_spigot + f3_fwd_pipes) - m3d.Manifold.batch_boolean(cuts, m3d.OpType.Add)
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
    tongue_fwd = _box_centered(x0 - 1.5, 0.0, 8.35, 5.4, 18.0, 1.8) + _box_centered(x0 + 1.1, 0.0, 9.55, 1.8, 18.0, 2.6)
    tongue_aft = _box_centered(x1 + 2.0, 0.0, 12.4, 5.2, 18.0, 2.0) - _cyl_along_z(-2.0, 0.0, 8.0, 16.0, 1.625, 24)

    assy = dome + tongue_fwd + tongue_aft
    prt = orient_manifold_for_print(assy, rot_xyz=(0.0, 90.0, 0.0))
    return assy, prt
