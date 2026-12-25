"""Pure OpenCASCADE (Build123d) NURBS / Analytic B-Rep STEP & SOLIDWORKS Kit Generator
for the ROC VTOL Y3 RTF O4 (1200 x 917 x 198 mm, 313 mm V-Tail) UAV
(Excluding DJI N3 Goggles & DJI O4 Air Unit — Empty Ready-to-Mount DJI O4 Nose Hood).

Constructs every structural mount, empty DJI O4 Ready Nose Hood, 0.42 mm single-wall ribbed
airframe skin, carbon-fibre tube, motor, and 8x4.5" 3D-twisted propeller as a smooth NURBS /
analytic OpenCASCADE B-Rep solid (zero mesh facets!) and exports:
  1. `cad/solidworks_1200mm/parts_step/*.step` — 29 individual STEP AP214 part files
  2. `cad/solidworks_1200mm/assemblies_step/`:
       - `ROC_VTOL_Y3_O4_1200_Complete_Assembly_Hover.step`
       - `ROC_VTOL_Y3_O4_1200_Complete_Assembly_Cruise.step`
  3. `cad/solidworks_1200mm/solidworks_native_kit/`:
       - `Batch_Convert_STEP_to_Native_SLDPRT_and_SLDASM.swb`
       - `Build_Native_FeatureTree_Wing_and_TiltPod.swb`
       - `ROC_VTOL_Y3_O4_1200_SolidWorks_Equations.txt`
       - `curves_sldcrv/*.sldcrv`
"""

from __future__ import annotations

import copy
import glob
import json
import math
import os
import time
import build123d as bd
import numpy as np
from OCP.BRepCheck import BRepCheck_Analyzer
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
    wing_section_xz_at_y,
    winglet_section_xz_at_u,
)
import build_structural_parts as sp


# Authentic ROC Wing VTOL Multi-Material Palette for SOLIDWORKS XCAF Appearances
COL_WHITE_PETG = bd.Color(0.94, 0.95, 0.97)
COL_O4_HOOD_GRAPHITE = bd.Color(0.20, 0.23, 0.28)
COL_STRUCT_PETG = bd.Color(0.20, 0.54, 0.88)
COL_CLEVIS_PETG = bd.Color(0.95, 0.50, 0.14)
COL_CARBON_3K = bd.Color(0.13, 0.14, 0.16)
COL_STEEL = bd.Color(0.74, 0.77, 0.81)
COL_MOTOR = bd.Color(0.18, 0.20, 0.25)
COL_PROP = bd.Color(0.10, 0.12, 0.14)
COL_CANOPY = bd.Color(0.22, 0.30, 0.42)


def _clean_files_in_dir(folder: str, pattern: str) -> None:
    if os.path.isdir(folder):
        for p in glob.glob(os.path.join(folder, pattern)):
            try:
                os.remove(p)
            except OSError:
                pass


def _tag(shape: bd.Shape, label: str, color: bd.Color) -> bd.Shape:
    out = _only_solids(shape)
    out.label = label
    out.color = color
    return out


def _heal_brep(shape: bd.Shape) -> bd.Shape:
    if BRepCheck_Analyzer(shape.wrapped).IsValid():
        return shape
    from OCP.ShapeFix import ShapeFix_Shape

    fixer = ShapeFix_Shape(shape.wrapped)
    fixer.SetPrecision(1e-3)
    fixer.SetMaxTolerance(0.05)
    fixer.Perform()
    return _only_solids(bd.Shape(fixer.Shape()))


def _only_solids(shape: bd.Shape) -> bd.Shape:
    sols = list(shape.solids())
    if not sols:
        raise RuntimeError("Operation produced 0 3D solids")
    return sols[0] if len(sols) == 1 else bd.Compound(sols)


def _safe_union(shapes: list[bd.Shape]) -> bd.Shape:
    clean = [s for shp in shapes for s in shp.solids()]
    if not clean:
        raise RuntimeError("No solids passed to _safe_union")
    if len(clean) == 1:
        return clean[0]
    in_comp = bd.Compound(clean)
    bb_in = in_comp.bounding_box()
    max_in_vol = max(float(s.volume) for s in clean)
    try:
        res = clean[0].fuse(*clean[1:])
        sols = list(res.solids())
        tot_vol = sum(float(s.volume) for s in sols)
        if sols and tot_vol >= 0.96 * max_in_vol:
            bb_out = res.bounding_box()
            if (
                bb_out.size.X >= 0.98 * bb_in.size.X
                and bb_out.size.Y >= 0.98 * bb_in.size.Y
                and bb_out.size.Z >= 0.98 * bb_in.size.Z
            ):
                return sols[0] if len(sols) == 1 else bd.Compound(sols)
    except Exception:
        pass
    return in_comp


def _safe_common(a: bd.Shape, b: bd.Shape) -> bd.Shape:
    return _only_solids(_only_solids(a).intersect(_only_solids(b)))


def _safe_cut(a: bd.Shape, cutters: list[bd.Shape] | bd.Shape) -> bd.Shape:
    """Cut each 3D Solid in `a` individually so multi-solid compounds NEVER skip boolean cuts in OCCT!"""
    c_list = cutters if isinstance(cutters, list) else [cutters]
    clean_cuts = [s for shp in c_list for s in shp.solids()]
    if not clean_cuts:
        return _only_solids(a)
    out_sols: list[bd.Solid] = []
    for s in a.solids():
        cut_res = s.cut(*clean_cuts)
        out_sols.extend(list(cut_res.solids()))
    if not out_sols:
        raise RuntimeError("Boolean cut removed all 3D solids")
    return out_sols[0] if len(out_sols) == 1 else bd.Compound(out_sols)


def _inset_and_subsample_2d(pts: np.ndarray, inset_mm: float, target_n: int = 45) -> list[tuple[float, float]]:
    """Resample open airfoil contour from exact Upper TE -> round LE -> exact Lower TE (`endpoint=True`!)
    so `Line(p2[-1], p2[0])` closes ONLY the 0.9 mm blunt trailing edge."""
    arr = np.asarray(pts, dtype=np.float64)
    if len(arr) > 2 and np.linalg.norm(arr[0] - arr[-1]) < 1e-6:
        arr = arr[:-1]
    if inset_mm > 1e-5:
        poly = ShpPolygon(arr).buffer(-inset_mm, join_style="mitre", mitre_limit=2.5)
        if poly.is_empty:
            raise ValueError(f"Inset {inset_mm} collapsed section")
        if poly.geom_type == "MultiPolygon":
            poly = max(poly.geoms, key=lambda g: g.area)
        arr = np.asarray(poly.exterior.coords[:-1], dtype=np.float64)

    area2 = float(np.sum(arr[:, 0] * np.roll(arr[:, 1], -1) - np.roll(arr[:, 0], -1) * arr[:, 1]))
    if area2 < 0.0:
        arr = arr[::-1].copy()

    n = len(arr)
    xmax = float(arr[:, 0].max())
    best_k = 0
    best_score = -1e9
    for k in range(n):
        p_a, p_b = arr[k], arr[(k + 1) % n]
        if 0.5 * (p_a[0] + p_b[0]) > xmax - 4.0 and p_b[1] > p_a[1]:
            score = 0.5 * (p_a[0] + p_b[0]) * 100.0 + (p_b[1] - p_a[1])
            if score > best_score:
                best_score = score
                best_k = (k + 1) % n
    arr = np.roll(arr, -best_k, axis=0)

    diffs = np.diff(arr, axis=0)
    ds = np.hypot(diffs[:, 0], diffs[:, 1])
    xm = 0.5 * (arr[:-1, 0] + arr[1:, 0])
    xmin = float(arr[:, 0].min())
    xnorm = (xm - xmin) / max(1.0, xmax - xmin)
    weight = ds * (1.0 + 2.2 * np.exp(-9.0 * xnorm))
    cum = np.concatenate([[0.0], np.cumsum(weight)])
    targets = np.linspace(0.0, cum[-1], target_n, endpoint=True)
    u = np.interp(targets, cum, arr[:, 0])
    v = np.interp(targets, cum, arr[:, 1])
    u[0], v[0] = float(arr[0, 0]), float(arr[0, 1])
    u[-1], v[-1] = float(arr[-1, 0]), float(arr[-1, 1])
    return [(float(u[i]), float(v[i])) for i in range(target_n)]


def _airfoil_spline_face_on_plane(pts_2d: np.ndarray, plane: bd.Plane, inset_mm: float = 0.0) -> bd.Face:
    p2 = _inset_and_subsample_2d(pts_2d, inset_mm=inset_mm, target_n=44)
    k_le = int(np.argmin([pt[0] for pt in p2]))
    if 2 <= k_le <= len(p2) - 3:
        wire = bd.Wire([bd.Spline(p2[: k_le + 1], periodic=False), bd.Spline(p2[k_le:], periodic=False), bd.Line(p2[-1], p2[0])])
    else:
        wire = bd.Wire([bd.Spline(p2, periodic=False), bd.Line(p2[-1], p2[0])])
    return plane * bd.make_face(wire)


def _periodic_spline_face_on_plane(pts_2d: np.ndarray, plane: bd.Plane, inset_mm: float = 0.0, n_ctrl: int = 36) -> bd.Face:
    arr = np.asarray(pts_2d, dtype=np.float64)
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

    half_n = max(10, n_ctrl // 2)
    t_top = np.linspace(0.0, math.pi, half_n + 1)
    t_bot = np.linspace(-math.pi, 0.0, half_n + 1)
    top_pts = [(float(np.interp(t, ang_ext, u_ext)), float(np.interp(t, ang_ext, v_ext))) for t in t_top]
    bot_pts = [(float(np.interp(t, ang_ext, u_ext)), float(np.interp(t, ang_ext, v_ext))) for t in t_bot]
    bot_pts[0] = top_pts[-1]
    bot_pts[-1] = top_pts[0]
    return plane * bd.make_face(bd.Wire([bd.Spline(top_pts, periodic=False), bd.Spline(bot_pts, periodic=False)]))


# ---------------------------------------------------------------------------
# 1. Pure NURBS B-Rep Swept Wing Panels, Blended Winglets & Ailerons
# ---------------------------------------------------------------------------

def _wing_plane_y(y_signed: float) -> bd.Plane:
    """CRITICAL: z_dir=(0,-1,0) so y_dir = z_dir x x_dir = (0,0,+1) = +Z UPWARD (right-side-up Clark-Y!)."""
    return bd.Plane(origin=(0.0, y_signed, 0.0), x_dir=(1.0, 0.0, 0.0), z_dir=(0.0, -1.0, 0.0))


def _cyl_between_3d_bd(p0: tuple[float, float, float], p1: tuple[float, float, float], radius: float) -> bd.Shape:
    dx, dy, dz = p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]
    length = math.sqrt(dx * dx + dy * dy + dz * dz)
    mid = (0.5 * (p0[0] + p1[0]), 0.5 * (p0[1] + p1[1]), 0.5 * (p0[2] + p1[2]))
    return bd.Plane(origin=mid, z_dir=(dx / length, dy / length, dz / length)) * bd.Cylinder(radius, length)


def _brep_wing_annular_collar(
    y0_signed: float,
    y1_signed: float,
    y_abs_a: float,
    y_abs_b: float,
    inset_outer: float,
    inset_inner: float,
    tip_taper: float = 0.0,
    cfg: AeroTri1200Config = CFG,
) -> bd.Shape:
    ymin, ymax = min(y0_signed, y1_signed), max(y0_signed, y1_signed)
    t_min = tip_taper if y1_signed < y0_signed else 0.0
    t_max = tip_taper if y1_signed >= y0_signed else 0.0
    f_out = bd.loft(
        [
            sp._common_wing_inset_face_at_y(ymin, y_abs_a, y_abs_b, inset_outer + t_min, cfg),
            sp._common_wing_inset_face_at_y(ymax, y_abs_a, y_abs_b, inset_outer + t_max, cfg),
        ],
        ruled=True,
    )
    f_in = bd.loft(
        [
            sp._common_wing_inset_face_at_y(ymin - 0.3, y_abs_a, y_abs_b, inset_inner, cfg),
            sp._common_wing_inset_face_at_y(ymax + 0.3, y_abs_a, y_abs_b, inset_inner, cfg),
        ],
        ruled=True,
    )
    return _safe_cut(f_out, f_in)


def build_brep_wing_panel(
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
) -> tuple[bd.Shape, bd.Shape]:
    y0, y1 = side * y_start_abs, side * y_end_abs
    p_start = wing_section_xz_at_y(y_start_abs, cfg, n_half=52)
    p_end = wing_section_xz_at_y(y_end_abs, cfg, n_half=52)

    outer = bd.loft(
        [
            _airfoil_spline_face_on_plane(p_start, _wing_plane_y(y0), 0.0),
            _airfoil_spline_face_on_plane(p_end, _wing_plane_y(y1), 0.0),
        ],
        ruled=True,
    )

    ya_in, yb_in = side * (y_start_abs + 0.85), side * (y_end_abs - 0.85)
    p_a = wing_section_xz_at_y(y_start_abs + 0.85, cfg, n_half=52)
    p_b = wing_section_xz_at_y(y_end_abs - 0.85, cfg, n_half=52)
    main_cav = bd.loft(
        [
            _airfoil_spline_face_on_plane(p_a, _wing_plane_y(ya_in), cfg.skin_wall_mm),
            _airfoil_spline_face_on_plane(p_b, _wing_plane_y(yb_in), cfg.skin_wall_mm),
        ],
        ruled=True,
    )
    end_open_0 = bd.loft(
        [
            _airfoil_spline_face_on_plane(p_start, _wing_plane_y(side * (y_start_abs - 0.4)), 2.4),
            _airfoil_spline_face_on_plane(p_a, _wing_plane_y(side * (y_start_abs + 1.2)), 2.4),
        ],
        ruled=True,
    )
    end_open_1 = bd.loft(
        [
            _airfoil_spline_face_on_plane(p_b, _wing_plane_y(side * (y_end_abs - 1.2)), 2.4),
            _airfoil_spline_face_on_plane(p_end, _wing_plane_y(side * (y_end_abs + 0.4)), 2.4),
        ],
        ruled=True,
    )
    shell = _safe_cut(outer, [main_cav, end_open_0, end_open_1])

    seg_len = y_end_abs - y_start_abs
    ym = side * 0.5 * (y_start_abs + y_end_abs)
    internals: list[bd.Shape] = []
    web_fracs = [0.16, 0.58, 0.70] if has_servo_pocket else ([0.16, 0.42, 0.58, 0.70] if aileron_bay_range else [0.16, 0.42, 0.58, 0.80])
    for frac in web_fracs:
        x0 = wing_le_x_at_y(y_start_abs, cfg) + frac * wing_chord_at_y(y_start_abs, cfg)
        x1 = wing_le_x_at_y(y_end_abs, cfg) + frac * wing_chord_at_y(y_end_abs, cfg)
        ang = math.degrees(math.atan2(x1 - x0, seg_len)) * side
        internals.append(bd.Pos(0.5 * (x0 + x1), ym, 0.0) * bd.Rot(0.0, 0.0, -ang) * bd.Box(cfg.rib_thickness_mm, seg_len - 0.4, 52.0))

    n_int = max(2, round(seg_len / 34.0))
    bay_y0 = aileron_bay_range[0] - cfg.aileron_cove_gap_y_mm if aileron_bay_range is not None else -1.0
    bay_y1 = aileron_bay_range[1] + cfg.aileron_cove_gap_y_mm if aileron_bay_range is not None else -1.0
    for k in range(1, n_int):
        yr = y_start_abs + (k / n_int) * seg_len
        if has_servo_pocket and abs(yr - cfg.wing_servo_y_mm) < 26.0:
            continue
        if aileron_bay_range is not None and (abs(yr - bay_y0) < 5.5 or abs(yr - bay_y1) < 5.5):
            continue
        pr = wing_section_xz_at_y(yr, cfg, n_half=48)
        f_out = _airfoil_spline_face_on_plane(pr, _wing_plane_y(side * (yr - 0.23)), 0.25)
        f_in = _airfoil_spline_face_on_plane(pr, _wing_plane_y(side * (yr - 0.30)), 2.4)
        internals.append(_safe_cut(bd.extrude(f_out, amount=0.46 * side), bd.extrude(f_in, amount=0.60 * side)))

    # Seal W2 outboard (396 mm) & W3 inboard socket-backing (402.3 mm) end bulkheads + bridge blind rear-pin boss so Solids=1!
    if abs(y_end_abs - cfg.w2_y_end_mm) < 0.5:
        internals.append(bd.Pos(135.0, side * (y_end_abs - 0.75), 0.0) * bd.Box(210.0, 1.50, 50.0))
    if abs(y_start_abs - cfg.w3_y_start_mm) < 0.5:
        internals.append(bd.Pos(135.0, side * (y_start_abs + 6.45), 0.0) * bd.Box(210.0, 1.50, 50.0))
    if has_rear_pin and pin_blind_end_abs is not None:
        internals.append(bd.Pos(cfg.rear_pin_x_mm, side * (pin_blind_end_abs - 1.2), 0.0) * bd.Box(26.0, 1.40, 22.0))

    cove_cut = None
    knuckle_raw_lugs: list[bd.Shape] = []
    hinge_bores: list[bd.Shape] = []
    if aileron_bay_range is not None:
        ay0 = max(y_start_abs, bay_y0)
        ay1 = min(y_end_abs, bay_y1)
        if ay1 > ay0 + 0.5:
            c_frac = 1.0 - cfg.aileron_chord_frac - 0.015
            xc0 = wing_le_x_at_y(ay0, cfg) + c_frac * wing_chord_at_y(ay0, cfg)
            xc1 = wing_le_x_at_y(ay1, cfg) + c_frac * wing_chord_at_y(ay1, cfg)
            slope_x = (xc1 - xc0) / (ay1 - ay0)
            ay0_ext = ay0 - (8.0 if abs(ay0 - y_start_abs) < 0.2 else 0.0)
            ay1_ext = ay1 + (8.0 if abs(ay1 - y_end_abs) < 0.2 else 0.0)
            x_e0 = xc0 - (0.25 if abs(ay0 - y_start_abs) < 0.2 else 0.0)
            x_e1 = xc1 - (0.25 if abs(ay1 - y_end_abs) < 0.2 else 0.0)
            pts_cove = [
                (x_e0, side * ay0_ext),
                (x_e0 + 95.0, side * ay0_ext),
                (x_e1 + 95.0, side * ay1_ext),
                (x_e1, side * ay1_ext),
            ]
            cove_cut = bd.Pos(0.0, 0.0, -30.0) * bd.extrude(bd.make_face(bd.Polygon(*pts_cove, align=None)), amount=60.0)

            yw0 = max(y_start_abs + 0.2, ay0 - 0.4)
            yw1 = min(y_end_abs - 0.2, ay1 + 0.4)
            xw0 = xc0 + slope_x * (yw0 - ay0)
            xw1 = xc0 + slope_x * (yw1 - ay0)
            pts_wall = [
                (xw0 - 0.78, side * yw0),
                (xw0 + 0.15, side * yw0),
                (xw1 + 0.15, side * yw1),
                (xw1 - 0.78, side * yw1),
            ]
            internals.append(bd.Pos(0.0, 0.0, -25.0) * bd.extrude(bd.make_face(bd.Polygon(*pts_wall, align=None)), amount=50.0))

            # 1. SOLID FLAT INBOARD CLOSING END-WALL + Ø2.20 mm Hinge-Rod Bearing Socket (zero open hole!)
            if ay0 > y_start_abs + 1.0:
                internals.append(bd.Pos(xc0 + 25.0, side * (ay0 - 2.25), 0.0) * bd.Box(62.0, 5.20, 50.0))
                xh_a, zh_a = aileron_hinge_line_xz_at_y(ay0 - 7.8, cfg)
                xh_b, zh_b = aileron_hinge_line_xz_at_y(ay0 + 0.4, cfg)
                internals.append(_cyl_between_3d_bd((xh_a, side * (ay0 - 7.8), zh_a), (xh_b, side * (ay0 + 0.4), zh_b), 2.25))
                xb0, zb0 = aileron_hinge_line_xz_at_y(ay0 - 6.6, cfg)
                xb1, zb1 = aileron_hinge_line_xz_at_y(ay0 + 2.0, cfg)
                hinge_bores.append(_cyl_between_3d_bd((xb0, side * (ay0 - 6.6), zb0), (xb1, side * (ay0 + 2.0), zb1), 0.5 * cfg.hinge_pin_bore_mm))

            # 2. SOLID FLAT OUTBOARD CLOSING END-WALL + Ø2.20 mm Hinge-Rod Bearing Socket (zero open hole!)
            if ay1 < y_end_abs - 1.0:
                internals.append(bd.Pos(xc1 + 25.0, side * (ay1 + 2.25), 0.0) * bd.Box(62.0, 5.20, 50.0))
                xh_a, zh_a = aileron_hinge_line_xz_at_y(ay1 - 0.4, cfg)
                xh_b, zh_b = aileron_hinge_line_xz_at_y(ay1 + 7.8, cfg)
                internals.append(_cyl_between_3d_bd((xh_a, side * (ay1 - 0.4), zh_a), (xh_b, side * (ay1 + 7.8), zh_b), 2.25))
                xb0, zb0 = aileron_hinge_line_xz_at_y(ay1 - 2.0, cfg)
                xb1, zb1 = aileron_hinge_line_xz_at_y(ay1 + 6.6, cfg)
                hinge_bores.append(_cyl_between_3d_bd((xb0, side * (ay1 - 2.0), zb0), (xb1, side * (ay1 + 6.6), zb1), 0.5 * cfg.hinge_pin_bore_mm))

            # 3. Mid-Span Molded Hinge-Rod Support Knuckles along the Cove Wall!
            for yk in (cfg.aileron_knuckle_y1_mm, cfg.aileron_knuckle_y2_mm):
                if max(y_start_abs + 4.0, ay0 + 4.0) < yk < min(y_end_abs - 4.0, ay1 - 4.0):
                    xc_k = wing_le_x_at_y(yk, cfg) + c_frac * wing_chord_at_y(yk, cfg)
                    xh_k, zh_k = aileron_hinge_line_xz_at_y(yk, cfg)
                    xk0, zk0 = aileron_hinge_line_xz_at_y(yk - 1.70, cfg)
                    xk1, zk1 = aileron_hinge_line_xz_at_y(yk + 1.70, cfg)
                    lug_cyl = _cyl_between_3d_bd((xk0, side * (yk - 1.70), zk0), (xk1, side * (yk + 1.70), zk1), 2.15)
                    lug_arm = bd.Pos(0.5 * (xc_k - 1.4 + xh_k), side * yk, zh_k) * bd.Box(xh_k - (xc_k - 1.4), 3.40, 4.10)
                    knuckle_raw_lugs.append(_only_solids(lug_cyl.fuse(lug_arm)))
                    xb0, zb0 = aileron_hinge_line_xz_at_y(yk - 3.0, cfg)
                    xb1, zb1 = aileron_hinge_line_xz_at_y(yk + 3.0, cfg)
                    hinge_bores.append(_cyl_between_3d_bd((xb0, side * (yk - 3.0), zb0), (xb1, side * (yk + 3.0), zb1), 0.5 * cfg.hinge_pin_bore_mm))

    bores: list[bd.Shape] = []
    extra_spigots: list[bd.Shape] = []
    slot_cuts: list[bd.Shape] = []
    slv_t = 0.62
    is_w3_tip = abs(y_end_abs - cfg.w3_y_end_mm) <= 1.0
    lip_len = 4.80 if is_w3_tip else 5.50
    slot_d = 5.80
    outboard_is_male = True  # W1 (189), W2 (396), AND W3 (535 -> W4 Winglet!) all have outboard Male Spigots!

    # Inboard (y_start_abs) Female Airfoil Perimeter Receiving Slot + Inner Backing Wall!
    internals.append(
        _brep_wing_annular_collar(side * y_start_abs, side * (y_start_abs + slot_d + 0.9), y_start_abs, y_start_abs + 6.4, 0.50, 3.00, 0.0, cfg)
    )
    slot_cuts.append(
        _brep_wing_annular_collar(side * (y_start_abs - 0.3), side * (y_start_abs + slot_d), y_start_abs, y_start_abs + 6.4, 0.62, 2.18, 0.0, cfg)
    )

    tip_span_ref = 5.8 if is_w3_tip else 6.4
    extra_spigots.append(
        _brep_wing_annular_collar(side * (y_end_abs - 0.6), side * (y_end_abs + lip_len), y_end_abs, y_end_abs + tip_span_ref, 0.92, 1.88, 0.06, cfg)
    )
    if is_w3_tip:
        # W3 outboard tip (Y = 535 mm): Flat closing bulkhead + Tubular Alignment Pipe Spigot (OD 7.60 / ID 5.20 mm) plugging into W4 Winglet!
        internals.append(bd.Pos(140.0, side * (y_end_abs - 0.75), 0.0) * bd.Box(160.0, 1.50, 40.0))
        internals.append(
            bd.Pos(cfg.winglet_pipe_x_mm, side * (y_end_abs - 5.0), cfg.winglet_pipe_z_mm)
            * bd.Rot(90.0, 0.0, 0.0)
            * bd.Cylinder(4.60, 10.0)
        )
        extra_spigots.append(
            bd.Pos(cfg.winglet_pipe_x_mm, side * (y_end_abs + 0.5 * (lip_len - 0.8)), cfg.winglet_pipe_z_mm)
            * bd.Rot(90.0, 0.0, 0.0)
            * bd.Cylinder(3.80, lip_len + 0.8)
        )
        bores.append(
            bd.Pos(cfg.winglet_pipe_x_mm, side * (y_end_abs + 0.5 * (lip_len - 10.0)), cfg.winglet_pipe_z_mm)
            * bd.Rot(90.0, 0.0, 0.0)
            * bd.Cylinder(2.60, lip_len + 12.0)
        )

    if has_spar:
        ye = min(y_end_abs, spar_blind_end_abs) if spar_blind_end_abs else y_end_abs
        if ye > y_start_abs:
            sl_end = min(y_end_abs, ye + (1.4 if spar_blind_end_abs else 0.0))
            internals.append(
                bd.Pos(cfg.spar_x_mm, side * 0.5 * (y_start_abs + sl_end), cfg.spar_z_mm)
                * bd.Rot(90.0, 0.0, 0.0)
                * bd.Cylinder(0.5 * cfg.spar_slip_bore_mm + slv_t, sl_end - y_start_abs)
            )
            internals.append(
                bd.Pos(cfg.spar_x_mm, side * (y_start_abs + 0.5 * (slot_d + 1.0)), cfg.spar_z_mm)
                * bd.Rot(90.0, 0.0, 0.0)
                * bd.Cylinder(7.95, slot_d + 1.0)
            )
            slot_cuts.append(
                bd.Pos(cfg.spar_x_mm, side * (y_start_abs + 0.5 * slot_d - 0.15), cfg.spar_z_mm)
                * bd.Rot(90.0, 0.0, 0.0)
                * bd.Cylinder(7.15, slot_d + 0.7)
            )
            b_y0 = y_start_abs - 1.5
            b_y1 = ye + (0.0 if spar_blind_end_abs else (lip_len + 1.5 if outboard_is_male else 1.5))
            if (not spar_blind_end_abs) and outboard_is_male:
                extra_spigots.append(
                    bd.Pos(cfg.spar_x_mm, side * (y_end_abs + 0.5 * (lip_len - 0.8)), cfg.spar_z_mm)
                    * bd.Rot(90.0, 0.0, 0.0)
                    * bd.Cylinder(6.95, lip_len + 0.8)
                )
            bores.append(
                bd.Pos(cfg.spar_x_mm, side * 0.5 * (b_y0 + b_y1), cfg.spar_z_mm)
                * bd.Rot(90.0, 0.0, 0.0)
                * bd.Cylinder(0.5 * cfg.spar_slip_bore_mm, b_y1 - b_y0)
            )

    if has_rear_pin:
        ye = min(y_end_abs, pin_blind_end_abs) if pin_blind_end_abs else y_end_abs
        if ye > y_start_abs:
            sl_end = min(y_end_abs, ye + (1.4 if pin_blind_end_abs else 0.0))
            internals.append(
                bd.Pos(cfg.rear_pin_x_mm, side * 0.5 * (y_start_abs + sl_end), cfg.rear_pin_z_mm)
                * bd.Rot(90.0, 0.0, 0.0)
                * bd.Cylinder(0.5 * cfg.rear_pin_slip_bore_mm + slv_t, sl_end - y_start_abs)
            )
            internals.append(
                bd.Pos(cfg.rear_pin_x_mm, side * (y_start_abs + 0.5 * (slot_d + 1.0)), cfg.rear_pin_z_mm)
                * bd.Rot(90.0, 0.0, 0.0)
                * bd.Cylinder(4.90, slot_d + 1.0)
            )
            slot_cuts.append(
                bd.Pos(cfg.rear_pin_x_mm, side * (y_start_abs + 0.5 * slot_d - 0.15), cfg.rear_pin_z_mm)
                * bd.Rot(90.0, 0.0, 0.0)
                * bd.Cylinder(4.10, slot_d + 0.7)
            )
            b_y0 = y_start_abs - 1.5
            b_y1 = ye + (0.0 if pin_blind_end_abs else (lip_len + 1.5 if outboard_is_male else 1.5))
            if (not pin_blind_end_abs) and outboard_is_male:
                extra_spigots.append(
                    bd.Pos(cfg.rear_pin_x_mm, side * (y_end_abs + 0.5 * (lip_len - 0.8)), cfg.rear_pin_z_mm)
                    * bd.Rot(90.0, 0.0, 0.0)
                    * bd.Cylinder(3.90, lip_len + 0.8)
                )
            bores.append(
                bd.Pos(cfg.rear_pin_x_mm, side * 0.5 * (b_y0 + b_y1), cfg.rear_pin_z_mm)
                * bd.Rot(90.0, 0.0, 0.0)
                * bd.Cylinder(0.5 * cfg.rear_pin_slip_bore_mm, b_y1 - b_y0)
            )

    if has_wire_conduit:
        ye = min(y_end_abs, cfg.wing_servo_y_mm - 22.0)
        if ye > y_start_abs:
            internals.append(
                bd.Pos(cfg.wire_conduit_x_mm, side * 0.5 * (y_start_abs + ye), cfg.wire_conduit_z_mm)
                * bd.Rot(90.0, 0.0, 0.0)
                * bd.Cylinder(3.85, ye - y_start_abs)
            )
            internals.append(
                bd.Pos(cfg.wire_conduit_x_mm, side * (y_start_abs + 0.5 * (slot_d + 1.0)), cfg.wire_conduit_z_mm)
                * bd.Rot(90.0, 0.0, 0.0)
                * bd.Cylinder(4.95, slot_d + 1.0)
            )
            slot_cuts.append(
                bd.Pos(cfg.wire_conduit_x_mm, side * (y_start_abs + 0.5 * slot_d - 0.15), cfg.wire_conduit_z_mm)
                * bd.Rot(90.0, 0.0, 0.0)
                * bd.Cylinder(4.10, slot_d + 0.7)
            )
            w_outboard_through = y_end_abs < (cfg.wing_servo_y_mm - 25.0)
            if w_outboard_through and outboard_is_male:
                extra_spigots.append(
                    bd.Pos(cfg.wire_conduit_x_mm, side * (y_end_abs + 0.5 * (lip_len - 0.8)), cfg.wire_conduit_z_mm)
                    * bd.Rot(90.0, 0.0, 0.0)
                    * bd.Cylinder(3.90, lip_len + 0.8)
                )
            b_y0 = y_start_abs - 1.5
            b_y1 = (y_end_abs + lip_len + 1.5) if (w_outboard_through and outboard_is_male) else (ye + 1.0)
            bores.append(
                bd.Pos(cfg.wire_conduit_x_mm, side * 0.5 * (b_y0 + b_y1), cfg.wire_conduit_z_mm)
                * bd.Rot(90.0, 0.0, 0.0)
                * bd.Cylinder(3.10, b_y1 - b_y0)
            )

    # Open-Underside Recessed Exact TowerPro MG90S Bay (centered to drive exact 50% middle of 1-piece aileron at |Y| = 383.00 mm!)
    # + Full-Height 8.60 x 9.35 mm Wire Pass-Through Holes directly through BOTH M2 Support Walls into the internal wing wire pipe!
    if has_servo_pocket:
        ys_abs = cfg.wing_servo_y_mm
        sy_c = side * ys_abs
        sx_c = cfg.wing_servo_x_mm
        z_seat = cfg.wing_servo_seat_z_mm  # -9.20 mm
        hp = 0.5 * cfg.mg90s_hole_pitch_mm  # 13.75 mm (27.50 mm exact!)
        pocket_d = cfg.mg90s_bottom_to_tab_mm + 0.30  # 16.80 mm
        internals.append(bd.Pos(sx_c - 2.4, side * (ys_abs - 1.2), -1.0) * bd.Box(20.8, 49.6, 22.0))
        servo_bores = [
            bd.Pos(sx_c, sy_c, 0.5 * (-20.0 + z_seat)) * bd.Box(13.00, 33.20, z_seat - (-20.0)),
            bd.Pos(sx_c, sy_c, 0.5 * (-21.3 + z_seat + pocket_d)) * bd.Box(cfg.mg90s_body_w_mm + 0.40, cfg.mg90s_body_l_mm + 0.50, (z_seat + pocket_d) - (-21.3)),
            # Direct Wire Pass-Through Holes (8.60 x 9.35 mm, Z = -2.025..+7.325 mm) through BOTH Inboard & Outboard M2 Support Walls!
            bd.Pos(sx_c, side * (ys_abs - 17.0), 2.65) * bd.Box(8.60, 13.00, 9.35),
            bd.Pos(sx_c, side * (ys_abs - 21.7), -0.60) * bd.Box(7.70, 5.00, 8.10),
            bd.Pos(sx_c, side * (ys_abs + 16.0), 2.60) * bd.Box(8.50, 11.00, 9.25),
            # Enclosed internal wire turnaround & return duct (non-coplanar staggered bounds, 1.15 mm solid wall to pocket!)
            bd.Pos(112.1, side * (ys_abs + 19.2), 1.70) * bd.Box(15.60, 3.80, 6.90),
            bd.Pos(106.6, side * (ys_abs - 1.2), 1.65) * bd.Box(3.90, 43.80, 6.40),
            bd.Pos(112.0, side * (ys_abs - 21.1), 1.45) * bd.Box(14.20, 4.20, 6.40),
            bd.Pos(sx_c, sy_c - hp, 0.5 * (-22.5 + z_seat + 6.40)) * bd.Cylinder(0.90, (z_seat + 6.40) - (-22.5)),
            bd.Pos(sx_c, sy_c + hp, 0.5 * (-23.2 + z_seat + 6.40)) * bd.Cylinder(0.90, (z_seat + 6.40) - (-23.2)),
        ]
        bores.append(_only_solids(servo_bores[0].fuse(*servo_bores[1:])))

    bores.extend(hinge_bores)
    mid_clip = bd.loft(
        [
            _airfoil_spline_face_on_plane(p_start, _wing_plane_y(y0), 0.18),
            _airfoil_spline_face_on_plane(p_end, _wing_plane_y(y1), 0.18),
        ],
        ruled=True,
    )
    assy = _safe_union([shell, _safe_common(_safe_union(internals), mid_clip)] + extra_spigots)
    if cove_cut is not None:
        assy = _safe_cut(assy, cove_cut)
    if knuckle_raw_lugs:
        clipped_lugs = [_safe_common(lg, mid_clip) for lg in knuckle_raw_lugs]
        assy = _safe_union([assy] + clipped_lugs)
    if slot_cuts:
        assy = _safe_cut(assy, slot_cuts)
    if bores:
        assy = _safe_cut(assy, bores)

    rot_x = -90.0 if side > 0 else 90.0
    prt = sp.place_on_print_bed(assy, rot=(rot_x, 0.0, 0.0))
    return assy, prt


def apply_brep_pitot_ports_w1_l(w1_l_shape: bd.Shape, cfg: AeroTri1200Config = CFG) -> bd.Shape:
    """Cut the mid-corridor Matek ASPD-4525 Pitot probe collar port, 20x20x4.5 mm PCB internal bay clearance,
    and I2C wire ports strictly on Port Inboard Wing 12_Wing_W1_Inboard_L at Y = cfg.pitot_y_mm (-75.50 mm)."""
    yp = cfg.pitot_y_mm
    xle_p = wing_le_x_at_y(abs(yp), cfg)
    pitot_cuts = [
        bd.Pos(xle_p + 6.0, yp, 0.80) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(3.20, 20.0),
        bd.Pos(xle_p + 34.0, yp, 0.0) * bd.Box(21.2, 21.2, 5.60),
        bd.Pos(95.5, yp, 8.20) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(1.65, 23.0),
        bd.Pos(110.25, yp, -0.35) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(2.05, 12.5),
    ]
    return _safe_cut(w1_l_shape, pitot_cuts)


def build_brep_blended_winglet(side: int = 1, cfg: AeroTri1200Config = CFG) -> tuple[bd.Shape, bd.Shape]:
    y0 = cfg.w3_y_end_mm
    dy_tot = cfg.winglet_span_y_mm
    dz_tot = cfg.winglet_rise_z_mm
    c0 = wing_chord_at_y(y0, cfg)
    c_tip = cfg.winglet_tip_chord_mm
    x_le0 = wing_le_x_at_y(y0, cfg)

    outer_faces, mid_faces = [], []
    u_vals = [0.0, 0.09, 0.25, 0.52, 0.78, 1.0]
    for u in u_vals:
        y_abs = y0 + u * dy_tot
        pts = winglet_section_xz_at_u(u, cfg, n_half=48)
        pl = _wing_plane_y(side * y_abs)
        outer_faces.append(_airfoil_spline_face_on_plane(pts, pl, 0.0))
        mid_faces.append(_airfoil_spline_face_on_plane(pts, pl, 0.18))

    # Hollow single-wall cavity starts at u = 0.105 (Y_abs = 541.8 mm, cleanly outboard of the 5.15 mm deep female receiving slot!)
    inner_faces = []
    u_cav = [0.105, 0.30, 0.56, 0.80, 0.98]
    for k, u in enumerate(u_cav):
        y_abs = y0 + u * dy_tot
        pts = winglet_section_xz_at_u(u, cfg, n_half=48)
        ins = 1.4 if k == len(u_cav) - 1 else cfg.skin_wall_mm
        inner_faces.append(_airfoil_spline_face_on_plane(pts, _wing_plane_y(side * y_abs), ins))

    outer = bd.loft(outer_faces, ruled=False)
    cavity = bd.loft(inner_faces, ruled=False)
    mid_wl = bd.loft(mid_faces, ruled=False)
    xw0 = x_le0 + 0.42 * c0
    xw1 = x_le0 + cfg.winglet_sweep_x_mm + 0.42 * c_tip
    ang = math.degrees(math.atan2(xw1 - xw0, dy_tot)) * side
    web = (
        bd.Pos(0.5 * (xw0 + xw1), side * (y0 + 0.5 * dy_tot), 0.5 * dz_tot)
        * bd.Rot(0.0, 0.0, -ang)
        * bd.Box(cfg.rib_thickness_mm, dy_tot - 2.0, dz_tot + 35.0)
    )
    body = _safe_union([_safe_cut(outer, cavity), _safe_common(web, mid_wl)])

    # Inboard (Y = 535.0 mm) 5.15 mm Deep Female Airfoil Perimeter Receiving Slot + Counterbored Circular Pipe Socket (ID 8.00 mm)!
    wl_airfoil_slot = _brep_wing_annular_collar(
        side * (y0 - 0.3), side * (y0 + 5.15), y0, y0 + 5.8, 0.62, 2.18, 0.0, cfg
    )
    wl_pipe_slot = (
        bd.Pos(cfg.winglet_pipe_x_mm, side * (y0 + 2.35), cfg.winglet_pipe_z_mm)
        * bd.Rot(90.0, 0.0, 0.0)
        * bd.Cylinder(4.00, 5.70)
    )
    wl_pipe_bore = (
        bd.Pos(cfg.winglet_pipe_x_mm, side * (y0 + 2.75), cfg.winglet_pipe_z_mm)
        * bd.Rot(90.0, 0.0, 0.0)
        * bd.Cylinder(2.60, 6.50)
    )
    assy = _safe_cut(_safe_cut(body, wl_airfoil_slot), [wl_pipe_slot, wl_pipe_bore])
    rot_x = -90.0 if side > 0 else 90.0
    prt = sp.place_on_print_bed(assy, rot=(rot_x, 0.0, 0.0))
    return assy, prt


def build_brep_aileron_segment(
    y_start_abs: float,
    y_end_abs: float,
    side: int = 1,
    has_horn_slot: bool = True,
    cfg: AeroTri1200Config = CFG,
) -> tuple[bd.Shape, bd.Shape]:
    def ail_face(y_abs: float, y_plane_signed: float, inset_mm: float = 0.0) -> bd.Face:
        pts2 = wing_section_xz_at_y(y_abs, cfg, n_half=56)
        chord = wing_chord_at_y(y_abs, cfg)
        x_le = wing_le_x_at_y(y_abs, cfg)
        x_h = x_le + (1.0 - cfg.aileron_chord_frac) * chord

        n_mid = len(pts2) // 2
        upper_branch = pts2[: n_mid + 1][::-1]
        lower_branch = pts2[n_mid:]

        x_b = x_h + 2.4
        x_te_u, z_te_u = float(pts2[0, 0]), float(pts2[0, 1])
        x_te_l, z_te_l = float(pts2[-1, 0]), float(pts2[-1, 1])
        x_m = 0.5 * (x_b + x_te_u)

        zu_b = float(np.interp(x_b, upper_branch[:, 0], upper_branch[:, 1]))
        zl_b = float(np.interp(x_b, lower_branch[:, 0], lower_branch[:, 1]))
        zu_m = float(np.interp(x_m, upper_branch[:, 0], upper_branch[:, 1]))
        zl_m = float(np.interp(x_m, lower_branch[:, 0], lower_branch[:, 1]))
        z_apex = 0.5 * (zu_b + zl_b)

        poly_pts = [
            (x_te_u, z_te_u),
            (x_m, zu_m),
            (x_b, zu_b),
            (x_h - 1.8, z_apex),
            (x_b, zl_b),
            (x_m, zl_m),
            (x_te_l, z_te_l),
        ]
        if inset_mm > 1e-5:
            p_in = ShpPolygon(poly_pts).buffer(-inset_mm, join_style="mitre", mitre_limit=3.0)
            if p_in.geom_type == "MultiPolygon":
                p_in = max(p_in.geoms, key=lambda g: g.area)
            pts2d = [(float(u), float(v)) for u, v in list(p_in.exterior.coords)[:-1]]
        else:
            pts2d = [(float(u), float(v)) for u, v in poly_pts]
        return _wing_plane_y(y_plane_signed) * bd.make_face(bd.Wire.make_polygon(pts2d))

    outer = bd.loft([ail_face(y_start_abs, side * y_start_abs, 0.0), ail_face(y_end_abs, side * y_end_abs, 0.0)], ruled=True)
    cav = bd.loft(
        [
            ail_face(y_start_abs + 0.85, side * (y_start_abs + 0.85), cfg.skin_wall_mm),
            ail_face(y_end_abs - 0.85, side * (y_end_abs - 0.85), cfg.skin_wall_mm),
        ],
        ruled=True,
    )
    shell = _safe_cut(outer, cav)

    xh0, zh0 = aileron_hinge_xz_at_y(y_start_abs, cfg)
    xh1, zh1 = aileron_hinge_xz_at_y(y_end_abs, cfg)
    p0_3d = (xh0, side * y_start_abs, zh0)
    p1_3d = (xh1, side * y_end_abs, zh1)
    dx, dy, dz = p1_3d[0] - p0_3d[0], p1_3d[1] - p0_3d[1], p1_3d[2] - p0_3d[2]
    plen = math.sqrt(dx * dx + dy * dy + dz * dz)
    ym, xm_h, zm_h = 0.5 * (p0_3d[1] + p1_3d[1]), 0.5 * (xh0 + xh1), 0.5 * (zh0 + zh1)
    seg_len = y_end_abs - y_start_abs
    ang_h = math.degrees(math.atan2(xh1 - xh0, seg_len)) * side

    pin_pl = bd.Plane(origin=(xm_h, ym, zm_h), z_dir=(dx / plen, dy / plen, dz / plen))
    pin_sleeve = pin_pl * bd.Cylinder(0.5 * cfg.hinge_pin_bore_mm + 0.65, plen)
    pin_bore = pin_pl * bd.Cylinder(0.5 * cfg.hinge_pin_bore_mm, plen + 4.0)
    web = bd.Pos(xm_h + 13.0, ym, zm_h) * bd.Rot(0.0, 0.0, -ang_h) * bd.Box(cfg.rib_thickness_mm, seg_len - 0.4, 24.0)

    internals = [pin_sleeve, web]
    knuckle_cuts = []
    for yk in (cfg.aileron_knuckle_y1_mm, cfg.aileron_knuckle_y2_mm):
        if y_start_abs + 4.0 < yk < y_end_abs - 4.0:
            xh_k, zh_k = aileron_hinge_line_xz_at_y(yk, cfg)
            internals.append(bd.Pos(xh_k + 0.8, side * yk, zh_k) * bd.Box(11.0, 7.20, 16.0))
            knuckle_cuts.append(bd.Pos(xh_k - 1.2, side * yk, zh_k) * bd.Box(7.60, 4.80, 16.0))

    y_horn_abs = 0.5 * (y_start_abs + y_end_abs)
    xh_horn, zh_horn = aileron_hinge_line_xz_at_y(y_horn_abs, cfg)
    yh_horn = side * y_horn_abs
    if has_horn_slot:
        internals.append(bd.Pos(xh_horn + 8.0, yh_horn, zh_horn - 1.5) * bd.Box(19.0, 9.2, 14.0))

    mid_ail = bd.loft([ail_face(y_start_abs, side * y_start_abs, 0.18), ail_face(y_end_abs, side * y_end_abs, 0.18)], ruled=True)
    assy = _safe_cut(_safe_union([shell, _safe_common(_safe_union(internals), mid_ail)]), pin_bore)
    if knuckle_cuts:
        assy = _safe_cut(assy, knuckle_cuts)
    if has_horn_slot:
        assy = _safe_cut(
            assy,
            [
                bd.Pos(xh_horn + 8.0, yh_horn, zh_horn - 3.5) * bd.Box(14.0, 1.6, 8.0),
                bd.Pos(xh_horn + 8.0, yh_horn + side * 2.0, zh_horn - 7.45) * bd.Box(14.0, 5.6, 8.0),
                bd.Pos(xh_horn + 4.0, yh_horn + side * 2.5, zh_horn - 5.0) * bd.Cylinder(0.925, 14.0),
                bd.Pos(xh_horn + 12.0, yh_horn + side * 2.5, zh_horn - 5.0) * bd.Cylinder(0.925, 14.0),
            ],
        )

    rot_x = -90.0 if side > 0 else 90.0
    prt = sp.place_on_print_bed(assy, rot=(rot_x, 0.0, 0.0))
    return assy, prt


# ---------------------------------------------------------------------------
# 2. Pure NURBS B-Rep 313.0 mm Span V-Tail Fins & Ruddervators
# ---------------------------------------------------------------------------

def _vtail_plane_z(s_mm: float) -> bd.Plane:
    return bd.Plane(origin=(0.0, 0.0, s_mm), x_dir=(1.0, 0.0, 0.0), z_dir=(0.0, 0.0, 1.0))


def _place_vtail_on_aircraft(local_shape: bd.Shape, side: int, cfg: AeroTri1200Config = CFG) -> bd.Shape:
    rx = -side * (90.0 - cfg.vtail_dihedral_deg)
    return (
        bd.Pos(cfg.vtail_le_x_mm, side * cfg.vtail_root_y_mm, cfg.tail_boom_z_mm + cfg.vtail_root_z_offset_mm)
        * bd.Rot(rx, 0.0, 0.0)
        * local_shape
    )


def build_brep_vtail_fin(side: int = 1, cfg: AeroTri1200Config = CFG) -> tuple[bd.Shape, bd.Shape]:
    span = cfg.vtail_slant_span_mm
    swp = cfg.vtail_le_sweep_mm
    s_root = 3.00  # Flush root datum plane mating with 06_VTail_Hub's sculpted NACA 00105 root saddle!

    def fin_pts(s_mm: float) -> np.ndarray:
        u = max(0.0, min(1.0, s_mm / span))
        c = cfg.vtail_root_chord_mm + u * (cfg.vtail_tip_chord_mm - cfg.vtail_root_chord_mm)
        pts = naca4_blunt_coords(c, 0.0, 0.4, 0.105, 1.00, 46)
        pts[:, 0] += swp * u
        return pts

    outer = bd.loft(
        [
            _airfoil_spline_face_on_plane(fin_pts(s_root), _vtail_plane_z(s_root), 0.0),
            _airfoil_spline_face_on_plane(fin_pts(span), _vtail_plane_z(span), 0.0),
        ],
        ruled=True,
    )
    cav = bd.loft(
        [
            _airfoil_spline_face_on_plane(fin_pts(s_root + 6.60), _vtail_plane_z(s_root + 6.60), cfg.skin_wall_mm),
            _airfoil_spline_face_on_plane(fin_pts(span - 0.85), _vtail_plane_z(span - 0.85), cfg.skin_wall_mm),
        ],
        ruled=True,
    )
    root_open = bd.loft(
        [
            _airfoil_spline_face_on_plane(fin_pts(s_root), _vtail_plane_z(s_root - 0.40), 2.95),
            _airfoil_spline_face_on_plane(fin_pts(s_root + 6.80), _vtail_plane_z(s_root + 6.80), 2.95),
        ],
        ruled=True,
    )
    # 5.55 mm Deep Prismatic Double-Wall Female NACA 00105 Root Receiving Slot (s = 3.00..8.55 mm) + Ø7.30 mm Pipe Socket!
    root_slot_outer = bd.loft(
        [
            sp._vtail_common_spigot_face(s_root - 0.40, s_root, s_root + 5.80, 0.62, cfg),
            sp._vtail_common_spigot_face(s_root + 5.55, s_root, s_root + 5.80, 0.62, cfg),
        ],
        ruled=True,
    )
    root_slot_inner = bd.loft(
        [
            sp._vtail_common_spigot_face(s_root - 0.80, s_root, s_root + 5.80, 2.15, cfg),
            sp._vtail_common_spigot_face(s_root + 5.90, s_root, s_root + 5.80, 2.15, cfg),
        ],
        ruled=True,
    )
    root_airfoil_slot = _safe_cut(root_slot_outer, root_slot_inner)
    root_pipe_socket = bd.Pos(32.0, 0.0, s_root + 2.55) * bd.Cylinder(3.65, 6.10)
    shell = _safe_cut(outer, [cav, root_open])

    sc0, sc1 = 14.0, 167.0
    lenc, zcm = sc1 - sc0, 0.5 * (sc0 + sc1)
    xc0 = swp * (sc0 / span) + 0.68 * (cfg.vtail_root_chord_mm + (sc0 / span) * (cfg.vtail_tip_chord_mm - cfg.vtail_root_chord_mm))
    xc1 = swp * (sc1 / span) + 0.68 * (cfg.vtail_root_chord_mm + (sc1 / span) * (cfg.vtail_tip_chord_mm - cfg.vtail_root_chord_mm))
    ang_c = math.degrees(math.atan2(xc1 - xc0, lenc))
    # Pure Z-end-aligned swept cove prism (y_dir = z_dir x x_dir = (0,-1,0)x(1,0,0) = (0,0,+1) = +Z_span; extrudes Y=+16..-16!)
    pl_vtc = bd.Plane(origin=(0.0, 16.0, 0.0), x_dir=(1.0, 0.0, 0.0), z_dir=(0.0, -1.0, 0.0))
    cove_cut = bd.extrude(
        pl_vtc * bd.make_face(bd.Polygon((xc0, sc0), (xc0 + 68.0, sc0), (xc1 + 68.0, sc1), (xc1, sc1), align=None)),
        amount=32.0,
    )
    cove_wall = bd.Pos(0.5 * (xc0 + xc1) - 0.32, 0.0, zcm) * bd.Rot(0.0, ang_c, 0.0) * bd.Box(0.75, 24.0, lenc + 2.0)
    end_wall_root = bd.Pos(xc0 + 20.0, 0.0, sc0 - 2.1) * bd.Box(52.0, 24.0, 4.8)
    end_wall_tip = bd.Pos(xc1 + 20.0, 0.0, sc1 + 2.1) * bd.Box(52.0, 24.0, 4.8)

    xh_rv0 = swp * (15.0 / span) + 0.715 * (cfg.vtail_root_chord_mm + (15.0 / span) * (cfg.vtail_tip_chord_mm - cfg.vtail_root_chord_mm))
    xh_rv1 = swp * (166.0 / span) + 0.715 * (cfg.vtail_root_chord_mm + (166.0 / span) * (cfg.vtail_tip_chord_mm - cfg.vtail_root_chord_mm))
    rv_slp = (xh_rv1 - xh_rv0) / (166.0 - 15.0)
    rv_pin_boss = _cyl_between_3d_bd(
        (xh_rv0 + rv_slp * (8.5 - 15.0), 0.0, 8.5),
        (xh_rv0 + rv_slp * (172.5 - 15.0), 0.0, 172.5),
        2.05,
    )
    rv_pin_bore = _cyl_between_3d_bd(
        (xh_rv0 + rv_slp * (9.2 - 15.0), 0.0, 9.2),
        (xh_rv0 + rv_slp * (171.8 - 15.0), 0.0, 171.8),
        0.5 * cfg.hinge_pin_bore_mm,
    )

    internals = [
        cove_wall,
        end_wall_root,
        end_wall_tip,
        rv_pin_boss,
        bd.Pos(32.0, 0.0, 0.5 * (s_root + 96.0)) * bd.Cylinder(2.15 + 0.65, 96.0 - s_root),
        bd.Pos(32.0, 0.0, s_root + 3.30) * bd.Cylinder(4.60, 6.60),
    ]
    for frac in (0.20, 0.48):
        xw0 = frac * cfg.vtail_root_chord_mm
        xw1 = swp + frac * cfg.vtail_tip_chord_mm
        ang_w = math.degrees(math.atan2(xw1 - xw0, span))
        internals.append(bd.Pos(0.5 * (xw0 + xw1), 0.0, 0.5 * (s_root + span)) * bd.Rot(0.0, ang_w, 0.0) * bd.Box(cfg.rib_thickness_mm, 24.0, (span - s_root) - 1.0))

    spar_bore = bd.Pos(32.0, 0.0, 48.0) * bd.Cylinder(2.15, 96.0)
    mid_fin = bd.loft(
        [
            _airfoil_spline_face_on_plane(fin_pts(s_root), _vtail_plane_z(s_root), 0.18),
            _airfoil_spline_face_on_plane(fin_pts(span), _vtail_plane_z(span), 0.18),
        ],
        ruled=True,
    )
    local_fin = _safe_cut(
        _safe_union([shell, _safe_common(_safe_union(internals), mid_fin)]),
        [cove_cut, spar_bore, rv_pin_bore, root_airfoil_slot, root_pipe_socket],
    )
    prt = sp.place_on_print_bed(local_fin)
    assy = _place_vtail_on_aircraft(local_fin, side, cfg)
    return assy, prt


def build_brep_vtail_ruddervator(side: int = 1, cfg: AeroTri1200Config = CFG) -> tuple[bd.Shape, bd.Shape]:
    s0, s1 = 15.0, 166.0
    slen = s1 - s0
    span = cfg.vtail_slant_span_mm
    swp = cfg.vtail_le_sweep_mm

    def rv_face(s_mm: float, inset_mm: float = 0.0) -> bd.Face:
        u = s_mm / span
        c = cfg.vtail_root_chord_mm + u * (cfg.vtail_tip_chord_mm - cfg.vtail_root_chord_mm)
        x_le = swp * u
        x_h = x_le + (1.0 - cfg.vtail_ruddervator_frac) * c
        x_te = x_le + c
        half_h = 0.038 * c
        poly_pts = [
            (x_te, 0.50),
            (x_h + 1.8, half_h),
            (x_h - 1.6, 0.0),
            (x_h + 1.8, -half_h),
            (x_te, -0.50),
        ]
        if inset_mm > 1e-5:
            p_in = ShpPolygon(poly_pts).buffer(-inset_mm, join_style="mitre", mitre_limit=3.0)
            if p_in.geom_type == "MultiPolygon":
                p_in = max(p_in.geoms, key=lambda g: g.area)
            pts2d = [(float(px), float(py)) for px, py in list(p_in.exterior.coords)[:-1]]
        else:
            pts2d = [(float(px), float(py)) for px, py in poly_pts]
        return _vtail_plane_z(s_mm) * bd.make_face(bd.Wire.make_polygon(pts2d))

    outer = bd.loft([rv_face(s0, 0.0), rv_face(s1, 0.0)], ruled=True)
    cav = bd.loft([rv_face(s0 + 0.85, cfg.skin_wall_mm), rv_face(s1 - 0.85, cfg.skin_wall_mm)], ruled=True)
    shell = _safe_cut(outer, cav)

    xh0 = swp * (s0 / span) + 0.715 * (cfg.vtail_root_chord_mm + (s0 / span) * (cfg.vtail_tip_chord_mm - cfg.vtail_root_chord_mm))
    xh1 = swp * (s1 / span) + 0.715 * (cfg.vtail_root_chord_mm + (s1 / span) * (cfg.vtail_tip_chord_mm - cfg.vtail_root_chord_mm))
    ang_h = math.degrees(math.atan2(xh1 - xh0, slen))
    pin_tf = bd.Pos(0.5 * (xh0 + xh1), 0.0, 0.5 * (s0 + s1)) * bd.Rot(0.0, ang_h, 0.0)
    pin_sleeve = pin_tf * bd.Cylinder(0.5 * cfg.hinge_pin_bore_mm + 0.60, slen)
    pin_bore = pin_tf * bd.Cylinder(0.5 * cfg.hinge_pin_bore_mm, slen + 4.0)
    horn_boss = bd.Pos(xh0 + 8.0, 0.0, s0 + 14.0) * bd.Box(16.0, 9.0, 8.6)
    horn_slot = bd.Pos(xh0 + 8.0, side * 2.5, s0 + 14.0) * bd.Box(12.0, 6.0, 1.5)
    m2_h1 = bd.Pos(xh0 + 5.0, 0.0, s0 + 14.0 + 2.2) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(0.925, 12.0)
    m2_h2 = bd.Pos(xh0 + 11.0, 0.0, s0 + 14.0 + 2.2) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(0.925, 12.0)

    mid_rv = bd.loft([rv_face(s0, 0.18), rv_face(s1, 0.18)], ruled=True)
    local_rv = _safe_cut(_safe_union([shell, _safe_common(_safe_union([pin_sleeve, horn_boss]), mid_rv)]), [pin_bore, horn_slot, m2_h1, m2_h2])
    prt = sp.place_on_print_bed(local_rv)
    assy = _place_vtail_on_aircraft(local_rv, side, cfg)
    return assy, prt


# ---------------------------------------------------------------------------
# 3. Class-A NURBS B-Rep ROC Fuselage Pod (F1, F2, F3, F4)
# ---------------------------------------------------------------------------

def _fuse_plane_x(x_mm: float) -> bd.Plane:
    return bd.Plane(origin=(x_mm, 0.0, 0.0), x_dir=(0.0, 1.0, 0.0), z_dir=(1.0, 0.0, 0.0))


def _fuse_yz_raw(x_mm: float, cfg: AeroTri1200Config = CFG, n_pts: int = 72) -> np.ndarray:
    return fuselage_yz_ring(x_mm, n_pts=n_pts, cfg=cfg)


def build_brep_fuselage_f1(cfg: AeroTri1200Config = CFG) -> tuple[bd.Shape, bd.Shape]:
    """PART 08b: Class-A NURBS Forward 6S Battery Bay (X = -145..+4 mm) with 360-deg Double-Wall Nose Receiving Slot,
    2x Counterbored Front Pipe Sockets, and 360-deg Aft Male Collar + 2x Aft Pipe Spigots!"""
    x0, x1 = cfg.fuse_x_nose_mm, cfg.fuse_x_f1_f2_mm
    xs_out = [x0, -112.0, -74.0, -32.0, x1]
    outer = bd.loft([_periodic_spline_face_on_plane(_fuse_yz_raw(x, cfg), _fuse_plane_x(x), 0.0) for x in xs_out], ruled=False)

    yz_x0 = _fuse_yz_raw(x0, cfg)
    yz_x1 = _fuse_yz_raw(x1, cfg)
    cav_open_fwd = bd.loft(
        [
            _periodic_spline_face_on_plane(yz_x0, _fuse_plane_x(x0 - 0.4), 4.10),
            _periodic_spline_face_on_plane(yz_x0, _fuse_plane_x(x0 + 7.2), 4.10),
        ],
        ruled=True,
    )
    cav_main = bd.loft(
        [
            _periodic_spline_face_on_plane(_fuse_yz_raw(x0 + 7.0, cfg), _fuse_plane_x(x0 + 7.0), 0.52),
            _periodic_spline_face_on_plane(_fuse_yz_raw(-95.0, cfg), _fuse_plane_x(-95.0), 0.52),
            _periodic_spline_face_on_plane(_fuse_yz_raw(-48.0, cfg), _fuse_plane_x(-48.0), 0.52),
            _periodic_spline_face_on_plane(_fuse_yz_raw(x1 - 1.0, cfg), _fuse_plane_x(x1 - 1.0), 0.52),
        ],
        ruled=False,
    )
    cav_open_aft = bd.loft(
        [
            _periodic_spline_face_on_plane(yz_x1, _fuse_plane_x(x1 - 1.4), 4.0),
            _periodic_spline_face_on_plane(yz_x1, _fuse_plane_x(x1 + 0.4), 4.0),
        ],
        ruled=True,
    )
    # 360-deg Front Female Perimeter Receiving Slot (6.30 mm deep: X = -145.0 .. -138.7 mm, inset 1.05..2.75 mm) receiving 08a Nose Hood!
    f1_fwd_slot = _safe_cut(
        bd.loft(
            [
                _periodic_spline_face_on_plane(yz_x0, _fuse_plane_x(x0 - 0.4), 1.05),
                _periodic_spline_face_on_plane(yz_x0, _fuse_plane_x(x0 + 6.3), 1.05),
            ],
            ruled=True,
        ),
        bd.loft(
            [
                _periodic_spline_face_on_plane(yz_x0, _fuse_plane_x(x0 - 0.8), 2.75),
                _periodic_spline_face_on_plane(yz_x0, _fuse_plane_x(x0 + 6.7), 2.75),
            ],
            ruled=True,
        ),
    )
    shell = _safe_cut(outer, [cav_open_fwd, cav_main, cav_open_aft])

    cx0, cx1 = cfg.canopy_x_fwd_mm, cfg.canopy_x_aft_mm
    cx_mid, clen = 0.5 * (cx0 + cx1), cx1 - cx0
    internals = [
        bd.Pos(0.5 * ((x0 + 7.2) + (x1 - 1.2)), 0.0, -45.95) * bd.Box((x1 - 1.2) - (x0 + 7.2), 76.0, 1.4),
        bd.Pos(cx_mid, -24.2, 8.0) * bd.Box(clen + 4.0, 2.4, 12.0),
        bd.Pos(cx_mid,  24.2, 8.0) * bd.Box(clen + 4.0, 2.4, 12.0),
        bd.Pos(-1.5, 0.0, 8.85) * bd.Box(5.0, 52.0, 5.0),
        # Front 2x Counterbored Pipe-Socket Bosses (Y = +-26.5, Z = -31.6) + radial webs to inner slot wall!
        bd.Pos(x0 + 3.6, -26.5, -31.6) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(4.90, 7.2),
        bd.Pos(x0 + 3.6,  26.5, -31.6) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(4.90, 7.2),
        bd.Pos(x0 + 3.6, -32.2, -31.6) * bd.Box(7.2, 9.0, 3.6),
        bd.Pos(x0 + 3.6,  32.2, -31.6) * bd.Box(7.2, 9.0, 3.6),
        # Aft 2x Pipe-Spigot Anchor Sleeves (Y = +-34.5, Z = -40.5) + radial hull/floor webs + 3x M3 Bulkhead Bosses!
        bd.Pos(x1 - 3.25, -34.5, -40.5) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(4.60, 6.5),
        bd.Pos(x1 - 3.25,  34.5, -40.5) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(4.60, 6.5),
        bd.Pos(x1 - 3.8, -39.5, -40.5) * bd.Box(5.4, 12.0, 3.6),
        bd.Pos(x1 - 3.8,  39.5, -40.5) * bd.Box(5.4, 12.0, 3.6),
        bd.Pos(x1 - 3.8, -34.5, -45.0) * bd.Box(5.4, 3.6, 10.0),
        bd.Pos(x1 - 3.8,  34.5, -45.0) * bd.Box(5.4, 3.6, 10.0),
        bd.Pos(x1 - 4.0, -42.0, -22.0) * bd.Box(8.0, 8.0, 8.0),
        bd.Pos(x1 - 4.0,  42.0, -22.0) * bd.Box(8.0, 8.0, 8.0),
        bd.Pos(x1 - 4.0,   0.0, -52.0) * bd.Box(8.0, 10.0, 8.0),
    ]
    mid_f1 = bd.loft([_periodic_spline_face_on_plane(_fuse_yz_raw(x, cfg), _fuse_plane_x(x), 0.20) for x in xs_out], ruled=False)
    cuts = [
        f1_fwd_slot,
        # Keyway notches in inner backing wall for 08a's captured M3 hex-nut bosses + dual O4 antenna relief!
        bd.Pos(x0 + 3.1, -32.8, -20.0) * bd.Box(6.8, 10.6, 11.2),
        bd.Pos(x0 + 3.1,  32.8, -20.0) * bd.Box(6.8, 10.6, 11.2),
        bd.Pos(-151.0, -15.5, -6.0) * bd.Rot(0.0, 28.0, 0.0) * bd.Cylinder(2.50, 40.0),
        bd.Pos(-151.0,  15.5, -6.0) * bd.Rot(0.0, 28.0, 0.0) * bd.Cylinder(2.50, 40.0),
        # Front 2x Counterbored Circular Pipe Sockets (ID 7.60 mm x 5.85 mm deep + ID 4.60 mm bore)!
        bd.Pos(x0 + 2.725, -26.5, -31.6) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(3.80, 6.25),
        bd.Pos(x0 + 2.725,  26.5, -31.6) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(3.80, 6.25),
        bd.Pos(x0 + 3.6, -26.5, -31.6) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(2.30, 8.6),
        bd.Pos(x0 + 3.6,  26.5, -31.6) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(2.30, 8.6),
        bd.Pos(cx_mid, 0.0, 12.0) * bd.Box(clen, 46.8, 20.0),
        bd.Pos(-1.5, 0.0, 14.40) * bd.Box(5.8, 18.6, 6.0),
        bd.Pos(x0 + 3.0, 0.0, -20.0) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(1.625, 92.0),
        bd.Pos(-2.0, 0.0, 11.0) * bd.Cylinder(1.30, 14.0),
        bd.Pos(x1 - 4.0, -42.0, -22.0) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(1.625, 11.0),
        bd.Pos(x1 - 4.0,  42.0, -22.0) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(1.625, 11.0),
        bd.Pos(x1 - 4.0,   0.0, -52.0) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(1.625, 11.0),
    ]
    # Full 360-deg Aft Stepped Male Perimeter Spigot + 2x Reduced-OD Tubular Pipe Spigots (Y = +-34.5, Z = -40.5) plugging into 09_F2!
    f1_aft_spigot = _safe_cut(
        bd.loft(
            [
                _periodic_spline_face_on_plane(yz_x1, _fuse_plane_x(x1 - 1.2), 0.90),
                _periodic_spline_face_on_plane(yz_x1, _fuse_plane_x(x1 + 5.5), 0.96),
            ],
            ruled=True,
        ),
        bd.loft(
            [
                _periodic_spline_face_on_plane(yz_x1, _fuse_plane_x(x1 - 1.5), 1.90),
                _periodic_spline_face_on_plane(yz_x1, _fuse_plane_x(x1 + 5.8), 1.90),
            ],
            ruled=True,
        ),
    )
    f1_aft_pipes = [
        bd.Pos(x1 + 2.35, -34.5, -40.5) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(3.60, 6.3),
        bd.Pos(x1 + 2.35,  34.5, -40.5) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(3.60, 6.3),
    ]
    f1_aft_pipe_bores = [
        bd.Pos(x1 + 1.0, -34.5, -40.5) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(2.30, 10.5),
        bd.Pos(x1 + 1.0,  34.5, -40.5) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(2.30, 10.5),
    ]
    assy = _heal_brep(
        _safe_cut(
            _safe_union(
                [
                    _safe_cut(_safe_union([shell, _safe_common(_safe_union(internals), mid_f1)]), cuts),
                    f1_aft_spigot,
                ]
                + f1_aft_pipes
            ),
            f1_aft_pipe_bores,
        )
    )
    prt = sp.place_on_print_bed(assy, rot=(0.0, -90.0, 0.0))
    return assy, prt


def _build_swept_wing_root_saddle(x0: float, x1: float, cfg: AeroTri1200Config = CFG, inset_mm: float = 0.0) -> bd.Shape:
    """Two-half ruled swept-wing carry-through saddle across Y = -48..0..+48 mm clipped to [x0, x1]."""
    yw = cfg.fuse_half_width_mm - (0.85 if inset_mm > 1e-5 else 0.0)
    p_side = wing_section_xz_at_y(yw, cfg, n_half=48)
    p_ctr = wing_section_xz_at_y(0.0, cfg, n_half=48)
    s_left = bd.loft(
        [
            _airfoil_spline_face_on_plane(p_side, _wing_plane_y(-yw), inset_mm),
            _airfoil_spline_face_on_plane(p_ctr, _wing_plane_y(0.0), inset_mm),
        ],
        ruled=True,
    )
    s_right = bd.loft(
        [
            _airfoil_spline_face_on_plane(p_ctr, _wing_plane_y(0.0), inset_mm),
            _airfoil_spline_face_on_plane(p_side, _wing_plane_y(yw), inset_mm),
        ],
        ruled=True,
    )
    margin_x = 1.8 if inset_mm > 1e-5 else 0.6
    clip_box = bd.Pos(0.5 * (x0 + x1), 0.0, 0.0) * bd.Box(x1 - x0 - margin_x, 130.0, 120.0)
    return _safe_common(_safe_union([s_left, s_right]), clip_box)


def build_brep_fuselage_f2(cfg: AeroTri1200Config = CFG) -> tuple[bd.Shape, bd.Shape]:
    """PART 09: Class-A NURBS Center Swept-Wing Root, Spar, Tail-Boom & ArgusFPV H7 FC Bay (X = +4..+182 mm)."""
    x0, x1 = cfg.fuse_x_f1_f2_mm, cfg.fuse_x_f2_f3_mm
    xs = [x0, 50.0, 110.0, 155.0, x1]
    fuse_outer = bd.loft([_periodic_spline_face_on_plane(_fuse_yz_raw(x, cfg), _fuse_plane_x(x), 0.0) for x in xs], ruled=False)
    wing_saddle = _build_swept_wing_root_saddle(x0, x1, cfg, inset_mm=0.0)
    wing_saddle_cav = _build_swept_wing_root_saddle(x0, x1, cfg, inset_mm=0.55)

    outer = _safe_union([fuse_outer, wing_saddle])
    # Constant-inset main cavity (zero spline overshoot!) + ruled end bulkhead openings
    cav_main = bd.loft(
        [
            _periodic_spline_face_on_plane(_fuse_yz_raw(x0 + 1.0, cfg), _fuse_plane_x(x0 + 1.0), 0.55),
            _periodic_spline_face_on_plane(_fuse_yz_raw(55.0, cfg), _fuse_plane_x(55.0), 0.55),
            _periodic_spline_face_on_plane(_fuse_yz_raw(120.0, cfg), _fuse_plane_x(120.0), 0.55),
            _periodic_spline_face_on_plane(_fuse_yz_raw(x1 - 1.0, cfg), _fuse_plane_x(x1 - 1.0), 0.55),
        ],
        ruled=False,
    )
    cav_fwd = bd.loft(
        [
            _periodic_spline_face_on_plane(_fuse_yz_raw(x0, cfg), _fuse_plane_x(x0 - 0.4), 3.0),
            _periodic_spline_face_on_plane(_fuse_yz_raw(x0 + 1.4, cfg), _fuse_plane_x(x0 + 1.4), 3.0),
        ],
        ruled=True,
    )
    cav_aft = bd.loft(
        [
            _periodic_spline_face_on_plane(_fuse_yz_raw(x1 - 1.4, cfg), _fuse_plane_x(x1 - 1.4), 3.0),
            _periodic_spline_face_on_plane(_fuse_yz_raw(x1, cfg), _fuse_plane_x(x1 + 0.4), 3.0),
        ],
        ruled=True,
    )
    shell = _safe_cut(outer, [cav_main, cav_fwd, cav_aft, wing_saddle_cav])

    tsq = cfg.tail_boom_clamp_mm
    x_tb_stop = cfg.spar_x_mm
    tb_len = x1 - x_tb_stop
    tb_xc = 0.5 * (x_tb_stop + x1)
    internals = [
        bd.Pos(0.5 * ((x0 + 7.0) + (x1 - 7.0)), 0.0, -45.95) * bd.Box((x1 - 7.0) - (x0 + 7.0), 72.0, 1.4),
        bd.Pos(cfg.spar_x_mm, 0.0, cfg.spar_z_mm) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(0.5 * cfg.spar_slip_bore_mm + 1.6, 95.0),
        bd.Pos(cfg.spar_x_mm, -26.0, -23.0) * bd.Box(12.0, 2.0, 45.0),
        bd.Pos(cfg.spar_x_mm,  26.0, -23.0) * bd.Box(12.0, 2.0, 45.0),
        bd.Pos(cfg.rear_pin_x_mm, 0.0, cfg.rear_pin_z_mm) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(0.5 * cfg.rear_pin_slip_bore_mm + 1.3, 95.0),
        bd.Pos(cfg.wire_conduit_x_mm, -42.5, cfg.wire_conduit_z_mm) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(3.6 + 0.8, 10.0),
        bd.Pos(cfg.wire_conduit_x_mm,  42.5, cfg.wire_conduit_z_mm) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(3.6 + 0.8, 10.0),
        bd.Pos(tb_xc, 0.0, cfg.tail_boom_z_mm) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(0.5 * tsq + 2.5, tb_len),
        bd.Pos(0.5 * (x_tb_stop + x1 - 0.8), 0.0, 2.0) * bd.Box((x1 - 0.8) - x_tb_stop, 2.80, 20.0),
        bd.Pos(128.0, 0.0, cfg.tail_boom_z_mm) * bd.Box(3.20, 92.0, 14.0),
        bd.Pos(cfg.rear_pin_x_mm, 0.0, -11.5) * bd.Box(3.40, 92.0, 17.0),
        bd.Pos(164.0, 0.0, -19.5) * bd.Box(14.0, 22.8, 21.0),
        bd.Pos(124.0, 0.0, cfg.tail_boom_z_mm + cfg.tail_boom_pin_z_offset_mm) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(3.20, 23.0),
        bd.Pos(x0 + 3.5, -34.5, -40.5) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(4.90, 7.0),
        bd.Pos(x0 + 3.5,  34.5, -40.5) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(4.90, 7.0),
        bd.Pos(x0 + 3.8, -39.5, -40.5) * bd.Box(6.8, 12.0, 3.6),
        bd.Pos(x0 + 3.8,  39.5, -40.5) * bd.Box(6.8, 12.0, 3.6),
        bd.Pos(x0 + 3.8, -34.5, -45.0) * bd.Box(6.8, 3.6, 10.0),
        bd.Pos(x0 + 3.8,  34.5, -45.0) * bd.Box(6.8, 3.6, 10.0),
        bd.Pos(x1 - 3.5, -31.5, -39.0) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(4.90, 7.0),
        bd.Pos(x1 - 3.5,  31.5, -39.0) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(4.90, 7.0),
        bd.Pos(x1 - 3.8, -36.5, -39.0) * bd.Box(6.8, 12.0, 3.6),
        bd.Pos(x1 - 3.8,  36.5, -39.0) * bd.Box(6.8, 12.0, 3.6),
        bd.Pos(x1 - 3.8, -31.5, -43.5) * bd.Box(6.8, 3.6, 10.0),
        bd.Pos(x1 - 3.8,  31.5, -43.5) * bd.Box(6.8, 3.6, 10.0),
        bd.Pos(x0 + 4.5, -42.0, -22.0) * bd.Box(8.5, 8.0, 8.0),
        bd.Pos(x0 + 4.5,  42.0, -22.0) * bd.Box(8.5, 8.0, 8.0),
        bd.Pos(x0 + 4.5,   0.0, -52.0) * bd.Box(8.5, 10.0, 8.0),
        bd.Pos(x1 - 4.5, -40.0, -22.0) * bd.Box(8.5, 8.0, 8.0),
        bd.Pos(x1 - 4.5,  40.0, -22.0) * bd.Box(8.5, 8.0, 8.0),
        bd.Pos(x1 - 4.5,   0.0, -50.0) * bd.Box(8.5, 10.0, 8.0),
    ] + [
        bd.Pos(63.0 + sx, sy, -44.65) * bd.Cylinder(3.0, 3.1)
        for sx in (-15.25, 15.25)
        for sy in (-15.25, 15.25)
    ] + [
        bd.Pos(134.0, y_rail, -44.0) * bd.Box(29.0, 1.20, 3.00)
        for y_rail in (-27.65, -11.35, -8.15, 8.15, 11.35, 27.65)
    ]
    cuts = [
        bd.Pos(cfg.spar_x_mm, 0.0, cfg.spar_z_mm) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(0.5 * cfg.spar_slip_bore_mm, 106.0),
        bd.Pos(cfg.spar_x_mm, -26.0, -17.5) * bd.Box(15.0, 6.0, 12.0),
        bd.Pos(cfg.spar_x_mm,  26.0, -17.5) * bd.Box(15.0, 6.0, 12.0),
        bd.Pos(cfg.rear_pin_x_mm, 0.0, cfg.rear_pin_z_mm) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(0.5 * cfg.rear_pin_slip_bore_mm, 106.0),
        bd.Pos(cfg.wire_conduit_x_mm, 0.0, cfg.wire_conduit_z_mm) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(3.6, 106.0),
        bd.Pos(0.5 * (cfg.tail_boom_x_fwd_mm - 0.3 + x1 + 3.0), 0.0, cfg.tail_boom_z_mm)
        * bd.Rot(0.0, 90.0, 0.0)
        * bd.Cylinder(0.5 * tsq, (x1 + 3.0) - (cfg.tail_boom_x_fwd_mm - 0.3)),
        bd.Pos(0.5 * (x_tb_stop - 2.0 + cfg.tail_boom_x_fwd_mm + 2.0), 0.0, -17.0)
        * bd.Rot(0.0, 90.0, 0.0)
        * bd.Cylinder(5.20, (cfg.tail_boom_x_fwd_mm + 2.0) - (x_tb_stop - 2.0)),
        bd.Pos(164.0, 0.0, -23.5) * bd.Box(14.6, 1.30, 15.0),
        bd.Pos(124.0, 0.0, cfg.tail_boom_z_mm + cfg.tail_boom_pin_z_offset_mm) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(1.35, 28.0),
        bd.Pos(44.0, -47.0, -18.0) * bd.Box(26.0, 12.0, 4.8),
        bd.Pos(44.0,  47.0, -18.0) * bd.Box(26.0, 12.0, 4.8),
        bd.Pos(x0 + 2.725, -34.5, -40.5) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(3.80, 6.25),
        bd.Pos(x0 + 2.725,  34.5, -40.5) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(3.80, 6.25),
        bd.Pos(x0 + 3.5, -34.5, -40.5) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(2.30, 8.5),
        bd.Pos(x0 + 3.5,  34.5, -40.5) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(2.30, 8.5),
        bd.Pos(x1 - 2.725, -31.5, -39.0) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(3.80, 6.25),
        bd.Pos(x1 - 2.725,  31.5, -39.0) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(3.80, 6.25),
        bd.Pos(x1 - 3.5, -31.5, -39.0) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(2.30, 8.5),
        bd.Pos(x1 - 3.5,  31.5, -39.0) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(2.30, 8.5),
        bd.Pos(x0 + 4.0, -42.0, -22.0) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(1.30, 11.0),
        bd.Pos(x0 + 4.0,  42.0, -22.0) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(1.30, 11.0),
        bd.Pos(x0 + 4.0,   0.0, -52.0) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(1.30, 11.0),
        bd.Pos(x1 - 4.0, -40.0, -22.0) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(1.30, 11.0),
        bd.Pos(x1 - 4.0,  40.0, -22.0) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(1.30, 11.0),
        bd.Pos(x1 - 4.0,   0.0, -50.0) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(1.30, 11.0),
    ] + [
        bd.Pos(63.0 + sx, sy, -45.0) * bd.Cylinder(1.25, 6.0)
        for sx in (-15.25, 15.25)
        for sy in (-15.25, 15.25)
    ] + sp._m3_clamp_port_along_y(164.0, 0.0, -25.8, 11.4, head_on_pos_y=True)
    # Full 360-deg Front & Aft Fuselage Double-Walled Female Receiving Slots + Left/Right Wing-Root Male Airfoil & 3-Pipe Spigots!
    yz_f2_x0 = _fuse_yz_raw(x0, cfg)
    f2_fwd_back = _safe_cut(
        bd.loft(
            [
                _periodic_spline_face_on_plane(yz_f2_x0, _fuse_plane_x(x0), 0.50),
                _periodic_spline_face_on_plane(yz_f2_x0, _fuse_plane_x(x0 + 6.8), 0.50),
            ],
            ruled=True,
        ),
        bd.loft(
            [
                _periodic_spline_face_on_plane(yz_f2_x0, _fuse_plane_x(x0 - 0.3), 3.10),
                _periodic_spline_face_on_plane(yz_f2_x0, _fuse_plane_x(x0 + 7.1), 3.10),
            ],
            ruled=True,
        ),
    )
    f2_fwd_slot = _safe_cut(
        bd.loft(
            [
                _periodic_spline_face_on_plane(yz_f2_x0, _fuse_plane_x(x0 - 0.3), 0.62),
                _periodic_spline_face_on_plane(yz_f2_x0, _fuse_plane_x(x0 + 5.8), 0.62),
            ],
            ruled=True,
        ),
        bd.loft(
            [
                _periodic_spline_face_on_plane(yz_f2_x0, _fuse_plane_x(x0 - 0.6), 2.18),
                _periodic_spline_face_on_plane(yz_f2_x0, _fuse_plane_x(x0 + 6.1), 2.18),
            ],
            ruled=True,
        ),
    )
    yz_f2_x1 = _fuse_yz_raw(x1, cfg)
    f2_aft_back = _safe_cut(
        bd.loft(
            [
                _periodic_spline_face_on_plane(yz_f2_x1, _fuse_plane_x(x1 - 6.8), 0.50),
                _periodic_spline_face_on_plane(yz_f2_x1, _fuse_plane_x(x1), 0.50),
            ],
            ruled=True,
        ),
        bd.loft(
            [
                _periodic_spline_face_on_plane(yz_f2_x1, _fuse_plane_x(x1 - 7.1), 3.10),
                _periodic_spline_face_on_plane(yz_f2_x1, _fuse_plane_x(x1 + 0.3), 3.10),
            ],
            ruled=True,
        ),
    )
    f2_aft_slot = _safe_cut(
        bd.loft(
            [
                _periodic_spline_face_on_plane(yz_f2_x1, _fuse_plane_x(x1 - 5.8), 0.62),
                _periodic_spline_face_on_plane(yz_f2_x1, _fuse_plane_x(x1 + 0.3), 0.62),
            ],
            ruled=True,
        ),
        bd.loft(
            [
                _periodic_spline_face_on_plane(yz_f2_x1, _fuse_plane_x(x1 - 6.1), 2.18),
                _periodic_spline_face_on_plane(yz_f2_x1, _fuse_plane_x(x1 + 0.6), 2.18),
            ],
            ruled=True,
        ),
    )
    yw = cfg.fuse_half_width_mm
    f2_wing_spigots: list[bd.Shape] = []
    for sgn in (-1, 1):
        f2_wing_spigots.append(
            _safe_common(
                _brep_wing_annular_collar(sgn * (yw - 0.6), sgn * (yw + 5.50), yw, yw + 6.4, 0.90, 1.90, 0.06, cfg),
                bd.Pos(0.5 * (x0 + x1), sgn * (yw + 2.5), 0.0) * bd.Box(x1 - x0 - 1.6, 16.0, 120.0),
            )
        )
        ym_s = sgn * (yw + 2.35)
        f2_wing_spigots.append(bd.Pos(cfg.spar_x_mm, ym_s, cfg.spar_z_mm) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(6.95, 6.3))
        f2_wing_spigots.append(bd.Pos(cfg.rear_pin_x_mm, ym_s, cfg.rear_pin_z_mm) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(3.90, 6.3))
        f2_wing_spigots.append(bd.Pos(cfg.wire_conduit_x_mm, ym_s, cfg.wire_conduit_z_mm) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(3.90, 6.3))

    f2_wing_bores = [
        bd.Pos(cfg.spar_x_mm, 0.0, cfg.spar_z_mm) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(0.5 * cfg.spar_slip_bore_mm, 120.0),
        bd.Pos(cfg.rear_pin_x_mm, 0.0, cfg.rear_pin_z_mm) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(0.5 * cfg.rear_pin_slip_bore_mm, 120.0),
        bd.Pos(cfg.wire_conduit_x_mm, 0.0, cfg.wire_conduit_z_mm) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(3.10, 120.0),
    ]
    mid_f2 = _safe_union(
        [
            bd.loft([_periodic_spline_face_on_plane(_fuse_yz_raw(x, cfg), _fuse_plane_x(x), 0.18) for x in xs], ruled=False),
            _build_swept_wing_root_saddle(x0, x1, cfg, inset_mm=0.18),
        ]
    )
    base_f2 = _safe_cut(
        _safe_union([shell, _safe_common(_safe_union([f2_fwd_back, f2_aft_back] + internals), mid_f2)]),
        cuts + [f2_fwd_slot, f2_aft_slot],
    )
    assy = _heal_brep(_safe_cut(_safe_union([base_f2] + f2_wing_spigots), f2_wing_bores))
    prt = sp.place_on_print_bed(assy, rot=(0.0, 90.0, 0.0))
    return assy, prt


def build_brep_fuselage_f3(cfg: AeroTri1200Config = CFG) -> tuple[bd.Shape, bd.Shape]:
    """PART 10: Class-A NURBS Aft Tailcone + Belly MicoAir MTF-01P Optical-Flow Window (X = +182..+322 mm)."""
    x0, x1 = cfg.fuse_x_f2_f3_mm, cfg.fuse_x_tail_mm
    xs = [x0, 220.0, 272.0, x1]
    fuse_outer = bd.loft([_periodic_spline_face_on_plane(_fuse_yz_raw(x, cfg), _fuse_plane_x(x), 0.0) for x in xs], ruled=False)
    wing_te = _build_swept_wing_root_saddle(x0, x1, cfg, inset_mm=0.0)

    outer = _safe_union([fuse_outer, wing_te])
    cav_main = bd.loft(
        [
            _periodic_spline_face_on_plane(_fuse_yz_raw(x0 + 1.0, cfg), _fuse_plane_x(x0 + 1.0), cfg.skin_wall_mm),
            _periodic_spline_face_on_plane(_fuse_yz_raw(220.0, cfg), _fuse_plane_x(220.0), cfg.skin_wall_mm),
            _periodic_spline_face_on_plane(_fuse_yz_raw(272.0, cfg), _fuse_plane_x(272.0), cfg.skin_wall_mm),
            _periodic_spline_face_on_plane(_fuse_yz_raw(x1 - 1.0, cfg), _fuse_plane_x(x1 - 1.0), cfg.skin_wall_mm),
        ],
        ruled=False,
    )
    cav_fwd = bd.loft(
        [
            _periodic_spline_face_on_plane(_fuse_yz_raw(x0, cfg), _fuse_plane_x(x0 - 0.4), 3.0),
            _periodic_spline_face_on_plane(_fuse_yz_raw(x0 + 1.4, cfg), _fuse_plane_x(x0 + 1.4), 3.0),
        ],
        ruled=True,
    )
    cav_aft = bd.loft(
        [
            _periodic_spline_face_on_plane(_fuse_yz_raw(x1 - 1.4, cfg), _fuse_plane_x(x1 - 1.4), 2.2),
            _periodic_spline_face_on_plane(_fuse_yz_raw(x1, cfg), _fuse_plane_x(x1 + 0.4), 2.2),
        ],
        ruled=True,
    )
    tsq = cfg.tail_boom_clamp_mm
    xc = 0.5 * (x0 + x1)
    internals = [
        bd.Pos(xc, 0.0, cfg.tail_boom_z_mm) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(0.5 * tsq + 2.5, x1 - x0 - 0.2),
        bd.Pos(xc, 0.0, -1.0) * bd.Box(x1 - x0 - 0.4, 2.40, 22.0),
        bd.Pos(xc, 0.0, cfg.tail_boom_z_mm) * bd.Box(x1 - x0 - 0.4, 82.0, 2.40),
        bd.Pos(199.0, 0.0, -4.0) * bd.Box(2.40, 78.0, 24.0),
        bd.Pos(199.0, -9.20, -32.0) * bd.Box(4.0, 2.40, 26.0),
        bd.Pos(199.0,  9.20, -32.0) * bd.Box(4.0, 2.40, 26.0),
        bd.Pos(252.0, 0.0, -4.0) * bd.Box(2.40, 62.0, 22.0),
        bd.Pos(252.0, -9.20, -30.0) * bd.Box(4.0, 2.40, 24.0),
        bd.Pos(252.0,  9.20, -30.0) * bd.Box(4.0, 2.40, 24.0),
        bd.Pos(280.0, 0.0, -8.5) * bd.Box(44.0, 46.0, 18.0),
        bd.Pos(x1 - 18.0, 0.0, cfg.tail_boom_z_mm - 10.4) * bd.Box(36.0, 9.6, 7.2),
        bd.Pos(224.0, 0.0, -46.5) * bd.Box(37.0, 25.0, 9.0),
        bd.Pos(x0 + 3.25, -31.5, -39.0) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(4.50, 6.5),
        bd.Pos(x0 + 3.25,  31.5, -39.0) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(4.50, 6.5),
        bd.Pos(x0 + 3.8, -36.5, -39.0) * bd.Box(5.4, 12.0, 3.6),
        bd.Pos(x0 + 3.8,  36.5, -39.0) * bd.Box(5.4, 12.0, 3.6),
        bd.Pos(x0 + 3.8, -31.5, -43.5) * bd.Box(5.4, 3.6, 10.0),
        bd.Pos(x0 + 3.8,  31.5, -43.5) * bd.Box(5.4, 3.6, 10.0),
        bd.Pos(x0 + 4.5, -40.0, -22.0) * bd.Box(8.5, 8.0, 8.0),
        bd.Pos(x0 + 4.5,  40.0, -22.0) * bd.Box(8.5, 8.0, 8.0),
        bd.Pos(x0 + 4.5,   0.0, -50.0) * bd.Box(8.5, 10.0, 8.0),
    ]
    cuts = [
        bd.Pos(xc, 0.0, cfg.tail_boom_z_mm) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(0.5 * tsq, x1 - x0 + 6.0),
        bd.Pos(291.5, 0.0, -2.5) * bd.Box(63.0, 1.25, 12.0),
        bd.Pos(x1 - 18.0, 0.0, cfg.tail_boom_z_mm - 10.6) * bd.Box(42.0, 5.8, 4.0),
        bd.Pos(224.0, 0.0, -47.0) * bd.Box(20.4, 10.0, 14.0),
        bd.Pos(x0 - 0.5, -31.5, -39.0) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(2.30, 12.5),
        bd.Pos(x0 - 0.5,  31.5, -39.0) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(2.30, 12.5),
        bd.Pos(x0 + 4.0, -40.0, -22.0) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(1.625, 11.0),
        bd.Pos(x0 + 4.0,  40.0, -22.0) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(1.625, 11.0),
        bd.Pos(x0 + 4.0,   0.0, -50.0) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(1.625, 11.0),
    ] + sp._m3_clamp_port_along_y(268.0, 0.0, -4.20, 10.50, head_on_pos_y=True, outer_reach_mm=16.5) + sp._m3_clamp_port_along_y(292.0, 0.0, -5.20, 10.20, head_on_pos_y=True, outer_reach_mm=15.0) + [
        bd.Pos(224.0 + sx, sy, -46.25) * bd.Cylinder(0.90, 9.5)
        for sx in (-12.15, 12.15)
        for sy in (-6.00, 6.00)
    ]
    mid_f3 = bd.loft([_periodic_spline_face_on_plane(_fuse_yz_raw(x, cfg), _fuse_plane_x(x), 0.18) for x in xs], ruled=False)
    yz_f3_com = _fuse_yz_raw(x0, cfg)
    f3_fwd_spigot = _safe_cut(
        bd.loft(
            [
                _periodic_spline_face_on_plane(yz_f3_com, _fuse_plane_x(x0 - 5.5), 0.96),
                _periodic_spline_face_on_plane(yz_f3_com, _fuse_plane_x(x0 + 1.2), 0.90),
            ],
            ruled=True,
        ),
        bd.loft(
            [
                _periodic_spline_face_on_plane(yz_f3_com, _fuse_plane_x(x0 - 5.8), 1.90),
                _periodic_spline_face_on_plane(yz_f3_com, _fuse_plane_x(x0 + 1.5), 1.90),
            ],
            ruled=True,
        ),
    )
    f3_fwd_pipes = [
        bd.Pos(x0 - 2.35, -31.5, -39.0) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(3.60, 6.3),
        bd.Pos(x0 - 2.35,  31.5, -39.0) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(3.60, 6.3),
    ]
    assy = _safe_cut(
        _safe_union([_safe_cut(outer, [cav_main, cav_fwd, cav_aft]), _safe_common(_safe_union(internals), mid_f3), f3_fwd_spigot] + f3_fwd_pipes),
        cuts,
    )
    prt = sp.place_on_print_bed(assy, rot=(0.0, 90.0, 0.0))
    return assy, prt


def build_brep_fuselage_f4(cfg: AeroTri1200Config = CFG) -> tuple[bd.Shape, bd.Shape]:
    """PART 11: Class-A NURBS Removable 6S Battery / O4 Canopy + Recessed 20.5x20.5 mm Matek M10Q-5883 GPS Pocket."""
    x0, x1 = cfg.canopy_x_fwd_mm, cfg.canopy_x_aft_mm
    xs = [x0, -92.0, -48.0, x1]
    outer_full = bd.loft([_periodic_spline_face_on_plane(_fuse_yz_raw(x, cfg), _fuse_plane_x(x), 0.0) for x in xs], ruled=False)
    inner_full = bd.loft([_periodic_spline_face_on_plane(_fuse_yz_raw(x, cfg), _fuse_plane_x(x), 0.95) for x in xs], ruled=False)

    gps_bezel = bd.Pos(-26.0, 0.0, 12.6) * bd.Box(25.0, 25.0, 6.0)
    gps_recess = bd.Pos(-26.0, 0.0, 16.0) * bd.Box(20.50, 20.50, 9.20)  # Floor at Z = +11.40 mm!
    gps_wire_hole = bd.Pos(-26.0, 0.0, 10.5) * bd.Cylinder(2.50, 5.0)
    clip = bd.Pos(0.5 * (x0 + x1), 0.0, 12.0) * bd.Box(x1 - x0 - 0.4, 46.4, 20.0)

    dome_shell = _safe_cut(_safe_common(_safe_union([outer_full, gps_bezel]), clip), inner_full)
    dome = _safe_cut(_safe_union([dome_shell, gps_bezel]), [gps_recess, gps_wire_hole])
    aft_tongue = _safe_cut(
        bd.Pos(x1 + 2.0, 0.0, 12.4) * bd.Box(5.2, 18.0, 2.0),
        bd.Pos(-2.0, 0.0, 12.4) * bd.Cylinder(1.625, 6.0),
    )
    assy = _safe_union([
        dome,
        bd.Pos(x0 - 1.5, 0.0, 8.35) * bd.Box(5.4, 18.0, 1.8),
        bd.Pos(x0 + 1.1, 0.0, 9.55) * bd.Box(1.8, 18.0, 2.6),
        aft_tongue,
    ])
    prt = sp.place_on_print_bed(assy, rot=(0.0, 90.0, 0.0))
    return assy, prt


# ---------------------------------------------------------------------------
# 4. Analytic B-Rep Exact SunnySky X2216 V3 Motors + Multi-Section NURBS 8x4.5" Propellers
# ---------------------------------------------------------------------------

def build_brep_motor_2814() -> bd.Shape:
    """Exact 1:1 SunnySky X2216 V3 Brushless Outrunner Motor:
      - Outer Rotor Diameter: Ø27.70 mm (R = 13.85 mm)
      - Motor Body Length:    34.00 mm (Z = 0.00 .. 34.00 mm; 16.00 x 19.00 mm 4x M3 stator base)
      - Bolt-On Prop Adapter: Ø16.00 x 3.50 mm flange (Z = 34.00 .. 37.50 mm) + M5 (Ø5.00 x 12.50 mm) shaft!
    """
    base = bd.Pos(0.0, 0.0, 2.00) * bd.Cylinder(13.85, 4.00)
    neck = bd.Pos(0.0, 0.0, 4.30) * bd.Cylinder(12.00, 1.00)
    bell = bd.Pos(0.0, 0.0, 17.80) * bd.Cylinder(13.85, 26.40)
    shoulder = bd.Pos(0.0, 0.0, 32.50) * bd.Cone(13.85, 8.50, 3.00)
    adapter = bd.Pos(0.0, 0.0, 35.75) * bd.Cylinder(8.00, 3.50)
    m5_shaft = bd.Pos(0.0, 0.0, 43.75) * bd.Cylinder(2.50, 12.50)
    return base + neck + bell + shoulder + adapter + m5_shaft


def build_brep_propeller_9x5(radius_mm: float = 101.6, folded_aft: bool = False) -> bd.Shape:
    """Smooth NURBS 8x4.5-inch (Ø203.20 mm, R=101.60 mm) Propeller + SunnySky M5 Bullet Spinner Nut
    seated on the Z = 37.50 mm SunnySky X2216 bolt-on prop adapter."""
    hub_ring = bd.Pos(0.0, 0.0, 40.75) * bd.Cylinder(7.00, 6.50)
    spinner = bd.Pos(0.0, 0.0, 48.25) * bd.Cone(6.20, 1.20, 8.50)

    def single_blade() -> bd.Shape:
        faces = []
        for u in (0.0, 0.25, 0.55, 0.82, 1.0):
            r = 4.5 + u * (radius_mm - 4.5)
            chord = 9.8 + 12.0 * math.sin(math.pi * (u**0.72)) * (1.0 - 0.35 * u)
            thick = max(1.3, 0.14 * chord * (1.0 - 0.32 * u))
            pitch = 26.5 - 16.0 * u
            pl = bd.Plane(origin=(0.0, r, 0.0), x_dir=(1.0, 0.0, 0.0), z_dir=(0.0, 1.0, 0.0))
            faces.append(pl * bd.Rot(0.0, 0.0, pitch) * bd.Ellipse(0.5 * chord, 0.5 * thick))
        return bd.loft(faces, ruled=True)

    b1 = single_blade()
    b2 = bd.Rot(0.0, 0.0, 180.0) * b1
    if not folded_aft:
        return _safe_union([spinner, hub_ring, bd.Pos(0.0, 0.0, 40.75) * b1, bd.Pos(0.0, 0.0, 40.75) * b2])
    yoke = (
        bd.Pos(2.5, 0.0, 40.75) * bd.Box(11.0, 23.0, 6.0)
        + bd.Pos(2.5, -11.5, 40.75) * bd.Cylinder(5.5, 6.0)
        + bd.Pos(2.5,  11.5, 40.75) * bd.Cylinder(5.5, 6.0)
    )
    fl = bd.Pos(6.5, -11.5, 40.50) * bd.Rot(0.0, 8.0, -90.0) * b1
    fr = bd.Pos(6.5, 11.5, 40.50) * bd.Rot(0.0, 8.0, -90.0) * b1
    return _safe_union([spinner, hub_ring, yoke, fl, fr])


# ---------------------------------------------------------------------------
# 5. SOLIDWORKS Native VBA Macros, Equations & .SLDCRV XYZ Curves Generator
# ---------------------------------------------------------------------------

def write_solidworks_native_kit(kit_dir: str, parts_step_dir: str, assy_step_dir: str, cfg: AeroTri1200Config = CFG) -> list[str]:
    os.makedirs(kit_dir, exist_ok=True)
    curves_dir = os.path.join(kit_dir, "curves_sldcrv")
    os.makedirs(curves_dir, exist_ok=True)
    _clean_files_in_dir(curves_dir, "*.sldcrv")
    written: list[str] = []

    eq_path = os.path.join(kit_dir, "ROC_VTOL_Y3_O4_1200_SolidWorks_Equations.txt")
    eq_lines = [
        f'"Wingspan" = {cfg.wingspan_mm}mm',
        '"AircraftLength" = 917.0mm',
        '"AircraftHeight" = 198.0mm',
        '"VTailSpan" = 313.0mm',
        f'"RootChord" = {cfg.root_chord_mm}mm',
        f'"PanelTipChord" = {cfg.panel_tip_chord_mm}mm',
        f'"LeadingEdgeSweep" = {cfg.le_sweep_at_560_mm}mm',
        f'"WingletTipChord" = {cfg.winglet_tip_chord_mm}mm',
        f'"WingletRise" = {cfg.winglet_rise_z_mm}mm',
        '"SkinWall" = 0.42mm',
        f'"RibPitch" = {cfg.rib_target_pitch_mm}mm',
        f'"MainSparOD" = {cfg.spar_od_mm}mm',
        f'"MainSparX" = {cfg.spar_x_mm}mm',
        f'"RearPinOD" = {cfg.rear_pin_od_mm}mm',
        f'"RearPinX" = {cfg.rear_pin_x_mm}mm',
        f'"NacelleY" = {cfg.nacelle_y_mm}mm',
        f'"FrontRotorX" = {cfg.front_rotor_x_mm}mm',
        f'"FrontTiltPivotZ" = {cfg.front_tilt_pivot_z_mm}mm',
        f'"RearRotorX" = {cfg.rear_rotor_x_mm}mm',
        f'"TargetCG_X" = {cfg.target_cg_x_mm}mm',
        f'"VTailDihedral" = {cfg.vtail_dihedral_deg}deg',
        f'"VTailSlantSpan" = {cfg.vtail_slant_span_mm}mm',
        f'"PropDiameter" = {cfg.prop_diameter_mm}mm',
        f'"DS3235MG_Length" = {cfg.ds3235_body_l_mm}mm',
        f'"DS3235MG_Width" = {cfg.ds3235_body_w_mm}mm',
        f'"DS3235MG_Height" = {cfg.ds3235_body_h_mm}mm',
        f'"DS3235MG_HolePitchX" = {cfg.ds3235_hole_x_pitch_mm}mm',
        f'"DS3235MG_HolePitchZ" = {cfg.ds3235_hole_z_pitch_mm}mm',
        f'"MG90S_Length" = {cfg.mg90s_body_l_mm}mm',
        f'"MG90S_Width" = {cfg.mg90s_body_w_mm}mm',
        f'"MG90S_Height" = {cfg.mg90s_body_h_mm}mm',
        f'"MG90S_HolePitch" = {cfg.mg90s_hole_pitch_mm}mm',
        f'"SunnySky_X2216_OD" = {cfg.motor_2216_od_mm}mm',
        f'"SunnySky_X2216_CanH" = {cfg.motor_2216_can_h_mm}mm',
        '"DJI_O4_Pro_Cam_L" = 25.55mm',
        '"DJI_O4_Pro_Cam_W" = 20.00mm',
        '"DJI_O4_Pro_Cam_H" = 23.30mm',
        '"DJI_O4_Pro_Cam_VerticalM2Pitch" = 16.00mm',
        '"DJI_O4_Pro_VTX_Size" = 33.50mm',
    ]
    with open(eq_path, "w", encoding="utf-8") as f:
        f.write("\n".join(eq_lines) + "\n")
    written.append(eq_path)

    curve_specs = [
        ("Wing_Root_Y0_220mm.sldcrv", [(x, 0.0, z) for x, z in wing_section_xz_at_y(0.0, cfg, 60)]),
        ("Wing_W1_Root_Y48_212mm.sldcrv", [(x, 48.0, z) for x, z in wing_section_xz_at_y(48.0, cfg, 60)]),
        ("Wing_Nacelle_Y205_188mm.sldcrv", [(x, 205.0, z) for x, z in wing_section_xz_at_y(205.0, cfg, 60)]),
        ("Wing_PanelTip_Y535_136mm.sldcrv", [(x, 535.0, z) for x, z in wing_section_xz_at_y(535.0, cfg, 60)]),
        ("VTail_Root_112mm.sldcrv", [(x, y, 0.0) for x, y in naca4_blunt_coords(112.0, 0.0, 0.4, 0.105, 1.0, 50)]),
        ("VTail_Tip_78mm.sldcrv", [(x + 24.0, y, 179.0) for x, y in naca4_blunt_coords(78.0, 0.0, 0.4, 0.105, 1.0, 50)]),
    ]
    for cname, pts3 in curve_specs:
        cp = os.path.join(curves_dir, cname)
        for px_list in [list(pts3) + [pts3[0]]]:
            with open(cp, "w", encoding="utf-8") as f:
                for px, py, pz in px_list:
                    f.write(f"{px:.4f}\t{py:.4f}\t{pz:.4f}\n")
        written.append(cp)

    macro_batch = os.path.join(kit_dir, "Batch_Convert_STEP_to_Native_SLDPRT_and_SLDASM.swb")
    vba_code = f"""' =========================================================================================
' ROC VTOL Y3 RTF O4 (1200x917x198 mm) — SOLIDWORKS Native .SLDPRT & .SLDASM Batch Converter
' Run in SOLIDWORKS: Tools -> Macro -> Run...
' =========================================================================================
Option Explicit

Sub main()
    Dim swApp As SldWorks.SldWorks
    Dim swModel As SldWorks.ModelDoc2
    Dim swImportData As SldWorks.ImportStepData
    Dim errs As Long, warns As Long
    Dim partsDir As String, assyDir As String, outDir As String
    Dim fileName As String, stem As String

    Set swApp = Application.SldWorks
    swApp.SetUserPreferenceToggle swUserPreferenceToggle_e.swMultiCAD_Enable3DInterconnect, False

    partsDir = "{parts_step_dir}\\"
    assyDir = "{assy_step_dir}\\"
    outDir = "{os.path.join(os.path.dirname(kit_dir), 'native_sldprt_sldasm')}\\"

    If Dir(outDir, vbDirectory) = "" Then MkDir outDir
    If Dir(outDir & "parts_sldprt\\", vbDirectory) = "" Then MkDir outDir & "parts_sldprt\\"

    fileName = Dir(partsDir & "*.step")
    Do While fileName <> ""
        stem = Left(fileName, Len(fileName) - 5)
        Set swImportData = swApp.GetImportFileData(partsDir & fileName)
        Set swModel = swApp.LoadFile4(partsDir & fileName, "r", swImportData, errs)
        If Not swModel Is Nothing Then
            swModel.ViewZoomtofit2
            swModel.Extension.SaveAs3 outDir & "parts_sldprt\\" & stem & ".SLDPRT", 0, 1, Nothing, Nothing, errs, warns
            swApp.CloseDoc swModel.GetTitle
        End If
        fileName = Dir()
    Loop

    fileName = Dir(assyDir & "*.step")
    Do While fileName <> ""
        stem = Left(fileName, Len(fileName) - 5)
        Set swImportData = swApp.GetImportFileData(assyDir & fileName)
        Set swModel = swApp.LoadFile4(assyDir & fileName, "r", swImportData, errs)
        If Not swModel Is Nothing Then
            swModel.ShowNamedView2 "*Isometric", 7
            swModel.ViewZoomtofit2
            swModel.Extension.SaveAs3 outDir & stem & ".SLDASM", 0, 1, Nothing, Nothing, errs, warns
        End If
        fileName = Dir()
    Loop

    MsgBox "ROC VTOL Y3 O4 native .SLDPRT & .SLDASM conversion complete! Saved in: " & outDir, vbInformation, "ROC VTOL Y3 O4"
End Sub
"""
    with open(macro_batch, "w", encoding="utf-8") as f:
        f.write(vba_code)
    written.append(macro_batch)

    macro_feat = os.path.join(kit_dir, "Build_Native_FeatureTree_Wing_and_TiltPod.swb")
    feat_vba = f"""' =========================================================================================
' ROC VTOL Y3 O4 — Native Editable Feature-Tree Swept Wing & Spar Builder Macro
' =========================================================================================
Option Explicit

Sub main()
    Dim swApp As SldWorks.SldWorks
    Dim swModel As SldWorks.ModelDoc2
    Dim curvesDir As String, outDir As String
    Dim bRet As Boolean

    Set swApp = Application.SldWorks
    curvesDir = "{curves_dir}\\"
    outDir = "{os.path.join(os.path.dirname(kit_dir), 'native_sldprt_sldasm')}\\"
    If Dir(outDir, vbDirectory) = "" Then MkDir outDir

    Set swModel = swApp.NewPart
    If swModel Is Nothing Then
        MsgBox "Please configure a Default Part Template in SOLIDWORKS Options -> Default Templates.", vbExclamation
        Exit Sub
    End If

    bRet = swModel.InsertCurveFile(curvesDir & "Wing_W1_Root_Y48_212mm.sldcrv")
    bRet = swModel.InsertCurveFile(curvesDir & "Wing_PanelTip_Y535_136mm.sldcrv")

    swModel.ClearSelection2 True
    swModel.Extension.SelectByID2 "Curve1", "REFERENCECURVES", 0, 0, 0, False, 1, Nothing, 0
    swModel.Extension.SelectByID2 "Curve2", "REFERENCECURVES", 0, 0, 0, True, 1, Nothing, 0
    swModel.FeatureManager.InsertProtrusionBlend False, True, False, 1, 0, 0, 1, 1, True, True, False, 0, 0, 0, True, True, True

    swModel.ClearSelection2 True
    swModel.Extension.SelectByID2 "Front Plane", "PLANE", 0, 0, 0, False, 0, Nothing, 0
    swModel.SketchManager.InsertSketch True
    swModel.SketchManager.CreateCircleByRadius 0.096, 0#, 0#, 0.006175
    swModel.SketchManager.CreateCircleByRadius 0.152, -0.00335, 0#, 0.00315
    swModel.FeatureManager.FeatureCut4 True, False, False, 1, 1, 0.6, 0.6, False, False, False, False, 0, 0, False, False, False, False, False, True, True, True, True, False, 0, 0, False, False

    swModel.ShowNamedView2 "*Isometric", 7
    swModel.ViewZoomtofit2
    swModel.SaveAs3 outDir & "ROC_VTOL_Y3_O4_Editable_FeatureTree_SweptWing.SLDPRT", 0, 2
    MsgBox "Created native editable Feature-Tree Swept Wing in: " & outDir, vbInformation
End Sub
"""
    with open(macro_feat, "w", encoding="utf-8") as f:
        f.write(feat_vba)
    written.append(macro_feat)

    return written


def render_colored_brep_assemblies(
    hover_parts: list[bd.Shape],
    cruise_parts: list[bd.Shape],
    out_png: str,
) -> None:
    from PIL import Image, ImageDraw
    import trimesh

    tmp_dir = r"C:\Users\yehte\.gemini\antigravity\brain\9d8f1518-0362-49a6-8e86-6d4f97c0ed73\scratch"

    def collect_colored_tris(parts: list[bd.Shape]) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        v_all, f_all, c_all = [], [], []
        v_off = 0
        for idx, p in enumerate(parts):
            tp = os.path.join(tmp_dir, f"_sw_part_{idx}.stl")
            bd.export_stl(p, tp, tolerance=0.12, angular_tolerance=0.22)
            tm = trimesh.load(tp, force="mesh")
            if os.path.exists(tp):
                os.remove(tp)
            v, f = trimesh.remesh.subdivide_to_size(tm.vertices, tm.faces, max_edge=22.0)
            v = np.asarray(v, dtype=np.float64)
            f = np.asarray(f, dtype=np.int64) + v_off
            rgba = tuple(p.color) if p.color is not None else (0.9, 0.9, 0.9, 1.0)
            rgb = np.tile(np.asarray(rgba[:3], dtype=np.float64), (len(f), 1))
            v_all.append(v)
            f_all.append(f)
            c_all.append(rgb)
            v_off += len(v)
        return np.vstack(v_all), np.vstack(f_all), np.vstack(c_all)

    def raster_scene(verts, faces, base_cols, cam_pos, focal_pt, width=820, height=560) -> Image.Image:
        cp, fp = np.asarray(cam_pos, dtype=np.float64), np.asarray(focal_pt, dtype=np.float64)
        up = np.array([0.0, 0.0, 1.0])
        fwd = fp - cp
        dist = float(np.linalg.norm(fwd))
        fwd /= dist
        right = np.cross(fwd, up)
        right /= np.linalg.norm(right)
        tup = np.cross(right, fwd)

        rel = verts - fp
        vx, vy = rel @ right, rel @ tup
        vz = (verts - cp) @ fwd
        persp = dist / np.maximum(vz, dist * 0.15)
        px, py = vx * persp, vy * persp

        ss = 2
        w2, h2 = width * ss, height * ss
        sc = min((w2 * 0.90) / (px.max() - px.min()), (h2 * 0.86) / (py.max() - py.min()))
        sx = (px - 0.5 * (px.max() + px.min())) * sc + 0.5 * w2
        sy = 0.5 * h2 - (py - 0.5 * (py.max() + py.min())) * sc

        t3 = verts[faces]
        nrm = np.cross(t3[:, 1] - t3[:, 0], t3[:, 2] - t3[:, 0])
        nlen = np.linalg.norm(nrm, axis=1, keepdims=True)
        ok = nlen[:, 0] > 1e-9
        faces, nrm, base_cols = faces[ok], nrm[ok] / nlen[ok], base_cols[ok]

        key = -0.58 * fwd - 0.42 * right + 0.70 * tup
        key /= np.linalg.norm(key)
        fill = -0.50 * fwd + 0.68 * right - 0.25 * tup
        fill /= np.linalg.norm(fill)
        hv = (key - fwd) / np.linalg.norm(key - fwd)

        shade = np.clip(0.26 + 0.60 * np.abs(nrm @ key) + 0.22 * np.abs(nrm @ fill), 0.18, 1.05)
        spec = (np.abs(nrm @ hv) ** 24) * 58.0
        rgb = np.clip(shade[:, None] * (base_cols * 255.0) + spec[:, None], 0, 255).astype(np.uint8)

        order = np.argsort(-vz[faces].mean(axis=1))
        coords = np.empty((len(order), 6), dtype=np.float32)
        coords[:, 0::2] = sx[faces][order]
        coords[:, 1::2] = sy[faces][order]

        im = Image.new("RGB", (w2, h2), (236, 241, 248))
        dr = ImageDraw.Draw(im)
        for pts6, col in zip(coords.tolist(), [tuple(map(int, c)) for c in rgb[order]]):
            dr.polygon(pts6, fill=col)
        return im.resize((width, height), Image.Resampling.LANCZOS)

    vh, fh, ch = collect_colored_tris(hover_parts)
    vc, fc, cc = collect_colored_tris(cruise_parts)
    im_h = raster_scene(vh, fh, ch, cam_pos=(-880.0, -1080.0, 580.0), focal_pt=(240.0, 0.0, -10.0))
    im_c = raster_scene(vc, fc, cc, cam_pos=(-910.0, -1050.0, 540.0), focal_pt=(240.0, 0.0, -10.0))

    canvas = Image.new("RGB", (1660, 580), (226, 232, 240))
    canvas.paste(im_h, (10, 10))
    canvas.paste(im_c, (830, 10))
    canvas.save(out_png)


def main() -> None:
    t0 = time.time()
    cfg = CFG
    sw_root = os.path.abspath(os.path.join(os.path.dirname(__file__), "solidworks_1200mm"))
    parts_dir = os.path.join(sw_root, "parts_step")
    assy_dir = os.path.join(sw_root, "assemblies_step")
    kit_dir = os.path.join(sw_root, "solidworks_native_kit")
    for d in (parts_dir, assy_dir, kit_dir):
        os.makedirs(d, exist_ok=True)
    _clean_files_in_dir(parts_dir, "*.step")
    _clean_files_in_dir(assy_dir, "*.step")

    print("=== 1. Building & Validating All 29 Individual ROC VTOL Y3 O4 NURBS/Analytic B-Rep STEP Parts ===")
    saddle_r_assy, saddle_r_prt = sp.build_front_tilt_saddle(1, cfg)
    saddle_l_assy, saddle_l_prt = sp.build_front_tilt_saddle(-1, cfg)
    clevis_r_hov, clevis_prt = sp.build_front_motor_clevis(1, 0.0, cfg)
    clevis_l_hov, _ = sp.build_front_motor_clevis(-1, 0.0, cfg)
    clevis_r_crz, _ = sp.build_front_motor_clevis(1, 90.0, cfg)
    clevis_l_crz, _ = sp.build_front_motor_clevis(-1, 90.0, cfg)
    clamp_l_assy, clamp_l_prt = sp.build_nacelle_spar_boom_gear_clamp(-1, cfg)
    clamp_r_assy, clamp_r_prt = sp.build_nacelle_spar_boom_gear_clamp(1, cfg)
    rear_mnt_assy, rear_mnt_prt = sp.build_rear_motor_mount(cfg)
    vhub_assy, vhub_prt = sp.build_vtail_110deg_hub(cfg)
    foot_l_assy, foot_prt = sp.build_landing_gear_foot(-1, cfg)
    foot_r_assy, _ = sp.build_landing_gear_foot(1, cfg)
    o4_hood_assy, o4_hood_prt = sp.build_dji_o4_ready_nose_hood(cfg)

    f1_assy, f1_prt = build_brep_fuselage_f1(cfg)
    f2_assy, f2_prt = build_brep_fuselage_f2(cfg)
    f3_assy, f3_prt = build_brep_fuselage_f3(cfg)
    f4_assy, f4_prt = build_brep_fuselage_f4(cfg)

    w1_r_assy, w1_r_prt = build_brep_wing_panel(cfg.w1_y_start_mm, cfg.w1_y_end_mm, 1, True, None, True, None, True, None, False, cfg)
    w1_l_assy = apply_brep_pitot_ports_w1_l(bd.mirror(w1_r_assy, about=bd.Plane.XZ), cfg)
    w1_l_prt = sp.place_on_print_bed(w1_l_assy, rot=(90.0, 0.0, 0.0))

    w2_r_assy, w2_r_prt = build_brep_wing_panel(cfg.w2_y_start_mm, cfg.w2_y_end_mm, 1, True, None, True, cfg.rear_pin_half_len_mm, True, (cfg.aileron_y_start_mm, cfg.aileron_y_end_mm), True, cfg)
    w2_l_assy = bd.mirror(w2_r_assy, about=bd.Plane.XZ)
    w2_l_prt = sp.place_on_print_bed(w2_l_assy, rot=(90.0, 0.0, 0.0))

    w3_r_assy, w3_r_prt = build_brep_wing_panel(cfg.w3_y_start_mm, cfg.w3_y_end_mm, 1, True, cfg.spar_half_len_mm, False, None, False, (cfg.aileron_y_start_mm, cfg.aileron_y_end_mm), False, cfg)
    w3_l_assy = bd.mirror(w3_r_assy, about=bd.Plane.XZ)
    w3_l_prt = sp.place_on_print_bed(w3_l_assy, rot=(90.0, 0.0, 0.0))

    w4_r_assy, w4_r_prt = build_brep_blended_winglet(1, cfg)
    w4_l_assy = bd.mirror(w4_r_assy, about=bd.Plane.XZ)
    w4_l_prt = sp.place_on_print_bed(w4_l_assy, rot=(90.0, 0.0, 0.0))

    ail_r_assy, ail_r_prt = build_brep_aileron_segment(cfg.aileron_y_start_mm, cfg.aileron_y_end_mm, 1, True, cfg)
    ail_l_assy = bd.mirror(ail_r_assy, about=bd.Plane.XZ)
    ail_l_prt = sp.place_on_print_bed(ail_l_assy, rot=(90.0, 0.0, 0.0))

    vt_r_assy, vt_r_prt = build_brep_vtail_fin(1, cfg)
    vt_l_assy = bd.mirror(vt_r_assy, about=bd.Plane.XZ)
    vt_l_prt = sp.place_on_print_bed(bd.mirror(vt_r_prt, about=bd.Plane.XZ))

    rv_r_assy, rv_r_prt = build_brep_vtail_ruddervator(1, cfg)
    rv_l_assy = bd.mirror(rv_r_assy, about=bd.Plane.XZ)
    rv_l_prt = sp.place_on_print_bed(bd.mirror(rv_r_prt, about=bd.Plane.XZ))

    individual_parts = [
        ("01a_Front_Tilt_Servo_Hinge_Mount_L", saddle_l_prt, COL_WHITE_PETG),
        ("01b_Front_Tilt_Servo_Hinge_Mount_R", saddle_r_prt, COL_WHITE_PETG),
        ("02_Front_Motor_Direct_Hinge_Cradle_x2", clevis_prt, COL_WHITE_PETG),
        ("03_Nacelle_Spar_Boom_Skid_Clamp_L", clamp_l_prt, COL_WHITE_PETG),
        ("04_Nacelle_Spar_Boom_Skid_Clamp_R", clamp_r_prt, COL_WHITE_PETG),
        ("05_Rear_Y3_Motor_Boom_Mount_x1", rear_mnt_prt, COL_STRUCT_PETG),
        ("06_VTail_313mm_Boom_Hub_TailSkid_x1", vhub_prt, COL_STRUCT_PETG),
        ("07_Conformal_Landing_Skid_Foot_x2", foot_prt, COL_STRUCT_PETG),
        ("08a_DJI_O4_Panoramic_Nose_Hood", o4_hood_prt, COL_O4_HOOD_GRAPHITE),
        ("08b_Fuselage_F1_Forward_6S_O4_Bay", f1_prt, COL_WHITE_PETG),
        ("09_Fuselage_F2_Center_SweptWing_H7_Bay", f2_prt, COL_WHITE_PETG),
        ("10_Fuselage_F3_Aft_Tailcone_OptFlow", f3_prt, COL_WHITE_PETG),
        ("11_Fuselage_F4_Canopy_M10_GPS_Hatch", f4_prt, COL_CANOPY),
        ("12_Wing_W1_Inboard_L", w1_l_prt, COL_WHITE_PETG),
        ("13_Wing_W1_Inboard_R", w1_r_prt, COL_WHITE_PETG),
        ("14_Wing_W2_MidServo_L", w2_l_prt, COL_WHITE_PETG),
        ("15_Wing_W2_MidServo_R", w2_r_prt, COL_WHITE_PETG),
        ("16_Wing_W3_Outboard_L", w3_l_prt, COL_WHITE_PETG),
        ("17_Wing_W3_Outboard_R", w3_r_prt, COL_WHITE_PETG),
        ("18_Wing_W4_Blended_Winglet_L", w4_l_prt, COL_WHITE_PETG),
        ("19_Wing_W4_Blended_Winglet_R", w4_r_prt, COL_WHITE_PETG),
        ("20_Aileron_SinglePiece_L", ail_l_prt, COL_WHITE_PETG),
        ("21_Aileron_SinglePiece_R", ail_r_prt, COL_WHITE_PETG),
        ("22_VTail_313mm_Fin_L", vt_l_prt, COL_WHITE_PETG),
        ("23_VTail_313mm_Fin_R", vt_r_prt, COL_WHITE_PETG),
        ("24_VTail_Ruddervator_L", rv_l_prt, COL_WHITE_PETG),
        ("25_VTail_Ruddervator_R", rv_r_prt, COL_WHITE_PETG),
    ]

    part_records = []
    for name, shp, col in individual_parts:
        shp = _heal_brep(shp)
        valid = BRepCheck_Analyzer(shp.wrapped).IsValid()
        assert valid, f"BRepCheck failed on {name}"
        tagged = _tag(shp, name, col)
        stp_file = os.path.join(parts_dir, f"{name}.step")
        bd.export_step(tagged, stp_file)
        part_records.append({"name": name, "step_file": f"cad/solidworks_1200mm/parts_step/{name}.step", "brep_valid": True, "solids": len(shp.solids())})
        print(f"  [STEP OK] {name:42s} | BRepValid={valid} | Solids={len(shp.solids())}")

    print("=== 2. Building Named & Colored Multi-Part XCAF STEP Assemblies (Hover & Cruise) ===")
    ltb = cfg.tail_boom_x_aft_mm - cfg.tail_boom_x_fwd_mm
    xtbc = 0.5 * (cfg.tail_boom_x_fwd_mm + cfg.tail_boom_x_aft_mm)
    lfb = cfg.front_boom_x_aft_mm - cfg.front_boom_x_fwd_mm
    xfbc = 0.5 * (cfg.front_boom_x_fwd_mm + cfg.front_boom_x_aft_mm)
    z_strut_ctr = cfg.skid_bottom_z_mm + 8.0 + 0.5 * cfg.gear_strut_len_mm

    cf01 = _tag(bd.Pos(cfg.spar_x_mm, 0.0, cfg.spar_z_mm) * bd.Rot(90, 0, 0) * (bd.Cylinder(6.0, 2 * cfg.spar_half_len_mm) - bd.Cylinder(5.0, 2 * cfg.spar_half_len_mm + 2.0)), "CF01_Main_Wing_Spar_OD12x830mm", COL_CARBON_3K)
    cf03 = _tag(bd.Pos(cfg.rear_pin_x_mm, 0.0, cfg.rear_pin_z_mm) * bd.Rot(90, 0, 0) * bd.Cylinder(3.0, 2 * cfg.rear_pin_half_len_mm), "CF03_Rear_Wing_Pin_OD6x476mm", COL_CARBON_3K)
    cf04 = _tag(sp.build_round_cf04_tail_boom(cfg), "CF04_Central_Tail_Boom_OD16x14x498mm", COL_CARBON_3K)
    cf05_l = _tag(sp.build_round_cf05_front_boom(-1, cfg), "CF05_Front_Boom_L_OD12x10x104mm", COL_CARBON_3K)
    cf05_r = _tag(sp.build_round_cf05_front_boom(1, cfg), "CF05_Front_Boom_R_OD12x10x104mm", COL_CARBON_3K)
    cf06_l = _tag(bd.Pos(cfg.spar_x_mm, -cfg.nacelle_y_mm, z_strut_ctr) * bd.Cylinder(4.0, cfg.gear_strut_len_mm), "CF06_Conformal_Strut_L_OD8x72mm", COL_CARBON_3K)
    cf06_r = _tag(bd.Pos(cfg.spar_x_mm,  cfg.nacelle_y_mm, z_strut_ctr) * bd.Cylinder(4.0, cfg.gear_strut_len_mm), "CF06_Conformal_Strut_R_OD8x72mm", COL_CARBON_3K)

    common_raw = [
        cf01, cf03, cf04, cf05_l, cf05_r, cf06_l, cf06_r,
        _tag(o4_hood_assy, "08a_DJI_O4_Panoramic_Nose_Hood", COL_O4_HOOD_GRAPHITE),
        _tag(f1_assy, "08b_F1_Forward_6S_O4_Bay", COL_WHITE_PETG),
        _tag(f2_assy, "09_F2_Center_SweptWing_H7_Bay", COL_WHITE_PETG),
        _tag(f3_assy, "10_F3_Aft_Tailcone_OptFlow", COL_WHITE_PETG),
        _tag(f4_assy, "11_F4_Canopy_M10_GPS_Hatch", COL_CANOPY),
        _tag(w1_l_assy, "W1_Wing_Inboard_L", COL_WHITE_PETG),
        _tag(w1_r_assy, "W1_Wing_Inboard_R", COL_WHITE_PETG),
        _tag(clamp_l_assy, "Nacelle_Spar_Boom_Skid_Clamp_L", COL_WHITE_PETG),
        _tag(clamp_r_assy, "Nacelle_Spar_Boom_Skid_Clamp_R", COL_WHITE_PETG),
        _tag(w2_l_assy, "W2_Wing_MidServo_L", COL_WHITE_PETG),
        _tag(w2_r_assy, "W2_Wing_MidServo_R", COL_WHITE_PETG),
        _tag(w3_l_assy, "W3_Wing_Outboard_L", COL_WHITE_PETG),
        _tag(w3_r_assy, "W3_Wing_Outboard_R", COL_WHITE_PETG),
        _tag(w4_l_assy, "W4_Blended_Winglet_L", COL_WHITE_PETG),
        _tag(w4_r_assy, "W4_Blended_Winglet_R", COL_WHITE_PETG),
        _tag(ail_l_assy, "Aileron_SinglePiece_L", COL_WHITE_PETG),
        _tag(ail_r_assy, "Aileron_SinglePiece_R", COL_WHITE_PETG),
        _tag(saddle_l_assy, "Front_Inline_KST_X12_Tilt_Boom_L", COL_WHITE_PETG),
        _tag(saddle_r_assy, "Front_Inline_KST_X12_Tilt_Boom_R", COL_WHITE_PETG),
        _tag(rear_mnt_assy, "Rear_Y3_Motor_Boom_Mount", COL_STRUCT_PETG),
        _tag(vhub_assy, "VTail_313mm_Boom_Hub_TailSkid", COL_STRUCT_PETG),
        _tag(vt_l_assy, "VTail_313mm_Fin_L", COL_WHITE_PETG),
        _tag(vt_r_assy, "VTail_313mm_Fin_R", COL_WHITE_PETG),
        _tag(rv_l_assy, "VTail_Ruddervator_L", COL_WHITE_PETG),
        _tag(rv_r_assy, "VTail_Ruddervator_R", COL_WHITE_PETG),
        _tag(foot_l_assy, "Conformal_Landing_Skid_Foot_L", COL_STRUCT_PETG),
        _tag(foot_r_assy, "Conformal_Landing_Skid_Foot_R", COL_STRUCT_PETG),
    ]

    def clone_node(shp: bd.Shape) -> bd.Shape:
        sols = [bd.Solid(s.wrapped) for s in shp.solids()]
        fresh = sols[0] if len(sols) == 1 else bd.Compound(children=sols)
        fresh.label = shp.label
        fresh.color = shp.color
        return fresh

    mot = build_brep_motor_2814()
    prop_open = build_brep_propeller_9x5(0.5 * cfg.prop_diameter_mm, folded_aft=False)
    prop_fold = build_brep_propeller_9x5(0.5 * cfg.prop_diameter_mm, folded_aft=True)
    zp = cfg.front_tilt_pivot_z_mm
    z_fdeck = zp + 28.5
    z_rdeck = cfg.rear_motor_deck_z_mm

    hover_children = [clone_node(c) for c in common_raw] + [
        _tag(clevis_l_hov, "Front_Motor_Direct_Hinge_Cradle_L", COL_CLEVIS_PETG),
        _tag(clevis_r_hov, "Front_Motor_Direct_Hinge_Cradle_R", COL_CLEVIS_PETG),
        _tag(bd.Pos(cfg.front_rotor_x_mm, -cfg.nacelle_y_mm, z_fdeck) * mot, "Motor_SunnySky_X2216_OD27p7x34mm_Front_L", COL_MOTOR),
        _tag(bd.Pos(cfg.front_rotor_x_mm,  cfg.nacelle_y_mm, z_fdeck) * mot, "Motor_SunnySky_X2216_OD27p7x34mm_Front_R", COL_MOTOR),
        _tag(bd.Pos(cfg.rear_rotor_x_mm,   0.0,              z_rdeck) * mot, "Motor_SunnySky_X2216_OD27p7x34mm_Rear_Y3", COL_MOTOR),
        _tag(bd.Pos(cfg.front_rotor_x_mm, -cfg.nacelle_y_mm, z_fdeck) * prop_open, "Prop_8x45_Front_L", COL_PROP),
        _tag(bd.Pos(cfg.front_rotor_x_mm,  cfg.nacelle_y_mm, z_fdeck) * prop_open, "Prop_8x45_Front_R", COL_PROP),
        _tag(bd.Pos(cfg.rear_rotor_x_mm,   0.0,              z_rdeck) * prop_open, "Prop_8x45_Rear_Folding", COL_PROP),
    ]
    hover_assy = bd.Compound(label="ROC_VTOL_Y3_O4_1200_Hover_Assembly", children=hover_children)
    hover_stp = os.path.join(assy_dir, "ROC_VTOL_Y3_O4_1200_Complete_Assembly_Hover.step")
    bd.export_step(hover_assy, hover_stp)

    crz_mot_tf_l = bd.Pos(cfg.front_rotor_x_mm, -cfg.nacelle_y_mm, zp) * bd.Rot(0.0, -90.0, 0.0) * bd.Pos(0.0, 0.0, 28.5)
    crz_mot_tf_r = bd.Pos(cfg.front_rotor_x_mm,  cfg.nacelle_y_mm, zp) * bd.Rot(0.0, -90.0, 0.0) * bd.Pos(0.0, 0.0, 28.5)
    cruise_children = [clone_node(c) for c in common_raw] + [
        _tag(clevis_l_crz, "Front_Motor_Direct_Hinge_Cradle_L_90deg", COL_CLEVIS_PETG),
        _tag(clevis_r_crz, "Front_Motor_Direct_Hinge_Cradle_R_90deg", COL_CLEVIS_PETG),
        _tag(crz_mot_tf_l * mot, "Motor_SunnySky_X2216_OD27p7x34mm_Front_L_Cruise", COL_MOTOR),
        _tag(crz_mot_tf_r * mot, "Motor_SunnySky_X2216_OD27p7x34mm_Front_R_Cruise", COL_MOTOR),
        _tag(bd.Pos(cfg.rear_rotor_x_mm, 0.0, z_rdeck) * mot, "Motor_SunnySky_X2216_OD27p7x34mm_Rear_Off", COL_MOTOR),
        _tag(crz_mot_tf_l * bd.Rot(0.0, 0.0, 62.0) * prop_open, "Prop_8x45_Front_L_Tractor", COL_PROP),
        _tag(crz_mot_tf_r * bd.Rot(0.0, 0.0, -62.0) * prop_open, "Prop_8x45_Front_R_Tractor", COL_PROP),
        _tag(bd.Pos(cfg.rear_rotor_x_mm, 0.0, z_rdeck) * prop_fold, "Prop_8x45_Rear_Folded_Aft", COL_PROP),
    ]
    cruise_assy = bd.Compound(label="ROC_VTOL_Y3_O4_1200_Cruise_Assembly", children=cruise_children)
    cruise_stp = os.path.join(assy_dir, "ROC_VTOL_Y3_O4_1200_Complete_Assembly_Cruise.step")
    bd.export_step(cruise_assy, cruise_stp)

    re_hov = bd.import_step(hover_stp)
    re_crz = bd.import_step(cruise_stp)
    assert len(re_hov.solids()) >= 40 and len(re_crz.solids()) >= 40, "STEP assembly missing solids!"
    bb_air = bd.Compound([clone_node(c) for c in common_raw]).bounding_box()
    span_mm = float(bb_air.max.Y - bb_air.min.Y)
    len_mm = float(bb_air.max.X - bb_air.min.X)
    h_mm = float(bb_air.max.Z - bb_air.min.Z)
    expected_len_mm = 917.0 + (cfg.vtail_le_x_mm - 600.0)
    assert abs(span_mm - 1200.0) < 1.5, f"STEP wingspan mismatch: {span_mm:.2f} mm"
    assert abs(len_mm - expected_len_mm) < 1.8, f"STEP length mismatch: {len_mm:.2f} mm != {expected_len_mm:.2f} mm"
    assert abs(h_mm - 198.0) < 1.8, f"STEP height mismatch: {h_mm:.2f} mm"
    print(f"  [ASSY STEP OK] Hover/Cruise: {len(hover_children)} parts | Span={span_mm:.2f}mm | Len={len_mm:.2f}mm | H={h_mm:.2f}mm")

    kit_files = write_solidworks_native_kit(kit_dir, parts_dir, assy_dir, cfg)
    render_path = os.path.join(sw_root, "ROC_VTOL_Y3_O4_1200_SolidWorks_STEP_Preview.png")
    render_colored_brep_assemblies(hover_children, cruise_children, render_path)

    manifest = {
        "suite": "ROC VTOL Y3 RTF O4 (1200x917x198 mm) SOLIDWORKS B-Rep STEP & Native Kit (Excluding DJI N3 Goggles & DJI O4 Air Unit)",
        "airframe_wingspan_mm": round(span_mm, 2),
        "airframe_length_mm": round(len_mm, 2),
        "airframe_height_mm": round(h_mm, 2),
        "named_assembly_components": len(hover_children),
        "assemblies": [
            "cad/solidworks_1200mm/assemblies_step/ROC_VTOL_Y3_O4_1200_Complete_Assembly_Hover.step",
            "cad/solidworks_1200mm/assemblies_step/ROC_VTOL_Y3_O4_1200_Complete_Assembly_Cruise.step",
        ],
        "solidworks_kit_files": [os.path.relpath(p, os.path.dirname(os.path.dirname(__file__))).replace("\\", "/") for p in kit_files],
        "parts": part_records,
    }
    with open(os.path.join(sw_root, "ROC_VTOL_Y3_O4_1200_SolidWorks_Manifest.json"), "w", encoding="utf-8") as f:
        json.dump(manifest, f, indent=2)

    print(f"\nALL 29 ROC VTOL Y3 O4 B-REP STEP PARTS + 2 XCAF ASSEMBLIES DONE IN {time.time() - t0:.2f}s!")


if __name__ == "__main__":
    main()
