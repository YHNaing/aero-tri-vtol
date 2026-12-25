"""Master STL & STEP generator, metrologist, and multi-view renderer for the
ROC VTOL Y3 RTF O4 (1200 mm) UAV (Excluding DJI N3 Goggles & DJI O4 Air Unit).

Generates:
  1. 9 Structural Regular PETG Hardware STLs (`cad/stl_1200mm/structural_petg/*.stl`), including:
       - `01a/01b` Simplified Direct-Servo (35kg MG) + Opposite Coaxial M4 Hinge Mounts (L & R)
       - `02`      Direct-Drive 25T Disc + M4 Double-Shear Motor Hinge U-Cradle (x2)
       - `03/04`   Swept-Wing Nacelle Spar + Boom + Conformal Skid Clamps (L & R)
       - `05`      Rear Y3 Motor Boom Mount (x1)
       - `06`      313 mm V-Tail Boom Hub + Conformal Tail Skid / Counterweight Bay (x1)
       - `07`      Conformal Arched Landing Skid Runner Feet (x2)
       - `08a`     Modular DJI O4 / O4 Pro Ready Nose Hood (O4 Air Unit Excluded / Ready-to-Install!)
  2. 20 Single-Wall (0.42 mm) Ribbed Regular PETG Airframe STLs (`cad/stl_1200mm/singlewall_petg/*.stl`)
  3. Complete Assembled 1:1 ROC VTOL Y3 O4 Drone STLs (`cad/stl_1200mm/assembled/`):
       - `ROC_VTOL_Y3_O4_1200_Complete_Hover.stl`
       - `ROC_VTOL_Y3_O4_1200_Complete_Cruise.stl`
  4. Verified Metrology JSON Manifest + High-Resolution 4-View, DJI O4 Nose Bay & Wing Cutaway PNG Renders.
"""

from __future__ import annotations

import glob
import json
import math
import os
import time
import build123d as bd
import manifold3d as m3d
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from OCP.BRepCheck import BRepCheck_Analyzer
from PIL import Image, ImageDraw
import trimesh

from aerotri_1200_config import AeroTri1200Config, CFG
import build_singlewall_skins as sw
import build_structural_parts as sp


def _clean_files_in_dir(folder: str, pattern: str) -> None:
    if os.path.isdir(folder):
        for p in glob.glob(os.path.join(folder, pattern)):
            try:
                os.remove(p)
            except OSError:
                pass


def bd_shape_to_manifold(shape: bd.Shape, tol: float = 0.05, ang_tol: float = 0.15) -> m3d.Manifold:
    """Tessellate an OpenCASCADE B-Rep solid and convert into an exact Manifold3D solid."""
    tmp_path = os.path.join(
        r"C:\Users\yehte\.gemini\antigravity\brain\9d8f1518-0362-49a6-8e86-6d4f97c0ed73\scratch",
        "_tmp_occt_part.stl",
    )
    bd.export_stl(shape, tmp_path, tolerance=tol, angular_tolerance=ang_tol)
    tm = trimesh.load(tmp_path, force="mesh")
    tm.merge_vertices()
    mesh = m3d.Mesh(
        vert_properties=np.asarray(tm.vertices, dtype=np.float32),
        tri_verts=np.asarray(tm.faces, dtype=np.uint32),
    )
    mesh.merge()
    mf = m3d.Manifold(mesh)
    if mf.status() != m3d.Error.NoError:
        raise RuntimeError(f"Failed converting B-Rep to Manifold: {mf.status()}")
    return mf


def _build_motor_and_prop_manifold(
    radius_mm: float = 101.6,
    folded_aft: bool = False,
) -> m3d.Manifold:
    """Exact 1:1 SunnySky X2216 V3 Brushless Outrunner (Ø27.70 x 34.00 mm can + bolt-on M5 prop adapter &
    M5 bullet spinner nut) + 8x4.5-inch (Ø203.20 mm) 3D twisted propeller."""
    base = m3d.Manifold.cylinder(4.0, 13.85, 13.85, 44)
    neck = m3d.Manifold.cylinder(1.2, 12.00, 12.00, 36).translate([0.0, 0.0, 3.7])
    bell = m3d.Manifold.cylinder(26.4, 13.85, 13.85, 44).translate([0.0, 0.0, 4.6])
    shoulder = m3d.Manifold.cylinder(3.0, 13.85, 8.50, 44).translate([0.0, 0.0, 31.0])
    adapter = m3d.Manifold.cylinder(3.5, 8.00, 8.00, 36).translate([0.0, 0.0, 34.0])
    hub_ring = m3d.Manifold.cylinder(6.5, 7.00, 7.00, 36).translate([0.0, 0.0, 37.5])
    spinner = m3d.Manifold.cylinder(8.5, 6.20, 1.20, 36).translate([0.0, 0.0, 44.0])
    motor = base + neck + bell + shoulder + adapter + hub_ring + spinner

    def make_blade() -> m3d.Manifold:
        n_sta = 9
        n_pts = 32
        secs = []
        for k in range(n_sta):
            u = k / (n_sta - 1)
            r = 6.2 + u * (radius_mm - 6.2)
            chord = 10.0 + 11.8 * math.sin(math.pi * (u**0.72)) * (1.0 - 0.35 * u)
            thick = max(1.25, 0.14 * chord * (1.0 - 0.35 * u))
            pitch_deg = 27.0 - 16.5 * u
            ang = np.linspace(0.0, 2.0 * math.pi, n_pts, endpoint=False)
            x2 = 0.5 * chord * np.cos(ang)
            z2 = 0.5 * thick * np.sin(ang)
            pr = math.radians(pitch_deg)
            xr = x2 * math.cos(pr) - z2 * math.sin(pr)
            zr = x2 * math.sin(pr) + z2 * math.cos(pr)
            secs.append(np.column_stack([xr, np.full(n_pts, r), zr]))
        return sw.loft_3d_sections(secs)

    b1 = make_blade()
    if not folded_aft:
        props = (b1 + b1.rotate([0.0, 0.0, 180.0])).translate([0.0, 0.0, 40.75])
    else:
        f_left = b1.rotate([0.0, 0.0, -90.0]).rotate([0.0, 8.0, 0.0]).translate([6.5, -11.5, 40.5])
        f_right = b1.rotate([0.0, 0.0, -90.0]).rotate([0.0, 8.0, 0.0]).translate([6.5, 11.5, 40.5])
        yoke = (
            m3d.Manifold.cube([11.0, 23.0, 6.0], center=True).translate([2.5, 0.0, 40.75])
            + m3d.Manifold.cylinder(6.0, 5.5, 5.5, 28).translate([2.5, -11.5, 37.75])
            + m3d.Manifold.cylinder(6.0, 5.5, 5.5, 28).translate([2.5,  11.5, 37.75])
        )
        props = yoke + f_left + f_right

    return motor + props


def build_carbon_skeleton_manifolds(cfg: AeroTri1200Config = CFG) -> tuple[list[m3d.Manifold], list[bd.Shape]]:
    """Build all carbon-fibre tubes + direct-servo / M4 hinge hardware for unified assembled STL."""
    mfs: list[m3d.Manifold] = []
    breps: list[bd.Shape] = []

    # CF-01: Main Wing Spar (OD 12 x ID 10 mm, Y = -415..+415 = 830 mm)
    mfs.append(
        sw._cyl_along_y(cfg.spar_x_mm, cfg.spar_z_mm, -cfg.spar_half_len_mm, cfg.spar_half_len_mm, 6.0)
        - sw._cyl_along_y(cfg.spar_x_mm, cfg.spar_z_mm, -cfg.spar_half_len_mm - 1.0, cfg.spar_half_len_mm + 1.0, 5.0)
    )
    breps.append(
        bd.Pos(cfg.spar_x_mm, 0.0, cfg.spar_z_mm)
        * bd.Rot(90.0, 0.0, 0.0)
        * (bd.Cylinder(6.0, 2 * cfg.spar_half_len_mm) - bd.Cylinder(5.0, 2 * cfg.spar_half_len_mm + 2.0))
    )

    # CF-03: Rear Wing Anti-Rotation Pin (OD 6 mm, Y = -238..+238 = 476 mm)
    mfs.append(sw._cyl_along_y(cfg.rear_pin_x_mm, cfg.rear_pin_z_mm, -cfg.rear_pin_half_len_mm, cfg.rear_pin_half_len_mm, 3.0))
    breps.append(
        bd.Pos(cfg.rear_pin_x_mm, 0.0, cfg.rear_pin_z_mm)
        * bd.Rot(90.0, 0.0, 0.0)
        * bd.Cylinder(3.0, 2 * cfg.rear_pin_half_len_mm)
    )

    # CF-04: Central Square Tail Boom (14x14 mm OD, 12x12 ID, X = +72..+684 = 612 mm)
    x_tb0, x_tb1 = cfg.tail_boom_x_fwd_mm, cfg.tail_boom_x_aft_mm
    ltb = x_tb1 - x_tb0
    xtbc = 0.5 * (x_tb0 + x_tb1)
    mfs.append(
        sw._box_centered(xtbc, 0.0, cfg.tail_boom_z_mm, ltb, 14.0, 14.0)
        - sw._box_centered(xtbc, 0.0, cfg.tail_boom_z_mm, ltb + 2.0, 12.0, 12.0)
    )
    breps.append(bd.Pos(xtbc, 0.0, cfg.tail_boom_z_mm) * (bd.Box(ltb, 14.0, 14.0) - bd.Box(ltb + 2.0, 12.0, 12.0)))

    # CF-05: Left & Right Front Tilt-Motor Square Booms (12x12 mm OD, X = -47..+132 = 179 mm)
    xb0, xb1 = cfg.front_boom_x_fwd_mm, cfg.front_boom_x_aft_mm
    lfb = xb1 - xb0
    xfbc = 0.5 * (xb0 + xb1)
    zp = cfg.front_tilt_pivot_z_mm
    xp = cfg.front_rotor_x_mm
    z_strut_bot = cfg.skid_bottom_z_mm + 8.0  # -93.97 mm -> top at -21.97 mm inside 03/04 socket!
    for side in (-1, 1):
        y0 = side * cfg.nacelle_y_mm
        mfs.append(
            sw._box_centered(xfbc, y0, cfg.front_boom_z_mm, lfb, 12.0, 12.0)
            - sw._box_centered(xfbc, y0, cfg.front_boom_z_mm, lfb + 2.0, 10.0, 10.0)
        )
        breps.append(bd.Pos(xfbc, y0, cfg.front_boom_z_mm) * (bd.Box(lfb, 12.0, 12.0) - bd.Box(lfb + 2.0, 10.0, 10.0)))

        # CF-06: Short Conformal Landing Skid Strut (OD 8 x 72 mm)
        mfs.append(m3d.Manifold.cylinder(cfg.gear_strut_len_mm, 4.0, 4.0, 36).translate([cfg.spar_x_mm, y0, z_strut_bot]))
        breps.append(bd.Pos(cfg.spar_x_mm, y0, z_strut_bot + 0.5 * cfg.gear_strut_len_mm) * bd.Cylinder(4.0, cfg.gear_strut_len_mm))

        # Exact DSSERVO DS3235MG (40.0 x 20.0 x 40.5 mm case + 54.5 x 20.0 x 2.5 mm ears) + Ø20.0 mm 25T Disc + M4x10 Hinge
        u_seat = cfg.ds3235_seat_u_mm  # +9.00 mm
        srv_mf = (
            sw._box_centered(xp + cfg.ds3235_shaft_offset_x_mm, y0 + side * 1.25, zp, 40.00, 40.50, 20.00)
            + sw._box_centered(xp + cfg.ds3235_shaft_offset_x_mm, y0 + side * (u_seat + 1.15), zp, 54.50, 2.70, 20.00)
            + sw._cyl_along_y(xp, zp, y0 + side * 21.0, y0 + side * 25.8, 3.00)
        )
        disc_mf = sw._cyl_along_y(xp, zp, y0 + side * 23.5, y0 + side * 26.6, 10.00)
        m4_mf = sw._cyl_along_y(xp, zp, y0 - side * 29.5, y0 - side * 19.3, 2.10)
        mfs.extend([srv_mf, disc_mf, m4_mf])

        # Swept-wing aileron hinge-pin joiner so ailerons connect cleanly in unified STL
        xh0, zh0 = sw.aileron_hinge_xz_at_y(cfg.aileron_y_start_mm, cfg)
        xh1, zh1 = sw.aileron_hinge_xz_at_y(cfg.aileron_y_end_mm, cfg)
        seg_a = cfg.aileron_y_end_mm - cfg.aileron_y_start_mm
        ang_a = math.degrees(math.atan2(xh1 - xh0, seg_a)) * side
        pit_a = math.degrees(math.atan2(zh1 - zh0, seg_a)) * side
        mfs.append(
            m3d.Manifold.cylinder(seg_a + 12.0, 1.3, 1.3, 18)
            .rotate([-90.0 * side, 0.0, 0.0])
            .translate([0.0, -0.5 * side * (seg_a + 12.0), 0.0])
            .rotate([pit_a, 0.0, -ang_a])
            .translate([0.5 * (xh0 + xh1), side * 0.5 * (cfg.aileron_y_start_mm + cfg.aileron_y_end_mm), 0.5 * (zh0 + zh1)])
        )

    return mfs, breps


def _vtk_render_stl_to_array(
    stl_path: str,
    cam_pos: tuple[float, float, float],
    focal_pt: tuple[float, float, float],
    view_up: tuple[float, float, float],
    color_rgb: tuple[float, float, float] = (0.28, 0.76, 0.97),
    parallel_proj: bool = False,
    width: int = 900,
    height: int = 600,
) -> np.ndarray:
    """Render 100% of STL triangles at 2x supersampled resolution using pure NumPy + Pillow Phong rasterizer."""
    tm = trimesh.load(stl_path, force="mesh")
    verts = np.asarray(tm.vertices, dtype=np.float64)
    faces = np.asarray(tm.faces, dtype=np.int64)

    cp = np.asarray(cam_pos, dtype=np.float64)
    fp = np.asarray(focal_pt, dtype=np.float64)
    up = np.asarray(view_up, dtype=np.float64)

    fwd = fp - cp
    dist_cam = float(np.linalg.norm(fwd))
    fwd /= max(dist_cam, 1e-9)
    right = np.cross(fwd, up)
    right /= max(float(np.linalg.norm(right)), 1e-9)
    true_up = np.cross(right, fwd)

    rel = verts - fp
    vx = rel @ right
    vy = rel @ true_up
    vz = (verts - cp) @ fwd

    ss = 2
    w_ss, h_ss = width * ss, height * ss
    if not parallel_proj:
        persp = dist_cam / np.maximum(vz, dist_cam * 0.15)
        px_raw = vx * persp
        py_raw = vy * persp
    else:
        px_raw = vx
        py_raw = vy

    pad = 0.88
    span_x = max(1e-6, float(px_raw.max() - px_raw.min()))
    span_y = max(1e-6, float(py_raw.max() - py_raw.min()))
    scale = min((w_ss * pad) / span_x, (h_ss * pad) / span_y)
    cx_mid = 0.5 * float(px_raw.max() + px_raw.min())
    cy_mid = 0.5 * float(py_raw.max() + py_raw.min())

    sx = (px_raw - cx_mid) * scale + 0.5 * w_ss
    sy = 0.5 * h_ss - (py_raw - cy_mid) * scale

    tris_3d = verts[faces]
    nrm = np.cross(tris_3d[:, 1] - tris_3d[:, 0], tris_3d[:, 2] - tris_3d[:, 0])
    nlen = np.linalg.norm(nrm, axis=1, keepdims=True)
    valid_mask = nlen[:, 0] > 1e-9
    faces = faces[valid_mask]
    nrm = nrm[valid_mask] / nlen[valid_mask]

    key_dir = -0.62 * fwd - 0.42 * right + 0.66 * true_up
    key_dir /= np.linalg.norm(key_dir)
    fill_dir = -0.55 * fwd + 0.65 * right - 0.30 * true_up
    fill_dir /= np.linalg.norm(fill_dir)

    ndotk = np.clip(np.abs(nrm @ key_dir), 0.0, 1.0)
    ndotf = np.clip(np.abs(nrm @ fill_dir), 0.0, 1.0)
    half_vec = key_dir - fwd
    half_vec /= np.linalg.norm(half_vec)
    spec = np.clip(np.abs(nrm @ half_vec), 0.0, 1.0) ** 22

    shade = np.clip(0.24 + 0.62 * ndotk + 0.22 * ndotf, 0.18, 1.05)
    base = np.asarray(color_rgb, dtype=np.float64) * 255.0
    rgb = np.clip(shade[:, None] * base[None, :] + (spec[:, None] * 68.0), 0, 255).astype(np.uint8)

    order = np.argsort(-vz[faces].mean(axis=1))
    coords = np.empty((len(order), 6), dtype=np.float32)
    coords[:, 0::2] = sx[faces][order]
    coords[:, 1::2] = sy[faces][order]

    img = Image.new("RGB", (w_ss, h_ss), (15, 23, 42))
    draw = ImageDraw.Draw(img)
    for pts6, col in zip(coords.tolist(), [tuple(map(int, c)) for c in rgb[order]]):
        draw.polygon(pts6, fill=col)
    return np.asarray(img.resize((width, height), Image.Resampling.LANCZOS))


def render_drone_views(
    hover_path: str,
    cruise_path: str,
    w1_prt_mf: m3d.Manifold,
    o4_hood_path: str,
    saddle_path: str,
    clevis_path: str,
    renders_dir: str,
) -> list[str]:
    """Render 4-view orthographic/3D + W1 cross-section + Empty DJI O4 Nose Hood + Direct-Servo Tilt Pod."""
    os.makedirs(renders_dir, exist_ok=True)
    saved_paths: list[str] = []

    foc = (240.0, 0.0, -10.0)
    img_hov = _vtk_render_stl_to_array(
        hover_path, cam_pos=(-880.0, -1080.0, 590.0), focal_pt=foc, view_up=(0.0, 0.0, 1.0),
        color_rgb=(0.32, 0.76, 0.98),
    )
    img_crz = _vtk_render_stl_to_array(
        cruise_path, cam_pos=(-910.0, -1050.0, 550.0), focal_pt=foc, view_up=(0.0, 0.0, 1.0),
        color_rgb=(0.24, 0.86, 0.62),
    )
    img_top = _vtk_render_stl_to_array(
        hover_path, cam_pos=(255.0, 0.0, 1950.0), focal_pt=(255.0, 0.0, 0.0), view_up=(-1.0, 0.0, 0.0),
        color_rgb=(0.45, 0.72, 0.98), parallel_proj=True,
    )
    img_side = _vtk_render_stl_to_array(
        cruise_path, cam_pos=(255.0, -1950.0, -5.0), focal_pt=(255.0, 0.0, -5.0), view_up=(0.0, 0.0, 1.0),
        color_rgb=(0.98, 0.76, 0.24), parallel_proj=True,
    )

    fig, axes = plt.subplots(2, 2, figsize=(15.5, 10.2), facecolor="#0f172a")
    panels = [
        (axes[0, 0], img_hov, "ROC VTOL Y3 O4 — VTOL Hover Mode (1200×917×198 mm · 8×4.5\" Props)"),
        (axes[0, 1], img_crz, "ROC VTOL Y3 O4 — 90° Forward Cruise + Folded Rear Prop"),
        (axes[1, 0], img_top, "Top Planform (1200 mm Swept Wing · 917 mm Length · 313 mm V-Tail)"),
        (axes[1, 1], img_side, "Side Elevation (198 mm Low-Profile Skids · Empty DJI O4 Nose Hood)"),
    ]
    for ax, im, ttl in panels:
        ax.imshow(im)
        ax.set_axis_off()
        ax.set_title(ttl, color="#f8fafc", fontsize=11.3, fontweight="bold", pad=6)
    plt.tight_layout()
    p_hero = os.path.join(renders_dir, "ROC_VTOL_Y3_O4_1200_Assembled_4View.png")
    fig.savefig(p_hero, dpi=170, facecolor="#0f172a")
    plt.close(fig)
    saved_paths.append(p_hero)

    # True Manifold3D boolean cross-section cut of W1 at Z = 70.0 mm + DJI O4 Hood + Direct-Servo Tilt Parts
    cut_mf = w1_prt_mf ^ sw._box_centered(0.0, 0.0, 35.0, 420.0, 420.0, 70.0)
    cut_stl = os.path.join(renders_dir, "_w1_section_cut.stl")
    sw.manifold_to_trimesh(cut_mf).export(cut_stl)

    im_cut = _vtk_render_stl_to_array(
        cut_stl, cam_pos=(120.0, -175.0, 195.0), focal_pt=(0.0, 0.0, 35.0), view_up=(0.0, 0.0, 1.0),
        color_rgb=(0.94, 0.96, 0.99), width=640, height=540,
    )
    im_o4 = _vtk_render_stl_to_array(
        o4_hood_path, cam_pos=(-105.0, -110.0, 115.0), focal_pt=(0.0, 0.0, 28.0), view_up=(0.0, 0.0, 1.0),
        color_rgb=(0.30, 0.85, 0.95), width=640, height=540,
    )
    im_sad = _vtk_render_stl_to_array(
        saddle_path, cam_pos=(-105.0, -115.0, 100.0), focal_pt=(0.0, 0.0, 15.0), view_up=(0.0, 0.0, 1.0),
        color_rgb=(0.98, 0.58, 0.24), width=640, height=540,
    )
    im_clv = _vtk_render_stl_to_array(
        clevis_path, cam_pos=(90.0, -95.0, 88.0), focal_pt=(0.0, 0.0, 22.0), view_up=(0.0, 0.0, 1.0),
        color_rgb=(0.68, 0.54, 0.98), width=640, height=540,
    )
    if os.path.exists(cut_stl):
        os.remove(cut_stl)

    fig2, axes2 = plt.subplots(1, 4, figsize=(17.5, 4.9), facecolor="#0f172a")
    for ax, im, ttl in [
        (axes2[0], im_cut, "Swept Wing Section (Clark-Y + Ribs)"),
        (axes2[1], im_o4, "Empty DJI O4 Ready Nose Hood (08a)"),
        (axes2[2], im_sad, "Direct 35kg Servo + M4 Hinge (01b)"),
        (axes2[3], im_clv, "25T Disc + M4 Motor U-Cradle (02)"),
    ]:
        ax.imshow(im)
        ax.set_axis_off()
        ax.set_title(ttl, color="#f8fafc", fontsize=10.5, fontweight="bold", pad=6)
    plt.tight_layout()
    p_cut = os.path.join(renders_dir, "ROC_VTOL_Y3_O4_1200_Details_and_Cutaway.png")
    fig2.savefig(p_cut, dpi=170, facecolor="#0f172a")
    plt.close(fig2)
    saved_paths.append(p_cut)

    return saved_paths


def main() -> None:
    t_start = time.time()
    cfg = CFG
    base_out = os.path.abspath(os.path.join(os.path.dirname(__file__), "stl_1200mm"))
    struct_dir = os.path.join(base_out, "structural_petg")
    skin_dir = os.path.join(base_out, "singlewall_petg")
    assy_dir = os.path.join(base_out, "assembled")
    renders_dir = os.path.join(base_out, "renders")
    for d in (struct_dir, skin_dir, assy_dir, renders_dir):
        os.makedirs(d, exist_ok=True)
        _clean_files_in_dir(d, "*.stl")
        _clean_files_in_dir(d, "*.step")

    manifest: list[dict] = []
    assy_common_mfs: list[m3d.Manifold] = []
    assy_breps_hover: list[bd.Shape] = []

    print("=== 1. Building & Exporting 9 Structural Regular PETG Hardware STLs ( incl. Empty DJI O4 Nose Hood ) ===")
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

    struct_exports = [
        ("01a_Front_Tilt_Servo_Hinge_Mount_L.stl", saddle_l_prt, 1, "4-5 walls, 45-50% gyroid PETG (servo pocket facing up)"),
        ("01b_Front_Tilt_Servo_Hinge_Mount_R.stl", saddle_r_prt, 1, "4-5 walls, 45-50% gyroid PETG (servo pocket facing up)"),
        ("02_Front_Motor_Direct_Hinge_Cradle_x2.stl", clevis_prt, 2, "4-5 walls, 50% gyroid PETG (flat on top motor deck)"),
        ("03_Nacelle_Spar_Boom_Skid_Clamp_L.stl", clamp_l_prt, 1, "4-5 walls, 45% gyroid PETG (spar axis vertical)"),
        ("04_Nacelle_Spar_Boom_Skid_Clamp_R.stl", clamp_r_prt, 1, "4-5 walls, 45% gyroid PETG (spar axis vertical)"),
        ("05_Rear_Y3_Motor_Boom_Mount_x1.stl", rear_mnt_prt, 1, "4-5 walls, 45% gyroid PETG (boom axis vertical)"),
        ("06_VTail_313mm_Boom_Hub_TailSkid_x1.stl", vhub_prt, 1, "4 walls, 40% gyroid PETG (front face on bed)"),
        ("07_Conformal_Landing_Skid_Foot_x2.stl", foot_prt, 2, "4 walls, 35% gyroid PETG or 95A TPU"),
        ("08a_DJI_O4_Panoramic_Nose_Hood.stl", o4_hood_prt, 1, "3-4 walls, 30% gyroid PETG (nose-up on aft collar, zero supports; panoramic front+ground slot for DJI O4 Pro)"),
    ]
    for fname, shape, qty, slicer_note in struct_exports:
        assert BRepCheck_Analyzer(shape.wrapped).IsValid(), f"Invalid B-Rep: {fname}"
        fpath = os.path.join(struct_dir, fname)
        bd.export_stl(shape, fpath, tolerance=0.03, angular_tolerance=0.12)
        tm = trimesh.load(fpath, force="mesh")
        assert tm.is_watertight, f"Non-watertight STL: {fname}"
        ext = [round(float(x), 2) for x in tm.extents]
        assert ext[2] <= 185.01, f"Print height > 185mm: {fname} ({ext[2]}mm)"
        unit_g = round((float(shape.volume) / 1000.0) * 1.27 * 0.62, 1)
        manifest.append({
            "category": "structural_petg",
            "file": f"cad/stl_1200mm/structural_petg/{fname}",
            "qty_to_print": qty,
            "bbox_mm": ext,
            "print_height_z_mm": ext[2],
            "watertight": True,
            "est_unit_mass_g": unit_g,
            "est_total_mass_g": round(unit_g * qty, 1),
            "slicer_settings": slicer_note,
        })
        print(f"  [OK] {fname:45s} | Z={ext[2]:6.2f}mm | WT=True | {unit_g:4.1f}g x{qty}")

    for s_assy in (saddle_l_assy, saddle_r_assy, clamp_l_assy, clamp_r_assy, rear_mnt_assy, vhub_assy, foot_l_assy, foot_r_assy, o4_hood_assy):
        assy_common_mfs.append(bd_shape_to_manifold(s_assy))
        assy_breps_hover.append(s_assy)
    assy_breps_hover.extend([clevis_l_hov, clevis_r_hov])

    print("=== 2. Building & Exporting 20 Single-Wall (0.42 mm) Ribbed Regular PETG Skin STLs ===")
    vt_l_assy, vt_l_prt = sw.build_vtail_fin(-1, cfg)
    vt_r_assy, vt_r_prt = sw.build_vtail_fin(1, cfg)
    rv_l_assy, rv_l_prt = sw.build_vtail_ruddervator(-1, cfg)
    rv_r_assy, rv_r_prt = sw.build_vtail_ruddervator(1, cfg)

    skin_builders = [
        ("08b_Fuselage_F1_Forward_6S_O4_Bay.stl", sw.build_fuselage_f1_nose_dome(cfg)),
        ("09_Fuselage_F2_Center_SweptWing_H7_Bay.stl", sw.build_fuselage_f2_center_bay(cfg)),
        ("10_Fuselage_F3_Aft_Tailcone_OptFlow.stl", sw.build_fuselage_f3_aft_tailcone(cfg)),
        ("11_Fuselage_F4_Canopy_M10_GPS_Hatch.stl", sw.build_fuselage_f4_canopy_hatch(cfg)),
        ("12_Wing_W1_Inboard_L.stl", sw.build_wing_panel_segment(cfg.w1_y_start_mm, cfg.w1_y_end_mm, -1, True, None, True, None, True, None, False, cfg)),
        ("13_Wing_W1_Inboard_R.stl", sw.build_wing_panel_segment(cfg.w1_y_start_mm, cfg.w1_y_end_mm,  1, True, None, True, None, True, None, False, cfg)),
        ("14_Wing_W2_MidServo_L.stl", sw.build_wing_panel_segment(cfg.w2_y_start_mm, cfg.w2_y_end_mm, -1, True, None, True, cfg.rear_pin_half_len_mm, True, (cfg.aileron_y_start_mm, cfg.aileron_y_end_mm), True, cfg)),
        ("15_Wing_W2_MidServo_R.stl", sw.build_wing_panel_segment(cfg.w2_y_start_mm, cfg.w2_y_end_mm,  1, True, None, True, cfg.rear_pin_half_len_mm, True, (cfg.aileron_y_start_mm, cfg.aileron_y_end_mm), True, cfg)),
        ("16_Wing_W3_Outboard_L.stl", sw.build_wing_panel_segment(cfg.w3_y_start_mm, cfg.w3_y_end_mm, -1, True, cfg.spar_half_len_mm, False, None, False, (cfg.aileron_y_start_mm, cfg.aileron_y_end_mm), False, cfg)),
        ("17_Wing_W3_Outboard_R.stl", sw.build_wing_panel_segment(cfg.w3_y_start_mm, cfg.w3_y_end_mm,  1, True, cfg.spar_half_len_mm, False, None, False, (cfg.aileron_y_start_mm, cfg.aileron_y_end_mm), False, cfg)),
        ("18_Wing_W4_Blended_Winglet_L.stl", sw.build_blended_winglet(-1, cfg)),
        ("19_Wing_W4_Blended_Winglet_R.stl", sw.build_blended_winglet( 1, cfg)),
        ("20_Aileron_Inboard_L.stl", sw.build_aileron_segment(cfg.aileron_y_start_mm, cfg.aileron_y_mid_mm, -1, True, cfg)),
        ("21_Aileron_Outboard_L.stl", sw.build_aileron_segment(cfg.aileron_y_mid_mm, cfg.aileron_y_end_mm, -1, False, cfg)),
        ("22_Aileron_Inboard_R.stl", sw.build_aileron_segment(cfg.aileron_y_start_mm, cfg.aileron_y_mid_mm,  1, True, cfg)),
        ("23_Aileron_Outboard_R.stl", sw.build_aileron_segment(cfg.aileron_y_mid_mm, cfg.aileron_y_end_mm,  1, False, cfg)),
        ("24_VTail_313mm_Fin_L.stl", (vt_l_assy, vt_l_prt)),
        ("25_VTail_313mm_Fin_R.stl", (vt_r_assy, vt_r_prt)),
        ("26_VTail_Ruddervator_L.stl", (rv_l_assy, rv_l_prt)),
        ("27_VTail_Ruddervator_R.stl", (rv_r_assy, rv_r_prt)),
    ]

    w1_print_mf = None
    for fname, (mf_assy, mf_prt) in skin_builders:
        assy_common_mfs.append(mf_assy)
        tm = sw.manifold_to_trimesh(mf_prt)
        assert tm.is_watertight, f"Non-watertight skin STL: {fname}"
        fpath = os.path.join(skin_dir, fname)
        tm.export(fpath)
        if fname == "13_Wing_W1_Inboard_R.stl":
            w1_print_mf = mf_prt
        ext = [round(float(x), 2) for x in tm.extents]
        assert ext[2] <= 185.01, f"Skin segment > 185mm: {fname} ({ext[2]}mm)"
        unit_g = round((float(tm.volume) / 1000.0) * 1.27, 1)
        manifest.append({
            "category": "singlewall_petg",
            "file": f"cad/stl_1200mm/singlewall_petg/{fname}",
            "qty_to_print": 1,
            "bbox_mm": ext,
            "print_height_z_mm": ext[2],
            "watertight": True,
            "est_unit_mass_g": unit_g,
            "est_total_mass_g": unit_g,
            "slicer_settings": "Regular PETG: 1 perimeter (0.42 mm width), 0% infill, 0 top/bottom solid shells except first 4 bed layers, 242 C",
        })
        print(f"  [OK] {fname:45s} | Z={ext[2]:6.2f}mm | WT=True | {unit_g:4.1f}g")

    print("=== 3. Building Complete Assembled 1200x917x198 mm ROC VTOL Y3 O4 STLs (Hover & Cruise) ===")
    cf_mfs, cf_breps = build_carbon_skeleton_manifolds(cfg)
    assy_common_mfs.extend(cf_mfs)
    assy_breps_hover.extend(cf_breps)

    for side in (-1, 1):
        pin_local = m3d.Manifold.cylinder(158.0, 1.3, 1.3, 16).translate([80.0, 0.0, 10.0])
        assy_common_mfs.append(sw._transform_vtail_to_aircraft(pin_local, side, cfg))

    motor_prop_open = _build_motor_and_prop_manifold(radius_mm=0.5 * cfg.prop_diameter_mm, folded_aft=False)
    motor_prop_folded = _build_motor_and_prop_manifold(radius_mm=0.5 * cfg.prop_diameter_mm, folded_aft=True)

    zp = cfg.front_tilt_pivot_z_mm
    z_front_deck = zp + 28.0
    z_rear_deck = cfg.rear_motor_deck_z_mm - 0.5

    hov_extra = [
        bd_shape_to_manifold(clevis_l_hov),
        bd_shape_to_manifold(clevis_r_hov),
        motor_prop_open.translate([cfg.front_rotor_x_mm, -cfg.nacelle_y_mm, z_front_deck]),
        motor_prop_open.translate([cfg.front_rotor_x_mm,  cfg.nacelle_y_mm, z_front_deck]),
        motor_prop_open.translate([cfg.rear_rotor_x_mm,   0.0,              z_rear_deck]),
    ]
    hover_mf = m3d.Manifold.batch_boolean(assy_common_mfs + hov_extra, m3d.OpType.Add)
    hover_tm = sw.manifold_to_trimesh(hover_mf)
    hover_path = os.path.join(assy_dir, "ROC_VTOL_Y3_O4_1200_Complete_Hover.stl")
    hover_tm.export(hover_path)

    front_crz_motor_l = motor_prop_open.rotate([0.0, 0.0, 62.0]).translate([0.0, 0.0, 28.0]).rotate([0.0, -90.0, 0.0])
    front_crz_motor_r = motor_prop_open.rotate([0.0, 0.0, -62.0]).translate([0.0, 0.0, 28.0]).rotate([0.0, -90.0, 0.0])
    crz_extra = [
        bd_shape_to_manifold(clevis_l_crz),
        bd_shape_to_manifold(clevis_r_crz),
        front_crz_motor_l.translate([cfg.front_rotor_x_mm, -cfg.nacelle_y_mm, zp]),
        front_crz_motor_r.translate([cfg.front_rotor_x_mm,  cfg.nacelle_y_mm, zp]),
        motor_prop_folded.translate([cfg.rear_rotor_x_mm,   0.0,              z_rear_deck]),
    ]
    cruise_mf = m3d.Manifold.batch_boolean(assy_common_mfs + crz_extra, m3d.OpType.Add)
    cruise_tm = sw.manifold_to_trimesh(cruise_mf)
    cruise_path = os.path.join(assy_dir, "ROC_VTOL_Y3_O4_1200_Complete_Cruise.stl")
    cruise_tm.export(cruise_path)

    step_path = os.path.join(assy_dir, "ROC_VTOL_Y3_O4_1200_Structural_Skeleton_Hover.step")
    bd.export_step(bd.Compound(assy_breps_hover), step_path)

    # Verify ALL 4 official ROC VTOL Y3 airframe dimensions!
    airframe_only_mf = m3d.Manifold.batch_boolean(assy_common_mfs, m3d.OpType.Add)
    af_tm = sw.manifold_to_trimesh(airframe_only_mf)
    airframe_span_mm = float(af_tm.bounds[1][1] - af_tm.bounds[0][1])
    airframe_len_mm = float(af_tm.bounds[1][0] - af_tm.bounds[0][0])
    airframe_h_mm = float(af_tm.bounds[1][2] - af_tm.bounds[0][2])

    vtail_tm = sw.manifold_to_trimesh(vt_l_assy + vt_r_assy)
    vtail_span_mm = float(vtail_tm.bounds[1][1] - vtail_tm.bounds[0][1])

    assert abs(airframe_span_mm - 1200.0) < 1.5, f"Wingspan mismatch: {airframe_span_mm:.2f} mm != 1200.0 mm"
    assert abs(airframe_len_mm - 917.0) < 1.8, f"Length mismatch: {airframe_len_mm:.2f} mm != 917.0 mm"
    assert abs(airframe_h_mm - 198.0) < 1.8, f"Height mismatch: {airframe_h_mm:.2f} mm != 198.0 mm"
    assert abs(vtail_span_mm - 313.0) < 1.8, f"V-Tail span mismatch: {vtail_span_mm:.2f} mm != 313.0 mm"
    assert hover_tm.is_watertight, "Assembled Hover drone STL is not watertight!"
    assert cruise_tm.is_watertight, "Assembled Cruise drone STL is not watertight!"

    for aname, atm in [
        ("ROC_VTOL_Y3_O4_1200_Complete_Hover.stl", hover_tm),
        ("ROC_VTOL_Y3_O4_1200_Complete_Cruise.stl", cruise_tm),
    ]:
        ext = [round(float(x), 2) for x in atm.extents]
        manifest.append({
            "category": "assembled_drone",
            "file": f"cad/stl_1200mm/assembled/{aname}",
            "qty_to_print": 1,
            "bbox_mm": ext,
            "airframe_wingspan_mm": round(airframe_span_mm, 2),
            "airframe_length_mm": round(airframe_len_mm, 2),
            "airframe_height_mm": round(airframe_h_mm, 2),
            "vtail_span_mm": round(vtail_span_mm, 2),
            "watertight": bool(atm.is_watertight),
            "faces": int(len(atm.faces)),
            "slicer_settings": "Full 1:1 ROC VTOL Y3 O4 digital twin (or scale to 15-20% for desktop display model)",
        })
        print(
            f"  [OK] {aname:42s} | WT={atm.is_watertight} | Span={airframe_span_mm:.1f}mm "
            f"| Len={airframe_len_mm:.1f}mm | H={airframe_h_mm:.1f}mm | VTail={vtail_span_mm:.1f}mm"
        )

    renders = render_drone_views(
        hover_path=hover_path,
        cruise_path=cruise_path,
        w1_prt_mf=w1_print_mf,
        o4_hood_path=os.path.join(struct_dir, "08a_DJI_O4_Panoramic_Nose_Hood.stl"),
        saddle_path=os.path.join(struct_dir, "01b_Front_Tilt_Servo_Hinge_Mount_R.stl"),
        clevis_path=os.path.join(struct_dir, "02_Front_Motor_Direct_Hinge_Cradle_x2.stl"),
        renders_dir=renders_dir,
    )

    summary = {
        "drone_model": "ROC VTOL Y3 RTF O4 Set (1200x917x198 mm, 313 mm V-Tail) — Excluding DJI N3 Goggles & DJI O4 Air Unit",
        "airframe_wingspan_mm": round(airframe_span_mm, 2),
        "airframe_length_mm": round(airframe_len_mm, 2),
        "airframe_height_mm": round(airframe_h_mm, 2),
        "vtail_span_mm": round(vtail_span_mm, 2),
        "propeller_size": "8x4.5 inch (203.2 mm)",
        "tilt_mechanism": "Simplified Direct-Drive 1x Strong MG Servo (25T Aluminum Disc) + Opposite Coaxial M4 Steel Hinge",
        "dji_o4_integration": "Empty Pre-Engineered 08a DJI O4 / O4 Pro Nose Hood (20mm camera bracket + 20x20 & 25.5x25.5mm M2 VTX cooling bay; O4 unit & N3 goggles excluded)",
        "max_part_print_height_mm": max(m["print_height_z_mm"] for m in manifest if "print_height_z_mm" in m),
        "all_parts_watertight": all(m["watertight"] for m in manifest),
        "total_structural_petg_mass_g": round(sum(m["est_total_mass_g"] for m in manifest if m["category"] == "structural_petg"), 1),
        "total_singlewall_petg_mass_g": round(sum(m["est_total_mass_g"] for m in manifest if m["category"] == "singlewall_petg"), 1),
        "renders": renders,
        "parts": manifest,
    }
    manifest_path = os.path.join(base_out, "ROC_VTOL_Y3_O4_1200_STL_Manifest.json")
    with open(manifest_path, "w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2)

    print(f"\nALL 31 ROC VTOL Y3 O4 STLs + STEP + RENDERS COMPLETED IN {time.time() - t_start:.2f}s!")


if __name__ == "__main__":
    main()
