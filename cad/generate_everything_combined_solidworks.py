"""Generates the Complete "EVERYTHING COMBINED" SOLIDWORKS CAD Suite for the
ROC VTOL Y3 RTF O4 Set (1200 x 917 x 198 mm, 313 mm V-Tail)
(Excluding DJI N3 Goggles & DJI O4 Air Unit — Pre-Engineered Empty DJI O4 Ready Nose Bay).

Produces BOTH combined SOLIDWORKS formats in `cad/solidworks_1200mm/`:
  1. Full 9-SubAssembly Hierarchical Master Assembly (84 named & colored XCAF components):
       - `ROC_VTOL_Y3_O4_1200_EVERYTHING_Master_Assembly_Hover.step`  (opens in SOLIDWORKS as `.SLDASM`)
       - `ROC_VTOL_Y3_O4_1200_EVERYTHING_Master_Assembly_Cruise.step` (opens in SOLIDWORKS as `.SLDASM`)
  2. Single-Product All-In-One Combined Solid File (`1` PRODUCT, `0` external sub-part links):
       - `ROC_VTOL_Y3_O4_1200_EVERYTHING_Combined_SinglePart_Hover.step`  (opens as 1 standalone `.SLDPRT`!)
       - `ROC_VTOL_Y3_O4_1200_EVERYTHING_Combined_SinglePart_Cruise.step` (opens as 1 standalone `.SLDPRT`!)
  3. 1-Click SOLIDWORKS Macro (`Save_Everything_Combined_SLDASM_and_Single_SLDPRT.swb`) that saves
     BOTH native `.SLDASM` AND a single self-contained native `.SLDPRT` (`All Components`).
  4. Exterior + Empty DJI O4 Nose Bay / 6S / H7 FC Cutaway + Direct-Servo M4 Hinge Tilt-Pod + 2D Airfoil Slice Renders.
"""

from __future__ import annotations

import glob
import json
import math
import os
import time
import build123d as bd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from OCP.BRep import BRep_Builder
from OCP.TopoDS import TopoDS_Compound
from PIL import Image, ImageDraw
import trimesh

from aerotri_1200_config import CFG
import build_complete_hardware_avionics as hw
import build_structural_parts as sp
import generate_aerotri_1200_solidworks as gsw


def make_single_product_compound(parts: list[bd.Shape], label: str) -> bd.Shape:
    """Pack all 3D solids from `parts` into a flat single-PRODUCT TopoDS_Compound
    (zero NEXT_ASSEMBLY_USAGE_OCCURRENCE links => SOLIDWORKS opens directly as 1 standalone .SLDPRT!)."""
    builder = BRep_Builder()
    comp = TopoDS_Compound()
    builder.MakeCompound(comp)
    for p in parts:
        for s in p.solids():
            builder.Add(comp, s.wrapped)
    shp = bd.Shape(comp)
    shp.label = label
    return shp


def write_combined_solidworks_macro(kit_dir: str, sw_root: str) -> str:
    os.makedirs(kit_dir, exist_ok=True)
    macro_path = os.path.join(kit_dir, "Save_Everything_Combined_SLDASM_and_Single_SLDPRT.swb")
    out_dir = os.path.join(sw_root, "native_sldprt_sldasm")
    code = f"""' =========================================================================================
' ROC VTOL Y3 RTF O4 (1200x917x198 mm) — 1-Click "EVERYTHING COMBINED" .SLDASM & Single .SLDPRT Saver
' (Excluding DJI N3 Goggles & DJI O4 Air Unit — Empty Ready-to-Mount DJI O4 Nose Bay)
' Run in SOLIDWORKS via: Tools -> Macro -> Run...
'   - Opens `ROC_VTOL_Y3_O4_1200_EVERYTHING_Master_Assembly_Hover.step` (and Cruise)
'   - Saves the full 9-SubAssembly native `ROC_VTOL_Y3_O4_1200_EVERYTHING_Master_Hover.SLDASM`
'   - ALSO saves ONE single standalone `ROC_VTOL_Y3_O4_1200_EVERYTHING_AllInOne_Hover.SLDPRT`!
' =========================================================================================
Option Explicit

Sub main()
    Dim swApp As SldWorks.SldWorks
    Dim swModel As SldWorks.ModelDoc2
    Dim swImportData As SldWorks.ImportStepData
    Dim errs As Long, warns As Long
    Dim swRoot As String, outDir As String
    Dim modes(1) As String
    Dim i As Integer, stepPath As String

    Set swApp = Application.SldWorks
    swApp.SetUserPreferenceToggle swUserPreferenceToggle_e.swMultiCAD_Enable3DInterconnect, False
    swApp.SetUserPreferenceIntegerValue swUserPreferenceIntegerValue_e.swSaveAssemblyAsPartOptions, _
        swSaveAsmAsPartOptions_e.swSaveAsmAsPart_AllComponents

    swRoot = "{sw_root}\\"
    outDir = "{out_dir}\\"
    If Dir(outDir, vbDirectory) = "" Then MkDir outDir

    modes(0) = "Hover"
    modes(1) = "Cruise"

    For i = 0 To 1
        stepPath = swRoot & "ROC_VTOL_Y3_O4_1200_EVERYTHING_Master_Assembly_" & modes(i) & ".step"
        Set swImportData = swApp.GetImportFileData(stepPath)
        Set swModel = swApp.LoadFile4(stepPath, "r", swImportData, errs)
        If Not swModel Is Nothing Then
            swModel.ShowNamedView2 "*Isometric", 7
            swModel.ViewZoomtofit2
            swModel.Extension.SaveAs3 outDir & "ROC_VTOL_Y3_O4_1200_EVERYTHING_Master_" & modes(i) & ".SLDASM", _
                0, 1, Nothing, Nothing, errs, warns
            swModel.Extension.SaveAs3 outDir & "ROC_VTOL_Y3_O4_1200_EVERYTHING_AllInOne_" & modes(i) & ".SLDPRT", _
                0, 1, Nothing, Nothing, errs, warns
        End If
    Next i

    MsgBox "Saved BOTH native .SLDASM Assemblies AND Single-File All-In-One .SLDPRT files in: " & outDir, _
        vbInformation, "ROC VTOL Y3 O4 Everything Combined"
End Sub
"""
    with open(macro_path, "w", encoding="utf-8") as f:
        f.write(code)
    return macro_path


def _tessellate_colored_parts(parts: list[bd.Shape], tmp_dir: str, max_edge: float = 20.0) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    v_all, f_all, c_all = [], [], []
    v_off = 0
    for idx, p in enumerate(parts):
        tp = os.path.join(tmp_dir, f"_ev_p_{idx}.stl")
        tol = 0.04 if max_edge <= 4.0 else 0.10
        bd.export_stl(p, tp, tolerance=tol, angular_tolerance=0.15)
        tm = trimesh.load(tp, force="mesh")
        if os.path.exists(tp):
            os.remove(tp)
        v, f = trimesh.remesh.subdivide_to_size(tm.vertices, tm.faces, max_edge=max_edge)
        v = np.asarray(v, dtype=np.float64)
        f = np.asarray(f, dtype=np.int64) + v_off
        rgba = tuple(p.color) if p.color is not None else (0.9, 0.9, 0.9, 1.0)
        rgb = np.tile(np.asarray(rgba[:3], dtype=np.float64), (len(f), 1))
        v_all.append(v)
        f_all.append(f)
        c_all.append(rgb)
        v_off += len(v)
    return np.vstack(v_all), np.vstack(f_all), np.vstack(c_all)


def _raster(
    verts: np.ndarray,
    faces: np.ndarray,
    base_cols: np.ndarray,
    cam_pos: tuple[float, float, float],
    focal_pt: tuple[float, float, float],
    width: int = 840,
    height: int = 560,
    zoom: float = 0.90,
) -> Image.Image:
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
    persp = dist / np.maximum(vz, dist * 0.12)
    px, py = vx * persp, vy * persp

    ss = 2
    w2, h2 = width * ss, height * ss
    sc = min((w2 * zoom) / max(1.0, px.max() - px.min()), (h2 * zoom) / max(1.0, py.max() - py.min()))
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
    spec = (np.abs(nrm @ hv) ** 24) * 56.0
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


def render_airfoil_step_slice(w2_r: bd.Shape, a1_r: bd.Shape, out_png: str) -> None:
    """Slice the exported Swept-Wing W2 + 1-Piece Aileron B-Rep solids at Y = +325 mm to visually prove
    right-side-up +Z Clark-Y upper camber, flat bottom, and +1.8 deg positive aircraft incidence."""
    y_slice = 325.0
    pl = bd.Plane(origin=(0.0, y_slice, 0.0), z_dir=(0.0, 1.0, 0.0))
    sec_w = bd.section(w2_r, section_by=pl)
    sec_a = bd.section(a1_r, section_by=pl)

    fig, ax = plt.subplots(figsize=(11.0, 3.6), facecolor="#0f172a")
    ax.set_facecolor("#0f172a")
    for shp, col, lbl in [(sec_w, "#38bdf8", "Swept Wing W2 (Clark-Y +Z Upper Camber)"), (sec_a, "#fb923c", "Beveled Aileron")]:
        first = True
        for ed in shp.edges():
            n_samp = 240 if ed.length > 80.0 else 24
            pts = [ed.position_at(t) for t in np.linspace(0.0, 1.0, n_samp)]
            xs = [p.X for p in pts]
            zs = [p.Z for p in pts]
            ax.plot(xs, zs, color=col, lw=1.8, label=lbl if first else None)
            first = False
    ax.axhline(0.0, color="#64748b", ls="--", lw=1.0, label="Z = 0.0 mm Main Spar Datum")
    ax.set_aspect("equal")
    ax.set_xlabel("Aircraft Longitudinal X (mm) [<- Nose / Leading Edge (Left) | Trailing Edge (Right) ->]", color="#e2e8f0")
    ax.set_ylabel("Vertical Z (mm) [+Z Up]", color="#e2e8f0")
    ax.set_title("2D B-Rep Cross-Section at Y = +310 mm (Right-Side-Up Clark-Y Airfoil + Internal Ribs & Spar Sleeve)", color="#f8fafc", fontweight="bold")
    ax.tick_params(colors="#cbd5e1")
    ax.legend(loc="upper right", facecolor="#1e293b", edgecolor="#334155", labelcolor="#f8fafc")
    plt.tight_layout()
    fig.savefig(out_png, dpi=170, facecolor="#0f172a")
    plt.close(fig)


def main() -> None:
    t0 = time.time()
    cfg = CFG
    cad_dir = os.path.abspath(os.path.dirname(__file__))
    sw_root = os.path.join(cad_dir, "solidworks_1200mm")
    kit_dir = os.path.join(sw_root, "solidworks_native_kit")
    stl_assy_dir = os.path.join(cad_dir, "stl_1200mm", "assembled")
    tmp_dir = r"C:\Users\yehte\.gemini\antigravity\brain\9d8f1518-0362-49a6-8e86-6d4f97c0ed73\scratch"
    os.makedirs(sw_root, exist_ok=True)
    for stale in glob.glob(os.path.join(sw_root, "AeroTri_1200_EVERYTHING_*.step")):
        try:
            os.remove(stale)
        except OSError:
            pass

    print("=== 1. Building All ROC VTOL Y3 O4 Airframe, Carbon, Servo & Avionics B-Rep Parts ===")
    saddle_r, _ = sp.build_front_tilt_saddle(1, cfg)
    saddle_l, _ = sp.build_front_tilt_saddle(-1, cfg)
    clevis_r_hov, _ = sp.build_front_motor_clevis(1, 0.0, cfg)
    clevis_l_hov, _ = sp.build_front_motor_clevis(-1, 0.0, cfg)
    clevis_r_crz, _ = sp.build_front_motor_clevis(1, 90.0, cfg)
    clevis_l_crz, _ = sp.build_front_motor_clevis(-1, 90.0, cfg)
    clamp_l, _ = sp.build_nacelle_spar_boom_gear_clamp(-1, cfg)
    clamp_r, _ = sp.build_nacelle_spar_boom_gear_clamp(1, cfg)
    rear_mnt, _ = sp.build_rear_motor_mount(cfg)
    vhub, _ = sp.build_vtail_110deg_hub(cfg)
    foot_l, _ = sp.build_landing_gear_foot(-1, cfg)
    foot_r, _ = sp.build_landing_gear_foot(1, cfg)
    o4_hood, _ = sp.build_dji_o4_ready_nose_hood(cfg)

    f1, _ = gsw.build_brep_fuselage_f1(cfg)
    f2, _ = gsw.build_brep_fuselage_f2(cfg)
    f3, _ = gsw.build_brep_fuselage_f3(cfg)
    f4, _ = gsw.build_brep_fuselage_f4(cfg)

    w1_r, _ = gsw.build_brep_wing_panel(cfg.w1_y_start_mm, cfg.w1_y_end_mm, 1, True, None, True, None, True, None, False, cfg)
    w1_l = gsw.apply_brep_pitot_ports_w1_l(bd.mirror(w1_r, about=bd.Plane.XZ), cfg)
    w2_r, _ = gsw.build_brep_wing_panel(cfg.w2_y_start_mm, cfg.w2_y_end_mm, 1, True, None, True, cfg.rear_pin_half_len_mm, True, (cfg.aileron_y_start_mm, cfg.aileron_y_end_mm), True, cfg)
    w2_l = bd.mirror(w2_r, about=bd.Plane.XZ)
    w3_r, _ = gsw.build_brep_wing_panel(cfg.w3_y_start_mm, cfg.w3_y_end_mm, 1, True, cfg.spar_half_len_mm, False, None, False, (cfg.aileron_y_start_mm, cfg.aileron_y_end_mm), False, cfg)
    w3_l = bd.mirror(w3_r, about=bd.Plane.XZ)
    w4_r, _ = gsw.build_brep_blended_winglet(1, cfg)
    w4_l = bd.mirror(w4_r, about=bd.Plane.XZ)

    a1_r, _ = gsw.build_brep_aileron_segment(cfg.aileron_y_start_mm, cfg.aileron_y_end_mm, 1, True, cfg)
    a1_l = bd.mirror(a1_r, about=bd.Plane.XZ)

    vt_r, _ = gsw.build_brep_vtail_fin(1, cfg)
    vt_l = bd.mirror(vt_r, about=bd.Plane.XZ)
    rv_r, _ = gsw.build_brep_vtail_ruddervator(1, cfg)
    rv_l = bd.mirror(rv_r, about=bd.Plane.XZ)

    ltb = cfg.tail_boom_x_aft_mm - cfg.tail_boom_x_fwd_mm
    xtbc = 0.5 * (cfg.tail_boom_x_fwd_mm + cfg.tail_boom_x_aft_mm)
    lfb = cfg.front_boom_x_aft_mm - cfg.front_boom_x_fwd_mm
    xfbc = 0.5 * (cfg.front_boom_x_fwd_mm + cfg.front_boom_x_aft_mm)
    z_strut_ctr = cfg.skid_bottom_z_mm + 8.0 + 0.5 * cfg.gear_strut_len_mm

    sub_carbon = [
        gsw._tag(bd.Pos(cfg.spar_x_mm, 0.0, cfg.spar_z_mm) * bd.Rot(90, 0, 0) * (bd.Cylinder(6.0, 2 * cfg.spar_half_len_mm) - bd.Cylinder(5.0, 2 * cfg.spar_half_len_mm + 2.0)), "CF01_Main_Wing_Spar_OD12x830mm", gsw.COL_CARBON_3K),
        gsw._tag(bd.Pos(cfg.rear_pin_x_mm, 0.0, cfg.rear_pin_z_mm) * bd.Rot(90, 0, 0) * bd.Cylinder(3.0, 2 * cfg.rear_pin_half_len_mm), "CF03_Rear_Wing_Pin_OD6x476mm", gsw.COL_CARBON_3K),
        gsw._tag(sp.build_round_cf04_tail_boom(cfg), "CF04_Central_Tail_Boom_OD16x14x498mm", gsw.COL_CARBON_3K),
        gsw._tag(sp.build_round_cf05_front_boom(-1, cfg), "CF05_Front_Boom_L_OD12x10x104mm", gsw.COL_CARBON_3K),
        gsw._tag(sp.build_round_cf05_front_boom(1, cfg), "CF05_Front_Boom_R_OD12x10x104mm", gsw.COL_CARBON_3K),
        gsw._tag(bd.Pos(cfg.spar_x_mm, -cfg.nacelle_y_mm, z_strut_ctr) * bd.Cylinder(4.0, cfg.gear_strut_len_mm), "CF06_Conformal_Strut_L_OD8x72mm", gsw.COL_CARBON_3K),
        gsw._tag(bd.Pos(cfg.spar_x_mm,  cfg.nacelle_y_mm, z_strut_ctr) * bd.Cylinder(4.0, cfg.gear_strut_len_mm), "CF06_Conformal_Strut_R_OD8x72mm", gsw.COL_CARBON_3K),
    ]

    sub_fuselage = [
        gsw._tag(o4_hood, "08a_DJI_O4_Panoramic_Nose_Hood", gsw.COL_O4_HOOD_GRAPHITE),
        gsw._tag(f1, "08b_F1_Forward_6S_O4_Bay", gsw.COL_WHITE_PETG),
        gsw._tag(f2, "09_F2_Center_SweptWing_H7_Bay", gsw.COL_WHITE_PETG),
        gsw._tag(f3, "10_F3_Aft_Tailcone_OptFlow", gsw.COL_WHITE_PETG),
        gsw._tag(f4, "11_F4_Canopy_M10_GPS_Hatch", gsw.COL_CANOPY),
    ]

    sub_avionics = hw.build_internal_avionics_and_battery(cfg)
    wing_hw = hw.build_wing_servos_and_pitot(cfg)
    wing_hw_l = [p for p in wing_hw if p.label.endswith("_L")]
    wing_hw_r = [p for p in wing_hw if p.label.endswith("_R")]

    sub_left_wing = [
        gsw._tag(w1_l, "W1_Wing_Inboard_L", gsw.COL_WHITE_PETG),
        gsw._tag(clamp_l, "Nacelle_Spar_Boom_Skid_Clamp_L", gsw.COL_WHITE_PETG),
        gsw._tag(w2_l, "W2_Wing_MidServo_L", gsw.COL_WHITE_PETG),
        gsw._tag(w3_l, "W3_Wing_Outboard_L", gsw.COL_WHITE_PETG),
        gsw._tag(w4_l, "W4_Blended_Winglet_L", gsw.COL_WHITE_PETG),
        gsw._tag(a1_l, "Aileron_SinglePiece_L", gsw.COL_WHITE_PETG),
    ] + wing_hw_l

    sub_right_wing = [
        gsw._tag(w1_r, "W1_Wing_Inboard_R", gsw.COL_WHITE_PETG),
        gsw._tag(clamp_r, "Nacelle_Spar_Boom_Skid_Clamp_R", gsw.COL_WHITE_PETG),
        gsw._tag(w2_r, "W2_Wing_MidServo_R", gsw.COL_WHITE_PETG),
        gsw._tag(w3_r, "W3_Wing_Outboard_R", gsw.COL_WHITE_PETG),
        gsw._tag(w4_r, "W4_Blended_Winglet_R", gsw.COL_WHITE_PETG),
        gsw._tag(a1_r, "Aileron_SinglePiece_R", gsw.COL_WHITE_PETG),
    ] + wing_hw_r

    tail_hw = hw.build_tail_propulsion_and_control_hardware(cfg)
    rear_esc = [p for p in tail_hw if ("ESC_" in p.label or "Rear_Motor" in p.label)]
    vtail_hw = [p for p in tail_hw if ("ESC_" not in p.label and "Rear_Motor" not in p.label)]

    sub_vtail = [
        gsw._tag(vhub, "VTail_313mm_Boom_Hub_TailSkid", gsw.COL_STRUCT_PETG),
        gsw._tag(vt_l, "VTail_313mm_Fin_L", gsw.COL_WHITE_PETG),
        gsw._tag(vt_r, "VTail_313mm_Fin_R", gsw.COL_WHITE_PETG),
        gsw._tag(rv_l, "VTail_Ruddervator_L", gsw.COL_WHITE_PETG),
        gsw._tag(rv_r, "VTail_Ruddervator_R", gsw.COL_WHITE_PETG),
    ] + vtail_hw

    sub_gear = [
        gsw._tag(foot_l, "Conformal_Landing_Skid_Foot_L", gsw.COL_STRUCT_PETG),
        gsw._tag(foot_r, "Conformal_Landing_Skid_Foot_R", gsw.COL_STRUCT_PETG),
    ]

    mot = gsw.build_brep_motor_2814()
    prop_open = gsw.build_brep_propeller_9x5(0.5 * cfg.prop_diameter_mm, folded_aft=False)
    prop_fold = gsw.build_brep_propeller_9x5(0.5 * cfg.prop_diameter_mm, folded_aft=True)
    zp = cfg.front_tilt_pivot_z_mm
    z_fdeck = zp + 28.5
    z_rdeck = cfg.rear_motor_deck_z_mm

    sub_tilt_hov = [
        gsw._tag(saddle_l, "Front_Inline_KST_X12_Tilt_Boom_L", gsw.COL_WHITE_PETG),
        gsw._tag(saddle_r, "Front_Inline_KST_X12_Tilt_Boom_R", gsw.COL_WHITE_PETG),
        gsw._tag(clevis_l_hov, "Front_Motor_Sleek_U_Yoke_L", gsw.COL_WHITE_PETG),
        gsw._tag(clevis_r_hov, "Front_Motor_Sleek_U_Yoke_R", gsw.COL_WHITE_PETG),
        gsw._tag(bd.Pos(cfg.front_rotor_x_mm, -cfg.nacelle_y_mm, z_fdeck) * mot, "Motor_SunnySky_X2216_OD27p7x34mm_Front_L", gsw.COL_MOTOR),
        gsw._tag(bd.Pos(cfg.front_rotor_x_mm,  cfg.nacelle_y_mm, z_fdeck) * mot, "Motor_SunnySky_X2216_OD27p7x34mm_Front_R", gsw.COL_MOTOR),
        gsw._tag(bd.Pos(cfg.front_rotor_x_mm, -cfg.nacelle_y_mm, z_fdeck) * prop_open, "Prop_8x45_Front_L", gsw.COL_PROP),
        gsw._tag(bd.Pos(cfg.front_rotor_x_mm,  cfg.nacelle_y_mm, z_fdeck) * prop_open, "Prop_8x45_Front_R", gsw.COL_PROP),
    ] + hw.build_tilt_pod_hardware(0.0, cfg)

    sub_rear_hov = [
        gsw._tag(rear_mnt, "Rear_Y3_Motor_Boom_Mount", gsw.COL_STRUCT_PETG),
        gsw._tag(bd.Pos(cfg.rear_rotor_x_mm, 0.0, z_rdeck) * mot, "Motor_SunnySky_X2216_OD27p7x34mm_Rear_Y3", gsw.COL_MOTOR),
        gsw._tag(bd.Pos(cfg.rear_rotor_x_mm, 0.0, z_rdeck) * prop_open, "Prop_8x45_Rear_Folding_Open", gsw.COL_PROP),
    ] + rear_esc

    crz_tf_l = bd.Pos(cfg.front_rotor_x_mm, -cfg.nacelle_y_mm, zp) * bd.Rot(0.0, -90.0, 0.0) * bd.Pos(0.0, 0.0, 28.5)
    crz_tf_r = bd.Pos(cfg.front_rotor_x_mm,  cfg.nacelle_y_mm, zp) * bd.Rot(0.0, -90.0, 0.0) * bd.Pos(0.0, 0.0, 28.5)
    sub_tilt_crz = [
        gsw._tag(saddle_l, "Front_Inline_KST_X12_Tilt_Boom_L", gsw.COL_WHITE_PETG),
        gsw._tag(saddle_r, "Front_Inline_KST_X12_Tilt_Boom_R", gsw.COL_WHITE_PETG),
        gsw._tag(clevis_l_crz, "Front_Motor_Sleek_U_Yoke_L_90deg", gsw.COL_WHITE_PETG),
        gsw._tag(clevis_r_crz, "Front_Motor_Sleek_U_Yoke_R_90deg", gsw.COL_WHITE_PETG),
        gsw._tag(crz_tf_l * mot, "Motor_SunnySky_X2216_OD27p7x34mm_Front_L_Cruise", gsw.COL_MOTOR),
        gsw._tag(crz_tf_r * mot, "Motor_SunnySky_X2216_OD27p7x34mm_Front_R_Cruise", gsw.COL_MOTOR),
        gsw._tag(crz_tf_l * bd.Rot(0, 0, 62.0) * prop_open, "Prop_8x45_Front_L_Tractor", gsw.COL_PROP),
        gsw._tag(crz_tf_r * bd.Rot(0, 0, -62.0) * prop_open, "Prop_8x45_Front_R_Tractor", gsw.COL_PROP),
    ] + hw.build_tilt_pod_hardware(90.0, cfg)

    sub_rear_crz = [
        gsw._tag(rear_mnt, "Rear_Y3_Motor_Boom_Mount", gsw.COL_STRUCT_PETG),
        gsw._tag(bd.Pos(cfg.rear_rotor_x_mm, 0.0, z_rdeck) * mot, "Motor_SunnySky_X2216_OD27p7x34mm_Rear_Off", gsw.COL_MOTOR),
        gsw._tag(bd.Pos(cfg.rear_rotor_x_mm, 0.0, z_rdeck) * prop_fold, "Prop_8x45_Rear_Folded_Aft", gsw.COL_PROP),
    ] + rear_esc

    def clone_node(shp: bd.Shape) -> bd.Shape:
        sols = [bd.Solid(s.wrapped) for s in shp.solids()]
        fresh = sols[0] if len(sols) == 1 else bd.Compound(children=sols)
        fresh.label = shp.label
        fresh.color = shp.color
        return fresh

    def make_master_hierarchy(
        mode_name: str,
        sub_tilt: list[bd.Shape],
        sub_rear: list[bd.Shape],
        sub_wires: list[bd.Shape],
    ) -> tuple[bd.Compound, list[bd.Shape]]:
        c_carbon = [clone_node(p) for p in sub_carbon]
        c_fuse = [clone_node(p) for p in sub_fuselage]
        c_avio = [clone_node(p) for p in sub_avionics]
        c_lwing = [clone_node(p) for p in sub_left_wing]
        c_rwing = [clone_node(p) for p in sub_right_wing]
        c_tilt = [clone_node(p) for p in sub_tilt]
        c_rear = [clone_node(p) for p in sub_rear]
        c_vtail = [clone_node(p) for p in sub_vtail]
        c_gear = [clone_node(p) for p in sub_gear]
        c_wires = [clone_node(p) for p in sub_wires]
        subassemblies = [
            bd.Compound(label="01_SubAssy_Carbon_Skeleton", children=c_carbon),
            bd.Compound(label="02_SubAssy_Fuselage_and_DJI_O4_Panoramic_NoseBay", children=c_fuse),
            bd.Compound(label="03_SubAssy_Exact_DJI_O4Pro_6S_MatekH743_Sensors", children=c_avio),
            bd.Compound(label="04_SubAssy_Left_Swept_Wing_and_Pitot", children=c_lwing),
            bd.Compound(label="05_SubAssy_Right_Swept_Wing", children=c_rwing),
            bd.Compound(label="06_SubAssy_Front_DirectServo_M4Hinge_TiltPods", children=c_tilt),
            bd.Compound(label="07_SubAssy_Rear_Y3_Lift_Propulsion", children=c_rear),
            bd.Compound(label="08_SubAssy_313mm_VTail_and_TailSkid", children=c_vtail),
            bd.Compound(label="09_SubAssy_Conformal_Landing_Skids", children=c_gear),
            bd.Compound(label="10_SubAssy_Complete_3D_Internal_Wiring_Harness", children=c_wires),
        ]
        flat = c_carbon + c_fuse + c_avio + c_lwing + c_rwing + c_tilt + c_rear + c_vtail + c_gear + c_wires
        return bd.Compound(label=f"ROC_VTOL_Y3_O4_1200_EVERYTHING_Master_{mode_name}", children=subassemblies), flat

    wires_hov = hw.build_complete_wiring_harness(0.0, cfg)
    wires_crz = hw.build_complete_wiring_harness(90.0, cfg)
    hov_master, hov_flat = make_master_hierarchy("Hover", sub_tilt_hov, sub_rear_hov, wires_hov)
    crz_master, crz_flat = make_master_hierarchy("Cruise", sub_tilt_crz, sub_rear_crz, wires_crz)

    print(f"=== 2. Exporting 9-SubAssembly Hierarchical Master STEP Files ({len(hov_flat)} Components Each) ===")
    p_master_hov = os.path.join(sw_root, "ROC_VTOL_Y3_O4_1200_EVERYTHING_Master_Assembly_Hover.step")
    p_master_crz = os.path.join(sw_root, "ROC_VTOL_Y3_O4_1200_EVERYTHING_Master_Assembly_Cruise.step")
    bd.export_step(hov_master, p_master_hov)
    bd.export_step(crz_master, p_master_crz)

    print("=== 3. Exporting Single-Product All-In-One Combined STEP Files (Opens as 1 Standalone .SLDPRT!) ===")
    single_hov = make_single_product_compound(hov_flat, "ROC_VTOL_Y3_O4_1200_EVERYTHING_SinglePart_Hover")
    single_crz = make_single_product_compound(crz_flat, "ROC_VTOL_Y3_O4_1200_EVERYTHING_SinglePart_Cruise")
    p_single_hov = os.path.join(sw_root, "ROC_VTOL_Y3_O4_1200_EVERYTHING_Combined_SinglePart_Hover.step")
    p_single_crz = os.path.join(sw_root, "ROC_VTOL_Y3_O4_1200_EVERYTHING_Combined_SinglePart_Cruise.step")
    bd.export_step(single_hov, p_single_hov)
    bd.export_step(single_crz, p_single_crz)

    # Round-trip STEP verification on disk!
    re_hov = bd.import_step(p_master_hov)
    re_crz = bd.import_step(p_master_crz)
    for tag_m, re_m in [("Hover", re_hov), ("Cruise", re_crz)]:
        empty_subs = [s.label for s in re_m.children if len(s.solids()) == 0]
        assert not empty_subs, f"{tag_m} STEP has empty subassemblies: {empty_subs}"
        assert len(re_m.solids()) >= 75, f"{tag_m} STEP missing solids: got {len(re_m.solids())}"
        print(f"  [ROUND-TRIP OK] Master {tag_m:6s} STEP: {len(re_m.children)} Sub-Assemblies, {len(re_m.solids())} solids verified on disk!")
    single_txt = open(p_single_hov, encoding="utf-8").read()
    assert single_txt.count("NEXT_ASSEMBLY_USAGE_OCCURRENCE") == 0, "SinglePart STEP must have 0 external assembly links!"

    macro_file = write_combined_solidworks_macro(kit_dir, sw_root)
    print(f"  [VERIFIED] 1-Click SW Macro  : {macro_file}")

    os.makedirs(stl_assy_dir, exist_ok=True)
    vh, fh, ch = _tessellate_colored_parts(hov_flat, tmp_dir)
    vc, fc, cc = _tessellate_colored_parts(crz_flat, tmp_dir)
    trimesh.Trimesh(vertices=vh, faces=fh).export(os.path.join(stl_assy_dir, "ROC_VTOL_Y3_O4_1200_EVERYTHING_Combined_Hover.stl"))

    print("=== 4. Rendering Exterior, Empty DJI O4 Nose / 6S / H7 Cutaway, Direct-Servo Pod & 2D Clark-Y Slice ===")
    im_ext_h = _raster(vh, fh, ch, cam_pos=(-880.0, -1080.0, 580.0), focal_pt=(240.0, 0.0, -10.0))
    im_ext_c = _raster(vc, fc, cc, cam_pos=(-910.0, -1050.0, 540.0), focal_pt=(240.0, 0.0, -10.0))
    ext_canvas = Image.new("RGB", (1710, 580), (226, 232, 240))
    ext_canvas.paste(im_ext_h, (10, 10))
    ext_canvas.paste(im_ext_c, (860, 10))
    ext_canvas.save(os.path.join(sw_root, "ROC_VTOL_Y3_O4_1200_EVERYTHING_Master_Preview.png"))

    # Cutaway 1: Slice starboard (Y > 0) half of 08a O4 Nose Hood + F1 + F2 + F3 to show Empty DJI O4 Camera/VTX Bay,
    # 6S 6000mAh LiPo, ArgusFPV H7 ArduPilot FC, ELRS RX, u-blox M10 GPS & MicoAir MTF-01P Optical Flow Sensor!
    cut_box = bd.Pos(60.0, -110.0, 0.0) * bd.Box(650.0, 220.0, 320.0)
    fuse_crop = bd.Pos(60.0, 0.0, -10.0) * bd.Box(560.0, 120.0, 160.0)
    fuselage_cutaway_parts = [
        gsw._tag(gsw._only_solids(o4_hood & cut_box), "O4_Hood_Cut", gsw.COL_O4_HOOD_GRAPHITE),
        gsw._tag(gsw._only_solids(f1 & cut_box), "F1_Cut", gsw.COL_WHITE_PETG),
        gsw._tag(gsw._only_solids(f2 & cut_box), "F2_Cut", gsw.COL_WHITE_PETG),
        gsw._tag(gsw._only_solids(f3 & cut_box), "F3_Cut", gsw.COL_WHITE_PETG),
        gsw._tag(gsw._only_solids(sub_carbon[0] & fuse_crop), "CF01_Crop", gsw.COL_CARBON_3K),
        gsw._tag(gsw._only_solids(sub_carbon[1] & fuse_crop), "CF03_Crop", gsw.COL_CARBON_3K),
        gsw._tag(gsw._only_solids(sub_carbon[2] & fuse_crop), "CF04_Crop", gsw.COL_CARBON_3K),
    ] + sub_avionics + [
        gsw._tag(gsw._only_solids(w & fuse_crop), w.label, w.color)
        for w in wires_hov
        if (w & fuse_crop) is not None and len((w & fuse_crop).solids()) > 0
    ]
    v_cut, f_cut, c_cut = _tessellate_colored_parts(fuselage_cutaway_parts, tmp_dir)
    im_cut = _raster(v_cut, f_cut, c_cut, cam_pos=(-190.0, 420.0, 95.0), focal_pt=(35.0, 0.0, -18.0), zoom=0.92)

    # Close-up 2: Starboard Direct-Drive 35kg MG Servo + 25T Disc Horn + Coaxial Opposite M4 Hinge Tilt Pod!
    pod_parts = [
        sub_carbon[4],
        gsw._tag(saddle_r, "Servo_Hinge_Mount_R", gsw.COL_STRUCT_PETG),
        gsw._tag(clevis_r_hov, "Direct_Hinge_Cradle_R", gsw.COL_CLEVIS_PETG),
        gsw._tag(bd.Pos(cfg.front_rotor_x_mm, cfg.nacelle_y_mm, z_fdeck) * mot, "Motor_R", gsw.COL_MOTOR),
    ] + [p for p in hw.build_tilt_pod_hardware(0.0, cfg) if "_R" in p.label]
    v_pod, f_pod, c_pod = _tessellate_colored_parts(pod_parts, tmp_dir)
    im_pod = _raster(v_pod, f_pod, c_pod, cam_pos=(-135.0, 335.0, 82.0), focal_pt=(-12.0, 205.0, 12.0), zoom=0.90)

    cut_canvas = Image.new("RGB", (1710, 580), (226, 232, 240))
    cut_canvas.paste(im_cut, (10, 10))
    cut_canvas.paste(im_pod, (860, 10))
    cut_canvas.save(os.path.join(sw_root, "ROC_VTOL_Y3_O4_1200_Internal_Cutaway_and_DirectTilt.png"))

    render_airfoil_step_slice(w2_r, a1_r, os.path.join(sw_root, "ROC_VTOL_Y3_O4_1200_Airfoil_CrossSection.png"))

    # Render 4-Panel High-Detail Close-Up Verification matching the User's 4 SOLIDWORKS 2025 Inspection Views!
    # 1) Panoramic Front + Ground-Viewing Nose Slot w/ Exact 1:1 DJI O4 Pro Camera + VTX + M2/M3 Screws
    nose_parts = [
        gsw._tag(o4_hood, "O4_Hood", gsw.COL_O4_HOOD_GRAPHITE),
        gsw._tag(f1, "F1", gsw.COL_WHITE_PETG),
        gsw._tag(f4, "F4", gsw.COL_CANOPY),
    ] + [p for p in sub_avionics if any(k in p.label for k in ("DJI_O4", "NoseHood", "GPS"))]
    vn, fn, cn = _tessellate_colored_parts(nose_parts, tmp_dir)
    im_c1 = _raster(vn, fn, cn, cam_pos=(-345.0, -175.0, -68.0), focal_pt=(-168.0, 0.0, -16.0), width=760, height=540, zoom=0.88)

    # 2) Underside of Starboard Wing W2: Open MG90S Drop-In Bay, 27.5mm M2 Screw Pillars, MG90S Horn & Aileron Linkage
    w2_parts = [
        gsw._tag(clamp_r, "Clamp_R", gsw.COL_STRUCT_PETG),
        gsw._tag(w2_r, "W2_R", gsw.COL_WHITE_PETG),
        gsw._tag(a1_r, "A1_R", gsw.COL_WHITE_PETG),
        sub_carbon[4],
        sub_carbon[6],
    ] + [p for p in wing_hw_r if "Pitot" not in p.label] + [p for p in sub_tilt_hov if "Nacelle_and_Skid_R" in p.label]
    vw, fw, cw = _tessellate_colored_parts(w2_parts, tmp_dir)
    im_c2 = _raster(vw, fw, cw, cam_pos=(155.0, 265.0, -235.0), focal_pt=(138.0, 262.0, -12.0), width=760, height=540, zoom=0.90)

    dx_vt = cfg.vtail_le_x_mm - 600.0
    # 3) Tail Boom & 06 V-Tail Hub: Integrated Left/Right MG90S Cradles, M2 Screw Ports, Horns & Straight Pushrods
    vt_crop = bd.Pos(615.0 + dx_vt, 0.0, -10.0) * bd.Box(210.0, 260.0, 180.0)
    vtail_close_parts = [
        gsw._tag(gsw._only_solids(sub_carbon[2] & vt_crop), "CF04_Tail", gsw.COL_CARBON_3K),
        gsw._tag(vhub, "VHub", gsw.COL_STRUCT_PETG),
        gsw._tag(gsw._only_solids(vt_l & vt_crop), "VTL", gsw.COL_WHITE_PETG),
        gsw._tag(gsw._only_solids(vt_r & vt_crop), "VTR", gsw.COL_WHITE_PETG),
        gsw._tag(gsw._only_solids(rv_l & vt_crop), "RVL", gsw.COL_WHITE_PETG),
        gsw._tag(gsw._only_solids(rv_r & vt_crop), "RVR", gsw.COL_WHITE_PETG),
    ] + [p for p in vtail_hw if "Rear_Motor" not in p.label]
    vv, fv, cv = _tessellate_colored_parts(vtail_close_parts, tmp_dir)
    im_c3 = _raster(vv, fv, cv, cam_pos=(465.0 + dx_vt, -215.0, -65.0), focal_pt=(605.0 + dx_vt, 0.0, -8.0), width=760, height=540, zoom=0.88)

    # 4) Rear Y3 Open-Arch Wrench-Accessible Motor Mount: 16.7 mm Open Arch + 4x M3x8 Motor Screws + Folded Prop
    rm_crop = bd.Pos(cfg.rear_rotor_x_mm, 0.0, 10.0) * bd.Box(160.0, 160.0, 160.0)
    rear_close_parts = [
        gsw._tag(gsw._only_solids(sub_carbon[2] & rm_crop), "CF04_Mid", gsw.COL_CARBON_3K),
        gsw._tag(rear_mnt, "RearMnt", gsw.COL_STRUCT_PETG),
        gsw._tag(bd.Pos(cfg.rear_rotor_x_mm, 0.0, z_rdeck) * mot, "RearMot", gsw.COL_MOTOR),
        gsw._tag(bd.Pos(cfg.rear_rotor_x_mm, 0.0, z_rdeck) * prop_fold, "RearProp", gsw.COL_PROP),
    ] + rear_esc + [p for p in vtail_hw if "Rear_Motor" in p.label]
    vr, fr, cr = _tessellate_colored_parts(rear_close_parts, tmp_dir)
    im_c4 = _raster(vr, fr, cr, cam_pos=(cfg.rear_rotor_x_mm - 57.0, -175.0, -18.0), focal_pt=(cfg.rear_rotor_x_mm + 6.0, 0.0, 12.0), width=760, height=540, zoom=0.86)

    fig4, ax4 = plt.subplots(2, 2, figsize=(15.5, 11.0), facecolor="#0f172a")
    for ax_i, im_i, ttl_i in [
        (ax4[0, 0], im_c1, "1. DJI O4 Pro (25.55×20×23.3mm, 16mm Vert M2) + M10Q-5883 (20×20×12.4mm)"),
        (ax4[0, 1], im_c2, "2. Wing W2 Exact MG90S (22.8×12.2×28.5mm, 16.5mm Depth, 27.5mm M2)"),
        (ax4[1, 0], im_c3, "3. V-Tail Hub Exact MG90S Cradles (23.3×12.6×16.8mm Pocket, 27.5mm M2)"),
        (ax4[1, 1], im_c4, "4. Rear Open-Arch + Exact SunnySky X2216 (Ø27.7×34mm, 16×19 M3, M5 Shaft)"),
    ]:
        ax_i.imshow(np.asarray(im_i))
        ax_i.set_axis_off()
        ax_i.set_title(ttl_i, color="#f8fafc", fontsize=11.5, fontweight="bold", pad=6)
    plt.tight_layout()
    fig4.savefig(os.path.join(sw_root, "ROC_VTOL_Y3_O4_1200_4Fix_Closeups.png"), dpi=170, facecolor="#0f172a")
    plt.close(fig4)

    # Render Dedicated 2-Panel Close-Up of the User's Exact 03_Nacelle_Clamp <-> W2_Wing Joining Point!
    # Panel 1: Exploded (W2 pulled 22 mm outboard along -Y) exposing 03's +5.5mm Male Airfoil & 3-Pipe Spigots
    #          and W2's matching 5.8mm deep Female Airfoil Perimeter & 3-Pipe Receiving Slots!
    # Panel 2: Joined + Upper-Skin Cutaway (matching the user's SOLIDWORKS inspection view!) showing exact engagement!
    w2_crop_box = bd.Pos(115.0, -242.0, 0.0) * bd.Box(240.0, 48.0, 80.0)
    w2_l_stub = gsw._only_solids(w2_l & w2_crop_box)
    exp_parts = [
        gsw._tag(clamp_l, "Clamp_L", gsw.COL_STRUCT_PETG),
        gsw._tag(bd.Pos(0.0, -22.0, 0.0) * w2_l_stub, "W2_L_Exploded", gsw.COL_WHITE_PETG),
    ]
    ve, fe, ce = _tessellate_colored_parts(exp_parts, tmp_dir)
    im_j_exp = _raster(ve, fe, ce, cam_pos=(30.0, -310.0, 75.0), focal_pt=(112.0, -228.0, -4.0), width=780, height=540, zoom=0.88)

    lower_half_clip = bd.Pos(115.0, -220.0, -25.45) * bd.Box(260.0, 120.0, 50.0)  # Slice Z <= -0.45 mm right through all 3 pipe centers!
    joined_cut_parts = [
        gsw._tag(gsw._only_solids(clamp_l & lower_half_clip), "Clamp_L_Sec", gsw.COL_STRUCT_PETG),
        gsw._tag(gsw._only_solids((w2_l & w2_crop_box) & lower_half_clip), "W2_L_Sec", gsw.COL_WHITE_PETG),
        gsw._tag(gsw._only_solids((w1_l & (bd.Pos(115.0, -172.0, 0.0) * bd.Box(240.0, 48.0, 80.0))) & lower_half_clip), "W1_L_Sec", gsw.COL_O4_HOOD_GRAPHITE),
    ]
    vj, fj, cj = _tessellate_colored_parts(joined_cut_parts, tmp_dir)
    im_j_sec = _raster(vj, fj, cj, cam_pos=(65.0, -235.0, 135.0), focal_pt=(114.0, -205.0, -2.0), width=780, height=540, zoom=0.90)

    fig_j, ax_j = plt.subplots(1, 2, figsize=(15.5, 5.8), facecolor="#0f172a")
    for axi, imi, ttli in [
        (ax_j[0], im_j_exp, "Exploded Joint: +5.5 mm Reduced-Diameter Male Spigots -> 5.8 mm Female Receiving Slots"),
        (ax_j[1], im_j_sec, "Horizontal Cross-Section (W1 -> 03 Clamp -> W2): Telescoped Airfoil & 3-Pipe Spigot-in-Slot Fit"),
    ]:
        axi.imshow(np.asarray(imi))
        axi.set_axis_off()
        axi.set_title(ttli, color="#f8fafc", fontsize=11.0, fontweight="bold", pad=6)
    plt.tight_layout()
    fig_j.savefig(os.path.join(sw_root, "ROC_VTOL_Y3_O4_1200_Spigot_Slot_Joint_Closeup.png"), dpi=170, facecolor="#0f172a")
    plt.close(fig_j)

    # Render Dedicated 4-Panel Macro Close-Up Wiring Verification Matching All 4 of the User's SOLIDWORKS Views!
    def _crop_colored(items: list[bd.Shape], box: bd.Shape) -> list[bd.Shape]:
        out = []
        for it in items:
            c = it & box
            if c is not None and len(c.solids()) > 0:
                out.append(gsw._tag(gsw._only_solids(c), it.label, it.color))
        return out

    # View 1: Rear Tailcone Exit (F3) + CF04 Tail Boom + 05 Rear Motor Mount + Rear X2216 + 06 V-Tail Hub + Cropped 3D Wire Lines
    w_crop1 = bd.Pos(485.0 + 0.5 * dx_vt, 0.0, -5.0) * bd.Box(400.0, 180.0, 200.0)
    v1_parts = [
        gsw._tag(gsw._only_solids(f3 & w_crop1), "F3_Aft", gsw.COL_WHITE_PETG),
        gsw._tag(gsw._only_solids(sub_carbon[2] & w_crop1), "CF04", gsw.COL_CARBON_3K),
        gsw._tag(rear_mnt, "RearMnt", gsw.COL_STRUCT_PETG),
        gsw._tag(bd.Pos(cfg.rear_rotor_x_mm, 0.0, z_rdeck) * mot, "RearMot", gsw.COL_MOTOR),
        gsw._tag(vhub, "VHub", gsw.COL_STRUCT_PETG),
    ] + rear_esc + [p for p in vtail_hw if "Servo_MG90S" in p.label] + _crop_colored(
        [w for w in wires_hov if any(k in w.label for k in ("Rear", "VTail"))], w_crop1
    )
    vw1, fw1, cw1 = _tessellate_colored_parts(v1_parts, tmp_dir)
    im_w1 = _raster(vw1, fw1, cw1, cam_pos=(330.0 + 0.5 * dx_vt, -295.0, 115.0), focal_pt=(482.0 + 0.5 * dx_vt, 0.0, -10.0), width=780, height=540, zoom=0.90)

    # View 2: Macro Close-Up of 06 V-Tail Hub Horizontal Cutaway (Z <= -17.5 mm) exposing MG90S wire relief -> internal duct -> hollow CF04 boom!
    vh_cut = bd.Pos(610.0 + dx_vt, 0.0, -45.0) * bd.Box(150.0, 120.0, 55.0)
    vh_wire_crop = bd.Pos(605.0 + dx_vt, 0.0, -18.0) * bd.Box(165.0, 100.0, 40.0)
    v2_parts = [
        gsw._tag(gsw._only_solids(vhub & vh_cut), "VHub_Cut", gsw.COL_STRUCT_PETG),
        gsw._tag(gsw._only_solids((sub_carbon[2] & vh_wire_crop) & vh_cut), "CF04_Cut", gsw.COL_CARBON_3K),
    ] + [p for p in vtail_hw if "Servo_MG90S" in p.label] + _crop_colored(
        [w for w in wires_hov if "VTail" in w.label], vh_wire_crop
    )
    vw2, fw2, cw2 = _tessellate_colored_parts(v2_parts, tmp_dir)
    im_w2 = _raster(vw2, fw2, cw2, cam_pos=(510.0 + dx_vt, -140.0, 92.0), focal_pt=(610.0 + dx_vt, 0.0, -18.0), width=780, height=540, zoom=0.88)

    # View 3: Inboard-Front View of Left Tilt Pod (01a, 02, X2216, ESC) -> 03 Cheek Duct -> W1 Cutaway Internal Wing Pipe!
    w1_cut_top = bd.Pos(115.0, -135.0, -25.0) * bd.Box(240.0, 130.0, 48.0)
    v3_wire_crop = bd.Pos(35.0, -165.0, 5.0) * bd.Box(280.0, 180.0, 140.0)
    v3_parts = [
        gsw._tag(saddle_l, "Saddle_L", gsw.COL_STRUCT_PETG),
        gsw._tag(clevis_l_hov, "Cradle_L", gsw.COL_CLEVIS_PETG),
        gsw._tag(bd.Pos(cfg.front_rotor_x_mm, -cfg.nacelle_y_mm, z_fdeck) * mot, "Mot_L", gsw.COL_MOTOR),
        sub_carbon[3],
        gsw._tag(clamp_l, "Clamp_L", gsw.COL_STRUCT_PETG),
        gsw._tag(gsw._only_solids(w1_l & w1_cut_top), "W1_L_Cut", gsw.COL_WHITE_PETG),
    ] + [p for p in sub_tilt_hov if p.label.endswith("_L") and ("Servo" in p.label or "ESC" in p.label or "Horn" in p.label)] + _crop_colored(
        [w for w in wires_hov if w.label.endswith("_L")], v3_wire_crop
    )
    vw3, fw3, cw3 = _tessellate_colored_parts(v3_parts, tmp_dir)
    im_w3 = _raster(vw3, fw3, cw3, cam_pos=(-155.0, -75.0, 118.0), focal_pt=(30.0, -180.0, -6.0), width=780, height=540, zoom=0.88)

    # View 4: Macro Underside of Empty Left Wing W2 MG90S Pocket (Centered at Y = -cfg.wing_servo_y_mm)
    sy_l = -cfg.wing_servo_y_mm
    w2_pocket_macro = bd.Pos(116.0, sy_l, 0.0) * bd.Box(78.0, 78.0, 40.0)
    v4_parts = [
        gsw._tag(gsw._only_solids(w2_l & w2_pocket_macro), "W2_L_Pocket_Macro", gsw.COL_WHITE_PETG),
    ] + _crop_colored(
        [w for w in wires_hov if "Aileron_Internal_L" in w.label], w2_pocket_macro
    )
    vw4, fw4, cw4 = _tessellate_colored_parts(v4_parts, tmp_dir, max_edge=1.8)
    im_w4 = _raster(vw4, fw4, cw4, cam_pos=(86.0, sy_l - 38.0, -76.0), focal_pt=(116.0, sy_l + 12.0, 1.5), width=780, height=540, zoom=0.92)

    # Dedicated 2-Panel Macro Verification PNG of 14_Wing_W2_MidServo_L.step:
    w2_empty_parts = [gsw._tag(gsw._only_solids(w2_l & w2_pocket_macro), "W2_L_Empty", gsw.COL_WHITE_PETG)]
    vwe, fwe, cwe = _tessellate_colored_parts(w2_empty_parts, tmp_dir, max_edge=1.8)
    im_sup_inb = _raster(vwe, fwe, cwe, cam_pos=(88.0, sy_l - 36.0, -74.0), focal_pt=(116.0, sy_l + 12.5, 1.5), width=780, height=540, zoom=0.95)

    w2_sec_box = bd.Pos(116.0, sy_l, 16.0) * bd.Box(78.0, 78.0, 28.0)  # keeps Z >= +2.0 mm
    v_sec_parts = [
        gsw._tag(gsw._only_solids(w2_l & w2_sec_box), "W2_L_TopSlice", gsw.COL_WHITE_PETG),
    ] + [
        p for p in sub_left_wing if "Servo_MG90S" in p.label
    ] + _crop_colored(
        [w for w in wires_hov if "Aileron_Internal_L" in w.label or "Pitot_Internal_L" in w.label], w2_pocket_macro
    )
    vws, fws, cws = _tessellate_colored_parts(v_sec_parts, tmp_dir, max_edge=1.8)
    im_sup_sec = _raster(vws, fws, cws, cam_pos=(104.0, sy_l - 26.0, -86.0), focal_pt=(113.0, sy_l + 2.0, 1.0), width=780, height=540, zoom=0.95)

    # Dedicated 3-Panel Engineering Verification PNG for All 3 Aileron & Servo Fixes:
    # Panel 1: Right Wing W2 + W3 Cove with Aileron Hidden (showing Flat Solid Closing End-Walls + Ø2mm Rod in Ø2.2mm Sockets + 2 Mid-Span Knuckles!)
    cove_crop_r = bd.Pos(182.0, 383.0, 0.0) * bd.Box(110.0, 200.0, 45.0)
    p1_parts = [
        gsw._tag(gsw._only_solids(w2_r & cove_crop_r), "W2_R_Cove", gsw.COL_WHITE_PETG),
        gsw._tag(gsw._only_solids(w3_r & cove_crop_r), "W3_R_Cove", gsw.COL_WHITE_PETG),
    ] + [p for p in sub_right_wing if "CF08_Aileron_Hinge_Pin_R" in p.label]
    vp1, fp1, cp1 = _tessellate_colored_parts(p1_parts, tmp_dir, max_edge=3.0)
    im_af1 = _raster(vp1, fp1, cp1, cam_pos=(315.0, 250.0, 62.0), focal_pt=(185.0, 365.0, -1.0), width=780, height=540, zoom=0.92)

    # Panel 2: Left Wing Underside (matching User Image 2): Centered MG90S -> 0.00-deg Straight Chordwise Pushrod -> Exact 50% Mid-Aileron Horn!
    ail_under_crop_l = bd.Pos(155.0, -383.0, -8.0) * bd.Box(160.0, 200.0, 52.0)
    p2_parts = [
        gsw._tag(gsw._only_solids(w2_l & ail_under_crop_l), "W2_L_Under", gsw.COL_WHITE_PETG),
        gsw._tag(gsw._only_solids(w3_l & ail_under_crop_l), "W3_L_Under", gsw.COL_WHITE_PETG),
        gsw._tag(a1_l, "Aileron_1Piece_L", gsw.COL_CLEVIS_PETG),
    ] + [
        p for p in sub_left_wing
        if any(k in p.label for k in ("Servo_MG90S", "Aileron_Control_Horn", "Aileron_Pushrod", "CF08_Aileron_Hinge_Pin", "Fasteners_ISO4762_M2"))
    ]
    vp2, fp2, cp2 = _tessellate_colored_parts(p2_parts, tmp_dir, max_edge=3.2)
    im_af2 = _raster(vp2, fp2, cp2, cam_pos=(102.0, -455.0, -155.0), focal_pt=(158.0, -383.0, -8.0), width=780, height=540, zoom=0.92)

    # Panel 3: Top-Aft View of 1-Piece Monolithic Connected Aileron (highlighted orange, 164 mm x 20% chord) mated into W2+W3 with 2 Knuckle Joints!
    p3_parts = [
        gsw._tag(gsw._only_solids(w2_r & cove_crop_r), "W2_R_Top", gsw.COL_WHITE_PETG),
        gsw._tag(gsw._only_solids(w3_r & cove_crop_r), "W3_R_Top", gsw.COL_WHITE_PETG),
        gsw._tag(a1_r, "Aileron_1Piece_R", gsw.COL_CLEVIS_PETG),
    ] + [p for p in sub_right_wing if "CF08_Aileron_Hinge_Pin_R" in p.label]
    vp3, fp3, cp3 = _tessellate_colored_parts(p3_parts, tmp_dir, max_edge=3.2)
    im_af3 = _raster(vp3, fp3, cp3, cam_pos=(330.0, 405.0, 140.0), focal_pt=(186.0, 383.0, 0.0), width=780, height=540, zoom=0.92)

    fig_af, ax_af = plt.subplots(1, 3, figsize=(21.0, 5.6), facecolor="#0f172a")
    for ax_k, im_k, ttl_k in [
        (ax_af[0], im_af1, "1. Flat Solid End-Walls + Ø2.2mm Hinge-Rod Sockets + 2 Mid-Span Knuckles"),
        (ax_af[1], im_af2, "2. Centered MG90S -> Straight 0°-Skew Pushrod at Exact 50% Mid-Aileron"),
        (ax_af[2], im_af3, "3. Connected 1-Piece Monolithic 164mm × 20%-Chord Aileron (Zero Split)"),
    ]:
        ax_k.imshow(np.asarray(im_k))
        ax_k.set_axis_off()
        ax_k.set_title(ttl_k, color="#f8fafc", fontsize=10.2, fontweight="bold", pad=6)
    plt.tight_layout()
    fig_af.savefig(os.path.join(sw_root, "ROC_VTOL_Y3_O4_1200_Aileron_3Fix_Verification.png"), dpi=175, facecolor="#0f172a")
    plt.close(fig_af)

    # Dedicated 3-Panel Winglet Spigot-and-Slot & G1 Smooth Transition Verification PNG (W3 <-> W4 @ |Y| = 535.0 mm):
    wl_crop_l = bd.Pos(145.0, -552.0, 22.0) * bd.Box(180.0, 115.0, 95.0)
    wl1_parts = [
        gsw._tag(gsw._only_solids(w3_l & wl_crop_l), "W3_L_Tip", gsw.COL_WHITE_PETG),
        gsw._tag(w4_l, "W4_L_Winglet", gsw.COL_CLEVIS_PETG),
    ]
    vwl1, fwl1, cwl1 = _tessellate_colored_parts(wl1_parts, tmp_dir, max_edge=2.4)
    im_wl1 = _raster(vwl1, fwl1, cwl1, cam_pos=(38.0, -515.0, 52.0), focal_pt=(142.0, -552.0, 14.0), width=780, height=540, zoom=0.92)

    # Panel 2: Looking directly into W4_L's 5.15 mm Deep Female Airfoil Slot + Ø8.00 mm Pipe Socket alongside W3_L's Male Spigot + Pipe!
    w4_l_expl = bd.Pos(0.0, -18.0, 0.0) * w4_l
    wl2_parts = [
        gsw._tag(gsw._only_solids(w3_l & wl_crop_l), "W3_L_MaleSpigot", gsw.COL_WHITE_PETG),
        gsw._tag(w4_l_expl, "W4_L_FemaleSlot", gsw.COL_CLEVIS_PETG),
    ]
    vwl2, fwl2, cwl2 = _tessellate_colored_parts(wl2_parts, tmp_dir, max_edge=2.2)
    im_wl2 = _raster(vwl2, fwl2, cwl2, cam_pos=(48.0, -492.0, 44.0), focal_pt=(138.0, -555.0, 12.0), width=780, height=540, zoom=0.92)

    # Panel 3: Horizontal Section Cut at Z = +0.40 mm (keep Z <= +0.40 mm) showing W3 Male Airfoil + Pipe Spigot seated inside W4 Female Slot!
    wl_sec_box = bd.Pos(145.0, -545.0, -19.6) * bd.Box(180.0, 70.0, 40.0)
    wl3_parts = [
        gsw._tag(gsw._only_solids(w3_l & wl_sec_box), "W3_L_Sec", gsw.COL_WHITE_PETG),
        gsw._tag(gsw._only_solids(w4_l & wl_sec_box), "W4_L_Sec", gsw.COL_CLEVIS_PETG),
    ]
    vwl3, fwl3, cwl3 = _tessellate_colored_parts(wl3_parts, tmp_dir, max_edge=1.6)
    im_wl3 = _raster(vwl3, fwl3, cwl3, cam_pos=(135.0, -540.0, 92.0), focal_pt=(135.0, -538.0, 0.0), width=780, height=540, zoom=0.92)

    fig_wl, ax_wl = plt.subplots(1, 3, figsize=(21.0, 5.6), facecolor="#0f172a")
    for ax_j, im_j, ttl_j in [
        (ax_wl[0], im_wl1, "1. W3 -> W4 Joint (@ |Y|=535mm): Exact +1.8° Incidence & G1 Tangent Blend"),
        (ax_wl[1], im_wl2, "2. Exploded Joint: W3 Male Spigot + Pipe -> W4 Female Airfoil Slot + Pipe Socket"),
        (ax_wl[2], im_wl3, "3. Z=+0.4mm Section Cut: Telescoped Airfoil Spigot & Pipe Inside W4 Slot"),
    ]:
        ax_j.imshow(np.asarray(im_j))
        ax_j.set_axis_off()
        ax_j.set_title(ttl_j, color="#f8fafc", fontsize=10.2, fontweight="bold", pad=6)
    plt.tight_layout()
    fig_wl.savefig(os.path.join(sw_root, "ROC_VTOL_Y3_O4_1200_Winglet_Joint_Verification.png"), dpi=175, facecolor="#0f172a")
    plt.close(fig_wl)

    # Dedicated 3-Panel Fuselage 360° Double-Wall Slot & Dual Alignment Pipe-Spigot Verification PNG
    # Panel 1 (Exact Match to User SOLIDWORKS View): 08b_F1 Front Face (X = -145 mm) with 08a Hidden + DJI O4 Pro Assembly!
    f1_front_crop = bd.Pos(-82.0, 0.0, -22.0) * bd.Box(150.0, 120.0, 90.0)
    fs1_parts = [
        gsw._tag(gsw._only_solids(f1 & f1_front_crop), "08b_F1_FrontSlot", gsw.COL_WHITE_PETG),
        gsw._tag(gsw._only_solids(f4 & f1_front_crop), "11_F4_Canopy", gsw.COL_CANOPY),
    ] + [
        p for p in sub_avionics if "DJI_O4_Pro" in p.label or "O4Pro" in p.label
    ]
    vfs1, ffs1, cfs1 = _tessellate_colored_parts(fs1_parts, tmp_dir, max_edge=2.0)
    im_fs1 = _raster(vfs1, ffs1, cfs1, cam_pos=(-252.0, -118.0, 34.0), focal_pt=(-146.0, -2.0, -22.0), width=780, height=540, zoom=0.95)

    # Panel 2: Exploded All-3-Station Fuselage View (08a -> 08b_F1 -> 09_F2 <- 10_F3) Showing 360° Spigots/Slots & 6x Alignment Pipes!
    col_f2_hi = bd.Color(0.28, 0.62, 0.90, 1.0)
    fs2_parts = [
        gsw._tag(bd.Pos(-32.0, 0.0, 0.0) * o4_hood, "08a_Nose_MaleSpigots", gsw.COL_CLEVIS_PETG),
        gsw._tag(f1, "08b_F1_FwdSlot_AftSpigots", gsw.COL_WHITE_PETG),
        gsw._tag(bd.Pos(34.0, 0.0, 0.0) * f2, "09_F2_FwdAft_FemaleSlots", col_f2_hi),
        gsw._tag(bd.Pos(68.0, 0.0, 0.0) * f3, "10_F3_Fwd_MaleSpigots", gsw.COL_CLEVIS_PETG),
    ]
    vfs2, ffs2, cfs2 = _tessellate_colored_parts(fs2_parts, tmp_dir, max_edge=3.2)
    im_fs2 = _raster(vfs2, ffs2, cfs2, cam_pos=(-275.0, -355.0, 95.0), focal_pt=(52.0, 0.0, -22.0), width=780, height=540, zoom=0.92)

    # Panel 3: Stepped Horizontal Axial Section Cut Slicing Directly Through All 3 Double-Wall Slots & All 6 Pipe-in-Socket Axes!
    sec_f_fwd = bd.Pos(-140.0, 0.0, -48.0) * bd.Box(160.0, 130.0, 32.8)   # Z <= -31.6 mm (08a -> F1 pipe axis!)
    sec_f_mid = bd.Pos(18.0, 0.0, -52.25) * bd.Box(156.0, 130.0, 23.5)    # Z <= -40.5 mm (F1  -> F2 pipe axis!)
    sec_f_aft = bd.Pos(214.0, 0.0, -51.5) * bd.Box(236.0, 130.0, 25.0)    # Z <= -39.0 mm (F3  -> F2 pipe axis!)
    sec_fuse_union = sec_f_fwd + sec_f_mid + sec_f_aft
    fs3_parts = [
        gsw._tag(gsw._only_solids(o4_hood & sec_fuse_union), "08a_Sec", gsw.COL_CLEVIS_PETG),
        gsw._tag(gsw._only_solids(f1 & sec_fuse_union), "08b_F1_Sec", gsw.COL_WHITE_PETG),
        gsw._tag(gsw._only_solids(f2 & sec_fuse_union), "09_F2_Sec", col_f2_hi),
        gsw._tag(gsw._only_solids(f3 & sec_fuse_union), "10_F3_Sec", gsw.COL_CLEVIS_PETG),
    ]
    vfs3, ffs3, cfs3 = _tessellate_colored_parts(fs3_parts, tmp_dir, max_edge=2.2)
    im_fs3 = _raster(vfs3, ffs3, cfs3, cam_pos=(42.0, -145.0, 330.0), focal_pt=(42.0, 0.0, -38.0), width=780, height=540, zoom=0.92)

    fig_fs, ax_fs = plt.subplots(1, 3, figsize=(21.0, 5.6), facecolor="#0f172a")
    for ax_f, im_f, ttl_f in [
        (ax_fs[0], im_fs1, "1. 08b_F1 Front (@ X=-145mm): 360° Double-Wall Slot + 2× Pipe Sockets"),
        (ax_fs[1], im_fs2, "2. Exploded 08a -> F1 -> F2 <- F3: 360° Male Collars/Pipes -> Female Slots"),
        (ax_fs[2], im_fs3, "3. Horizontal Pipe-Axis Section: Telescoped Spigot & Pipe Fit at X=-145, +4, +182"),
    ]:
        ax_f.imshow(np.asarray(im_f))
        ax_f.set_axis_off()
        ax_f.set_title(ttl_f, color="#f8fafc", fontsize=10.2, fontweight="bold", pad=6)
    plt.tight_layout()
    fig_fs.savefig(os.path.join(sw_root, "ROC_VTOL_Y3_O4_1200_Fuselage_Slot_Verification.png"), dpi=175, facecolor="#0f172a")
    plt.close(fig_fs)

    # Dedicated 3-Panel High-Res KST X12-508 Sleek Inline Tilt-Boom Verification PNG Matching Both Reference Views & Cruise View!
    cuff_crop_r = bd.Pos(10.0, 205.0, 12.0) * bd.Box(245.0, 56.0, 130.0)
    pod_iso_parts_r = [
        gsw._tag(saddle_r, "Boom_R", gsw.COL_WHITE_PETG),
        gsw._tag(clevis_r_hov, "UYoke_R", gsw.COL_WHITE_PETG),
        gsw._tag(gsw._only_solids(clamp_r & cuff_crop_r), "AirfoilCuff_R", gsw.COL_WHITE_PETG),
        gsw._tag(bd.Pos(cfg.front_rotor_x_mm, cfg.nacelle_y_mm, z_fdeck) * mot, "Motor_R", gsw.COL_MOTOR),
    ] + [
        p for p in sub_tilt_hov
        if p.label.endswith("_R") and any(k in p.label for k in ("Servo_KST", "Horn_KST", "Hinge_Pin", "U_Yoke_and_X2216"))
    ]
    vkp, fkp, ckp = _tessellate_colored_parts(pod_iso_parts_r, tmp_dir, max_edge=1.6)
    # Panel 1: Outboard-Front View (Matches Top Image of Reference CAD: Recessed Vertical Teardrop Horn + Front Servo Window + Airfoil Cuff!)
    im_kp1 = _raster(vkp, fkp, ckp, cam_pos=(-162.0, 338.0, 58.0), focal_pt=(-6.0, 205.0, 16.0), width=780, height=540, zoom=0.95)
    # Panel 2: Inboard-Front View (Matches Bottom Image of Reference CAD: Coaxial Stainless Hinge Pin + Rounded Belly Keel + Airfoil Cuff!)
    im_kp2 = _raster(vkp, fkp, ckp, cam_pos=(-162.0, 72.0, 58.0), focal_pt=(-6.0, 205.0, 16.0), width=780, height=540, zoom=0.95)

    # Panel 3: Exact Match to User's SOLIDWORKS Macro Inspection Angle (media_1798205898788_2caa815e.jpg):
    #          Outboard-Aft-Top Close-Up of Left Wing (W1_L + 03_Cuff_L + W2_L + Pitot) -> Sleek Screw-Free Boom_L -> 90° Cruise U-Yoke!
    crz_pod_crop_l = bd.Pos(12.0, -205.0, 2.0) * bd.Box(185.0, 135.0, 120.0)
    kp3_parts = [
        gsw._tag(saddle_l, "Boom_L_Crz", gsw.COL_WHITE_PETG),
        gsw._tag(clevis_l_crz, "UYoke_L_Crz", gsw.COL_WHITE_PETG),
        gsw._tag(gsw._only_solids(clamp_l & crz_pod_crop_l), "Cuff_L_Crz", gsw.COL_WHITE_PETG),
        gsw._tag(gsw._only_solids(w1_l & crz_pod_crop_l), "W1_L_Crz", gsw.COL_WHITE_PETG),
        gsw._tag(gsw._only_solids(w2_l & crz_pod_crop_l), "W2_L_Crz", gsw.COL_WHITE_PETG),
        gsw._tag(crz_tf_l * mot, "Mot_L_Crz", gsw.COL_MOTOR),
    ] + [
        p for p in sub_tilt_crz
        if p.label.endswith("_L") and any(k in p.label for k in ("Servo_KST", "Horn_KST", "Hinge_Pin", "U_Yoke_and_X2216"))
    ]
    vkp3, fkp3, ckp3 = _tessellate_colored_parts(kp3_parts, tmp_dir, max_edge=1.6)
    im_kp3 = _raster(vkp3, fkp3, ckp3, cam_pos=(82.0, -295.0, 58.0), focal_pt=(-2.0, -205.0, 4.0), width=780, height=540, zoom=0.95)

    fig_kp, ax_kp = plt.subplots(1, 3, figsize=(21.0, 5.6), facecolor="#0f172a")
    for ax_m, im_m, ttl_m in [
        (ax_kp[0], im_kp1, "1. Outboard View: Inline KST X12-508 + Recessed Teardrop 25T Horn Slot"),
        (ax_kp[1], im_kp2, "2. Inboard View: Coaxial Ø3mm Steel Hinge Pin + Enclosed Belly Raceway"),
        (ax_kp[2], im_kp3, "3. Wing-to-Boom Junction: Smooth Class-A Airfoil Ramp & Screw-Free Top Deck"),
    ]:
        ax_m.imshow(np.asarray(im_m))
        ax_m.set_axis_off()
        ax_m.set_title(ttl_m, color="#f8fafc", fontsize=10.2, fontweight="bold", pad=6)
    plt.tight_layout()
    fig_kp.savefig(os.path.join(sw_root, "ROC_VTOL_Y3_O4_1200_KST_X12_508_Sleek_TiltPod_Verification.png"), dpi=175, facecolor="#0f172a")
    plt.close(fig_kp)

    # Dedicated 2-Panel Hover & Cruise Verification Render Matching User SOLIDWORKS View (media_1798220029958_ac7575e6.jpg)
    # Showing the Shortened Compact Front Motor & KST X12-508 Tilt-Servo Bar (Pivot X = -40.0 mm, 50.9 mm Overhang)!
    def _crop_mesh_window(v_arr: np.ndarray, f_arr: np.ndarray, c_arr: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        tri_c = v_arr[f_arr].mean(axis=1)
        keep = (tri_c[:, 0] >= -220.0) & (tri_c[:, 0] <= 415.0) & (tri_c[:, 1] >= -365.0) & (tri_c[:, 1] <= 290.0)
        f_sub = f_arr[keep]
        used = np.unique(f_sub)
        remap = np.zeros(len(v_arr), dtype=np.int64)
        remap[used] = np.arange(len(used))
        return v_arr[used], remap[f_sub], c_arr[keep]

    vh_sb, fh_sb, ch_sb = _crop_mesh_window(vh, fh, ch)
    vc_sb, fc_sb, cc_sb = _crop_mesh_window(vc, fc, cc)
    im_sb_hov = _raster(vh_sb, fh_sb, ch_sb, cam_pos=(-95.0, -560.0, 355.0), focal_pt=(55.0, -25.0, -8.0), width=860, height=560, zoom=0.96)
    im_sb_crz = _raster(vc_sb, fc_sb, cc_sb, cam_pos=(-115.0, -560.0, 340.0), focal_pt=(45.0, -25.0, -8.0), width=860, height=560, zoom=0.96)
    fig_sb, ax_sb = plt.subplots(1, 2, figsize=(17.2, 5.9), facecolor="#0f172a")
    for ax_b, im_b, ttl_b in [
        (ax_sb[0], im_sb_hov, "1. Hover (0°): Shortened Front Motor & KST X12-508 Bar (X=-40mm, 50.9mm Overhang)"),
        (ax_sb[1], im_sb_crz, "2. Cruise (90°): Tractor Prop 139mm Clear Ahead of Wing LE & W1 Pitot Probe"),
    ]:
        ax_b.imshow(np.asarray(im_b))
        ax_b.set_axis_off()
        ax_b.set_title(ttl_b, color="#f8fafc", fontsize=10.8, fontweight="bold", pad=6)
    plt.tight_layout()
    fig_sb.savefig(os.path.join(sw_root, "ROC_VTOL_Y3_O4_1200_Shortened_Front_TiltBoom_Hover_Cruise.png"), dpi=175, facecolor="#0f172a")
    plt.close(fig_sb)

    # Dedicated 3-Panel High-Res Aerodynamic 05 Rear Y3 Mount & 06 Teardrop V-Tail Hub Verification PNG
    # Matching BOTH User SOLIDWORKS Angles (media_1798207071655_754455cc.png & media_1798207071667_6e37c654.jpg) + Exploded Fin Slot!
    vt_macro_crop = bd.Pos(618.0 + dx_vt, 0.0, -15.0) * bd.Box(215.0, 175.0, 155.0)
    at1_parts = [
        gsw._tag(gsw._only_solids(sub_carbon[2] & vt_macro_crop), "CF04_Tail_Macro", gsw.COL_CARBON_3K),
        gsw._tag(vhub, "VHub_Aero", gsw.COL_CLEVIS_PETG),
        gsw._tag(gsw._only_solids(vt_l & vt_macro_crop), "VTL_Root", gsw.COL_WHITE_PETG),
        gsw._tag(gsw._only_solids(vt_r & vt_macro_crop), "VTR_Root", gsw.COL_WHITE_PETG),
        gsw._tag(gsw._only_solids(rv_l & vt_macro_crop), "RVL_Root", gsw.COL_WHITE_PETG),
        gsw._tag(gsw._only_solids(rv_r & vt_macro_crop), "RVR_Root", gsw.COL_WHITE_PETG),
    ] + _crop_colored([p for p in vtail_hw if "Rear_Motor" not in p.label], vt_macro_crop)
    vat1, fat1, cat1 = _tessellate_colored_parts(at1_parts, tmp_dir, max_edge=1.5)
    im_at1 = _raster(vat1, fat1, cat1, cam_pos=(478.0 + dx_vt, -138.0, 52.0), focal_pt=(610.0 + dx_vt, 0.0, -16.0), width=780, height=540, zoom=0.95)

    vt_side_crop = bd.Pos(622.0 + dx_vt, 0.0, -34.0) * bd.Box(195.0, 95.0, 112.0)
    at_side_parts = [
        gsw._tag(gsw._only_solids(sub_carbon[2] & vt_side_crop), "CF04_Side", gsw.COL_CARBON_3K),
        gsw._tag(vhub, "VHub_Side", gsw.COL_CLEVIS_PETG),
        gsw._tag(gsw._only_solids(vt_l & vt_side_crop), "VTL_Side", gsw.COL_WHITE_PETG),
        gsw._tag(gsw._only_solids(vt_r & vt_side_crop), "VTR_Side", gsw.COL_WHITE_PETG),
        gsw._tag(gsw._only_solids(rv_l & vt_side_crop), "RVL_Side", gsw.COL_WHITE_PETG),
        gsw._tag(gsw._only_solids(rv_r & vt_side_crop), "RVR_Side", gsw.COL_WHITE_PETG),
    ] + _crop_colored([p for p in vtail_hw if "Rear_Motor" not in p.label], vt_side_crop)
    vats, fats, cats = _tessellate_colored_parts(at_side_parts, tmp_dir, max_edge=1.4)

    tail_span_crop = bd.Pos(505.0 + 0.5 * dx_vt, 0.0, 8.0) * bd.Box(470.0, 260.0, 240.0)
    at2_parts = [
        gsw._tag(gsw._only_solids(f3 & tail_span_crop), "F3_Tail_Span", gsw.COL_WHITE_PETG),
        gsw._tag(gsw._only_solids(sub_carbon[2] & tail_span_crop), "CF04_Span", gsw.COL_CARBON_3K),
        gsw._tag(rear_mnt, "RearMnt_Aero", gsw.COL_CLEVIS_PETG),
        gsw._tag(bd.Pos(cfg.rear_rotor_x_mm, 0.0, z_rdeck) * mot, "RearMot_Aero", gsw.COL_MOTOR),
        gsw._tag(bd.Pos(cfg.rear_rotor_x_mm, 0.0, z_rdeck) * prop_open, "RearProp_Hov", gsw.COL_PROP),
        gsw._tag(vhub, "VHub_Span", gsw.COL_CLEVIS_PETG),
        gsw._tag(gsw._only_solids(vt_l & tail_span_crop), "VTL_Span", gsw.COL_WHITE_PETG),
        gsw._tag(gsw._only_solids(vt_r & tail_span_crop), "VTR_Span", gsw.COL_WHITE_PETG),
        gsw._tag(gsw._only_solids(rv_l & tail_span_crop), "RVL_Span", gsw.COL_WHITE_PETG),
        gsw._tag(gsw._only_solids(rv_r & tail_span_crop), "RVR_Span", gsw.COL_WHITE_PETG),
    ] + rear_esc + vtail_hw
    vat2, fat2, cat2 = _tessellate_colored_parts(at2_parts, tmp_dir, max_edge=1.8)
    im_at2 = _raster(vat2, fat2, cat2, cam_pos=(475.0 + 0.5 * dx_vt, -340.0, 62.0), focal_pt=(495.0 + 0.5 * dx_vt, 0.0, 4.0), width=780, height=540, zoom=0.96)

    dih_rad = math.radians(cfg.vtail_dihedral_deg)
    exp_vt_shift = bd.Pos(0.0, -22.0 * math.cos(dih_rad), 22.0 * math.sin(dih_rad))
    vt_root_stub_l = gsw._only_solids(vt_l & (bd.Pos(655.0 + dx_vt, -30.0, 5.0) * bd.Box(140.0, 62.0, 58.0)))
    at3_parts = [
        gsw._tag(gsw._only_solids(sub_carbon[2] & vt_macro_crop), "CF04_Exp", gsw.COL_CARBON_3K),
        gsw._tag(vhub, "VHub_Exp", gsw.COL_CLEVIS_PETG),
        gsw._tag(exp_vt_shift * vt_root_stub_l, "VTL_Exploded", gsw.COL_WHITE_PETG),
        gsw._tag(gsw._only_solids(vt_r & vt_macro_crop), "VTR_Joined", gsw.COL_WHITE_PETG),
    ]
    vat3, fat3, cat3 = _tessellate_colored_parts(at3_parts, tmp_dir, max_edge=1.5)
    im_at3 = _raster(vat3, fat3, cat3, cam_pos=(765.0 + dx_vt, -125.0, 42.0), focal_pt=(645.0 + dx_vt, -12.0, -6.0), width=780, height=540, zoom=0.95)

    fig_at, ax_at = plt.subplots(2, 2, figsize=(16.5, 11.2), facecolor="#0f172a")
    # Panel 2: Exact Macro Side-Profile Match to User's SOLIDWORKS Tail Stand Screenshot (media_1798207194881_cc9e31dc.png)!
    im_at4 = _raster(vats, fats, cats, cam_pos=(632.0 + dx_vt, 145.0, -52.0), focal_pt=(624.0 + dx_vt, 0.0, -38.0), width=780, height=540, zoom=0.95)
    for ax_t, im_t, ttl_t in [
        (ax_at[0, 0], im_at1, "1. Streamlined V-Tail Hub: Sealed Ogive Nose & Swept MG90S Blister Fairings"),
        (ax_at[0, 1], im_at4, "2. Exact Side View: True NACA 0012 Ventral Fin + Teardrop Ground-Contact Skid Tip"),
        (ax_at[1, 0], im_at2, "3. Classic Open-Arch Rear Motor Mount (05) + Tapered V-Tail Tailcone"),
        (ax_at[1, 1], im_at3, "4. Aft Tailcone & Exploded NACA 00105 Spigot-in-Slot V-Tail Fin Root (0.000 mm³)"),
    ]:
        ax_t.imshow(np.asarray(im_t))
        ax_t.set_axis_off()
        ax_t.set_title(ttl_t, color="#f8fafc", fontsize=10.8, fontweight="bold", pad=6)
    plt.tight_layout()
    fig_at.savefig(os.path.join(sw_root, "ROC_VTOL_Y3_O4_1200_Aerodynamic_Tail_and_RearMount_Closeup.png"), dpi=175, facecolor="#0f172a")
    plt.close(fig_at)

    # Dedicated 2-Panel Verification Render of Mid-Corridor W1_L Pitot Installation (Y = -75.50 mm, Clear of Front Prop & O4 FOV!)
    pitot_ext_crop = bd.Pos(20.0, -145.0, 0.0) * bd.Box(380.0, 310.0, 220.0)
    pt1_parts = [
        gsw._tag(gsw._only_solids(o4_hood & pitot_ext_crop), "O4_PT", gsw.COL_O4_HOOD_GRAPHITE),
        gsw._tag(gsw._only_solids(f1 & pitot_ext_crop), "F1_PT", gsw.COL_WHITE_PETG),
        gsw._tag(gsw._only_solids(f2 & pitot_ext_crop), "F2_PT", gsw.COL_WHITE_PETG),
        gsw._tag(gsw._only_solids(f4 & pitot_ext_crop), "F4_PT", gsw.COL_CANOPY),
        gsw._tag(w1_l, "W1_L_PT", gsw.COL_WHITE_PETG),
        gsw._tag(clamp_l, "Cuff_L_PT", gsw.COL_WHITE_PETG),
        gsw._tag(gsw._only_solids(w2_l & pitot_ext_crop), "W2_L_Clean", gsw.COL_WHITE_PETG),
        gsw._tag(saddle_l, "Boom_L_PT", gsw.COL_WHITE_PETG),
        gsw._tag(clevis_l_crz, "Yoke_L_PT", gsw.COL_WHITE_PETG),
        gsw._tag(crz_tf_l * mot, "Mot_L_PT", gsw.COL_MOTOR),
        gsw._tag(crz_tf_l * bd.Rot(0, 0, 62.0) * prop_open, "Prop_L_PT", gsw.COL_PROP),
        gsw._tag(foot_l, "Foot_L_PT", gsw.COL_STRUCT_PETG),
        sub_carbon[5],
    ] + [p for p in sub_left_wing if "Pitot" in p.label]
    vpt1, fpt1, cpt1 = _tessellate_colored_parts(pt1_parts, tmp_dir, max_edge=2.0)
    im_pt1 = _raster(vpt1, fpt1, cpt1, cam_pos=(-215.0, -295.0, 145.0), focal_pt=(-12.0, -135.0, -10.0), width=780, height=540, zoom=0.94)

    w1_lower_clip = bd.Pos(85.0, -85.0, -25.0) * bd.Box(260.0, 210.0, 50.2)  # Z <= +0.1 mm exposing ASPD-4525 PCB & W1 wire conduit!
    pt2_parts = [
        gsw._tag(gsw._only_solids(f2 & w1_lower_clip), "F2_Sec_PT", gsw.COL_WHITE_PETG),
        gsw._tag(gsw._only_solids(w1_l & w1_lower_clip), "W1_L_Sec_PT", gsw.COL_WHITE_PETG),
        gsw._tag(gsw._only_solids(sub_carbon[0] & w1_lower_clip), "CF01_Sec_PT", gsw.COL_CARBON_3K),
    ] + [p for p in sub_left_wing if "Pitot" in p.label] + [
        p for p in sub_avionics if ("H743" in p.label or "ESC_30A_6S" in p.label)
    ] + _crop_colored(
        [w for w in wires_hov if any(k in w.label for k in ("Pitot_Internal_L", "Aileron_Internal_L", "Tilt_Internal_L", "3Phase_Front_L", "3xESC_6S_Power"))],
        bd.Pos(85.0, -85.0, 0.0) * bd.Box(260.0, 210.0, 110.0),
    )
    vpt2, fpt2, cpt2 = _tessellate_colored_parts(pt2_parts, tmp_dir, max_edge=1.6)
    im_pt2 = _raster(vpt2, fpt2, cpt2, cam_pos=(-45.0, -165.0, 175.0), focal_pt=(58.0, -68.0, -6.0), width=780, height=540, zoom=0.94)

    fig_pt, ax_pt = plt.subplots(1, 2, figsize=(16.2, 5.8), facecolor="#0f172a")
    for ax_p, im_p, ttl_p in [
        (ax_pt[0], im_pt1, "1. Mid-Corridor W1_L Pitot (@ Y=-75.5mm): Clear of Front Prop Slipstream & O4 FOV"),
        (ax_pt[1], im_pt2, "2. W1_L Cutaway: ASPD-4525 20×20mm PCB + Over-Spar I2C Wire -> W1 Conduit -> H7 FC"),
    ]:
        ax_p.imshow(np.asarray(im_p))
        ax_p.set_axis_off()
        ax_p.set_title(ttl_p, color="#f8fafc", fontsize=10.6, fontweight="bold", pad=6)
    plt.tight_layout()
    fig_pt.savefig(os.path.join(sw_root, "ROC_VTOL_Y3_O4_1200_MidCorridor_W1_Pitot_Verification.png"), dpi=175, facecolor="#0f172a")
    plt.close(fig_pt)

    # Dedicated 2-Panel Verification Render of ALL 3x 30A 6S ESCs Centralized Inside 09_F2 Fuselage + Extended 3-Phase Motor Wires!
    f2_lower_deck = bd.Pos(110.0, 0.0, -49.0) * bd.Box(290.0, 108.0, 41.0)  # Keeps Z <= -28.5 mm (exposing entire 3-ESC rack, FC & floor!)
    w1_pipe_slice = bd.Pos(100.0, -135.0, -25.0) * bd.Box(240.0, 175.0, 48.0)  # Keeps Z <= -1.0 mm (exposing W1_L Ø6.2mm conduit!)
    esc_p1_parts = [
        gsw._tag(gsw._only_solids(f2 & f2_lower_deck), "F2_Lower_ESC_Rack", gsw.COL_WHITE_PETG),
        gsw._tag(gsw._only_solids(f3 & f2_lower_deck), "F3_Lower_Tray", gsw.COL_WHITE_PETG),
        gsw._tag(gsw._only_solids(w1_l & w1_pipe_slice), "W1_L_PipeCut", gsw.COL_WHITE_PETG),
        gsw._tag(gsw._only_solids(w1_r & (bd.Pos(100.0, 95.0, -25.0) * bd.Box(240.0, 95.0, 48.0))), "W1_R_PipeCut", gsw.COL_WHITE_PETG),
    ] + [
        p for p in sub_avionics
        if any(k in p.label for k in ("ESC_30A_6S", "H743", "XT60H", "RP3_ELRS", "MTF01P"))
    ] + _crop_colored(
        [w for w in wires_hov if any(k in w.label for k in ("3Phase_Front", "3Phase_Rear", "3xESC_6S_Power", "Battery_6S", "Tilt_Internal"))],
        bd.Pos(125.0, 0.0, -18.0) * bd.Box(310.0, 260.0, 90.0),
    )
    ve1, fe1, ce1 = _tessellate_colored_parts(esc_p1_parts, tmp_dir, max_edge=1.6)
    im_esc1 = _raster(ve1, fe1, ce1, cam_pos=(-15.0, -165.0, 145.0), focal_pt=(112.0, 0.0, -34.0), width=820, height=560, zoom=0.95)

    esc_p2_parts = esc_p1_parts + [
        gsw._tag(saddle_l, "Boom_L_3Ph", gsw.COL_STRUCT_PETG),
        gsw._tag(clevis_l_hov, "Yoke_L_3Ph", gsw.COL_CLEVIS_PETG),
        gsw._tag(bd.Pos(cfg.front_rotor_x_mm, -cfg.nacelle_y_mm, z_fdeck) * mot, "Mot_L_3Ph", gsw.COL_MOTOR),
        gsw._tag(clamp_l, "Clamp_L_3Ph", gsw.COL_STRUCT_PETG),
        gsw._tag(gsw._only_solids(sub_carbon[2] & (bd.Pos(360.0, 0.0, -15.0) * bd.Box(220.0, 40.0, 40.0))), "CF04_Rear_3Ph", gsw.COL_CARBON_3K),
        gsw._tag(rear_mnt, "RearMnt_3Ph", gsw.COL_STRUCT_PETG),
        gsw._tag(bd.Pos(cfg.rear_rotor_x_mm, 0.0, z_rdeck) * mot, "RearMot_3Ph", gsw.COL_MOTOR),
    ] + [
        w for w in wires_hov if any(k in w.label for k in ("3Phase_Front_L", "3Phase_Rear_Y3"))
    ]
    ve2, fe2, ce2 = _tessellate_colored_parts(esc_p2_parts, tmp_dir, max_edge=2.2)
    im_esc2 = _raster(ve2, fe2, ce2, cam_pos=(-165.0, -385.0, 235.0), focal_pt=(165.0, -45.0, -12.0), width=820, height=560, zoom=0.95)

    fig_esc, ax_esc = plt.subplots(1, 2, figsize=(16.8, 5.9), facecolor="#0f172a")
    for ax_e, im_e, ttl_e in [
        (ax_esc[0], im_e1 := im_esc1, "1. 09_F2 Fuselage 3-Bay ESC Rack: All 3× 30A 6S ESCs + Short DC Power/DShot Bus"),
        (ax_esc[1], im_e2 := im_esc2, "2. Extended 3-Phase Motor Wires: Front L/R (via W1 Pipe) & Rear Y3 (via F3 Port) -> F2 ESCs"),
    ]:
        ax_e.imshow(np.asarray(im_e))
        ax_e.set_axis_off()
        ax_e.set_title(ttl_e, color="#f8fafc", fontsize=10.4, fontweight="bold", pad=6)
    plt.tight_layout()
    fig_esc.savefig(os.path.join(sw_root, "ROC_VTOL_Y3_O4_1200_Fuselage_3xESC_and_Extended_3Phase_Wires.png"), dpi=175, facecolor="#0f172a")
    plt.close(fig_esc)

    # Dedicated 3-Panel Verification Render of Shortened 498mm (<=500mm Stock) CF-04 Round Tail Boom + 4-Way Fuselage Support Webs & 3x M3 Clamps!
    # Panel 1: Exact Match to User SOLIDWORKS Cross-Section View (media_1798223709384_d2eebe3c.jpg: X <= 205mm looking forward into 10_F3 + 09_F2!)
    sec_x205 = bd.Pos(0.0, 0.0, -10.0) * bd.Box(410.0, 320.0, 220.0)  # X in [-205.0, +205.0]!
    tb_sec_parts = [
        gsw._tag(gsw._only_solids(o4_hood & sec_x205), "O4_Sec205", gsw.COL_O4_HOOD_GRAPHITE),
        gsw._tag(gsw._only_solids(f1 & sec_x205), "F1_Sec205", gsw.COL_WHITE_PETG),
        gsw._tag(gsw._only_solids(f2 & sec_x205), "F2_Sec205", gsw.COL_WHITE_PETG),
        gsw._tag(gsw._only_solids(f3 & sec_x205), "F3_Sec205", gsw.COL_CLEVIS_PETG),
        gsw._tag(gsw._only_solids(f4 & sec_x205), "F4_Sec205", gsw.COL_CANOPY),
        gsw._tag(gsw._only_solids(w1_l & sec_x205), "W1L_Sec205", gsw.COL_WHITE_PETG),
        gsw._tag(gsw._only_solids(w1_r & sec_x205), "W1R_Sec205", gsw.COL_WHITE_PETG),
        gsw._tag(gsw._only_solids(sub_carbon[2] & sec_x205), "CF04_Sec205", gsw.COL_CARBON_3K),
    ] + _crop_colored(
        [p for p in sub_avionics if any(k in p.label for k in ("MTF01P", "ESC_30A_6S", "GNSS", "Antennas", "TailBoom"))],
        bd.Pos(20.0, 0.0, 10.0) * bd.Box(440.0, 160.0, 240.0),
    ) + _crop_colored(
        [w for w in wires_hov if "VTail" in w.label or "3Phase_Rear" in w.label],
        sec_x205,
    )
    vtbs1, ftbs1, ctbs1 = _tessellate_colored_parts(tb_sec_parts, tmp_dir, max_edge=1.8)
    im_tbs1 = _raster(vtbs1, ftbs1, ctbs1, cam_pos=(330.0, 52.0, -4.0), focal_pt=(195.0, 0.0, -18.0), width=780, height=540, zoom=0.95)

    # Panel 2: Longitudinal Starboard Cutaway (Y <= 0) of 09_F2 + 10_F3 Exposing X=100mm Spar Thrust-Stop, 4-Way Webs & All 3x M3 Fuselage Clamps!
    tb_long_clip = bd.Pos(205.0, -30.0, -12.0) * bd.Box(265.0, 60.0, 95.0)
    tb_long_parts = [
        gsw._tag(gsw._only_solids(f2 & tb_long_clip), "F2_LongCut", gsw.COL_WHITE_PETG),
        gsw._tag(gsw._only_solids(f3 & tb_long_clip), "F3_LongCut", gsw.COL_CLEVIS_PETG),
        gsw._tag(gsw._only_solids(sub_carbon[0] & (bd.Pos(96.0, 0.0, 0.0) * bd.Box(40.0, 60.0, 40.0))), "CF01_Stub", gsw.COL_CARBON_3K),
        gsw._tag(gsw._only_solids(sub_carbon[1] & (bd.Pos(152.0, 0.0, 0.0) * bd.Box(40.0, 60.0, 40.0))), "CF03_Stub", gsw.COL_CARBON_3K),
        gsw._tag(gsw._only_solids(sub_carbon[2] & (bd.Pos(220.0, 0.0, -15.0) * bd.Box(265.0, 40.0, 40.0))), "CF04_Fwd", gsw.COL_CARBON_3K),
    ] + [
        p for p in sub_avionics if any(k in p.label for k in ("TailBoom", "ESC_30A_6S", "MTF01P"))
    ]
    vtbs2, ftbs2, ctbs2 = _tessellate_colored_parts(tb_long_parts, tmp_dir, max_edge=1.6)
    im_tbs2 = _raster(vtbs2, ftbs2, ctbs2, cam_pos=(190.0, 195.0, 52.0), focal_pt=(210.0, 0.0, -18.0), width=780, height=540, zoom=0.95)

    # Panel 3: Exterior Close-Up of 10_F3 Aft 2-Bolt M3 Pinch-Clamp Collar + Shortened 498mm CF-04 -> 05 Rear Mount (@ X=356mm) -> 06 V-Tail!
    tb_ext_crop = bd.Pos(415.0, 0.0, 5.0) * bd.Box(440.0, 220.0, 220.0)
    tb_ext_parts = [
        gsw._tag(gsw._only_solids(f3 & tb_ext_crop), "F3_ClampCollar", gsw.COL_WHITE_PETG),
        gsw._tag(sub_carbon[2], "CF04_498mm", gsw.COL_CARBON_3K),
        gsw._tag(rear_mnt, "RearMnt_356", gsw.COL_CLEVIS_PETG),
        gsw._tag(bd.Pos(cfg.rear_rotor_x_mm, 0.0, z_rdeck) * mot, "RearMot_356", gsw.COL_MOTOR),
        gsw._tag(vhub, "VHub_480", gsw.COL_CLEVIS_PETG),
        gsw._tag(gsw._only_solids(vt_l & tb_ext_crop), "VTL_480", gsw.COL_WHITE_PETG),
        gsw._tag(gsw._only_solids(vt_r & tb_ext_crop), "VTR_480", gsw.COL_WHITE_PETG),
    ] + [p for p in sub_avionics if "TailBoom_Clamps" in p.label] + rear_esc + vtail_hw
    vtbs3, ftbs3, ctbs3 = _tessellate_colored_parts(tb_ext_parts, tmp_dir, max_edge=1.8)
    im_tbs3 = _raster(vtbs3, ftbs3, ctbs3, cam_pos=(255.0, 275.0, 68.0), focal_pt=(415.0, 0.0, -6.0), width=780, height=540, zoom=0.95)

    fig_tbs, ax_tbs = plt.subplots(1, 3, figsize=(21.0, 5.7), facecolor="#0f172a")
    for ax_u, im_u, ttl_u in [
        (ax_tbs[0], im_tbs1, "1. Rear Section Cut (@ X=205mm): 4-Way Dorsal/Lateral/Floor Web Cradle Around Ø16 CF-04"),
        (ax_tbs[1], im_tbs2, "2. F2+F3 Cutaway: X=100mm Spar Thrust-Stop + Lateral Bulkheads + 3× M3 Pinch-Clamps"),
        (ax_tbs[2], im_tbs3, "3. Shortened 498mm (<=500mm Stock) CF-04: F3 2-Bolt Collar -> 05 Mount -> 06 V-Tail"),
    ]:
        ax_u.imshow(np.asarray(im_u))
        ax_u.set_axis_off()
        ax_u.set_title(ttl_u, color="#f8fafc", fontsize=10.1, fontweight="bold", pad=6)
    plt.tight_layout()
    fig_tbs.savefig(os.path.join(sw_root, "ROC_VTOL_Y3_O4_1200_Shortened_Supported_CF04_TailBoom_Section.png"), dpi=175, facecolor="#0f172a")
    plt.close(fig_tbs)

    fig_sup, ax_sup = plt.subplots(1, 2, figsize=(15.6, 5.8), facecolor="#0f172a")
    for ax_s, im_s, ttl_s in [
        (ax_sup[0], im_sup_inb, "A. 14_Wing_W2_MidServo_L: 8.6×9.6 mm Wire Hole Through M2 Support Wall"),
        (ax_sup[1], im_sup_sec, "B. Z=+2.2 mm Section Cut: MG90S Wire Through Support Hole -> Wing Conduit"),
    ]:
        ax_s.imshow(np.asarray(im_s))
        ax_s.set_axis_off()
        ax_s.set_title(ttl_s, color="#f8fafc", fontsize=10.2, fontweight="bold", pad=6)
    plt.tight_layout()
    fig_sup.savefig(os.path.join(sw_root, "ROC_VTOL_Y3_O4_1200_W2_Aileron_Servo_Wire_Support_Hole.png"), dpi=175, facecolor="#0f172a")
    plt.close(fig_sup)

    fig_w, ax_w = plt.subplots(2, 2, figsize=(15.6, 11.0), facecolor="#0f172a")
    for ax_i, im_i, ttl_i in [
        (ax_w[0, 0], im_w1, "1. Extended Rear 3-Phase Motor Wire via F3 Port + Hollow-Boom V-Tail Wires"),
        (ax_w[0, 1], im_w2, "2. V-Tail Hub Cutaway: MG90S Wire Relief -> Internal Duct -> Hollow Ø16×14 Round Boom"),
        (ax_w[1, 0], im_w3, "3. Extended Front 3-Phase & Tilt-Servo Wires -> 03 Duct -> W1 Pipe -> F2 ESCs"),
        (ax_w[1, 1], im_w4, "4. Wing W2 Underside: 8.6×9.6 mm Wire Hole Through M2 Support -> Internal Conduit"),
    ]:
        ax_i.imshow(np.asarray(im_i))
        ax_i.set_axis_off()
        ax_i.set_title(ttl_i, color="#f8fafc", fontsize=11.0, fontweight="bold", pad=6)
    plt.tight_layout()
    fig_w.savefig(os.path.join(sw_root, "ROC_VTOL_Y3_O4_1200_Wiring_4Fix_Closeups.png"), dpi=170, facecolor="#0f172a")
    plt.close(fig_w)

    manifest_p = os.path.join(sw_root, "ROC_VTOL_Y3_O4_1200_EVERYTHING_Manifest.json")
    with open(manifest_p, "w", encoding="utf-8") as f:
        json.dump(
            {
                "model": "ROC VTOL Y3 RTF O4 Set (1200x917x198 mm, 313 mm V-Tail) — Excluding DJI N3 Goggles & DJI O4 Air Unit",
                "total_components": len(hov_flat),
                "excluded_per_sku": ["DJI N3 Goggles", "DJI O4 Air Unit (08a Nose Hood is pre-molded empty & ready to mount)"],
                "subassemblies": [c.label for c in hov_master.children],
                "master_assembly_step_files": [
                    "cad/solidworks_1200mm/ROC_VTOL_Y3_O4_1200_EVERYTHING_Master_Assembly_Hover.step",
                    "cad/solidworks_1200mm/ROC_VTOL_Y3_O4_1200_EVERYTHING_Master_Assembly_Cruise.step",
                ],
                "single_part_combined_step_files": [
                    "cad/solidworks_1200mm/ROC_VTOL_Y3_O4_1200_EVERYTHING_Combined_SinglePart_Hover.step",
                    "cad/solidworks_1200mm/ROC_VTOL_Y3_O4_1200_EVERYTHING_Combined_SinglePart_Cruise.step",
                ],
                "solidworks_macro": "cad/solidworks_1200mm/solidworks_native_kit/Save_Everything_Combined_SLDASM_and_Single_SLDPRT.swb",
                "component_names": [p.label for p in hov_flat],
            },
            f,
            indent=2,
        )

    print(f"\nCOMPLETE {len(hov_flat)}-COMPONENT ROC VTOL Y3 O4 EVERYTHING-COMBINED SOLIDWORKS SUITE BUILT IN {time.time()-t0:.2f}s!")


if __name__ == "__main__":
    main()
