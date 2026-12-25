"""Parametric master configuration and airfoil math for the ROC VTOL Y3 RTF O4 (1200 mm) UAV.

All COTS hardware models and mating airframe pockets use 100% exact manufacturer datasheet dimensions:
  - Front Tilt Servos (2x): KST X12-508 V8.0 HV Coreless Hardened-Steel-Gear CNC-Aluminum Digital Servo
                            (23.00 x 12.00 x 27.50 mm case, 16.40 mm bottom-to-flange, 32.00 x 12.00 x 3.60 mm
                            tabs, 28.00 mm 2x M2 hole pitch, +5.75 mm shaft offset, Ø4.90 mm 25T metal spline)
                            mounted inline inside sleek streamlined front nacelle boom + recessed single-arm
                            horn U-yoke + opposite coaxial Ø3.00 mm hardened stainless steel hinge shaft!
  - Control Servos (4x):    TowerPro MG90S / KST X12-508 compatible (22.8 x 12.2 x 28.5 mm case,
                            16.5 mm bottom-to-flange, 32.2 x 12.2 x 2.5 mm ears, 27.50 mm M2 hole spacing)
  - Brushless Motors (3x):  SunnySky X2216 V3 (Ø27.7 x 34.0 mm can, 16.0 x 19.0 mm 4x M3 stator base,
                            bolt-on M5 prop shaft & M5 bullet spinner nut, 8x4.5" Ø203.2 mm propellers)
  - Digital FPV System:     DJI O4 Air Unit Pro Camera (25.55 x 20.00 x 23.30 mm, 2x M2 per side spaced
                            16.00 mm vertically at 7.50 mm from rear face) + VTX (33.50 x 33.50 x 13.00 mm,
                            25.50 x 25.50 mm M2 pattern) + 2x 110 mm Dipole Antennas
  - Flight Controller:      Matek H743-WING / ArgusFPV H7 (54.0 x 36.0 x 13.0 mm, 30.5 x 30.5 mm M3)
  - Sensors & Power:        Matek M10Q-5883 GPS (20.0 x 20.0 x 12.4 mm), Matek ASPD-4525 Pitot (20x20 mm PCB +
                            Ø4.0 mm probe), MicoAir MTF-01P OptFlow/LiDAR (33.2 x 20.8 x 16.8 mm, 24.3 x 12.0 mm M2),
                            RadioMaster RP3 ELRS (22.0 x 13.0 x 4.0 mm), 30A 6S ESC (29.0 x 14.5 x 5.5 mm),
                            6S 6000mAh LiPo (148.0 x 45.0 x 46.0 mm) + Amass XT60H (15.5 x 8.1 x 20.0 mm).
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import numpy as np


@dataclass(frozen=True)
class AeroTri1200Config:
    # --- Master ROC Swept-Wing Planform (1200.0 mm exact total projected span) ---
    wingspan_mm: float = 1200.0
    half_span_mm: float = 600.0
    wing_panel_tip_y_mm: float = 535.0
    winglet_span_y_mm: float = 65.0
    winglet_rise_z_mm: float = 54.0
    winglet_tip_chord_mm: float = 68.0
    winglet_sweep_x_mm: float = 38.0

    root_chord_mm: float = 220.0
    panel_tip_chord_mm: float = 136.0
    le_sweep_at_560_mm: float = 78.0

    airfoil_camber_m: float = 0.034
    airfoil_camber_p: float = 0.32
    airfoil_thickness_t: float = 0.126
    wing_incidence_deg: float = 1.8
    te_blunt_thickness_mm: float = 0.90

    # --- 100% Regular PETG Single-Wall Skin & Rib Slicer Parameters ---
    skin_wall_mm: float = 0.44
    rib_thickness_mm: float = 0.46
    rib_target_pitch_mm: float = 26.5
    sleeve_wall_mm: float = 1.10
    joint_lip_len_mm: float = 6.0
    joint_clearance_mm: float = 0.20

    # --- Spanwise Wing Segmentation (all segments <= 179 mm tall <= 185 mm!) ---
    fuse_half_width_mm: float = 48.0
    w1_y_start_mm: float = 48.0
    w1_y_end_mm: float = 189.0
    clamp_y_start_mm: float = 189.0
    clamp_y_end_mm: float = 221.0
    nacelle_y_mm: float = 205.0
    w2_y_start_mm: float = 221.0
    w2_y_end_mm: float = 396.0
    w3_y_start_mm: float = 396.0
    w3_y_end_mm: float = 535.0

    # --- Exact TowerPro MG90S (22.8 x 12.2 x 28.5 mm, 16.5 mm bottom-to-flange, 27.50 mm M2 pitch) ---
    # 1-Piece Monolithic High-Torque-Margin Aileron (164.0 mm <= 185 mm print bed, 20% chord => >10x MG90S torque margin!)
    # Driven straight (0.00 deg sideways skew) right at the exact 50.0% spanwise midpoint (|Y| = 383.00 mm)!
    aileron_y_start_mm: float = 301.0
    aileron_y_mid_mm: float = 383.0
    aileron_y_end_mm: float = 465.0
    aileron_cove_gap_y_mm: float = 0.80
    aileron_knuckle_y1_mm: float = 342.0
    aileron_knuckle_y2_mm: float = 424.0
    aileron_chord_frac: float = 0.20
    hinge_pin_bore_mm: float = 2.20
    wing_servo_x_mm: float = 116.0
    wing_servo_y_mm: float = 367.20     # Shaft (+5.30) + 10.50 mm horn arm => pushrod at |Y| = 383.00 mm (EXACT aileron center!)
    wing_servo_seat_z_mm: float = -9.20 # 16.5 mm lower case reaches +7.30 mm (+1.56 mm solid upper skin margin!)
    mg90s_aileron_horn_len_mm: float = 10.50
    mg90s_body_l_mm: float = 22.80
    mg90s_body_w_mm: float = 12.20
    mg90s_body_h_mm: float = 28.50
    mg90s_bottom_to_tab_mm: float = 16.50
    mg90s_tab_span_mm: float = 32.20
    mg90s_tab_thick_mm: float = 2.50
    mg90s_hole_pitch_mm: float = 27.50
    mg90s_shaft_offset_x_mm: float = 5.30

    # --- Exact KST X12-508 V8.0 Inline Tilt-Boom Servo (23.00 x 12.00 x 27.50 mm, 16.40 mm bottom-to-tab, 28.00 mm M2) ---
    kst_x12_body_l_mm: float = 23.00
    kst_x12_body_w_mm: float = 12.00
    kst_x12_body_h_mm: float = 27.50
    kst_x12_bottom_to_tab_mm: float = 16.40
    kst_x12_tab_span_mm: float = 32.00
    kst_x12_tab_thick_mm: float = 3.60
    kst_x12_hole_pitch_mm: float = 28.00
    kst_x12_shaft_offset_x_mm: float = 5.75
    kst_x12_top_u_mm: float = 15.00     # Flush inside u = +15.20 mm outer side face of 30.40 mm sleek nacelle boom!
    nacelle_box_w_mm: float = 30.40
    nacelle_box_z_top_mm: float = 10.60
    nacelle_box_z_bot_mm: float = -6.00
    nacelle_keel_w_mm: float = 21.60
    nacelle_keel_z_bot_mm: float = -12.20
    nacelle_nose_x_mm: float = -52.50   # Shortened by 38.0 mm (79.0 mm compact boom projection ahead of X=+26.5 wing cuff!)
    nacelle_joint_x_mm: float = 26.50
    cradle_inner_half_y_mm: float = 15.60
    cradle_cheek_t_mm: float = 3.80
    # Legacy aliases kept for backwards equation compatibility
    ds3235_body_l_mm: float = 23.00
    ds3235_body_w_mm: float = 12.00
    ds3235_body_h_mm: float = 27.50
    ds3235_bottom_to_tab_mm: float = 16.40
    ds3235_tab_span_mm: float = 32.00
    ds3235_tab_thick_mm: float = 3.60
    ds3235_hole_x_pitch_mm: float = 28.00
    ds3235_hole_z_pitch_mm: float = 0.00
    ds3235_shaft_offset_x_mm: float = 5.75
    ds3235_seat_u_mm: float = 3.90

    # --- Exact SunnySky X2216 Brushless Outrunner Motor (Ø27.7 x 34.0 mm, 16x19 mm M3, M5 shaft) ---
    motor_2216_od_mm: float = 27.70
    motor_2216_can_h_mm: float = 34.00
    motor_bolt_pitch_x_mm: float = 16.00
    motor_bolt_pitch_y_mm: float = 19.00

    # --- Carbon-Fibre Skeleton Stock & Clearances ---
    spar_x_mm: float = 96.0
    spar_z_mm: float = 0.0
    spar_od_mm: float = 12.0
    spar_half_len_mm: float = 415.0
    spar_slip_bore_mm: float = 12.35
    spar_clamp_bore_mm: float = 12.15

    rear_pin_x_mm: float = 152.0
    rear_pin_z_mm: float = -3.35
    rear_pin_od_mm: float = 6.0
    rear_pin_half_len_mm: float = 238.0
    rear_pin_slip_bore_mm: float = 6.30
    rear_pin_clamp_bore_mm: float = 6.15

    wire_conduit_x_mm: float = 116.0
    wire_conduit_z_mm: float = -1.50
    pitot_y_mm: float = -75.50          # Mid-corridor on W1_L (midway between Y=-48mm fuselage & Y=-103.4mm front prop tip!)
    winglet_pipe_x_mm: float = 118.0
    winglet_pipe_z_mm: float = 0.40

    front_boom_od_mm: float = 12.0
    front_boom_id_mm: float = 10.0
    front_boom_sq_mm: float = 12.0
    front_boom_clamp_mm: float = 12.18
    front_boom_z_mm: float = 2.40
    front_boom_x_aft_mm: float = 87.5
    front_boom_x_fwd_mm: float = -16.5  # 104.0 mm hollow round OD12x10 CF-05 spine (43.0 mm + 5.5 mm spigot engagement!)

    tail_boom_od_mm: float = 16.0
    tail_boom_id_mm: float = 14.0
    tail_boom_sq_mm: float = 16.0
    tail_boom_clamp_mm: float = 16.20
    tail_boom_pin_z_offset_mm: float = 3.00  # Horizontal M2.5 anti-rotation pins @ Z = -12.50 mm (above wire path!)
    tail_boom_z_mm: float = -15.5
    tail_boom_x_fwd_mm: float = 100.0   # Anchored against X=96..100mm main-spar thrust stop (498.0 mm <= 500 mm standard stock!)
    tail_boom_x_aft_mm: float = 598.0   # Shortened by 76.0 mm externally (total CF-04 length = 498.0 mm!)

    gear_strut_od_mm: float = 8.0
    gear_strut_clamp_mm: float = 8.15
    gear_strut_len_mm: float = 72.0
    skid_bottom_z_mm: float = -101.97

    # --- ROC Y3 Inline Sleek Compact Tilt-Rotor & Open-Arch Rear Motor Geometry ---
    target_cg_x_mm: float = 92.0
    front_rotor_x_mm: float = -40.0     # Shortened by 38.0 mm closer to wing LE (d_front = 132.0 mm ahead of CG!)
    front_tilt_pivot_z_mm: float = 2.40
    rear_rotor_x_mm: float = 356.0      # Exact 2.000:1 Y3 hover thrust balance (d_rear = 264.0 mm = 2 x 132.0 mm aft of CG!)
    rear_motor_deck_z_mm: float = 15.0
    prop_diameter_mm: float = 203.2     # 8 x 4.5 inch (203.20 mm)

    # --- Exact DJI O4 Air Unit Pro (25.55 x 20.00 x 23.30 mm Camera, 16.0 mm vertical M2 @ 7.5 mm from back) ---
    o4_cam_ref_x_mm: float = -186.50    # Midpoint of 16.0 mm vertical M2 hole pair (7.50 mm from rear face)
    o4_cam_ref_z_mm: float = -21.50
    o4_cam_pitch_down_deg: float = 24.0
    o4_vtx_center_x_mm: float = -156.25 # 33.50 x 33.50 x 13.00 mm VTX, 25.50 x 25.50 mm M2 holes
    o4_vtx_deck_top_z_mm: float = -30.0

    fuse_x_o4_nose_mm: float = -205.0
    fuse_x_nose_mm: float = -145.0
    fuse_x_f1_f2_mm: float = 4.0
    fuse_x_f2_f3_mm: float = 182.0
    fuse_x_tail_mm: float = 322.0
    canopy_x_fwd_mm: float = -128.0
    canopy_x_aft_mm: float = -4.0

    # --- 313.0 mm Span V-Tail + Integrated MG90S Servo Hub (Shortened by 76.0 mm along 498 mm CF-04!) ---
    vtail_hub_fwd_x_mm: float = 480.0
    vtail_servo_x_mm: float = 500.0
    vtail_servo_seat_y_mm: float = 26.20 # 16.8 mm pocket depth reaches |Y| = 9.40 mm (1.30 mm wall to Ø16.20 round boom!)
    vtail_le_x_mm: float = 524.0
    vtail_root_y_mm: float = 7.52
    vtail_root_z_offset_mm: float = 5.5
    vtail_dihedral_deg: float = 35.0
    vtail_slant_span_mm: float = 179.0
    vtail_le_sweep_mm: float = 24.0
    vtail_root_chord_mm: float = 112.0
    vtail_tip_chord_mm: float = 78.0
    vtail_ruddervator_frac: float = 0.30


CFG = AeroTri1200Config()


def fuselage_profile_params(x_mm: float, cfg: AeroTri1200Config = CFG) -> tuple[float, float, float, float]:
    x_o4 = cfg.fuse_x_o4_nose_mm
    x_tail = cfg.fuse_x_tail_mm
    if x_mm <= -70.0:
        u = max(0.0, min(1.0, (x_mm - x_o4) / (-70.0 - x_o4)))
        s = 0.45 + 0.55 * (math.sin(0.5 * math.pi * u) ** 0.78)
        half_w = 48.0 * s
        half_h = 36.0 * s
        z_ctr = -22.0 + 2.2 * (1.0 - s)
        exp_n = 3.2 - 0.4 * u
    elif x_mm <= 165.0:
        half_w = 48.0
        half_h = 36.0
        z_ctr = -22.0
        exp_n = 2.8
    else:
        u = max(0.0, min(1.0, (x_mm - 165.0) / (x_tail - 165.0)))
        s = 1.0 - 0.72 * (u**1.15)
        half_w = max(12.8, 48.0 * s)
        half_h = max(12.8, 36.0 * s)
        z_ctr = -22.0 + 6.5 * u
        exp_n = 2.8 - 0.5 * u
    return half_w, half_h, z_ctr, exp_n


def fuselage_yz_ring(x_mm: float, n_pts: int = 88, cfg: AeroTri1200Config = CFG) -> np.ndarray:
    half_w, half_h, z_ctr, exp_n = fuselage_profile_params(x_mm, cfg)
    ang = np.linspace(0.0, 2.0 * math.pi, n_pts, endpoint=False)
    ca, sa = np.cos(ang), np.sin(ang)
    y = half_w * np.sign(ca) * (np.abs(ca) ** (2.0 / exp_n))
    z = z_ctr + half_h * np.sign(sa) * (np.abs(sa) ** (2.0 / exp_n))
    return np.column_stack([y, z])


def wing_chord_at_y(y_mm: float, cfg: AeroTri1200Config = CFG) -> float:
    ya = min(abs(y_mm), cfg.wing_panel_tip_y_mm)
    return cfg.root_chord_mm + (ya / cfg.wing_panel_tip_y_mm) * (cfg.panel_tip_chord_mm - cfg.root_chord_mm)


def wing_le_x_at_y(y_mm: float, cfg: AeroTri1200Config = CFG) -> float:
    ya = min(abs(y_mm), cfg.wing_panel_tip_y_mm)
    return cfg.le_sweep_at_560_mm * (ya / cfg.wing_panel_tip_y_mm)


def naca4_blunt_coords(
    chord_mm: float,
    m: float,
    p: float,
    t: float,
    te_thick_mm: float,
    n_half: int = 44,
) -> np.ndarray:
    beta = np.linspace(0.0, math.pi, n_half + 1)
    xc = 0.5 * (1.0 - np.cos(beta))

    yt_unit = 5.0 * t * (
        0.2969 * np.sqrt(xc)
        - 0.1260 * xc
        - 0.3516 * xc**2
        + 0.2843 * xc**3
        - 0.1036 * xc**4
    )
    half_te_frac = 0.5 * (te_thick_mm / max(chord_mm, 20.0))
    yt = (yt_unit + xc * half_te_frac) * chord_mm

    if m > 1e-6 and 0.05 < p < 0.95:
        yc_unit = np.where(
            xc < p,
            (m / (p**2)) * (2.0 * p * xc - xc**2),
            (m / ((1.0 - p) ** 2)) * ((1.0 - 2.0 * p) + 2.0 * p * xc - xc**2),
        )
        dyc_dx = np.where(
            xc < p,
            (2.0 * m / (p**2)) * (p - xc),
            (2.0 * m / ((1.0 - p) ** 2)) * (p - xc),
        )
        theta = np.arctan(dyc_dx)
    else:
        yc_unit = np.zeros_like(xc)
        theta = np.zeros_like(xc)

    yc = yc_unit * chord_mm
    x_mm = xc * chord_mm

    xu = x_mm - yt * np.sin(theta)
    zu = yc + yt * np.cos(theta)
    xl = x_mm + yt * np.sin(theta)
    zl = yc - yt * np.cos(theta)

    upper = np.column_stack([xu[::-1], zu[::-1]])
    lower = np.column_stack([xl[1:], zl[1:]])
    return np.vstack([upper, lower])


def wing_section_xz_at_y(
    y_mm: float,
    cfg: AeroTri1200Config = CFG,
    n_half: int = 44,
) -> np.ndarray:
    chord = wing_chord_at_y(y_mm, cfg)
    x_le = wing_le_x_at_y(y_mm, cfg)
    pts = naca4_blunt_coords(
        chord_mm=chord,
        m=cfg.airfoil_camber_m,
        p=cfg.airfoil_camber_p,
        t=cfg.airfoil_thickness_t,
        te_thick_mm=cfg.te_blunt_thickness_mm,
        n_half=n_half,
    )
    pts[:, 0] += x_le

    xc_spar = max(0.05, min(0.95, (cfg.spar_x_mm - x_le) / chord))
    m, p = cfg.airfoil_camber_m, cfg.airfoil_camber_p
    if xc_spar < p:
        zc_mid = (m / (p**2)) * (2.0 * p * xc_spar - xc_spar**2) * chord
    else:
        zc_mid = (m / ((1.0 - p) ** 2)) * ((1.0 - 2.0 * p) + 2.0 * p * xc_spar - xc_spar**2) * chord

    pts[:, 1] -= zc_mid

    inc_rad = math.radians(getattr(cfg, "wing_incidence_deg", 0.0))
    if abs(inc_rad) > 1e-6:
        dx = pts[:, 0] - cfg.spar_x_mm
        dz = pts[:, 1]
        ci, si = math.cos(inc_rad), math.sin(inc_rad)
        pts[:, 0] = cfg.spar_x_mm + dx * ci + dz * si
        pts[:, 1] = -dx * si + dz * ci

    return pts


def winglet_section_xz_at_u(
    u: float,
    cfg: AeroTri1200Config = CFG,
    n_half: int = 48,
) -> np.ndarray:
    """G1-tangent blended winglet cross-section for u in [0, 1] (Y_abs = 535 + 65*u).
    At u = 0.0, matches `wing_section_xz_at_y(535.0)` to 0.000000 mm (including +1.8 deg incidence)
    AND matches W3's exact spanwise LE sweep slope, TE taper slope, and 0-deg horizontal dihedral tangent!"""
    u_c = max(0.0, min(1.2, float(u)))
    y0 = cfg.wing_panel_tip_y_mm
    dy = cfg.winglet_span_y_mm
    c0 = wing_chord_at_y(y0, cfg)
    x_le0 = wing_le_x_at_y(y0, cfg)

    # Exact G1 boundary derivatives matching W3 at |Y| = 535.0 mm:
    dx_le_du0 = dy * (cfg.le_sweep_at_560_mm / y0)
    dc_du0 = dy * ((cfg.panel_tip_chord_mm - cfg.root_chord_mm) / y0)

    x_off = dx_le_du0 * u_c + (cfg.winglet_sweep_x_mm - dx_le_du0) * (u_c**2)
    chord = c0 + dc_du0 * u_c + ((cfg.winglet_tip_chord_mm - c0) - dc_du0) * (u_c**2)
    z_off = cfg.winglet_rise_z_mm * (u_c**2)

    m_u = cfg.airfoil_camber_m * (1.0 - 0.70 * (min(1.0, u_c) ** 1.5))
    t_u = cfg.airfoil_thickness_t * (1.0 - 0.16 * (min(1.0, u_c) ** 1.5))
    pts = naca4_blunt_coords(
        chord_mm=chord,
        m=m_u,
        p=cfg.airfoil_camber_p,
        t=t_u,
        te_thick_mm=cfg.te_blunt_thickness_mm,
        n_half=n_half,
    )
    pts[:, 0] += x_le0 + x_off

    # Exact camber datum & +1.8 deg incidence continuity at u = 0.0 (washing out smoothly toward winglet tip):
    xc_spar0 = max(0.05, min(0.95, (cfg.spar_x_mm - x_le0) / c0))
    m0, p0 = cfg.airfoil_camber_m, cfg.airfoil_camber_p
    if xc_spar0 < p0:
        zc_mid0 = (m0 / (p0**2)) * (2.0 * p0 * xc_spar0 - xc_spar0**2) * c0
    else:
        zc_mid0 = (m0 / ((1.0 - p0) ** 2)) * ((1.0 - 2.0 * p0) + 2.0 * p0 * xc_spar0 - xc_spar0**2) * c0
    pts[:, 1] -= zc_mid0 * (1.0 - 0.50 * (min(1.0, u_c) ** 2))

    inc_rad = math.radians(getattr(cfg, "wing_incidence_deg", 0.0) * (1.0 - 0.65 * (min(1.0, u_c) ** 2)))
    if abs(inc_rad) > 1e-6:
        dx = pts[:, 0] - cfg.spar_x_mm
        dz = pts[:, 1]
        ci, si = math.cos(inc_rad), math.sin(inc_rad)
        pts[:, 0] = cfg.spar_x_mm + dx * ci + dz * si
        pts[:, 1] = -dx * si + dz * ci

    pts[:, 1] += z_off
    return pts


def wing_or_winglet_section_xz_at_y(
    y_mm: float,
    cfg: AeroTri1200Config = CFG,
    n_half: int = 48,
) -> np.ndarray:
    ya = abs(float(y_mm))
    if ya <= cfg.wing_panel_tip_y_mm + 1e-6:
        return wing_section_xz_at_y(ya, cfg, n_half=n_half)
    u = (ya - cfg.wing_panel_tip_y_mm) / cfg.winglet_span_y_mm
    return winglet_section_xz_at_u(u, cfg, n_half=n_half)


def aileron_hinge_xz_at_y(y_abs: float, cfg: AeroTri1200Config = CFG) -> tuple[float, float]:
    pts = wing_section_xz_at_y(y_abs, cfg, n_half=56)
    chord = wing_chord_at_y(y_abs, cfg)
    x_le = wing_le_x_at_y(y_abs, cfg)
    x_h = x_le + (1.0 - cfg.aileron_chord_frac + 0.015) * chord
    n_mid = len(pts) // 2
    up = pts[: n_mid + 1][::-1]
    lo = pts[n_mid:]
    zu = float(np.interp(x_h, up[:, 0], up[:, 1]))
    zl = float(np.interp(x_h, lo[:, 0], lo[:, 1]))
    return float(x_h), 0.5 * (zu + zl)


def aileron_hinge_line_xz_at_y(y_abs: float, cfg: AeroTri1200Config = CFG) -> tuple[float, float]:
    """Exact collinear 3D carbon hinge-rod (X, Z) coordinates at any |Y| (including inside W2/W3 end-wall sockets)."""
    x0, z0 = aileron_hinge_xz_at_y(cfg.aileron_y_start_mm, cfg)
    x1, z1 = aileron_hinge_xz_at_y(cfg.aileron_y_end_mm, cfg)
    u = (abs(y_abs) - cfg.aileron_y_start_mm) / max(1.0, cfg.aileron_y_end_mm - cfg.aileron_y_start_mm)
    return float(x0 + u * (x1 - x0)), float(z0 + u * (z1 - z0))
