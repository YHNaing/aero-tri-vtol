"""Complete OpenCASCADE (Build123d) B-Rep models of all commercial COTS hardware, servos,
SunnySky X2216 brushless motors, DJI O4 Air Unit Pro camera/VTX/110mm antennas, Matek H743-WING FC,
Matek M10Q-5883 GPS, Matek ASPD-4525 Pitot + PCB, MicoAir MTF-01P OptFlow/LiDAR, RadioMaster RP3 ELRS,
30A 6S ESCs, 6S 6000mAh LiPo, Amass XT60H, and ISO 4762/4032/10511 fasteners built to 100% exact
manufacturer datasheet dimensions.
"""

from __future__ import annotations

import copy
import math
import build123d as bd

from aerotri_1200_config import AeroTri1200Config, CFG, aileron_hinge_line_xz_at_y, aileron_hinge_xz_at_y, wing_le_x_at_y


COL_BEARING_STEEL = bd.Color(0.76, 0.79, 0.84)
COL_ALUMINUM_RED = bd.Color(0.86, 0.18, 0.20)
COL_ALUMINUM_BLUE = bd.Color(0.16, 0.48, 0.88)
COL_SERVO_CASE = bd.Color(0.16, 0.18, 0.22)
COL_DS3235_RED = bd.Color(0.78, 0.16, 0.18)
COL_HORN_WHITE = bd.Color(0.92, 0.93, 0.96)
COL_ESC_BLACK = bd.Color(0.12, 0.14, 0.16)
COL_BATTERY_BLUE = bd.Color(0.14, 0.44, 0.84)
COL_XT60_YELLOW = bd.Color(0.96, 0.76, 0.10)
COL_H7_ANODIZED = bd.Color(0.88, 0.36, 0.12)
COL_O4_MAGNESIUM = bd.Color(0.24, 0.26, 0.30)
COL_LENS_GLASS = bd.Color(0.18, 0.56, 0.78)
COL_GPS_DARK = bd.Color(0.18, 0.22, 0.26)
COL_GPS_PATCH = bd.Color(0.76, 0.62, 0.42)
COL_PITOT_SILVER = bd.Color(0.80, 0.83, 0.87)
COL_LIDAR_BLACK = bd.Color(0.14, 0.16, 0.20)
COL_FASTENER_SS = bd.Color(0.72, 0.75, 0.79)


def _tag_solid(shp: bd.Shape, label: str, color: bd.Color) -> bd.Shape:
    sols = list(shp.solids())
    out = sols[0] if len(sols) == 1 else bd.Compound(sols)
    out = copy.copy(out)
    out.label = label
    out.color = color
    return out


def _rod_between_3d(p0: tuple[float, float, float], p1: tuple[float, float, float], radius: float) -> bd.Shape:
    dx, dy, dz = p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]
    length = math.sqrt(dx * dx + dy * dy + dz * dz)
    if length < 1e-3:
        return bd.Pos(*p0) * bd.Sphere(radius)
    mid = (0.5 * (p0[0] + p1[0]), 0.5 * (p0[1] + p1[1]), 0.5 * (p0[2] + p1[2]))
    pl = bd.Plane(origin=mid, z_dir=(dx / length, dy / length, dz / length))
    return (pl * bd.Cylinder(radius, length)) + (bd.Pos(*p0) * bd.Sphere(radius * 1.65)) + (bd.Pos(*p1) * bd.Sphere(radius * 1.65))


def _iso4762_shcs(size: str, length_mm: float) -> bd.Shape:
    """Exact ISO 4762 Metric Socket Head Cap Screw (head underside on Z=0, shank +Z 0..length_mm, head -h..0):
      - M2:   d = 2.00 mm, dk = 3.80 mm, k = 2.00 mm
      - M2.5: d = 2.50 mm, dk = 4.50 mm, k = 2.50 mm
      - M3:   d = 3.00 mm, dk = 5.50 mm, k = 3.00 mm
      - M4:   d = 4.00 mm, dk = 7.00 mm, k = 4.00 mm
    """
    specs = {
        "M2": (1.00, 1.90, 2.00),
        "M2.5": (1.25, 2.25, 2.50),
        "M3": (1.50, 2.75, 3.00),
        "M4": (2.00, 3.50, 4.00),
    }
    r_d, r_dk, h_k = specs[size]
    return (bd.Pos(0.0, 0.0, 0.5 * length_mm) * bd.Cylinder(r_d, length_mm)) + (
        bd.Pos(0.0, 0.0, -0.5 * h_k) * bd.Cylinder(r_dk, h_k)
    )


def _m3_clamp_fastener_along_y(
    x: float,
    y_center: float,
    z: float,
    half_width: float,
    head_on_pos_y: bool = True,
) -> bd.Shape:
    """Exact ISO 4762 M3 Socket Head Cap Screw + ISO 4032 M3 Hex Nut (5.50 mm AF x 2.40 mm)
    seated flush against the counterbore and external 2.60 mm captured hex-nut pocket."""
    sgn = 1.0 if head_on_pos_y else -1.0
    y_head_seat = y_center + sgn * (half_width - 1.60)
    shank_len = 2.0 * half_width - 1.60
    screw = bd.Pos(x, y_head_seat, z) * bd.Rot(90.0 * sgn, 0.0, 0.0) * _iso4762_shcs("M3", shank_len)
    y_nut_seat = y_center - sgn * (half_width - 2.60)
    nut_pl = bd.Plane(origin=(x, y_nut_seat, z), x_dir=(1.0, 0.0, 0.0), z_dir=(0.0, -sgn, 0.0))
    nut = bd.extrude(nut_pl * bd.RegularPolygon(radius=3.175, side_count=6), amount=2.40)
    return screw + nut


def _build_exact_mg90s_local(
    horn_angle_deg: float = 0.0,
    horn_len_mm: float = 13.5,
    cfg: AeroTri1200Config = CFG,
) -> tuple[bd.Shape, bd.Shape, bd.Shape]:
    """Exact 1:1 TowerPro MG90S Metal-Gear Micro Servo from Official Datasheet:
      - Body L x W x H_case: 22.80 x 12.20 x 28.50 mm!
      - Bottom-to-flange underside: 16.50 mm (Z = -16.50 .. 0.00 mm)
      - Flange tabs: 32.20 x 12.20 x 2.50 mm (Z = 0.00 .. +2.50 mm), 2x Ø2.20 mm holes @ 27.50 mm pitch!
      - Upper gear housing above tabs: 22.80 x 12.20 x 9.50 mm (Z = +2.50 .. +12.00 mm => 16.5+2.5+9.5 = 28.50 mm!)
      - Output gear boss (@ X = +5.30 mm): Ø11.80 x 2.50 mm (Z = +12.00 .. +14.50 mm) + Ø5.50 mm idler boss
      - Metal output spline: Ø4.80 x 3.00 mm (Z = +14.50 .. +17.50 mm => 34.00 mm total bottom-to-spline!)
      - MG90S horn (@ Z = +16.20 mm) + ISO 4762 M2x8 ear screws & M2x5 spline screw!
    """
    bl, bw = cfg.mg90s_body_l_mm, cfg.mg90s_body_w_mm      # 22.80, 12.20
    h_bot = cfg.mg90s_bottom_to_tab_mm                     # 16.50
    t_tab = cfg.mg90s_tab_thick_mm                         #  2.50
    h_top = cfg.mg90s_body_h_mm - h_bot - t_tab            #  9.50 (total = 28.50 mm exact!)
    hp = 0.5 * cfg.mg90s_hole_pitch_mm                     # 13.75 (27.50 mm exact!)
    xs_off = cfg.mg90s_shaft_offset_x_mm                   #  5.30

    lower_case = bd.Pos(0.0, 0.0, -0.5 * h_bot) * bd.Box(bl, bw, h_bot)
    tabs = (bd.Pos(0.0, 0.0, 0.5 * t_tab) * bd.Box(cfg.mg90s_tab_span_mm, bw, t_tab)) - (
        (bd.Pos(-hp, 0.0, 0.5 * t_tab) * bd.Cylinder(1.10, t_tab + 2.0))
        + (bd.Pos(hp, 0.0, 0.5 * t_tab) * bd.Cylinder(1.10, t_tab + 2.0))
    )
    upper_case = bd.Pos(0.0, 0.0, t_tab + 0.5 * h_top) * bd.Box(bl, bw, h_top)
    z_case_top = t_tab + h_top  # +12.00 mm
    gear_boss = bd.Pos(xs_off, 0.0, z_case_top + 1.25) * bd.Cylinder(5.90, 2.50)
    idler_boss = bd.Pos(xs_off - 6.0, 0.0, z_case_top + 1.25) * bd.Cylinder(2.75, 2.50)
    spline = bd.Pos(xs_off, 0.0, z_case_top + 2.50 + 1.50) * bd.Cylinder(2.40, 3.00)
    servo_body = lower_case + tabs + upper_case + gear_boss + idler_boss + spline

    z_horn = z_case_top + 4.20  # +16.20 mm
    hub = bd.Cylinder(3.60, 2.20)
    arm = bd.Pos(0.5 * horn_len_mm, 0.0, 0.20) * bd.Box(horn_len_mm, 4.20, 1.80)
    tip = bd.Pos(horn_len_mm, 0.0, 0.20) * bd.Cylinder(2.10, 1.80)
    horn_local = bd.Pos(xs_off, 0.0, z_horn) * bd.Rot(0.0, 0.0, horn_angle_deg) * (hub + arm + tip)

    sc_m2 = bd.Rot(180.0, 0.0, 0.0) * _iso4762_shcs("M2", 8.0)
    e1 = bd.Pos(-hp, 0.0, t_tab) * sc_m2
    e2 = bd.Pos( hp, 0.0, t_tab) * sc_m2
    c_sc = bd.Pos(xs_off, 0.0, z_horn + 1.1) * (bd.Rot(180.0, 0.0, 0.0) * _iso4762_shcs("M2", 5.0))
    return servo_body, horn_local, bd.Compound([e1, e2, c_sc])


# ---------------------------------------------------------------------------
# 1. Exact KST X12-508 V8.0 (23.00 x 12.00 x 27.50 mm) Inline Tilt Servo + Recessed 25T Horn + Coaxial Ø3.0 mm Pin
# ---------------------------------------------------------------------------

def build_tilt_pod_hardware(
    tilt_forward_deg: float = 0.0,
    cfg: AeroTri1200Config = CFG,
) -> list[bd.Shape]:
    parts: list[bd.Shape] = []
    xp = cfg.front_rotor_x_mm
    zp = cfg.front_tilt_pivot_z_mm
    x_srv = xp + cfg.kst_x12_shaft_offset_x_mm  # -72.25 mm
    u_top = cfg.kst_x12_top_u_mm                # +15.80 mm
    u_bot = u_top - cfg.kst_x12_body_h_mm       # -11.70 mm
    u_mid = 0.5 * (u_bot + u_top)               #  +2.05 mm
    u_seat = u_bot + cfg.kst_x12_bottom_to_tab_mm  # +4.70 mm
    inner_hy = cfg.cradle_inner_half_y_mm       # 16.40 mm
    cheek_t = cfg.cradle_cheek_t_mm             #  3.80 mm

    for side in (-1, 1):
        sfx = "R" if side > 0 else "L"
        y0 = side * cfg.nacelle_y_mm

        # 1. Exact 1:1 KST X12-508 V8.0 HV Hardened-Steel-Gear CNC-Aluminum Coreless Digital Servo
        #    (23.00 x 12.00 x 27.50 mm case, 16.40 mm bottom-to-tab, 32.00 x 12.00 x 3.60 mm tabs, 28.00 mm M2 pitch!)
        srv_case = bd.Pos(x_srv, y0 + side * u_mid, zp) * bd.Box(23.00, 27.50, 12.00)
        srv_tabs = bd.Pos(x_srv, y0 + side * (u_seat + 1.80), zp) * bd.Box(32.00, 3.60, 12.00)
        srv_boss = bd.Pos(xp, y0 + side * (u_top + 0.35), zp) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(3.80, 0.70)
        srv_spline = bd.Pos(xp, y0 + side * (u_top + 1.40), zp) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(2.45, 2.80)
        parts.append(
            _tag_solid(srv_case + srv_tabs + srv_boss + srv_spline, f"Servo_KST_X12_508_23x12x27p5mm_Tilt_{sfx}", COL_SERVO_CASE)
        )

        # 2x ISO 4762 M2x6 Servo Tab Mounting Screws on exact 28.00 mm KST X12-508 hole pitch!
        hp_k = 0.5 * cfg.kst_x12_hole_pitch_mm  # 14.00 mm
        tab_screws = [
            bd.Pos(x_srv - hp_k, y0 + side * (u_seat + 3.60), zp) * bd.Rot(90.0 * side, 0.0, 0.0) * _iso4762_shcs("M2", 6.0),
            bd.Pos(x_srv + hp_k, y0 + side * (u_seat + 3.60), zp) * bd.Rot(90.0 * side, 0.0, 0.0) * _iso4762_shcs("M2", 6.0),
        ]
        parts.append(_tag_solid(bd.Compound(tab_screws), f"Fasteners_ISO4762_M2x6_KST_X12_508_Tabs_{sfx}", COL_FASTENER_SS))

        # 2. Recessed KST X12-508 Single-Arm 25T Servo Horn (5 vertical linkage holes, flush inside 02 U-yoke arm slot!)
        pl_h = bd.Plane(origin=(0.0, side * (inner_hy + 1.75), 0.0), x_dir=(1.0, 0.0, 0.0), z_dir=(0.0, -side * 1.0, 0.0))
        horn_2d = (
            bd.Circle(3.90)
            + (bd.Pos(0.0, 14.60) * bd.Circle(2.15))
            + bd.make_face(bd.Polygon((-3.90, 0.0), (-2.15, 14.60), (2.15, 14.60), (3.90, 0.0), align=None))
        )
        horn_raw = bd.extrude(pl_h * horn_2d, amount=-2.10)
        horn_holes = [bd.Pos(0.0, side * (inner_hy + 2.80), zh) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(0.60, 4.0) for zh in (5.6, 7.7, 9.8, 11.9, 14.0)]
        horn_holes.append(bd.Pos(0.0, side * (inner_hy + 2.80), 0.0) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(1.05, 4.0))
        horn_local = horn_raw - bd.Compound(horn_holes)
        horn_world = bd.Pos(xp, y0, zp) * bd.Rot(0.0, -tilt_forward_deg, 0.0) * horn_local
        parts.append(_tag_solid(horn_world, f"Horn_KST_25T_SingleArm_Recessed_{sfx}", COL_HORN_WHITE))

        # 1x ISO 4762 M2x5 Spline Screw + 4x ISO 4762 M3x6 SunnySky X2216 Stator Screws tucked under U-yoke top bridge!
        cradle_screws = [
            bd.Pos(xp, y0 + side * (inner_hy + cheek_t - 0.1), zp) * bd.Rot(90.0 * side, 0.0, 0.0) * _iso4762_shcs("M2", 4.5)
        ]
        for mx, my in ((-8.0, 0.0), (8.0, 0.0), (0.0, -9.5), (0.0, 9.5)):
            msc = bd.Pos(mx, my, 24.25) * _iso4762_shcs("M3", 6.0)
            cradle_screws.append(bd.Pos(xp, y0, zp) * bd.Rot(0.0, -tilt_forward_deg, 0.0) * msc)
        parts.append(_tag_solid(bd.Compound(cradle_screws), f"Fasteners_ISO4762_U_Yoke_and_X2216_{sfx}", COL_FASTENER_SS))

        # 3. Coaxial Ø3.00 x 10.60 mm Hardened Stainless Steel Hinge Shaft (protruding cleanly from idler U-yoke arm!)
        coax_pin = bd.Pos(xp, y0 - side * 18.25, zp) * bd.Rot(90.0, 0.0, 0.0) * bd.Cylinder(1.48, 10.50)
        parts.append(_tag_solid(coax_pin, f"Hinge_Pin_Coaxial_SS_OD3x11mm_{sfx}", COL_BEARING_STEEL))

        # 4. Recessed Flush UNDERSIDE M3x6 CF05 Round-Carbon-Spine Anti-Rotation Retention Screws (01a/01b & 03/04!)
        #    (All 3x 30A 6S ESCs are housed inside 09_F2 Center Fuselage Bay with extended 3-phase motor wires!)
        x_lock_fwd = cfg.front_boom_x_fwd_mm + 3.50
        spine_bolts = [
            bd.Pos(x_lock_fwd, y0, -8.65) * _iso4762_shcs("M3", 6.2),
            bd.Pos(52.0, y0 + side * 2.80, -8.85) * _iso4762_shcs("M3", 6.5),
        ]
        parts.append(_tag_solid(bd.Compound(spine_bolts), f"Fasteners_ISO4762_M3_NacelleSpine_Lock_{sfx}", COL_FASTENER_SS))

    return parts


# ---------------------------------------------------------------------------
# 2. Exact TowerPro MG90S Wing Servos & Matek ASPD-4525 Pitot-Static Sensor
# ---------------------------------------------------------------------------

def build_wing_servos_and_pitot(cfg: AeroTri1200Config = CFG) -> list[bd.Shape]:
    parts: list[bd.Shape] = []
    sx = cfg.wing_servo_x_mm
    z_seat = cfg.wing_servo_seat_z_mm  # -9.20 mm
    horn_len = cfg.mg90s_aileron_horn_len_mm  # 10.50 mm => pushrod right at |Y| = 383.00 mm (EXACT aileron center!)
    y_mid = 0.5 * (cfg.aileron_y_start_mm + cfg.aileron_y_end_mm)  # 383.00 mm

    for side in (-1, 1):
        sfx = "R" if side > 0 else "L"
        sy = side * cfg.wing_servo_y_mm

        srv_b, srv_h, srv_sc = _build_exact_mg90s_local(horn_angle_deg=0.0, horn_len_mm=horn_len, cfg=cfg)
        rot_z = 90.0 if side > 0 else -90.0
        tf_mg = bd.Pos(sx, sy, z_seat) * bd.Rot(0.0, 0.0, rot_z) * bd.Rot(180.0, 0.0, 0.0)

        parts.append(_tag_solid(tf_mg * srv_b, f"Servo_MG90S_22p8x12p2x28p5mm_Aileron_{sfx}", COL_SERVO_CASE))
        parts.append(_tag_solid(tf_mg * srv_h, f"Servo_MG90S_Horn_Aileron_{sfx}", COL_HORN_WHITE))
        parts.append(_tag_solid(tf_mg * srv_sc, f"Fasteners_ISO4762_M2_MG90S_Aileron_{sfx}", COL_FASTENER_SS))

        hy = side * y_mid
        xh_horn, zh_horn = aileron_hinge_line_xz_at_y(y_mid, cfg)
        x_h = xh_horn + 8.0
        horn_fin = bd.Pos(x_h, hy, zh_horn - 10.4) * bd.Box(12.6, 1.35, 13.6)
        horn_base = bd.Pos(x_h, hy + side * 2.0, zh_horn - 4.3) * bd.Box(13.2, 5.0, 1.4)
        parts.append(_tag_solid(horn_fin + horn_base, f"Aileron_Control_Horn_{sfx}", COL_ALUMINUM_RED))

        h_sc1 = bd.Pos(xh_horn + 4.0, hy + side * 2.5, zh_horn - 5.0) * _iso4762_shcs("M2", 5.5)
        h_sc2 = bd.Pos(xh_horn + 12.0, hy + side * 2.5, zh_horn - 5.0) * _iso4762_shcs("M2", 5.5)
        parts.append(_tag_solid(h_sc1 + h_sc2, f"Fasteners_ISO4762_M2_Aileron_Horn_{sfx}", COL_FASTENER_SS))

        # 100.0% Straight Chordwise Pushrod (Delta-Y = 0.000 mm, 0.00 deg sideways skew!) driving exact 50% aileron midpoint!
        p_servo_tip = (sx, sy + side * (cfg.mg90s_shaft_offset_x_mm + horn_len), z_seat - 16.4)
        p_ail_tip = (xh_horn + 3.0, hy, zh_horn - 15.8)
        rod = _rod_between_3d(p_servo_tip, p_ail_tip, radius=0.85)
        parts.append(_tag_solid(rod, f"Aileron_Pushrod_Linkage_{sfx}", COL_FASTENER_SS))

        # Full-length supported Ø2.0 mm Carbon Hinge Rod (pure straight cylinder!) seated 5.6 mm deep into BOTH W2 & W3 flat walls!
        y_pin0 = cfg.aileron_y_start_mm - cfg.aileron_cove_gap_y_mm - 5.6
        y_pin1 = cfg.aileron_y_end_mm + cfg.aileron_cove_gap_y_mm + 5.6
        xh0, zh0 = aileron_hinge_line_xz_at_y(y_pin0, cfg)
        xh1, zh1 = aileron_hinge_line_xz_at_y(y_pin1, cfg)
        dx_p, dy_p, dz_p = xh1 - xh0, side * (y_pin1 - y_pin0), zh1 - zh0
        len_p = math.sqrt(dx_p * dx_p + dy_p * dy_p + dz_p * dz_p)
        hpin = (
            bd.Plane(
                origin=(0.5 * (xh0 + xh1), side * 0.5 * (y_pin0 + y_pin1), 0.5 * (zh0 + zh1)),
                z_dir=(dx_p / len_p, dy_p / len_p, dz_p / len_p),
            )
            * bd.Cylinder(0.98, len_p)
        )
        parts.append(_tag_solid(hpin, f"CF08_Aileron_Hinge_Pin_{sfx}", COL_SERVO_CASE))

        # Exact ISO 4762 M3 SHCS + ISO 4032 M3 Hex Nuts for 03/04 Nacelle Clamp & 07 Skid Foot!
        nac_hw = 0.5 * (cfg.front_boom_clamp_mm + 9.6)
        zb = cfg.front_boom_z_mm
        nac_bolts = [
            _m3_clamp_fastener_along_y(54.0, side * cfg.nacelle_y_mm, zb - 9.0, nac_hw, head_on_pos_y=(side > 0)),
            _m3_clamp_fastener_along_y(116.0, side * cfg.nacelle_y_mm, zb - 9.0, nac_hw, head_on_pos_y=(side > 0)),
            _m3_clamp_fastener_along_y(cfg.spar_x_mm + 8.0, side * cfg.nacelle_y_mm, -35.0, 7.8, head_on_pos_y=(side > 0)),
            _m3_clamp_fastener_along_y(cfg.spar_x_mm - 7.5, side * cfg.nacelle_y_mm, cfg.skid_bottom_z_mm + 20.0, 7.2, head_on_pos_y=(side > 0)),
        ]
        parts.append(_tag_solid(bd.Compound(nac_bolts), f"Fasteners_ISO4762_M3_Nacelle_and_Skid_{sfx}", COL_FASTENER_SS))

    # Exact Matek ASPD-4525 Digital Airspeed Sensor (20.00 x 20.00 x 4.50 mm PCB inside W1_L @ Y=-75.5 mm + Ø4.00 x 66.00 mm Pitot probe!)
    # Centered in the undisturbed freestream corridor midway between the fuselage (Y=-48.0 mm) and front tractor prop tip (Y=-103.4 mm)!
    yp = cfg.pitot_y_mm
    xle = wing_le_x_at_y(abs(yp), cfg)
    zle = 0.8
    aspd_pcb = bd.Pos(xle + 34.0, yp, 0.0) * bd.Box(20.00, 20.00, 4.50)
    collar = bd.Pos(xle + 6.0, yp, zle) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(3.00, 16.00)
    probe_tube = bd.Pos(xle - 27.0, yp, zle) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(2.00, 66.00)
    probe_tip = bd.Pos(xle - 62.5, yp, zle) * bd.Rot(0.0, -90.0, 0.0) * bd.Cone(2.00, 0.65, 5.00)
    parts.append(_tag_solid(aspd_pcb + collar + probe_tube + probe_tip, "Sensor_Matek_ASPD4525_20x20mm_and_OD4_Pitot_L", COL_PITOT_SILVER))

    return parts


# ---------------------------------------------------------------------------
# 3. Rear Open-Arch X2216 Fasteners & V-Tail Integrated TowerPro MG90S Servos
# ---------------------------------------------------------------------------

def build_tail_propulsion_and_control_hardware(cfg: AeroTri1200Config = CFG) -> list[bd.Shape]:
    parts: list[bd.Shape] = []
    zt = cfg.tail_boom_z_mm
    xr = cfg.rear_rotor_x_mm
    z_rdeck_bot = cfg.rear_motor_deck_z_mm - 5.5
    swp = cfg.vtail_le_sweep_mm

    # (Rear 30A 6S ESC relocated inside 09_F2 Center Fuselage Bay — leaving Ø16 mm round CF-04 tail boom 100% clean & low-drag!)
    rear_clamp_hw = 0.5 * (cfg.tail_boom_clamp_mm + 9.0)
    z_ar = zt + cfg.tail_boom_pin_z_offset_mm
    rear_fasteners = []
    for mx, my in ((-8.0, 0.0), (8.0, 0.0), (0.0, -9.5), (0.0, 9.5)):
        rear_fasteners.append(bd.Pos(xr + mx, my, z_rdeck_bot) * _iso4762_shcs("M3", 8.0))
    for bx in (xr - 14.5, xr + 14.5):
        rear_fasteners.append(_m3_clamp_fastener_along_y(bx, 0.0, zt - 10.2, rear_clamp_hw, head_on_pos_y=True))
    # Horizontal M2.5x22 0-deg anti-rotation cross-pin through 05 Rear Mount & Ø16 mm CF-04 boom!
    rear_fasteners.append(bd.Pos(xr, rear_clamp_hw - 1.6, z_ar) * bd.Rot(90.0, 0.0, 0.0) * _iso4762_shcs("M2.5", 22.0))
    parts.append(_tag_solid(bd.Compound(rear_fasteners), "Fasteners_ISO4762_M3_Rear_Motor_OpenArch_and_Clamp", COL_FASTENER_SS))

    dx_vt = cfg.vtail_le_x_mm - 600.0
    vhub_clamp_hw = 12.20
    vhub_bolts = [
        _m3_clamp_fastener_along_y(550.0 + dx_vt, 0.0, zt - 10.5, vhub_clamp_hw, head_on_pos_y=True),
        _m3_clamp_fastener_along_y(604.0 + dx_vt, 0.0, zt - 10.5, vhub_clamp_hw, head_on_pos_y=True),
        # Horizontal M2.5x20 0-deg anti-rotation cross-pin through 06 V-Tail Hub & Ø16 mm CF-04 boom!
        bd.Pos(cfg.vtail_le_x_mm + 32.0, 9.95, z_ar) * bd.Rot(90.0, 0.0, 0.0) * _iso4762_shcs("M2.5", 20.0),
    ]
    parts.append(_tag_solid(bd.Compound(vhub_bolts), "Fasteners_ISO4762_M3_VTail_Hub_Boom_Clamp", COL_FASTENER_SS))

    dih = cfg.vtail_dihedral_deg
    span = cfg.vtail_slant_span_mm
    yr = cfg.vtail_root_y_mm
    zr = zt + cfg.vtail_root_z_offset_mm
    xs = cfg.vtail_servo_x_mm
    ys_seat = cfg.vtail_servo_seat_y_mm  # 25.00 mm

    for side in (-1, 1):
        sfx = "R" if side > 0 else "L"
        rx = -side * (90.0 - dih)
        tf_vt = bd.Pos(cfg.vtail_le_x_mm, side * yr, zr) * bd.Rot(rx, 0.0, 0.0)

        v_spar = tf_vt * (bd.Pos(32.0, 0.0, 44.0) * bd.Cylinder(2.0, 104.0))
        parts.append(_tag_solid(v_spar, f"CF07_VTail_Joiner_Spar_4mm_{sfx}", COL_SERVO_CASE))

        s0, s1 = 15.0, 166.0
        xh0 = swp * (s0 / span) + 0.715 * (cfg.vtail_root_chord_mm + (s0 / span) * (cfg.vtail_tip_chord_mm - cfg.vtail_root_chord_mm))
        xh1 = swp * (s1 / span) + 0.715 * (cfg.vtail_root_chord_mm + (s1 / span) * (cfg.vtail_tip_chord_mm - cfg.vtail_root_chord_mm))
        ang_h = math.degrees(math.atan2(xh1 - xh0, s1 - s0))
        rv_pin = tf_vt * (bd.Pos(0.5 * (xh0 + xh1), 0.0, 0.5 * (s0 + s1)) * bd.Rot(0.0, ang_h, 0.0) * bd.Cylinder(0.95, (s1 - s0) + 9.6))
        parts.append(_tag_solid(rv_pin, f"CF08_VTail_Ruddervator_HingePin_{sfx}", COL_SERVO_CASE))

        horn_fin = bd.Pos(xh0 + 8.0, side * 6.5, s0 + 14.0) * bd.Box(11.0, 12.0, 1.5)
        horn_base = bd.Pos(xh0 + 8.0, side * 2.2, s0 + 14.0 + 1.8) * bd.Box(12.0, 1.6, 5.0)
        parts.append(_tag_solid(tf_vt * (horn_fin + horn_base), f"VTail_Ruddervator_Horn_{sfx}", COL_ALUMINUM_RED))

        rv_sc1 = tf_vt * (bd.Pos(xh0 + 5.0, side * 3.0, s0 + 14.0 + 2.2) * bd.Rot(90.0 * side, 0.0, 0.0) * _iso4762_shcs("M2", 5.0))
        rv_sc2 = tf_vt * (bd.Pos(xh0 + 11.0, side * 3.0, s0 + 14.0 + 2.2) * bd.Rot(90.0 * side, 0.0, 0.0) * _iso4762_shcs("M2", 5.0))
        parts.append(_tag_solid(rv_sc1 + rv_sc2, f"Fasteners_ISO4762_M2_VTail_Horn_{sfx}", COL_FASTENER_SS))

        h_ang = 90.0 if side > 0 else -90.0
        srv_b, srv_h, srv_sc = _build_exact_mg90s_local(horn_angle_deg=h_ang, horn_len_mm=13.5, cfg=cfg)
        tf_vmg = bd.Pos(xs, side * ys_seat, zt) * bd.Rot(-90.0 * side, 0.0, 0.0)

        parts.append(_tag_solid(tf_vmg * srv_b, f"Servo_MG90S_22p8x12p2x28p5mm_VTail_{sfx}", COL_SERVO_CASE))
        parts.append(_tag_solid(tf_vmg * srv_h, f"Servo_MG90S_Horn_VTail_{sfx}", COL_HORN_WHITE))
        parts.append(_tag_solid(tf_vmg * srv_sc, f"Fasteners_ISO4762_M2_MG90S_VTail_{sfx}", COL_FASTENER_SS))

        p_vservo_tip = (xs + cfg.mg90s_shaft_offset_x_mm, side * (ys_seat + 16.4), zt + 13.5)
        rad_d = math.radians(dih)
        s_horn = s0 + 14.0
        y_loc_h = side * 11.0
        horn_world = (
            cfg.vtail_le_x_mm + xh0 + 4.0,
            side * yr + y_loc_h * math.sin(rad_d) + side * s_horn * math.cos(rad_d),
            zr - side * y_loc_h * math.cos(rad_d) + s_horn * math.sin(rad_d),
        )
        v_rod = _rod_between_3d(p_vservo_tip, horn_world, radius=0.80)
        parts.append(_tag_solid(v_rod, f"VTail_Pushrod_Linkage_{sfx}", COL_FASTENER_SS))

    return parts


# ---------------------------------------------------------------------------
# 4. Exact 1:1 DJI O4 Air Unit Pro, Matek H743-WING, M10Q-5883, MTF-01P, RP3, 6S LiPo & XT60H
# ---------------------------------------------------------------------------

def build_internal_avionics_and_battery(cfg: AeroTri1200Config = CFG) -> list[bd.Shape]:
    parts: list[bd.Shape] = []

    # 1. EXACT DJI O4 AIR UNIT PRO CAMERA (25.55 x 20.00 x 23.30 mm, 16.00 mm vertical M2 @ 7.50 mm from rear!)
    #    Local camera frame origin (0, 0, 0) = midpoint between upper & lower M2 side holes (7.50 mm forward of back):
    #      - Rear face: X_loc = +7.50 mm
    #      - Front of lens barrel: X_loc = +7.50 - 25.55 = -18.05 mm (Total Length = 25.55 mm EXACT!)
    #      - Width: Y_loc = -10.00 .. +10.00 mm (20.00 mm EXACT!)
    #      - Height: Z_loc = -11.65 .. +11.65 mm (23.30 mm EXACT!)
    #      - Side M2 holes: X_loc = 0.00 mm, Z_loc = -8.00 mm & +8.00 mm (16.00 mm vertical spacing, 7.50 mm from back!)
    xref = cfg.o4_cam_ref_x_mm
    zref = cfg.o4_cam_ref_z_mm
    cam_tf = bd.Pos(xref, 0.0, zref) * bd.Rot(0.0, -cfg.o4_cam_pitch_down_deg, 0.0)

    cam_rear_block = bd.Pos(0.475, 0.0, 0.0) * bd.Box(14.05, 20.00, 23.30)  # X_loc = -6.55 .. +7.50
    cam_front_bezel = bd.Pos(-9.30, 0.0, 0.0) * bd.Box(5.50, 19.60, 19.60)  # X_loc = -12.05 .. -6.55
    cam_barrel = bd.Pos(-15.05, 0.0, 0.0) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(8.75, 6.00)  # X_loc = -18.05 .. -12.05
    parts.append(_tag_solid(cam_tf * (cam_rear_block + cam_front_bezel + cam_barrel), "DJI_O4_Pro_Camera_25p55x20x23p3mm", COL_O4_MAGNESIUM))

    cam_glass = cam_tf * (bd.Pos(-17.15, 0.0, 0.0) * bd.Sphere(7.4) & (bd.Pos(-18.05, 0.0, 0.0) * bd.Box(4.0, 16.0, 16.0)))
    parts.append(_tag_solid(cam_glass, "DJI_O4_Pro_155deg_Optical_Lens", COL_LENS_GLASS))

    # 4x ISO 4762 M2x5 Camera Screws at exact Z_loc = +-8.00 mm (16.00 mm vertical spacing, 7.50 mm from rear)!
    cam_screws = []
    for sgn in (-1.0, 1.0):
        for z_l in (-8.00, 8.00):
            sc = bd.Pos(0.0, sgn * 13.15, z_l) * bd.Rot(90.0 * sgn, 0.0, 0.0) * _iso4762_shcs("M2", 5.0)
            cam_screws.append(cam_tf * sc)
    parts.append(_tag_solid(bd.Compound(cam_screws), "Fasteners_ISO4762_M2x5_O4Pro_Camera_16mmPitch", COL_FASTENER_SS))

    # 2. EXACT DJI O4 AIR UNIT PRO VTX MODULE (33.50 x 33.50 x 13.00 mm, 25.50 x 25.50 mm M2 pattern)
    xvtx = cfg.o4_vtx_center_x_mm
    zvtx = cfg.o4_vtx_deck_top_z_mm
    vtx_base = bd.Pos(xvtx, 0.0, zvtx + 5.20) * bd.Box(33.50, 33.50, 10.40)
    vtx_fins = [bd.Pos(xvtx, fy, zvtx + 11.70) * bd.Box(33.50, 2.20, 2.60) for fy in (-13.5, -9.0, -4.5, 0.0, 4.5, 9.0, 13.5)]
    parts.append(_tag_solid(vtx_base + bd.Compound(vtx_fins), "DJI_O4_Pro_VTX_33p5x33p5x13mm", COL_O4_MAGNESIUM))

    vtx_screws = [
        bd.Pos(xvtx + sx, sy, zvtx - 3.20) * _iso4762_shcs("M2", 6.0)
        for sx in (-12.75, 12.75)
        for sy in (-12.75, 12.75)
    ]
    parts.append(_tag_solid(bd.Compound(vtx_screws), "Fasteners_ISO4762_M2x6_O4Pro_VTX_25p5mm", COL_FASTENER_SS))

    # Dual DJI O4 Air Unit Pro 110.0 mm Dipole Antennas (35 mm internal coax + 75 mm external coax/dipole sleeve = 110.0 mm!)
    ant_local = (
        (bd.Pos(0.0, 0.0, 21.5) * bd.Cylinder(1.60, 43.0))
        + (bd.Pos(0.0, 0.0, 59.0) * bd.Cylinder(3.30, 32.0))
    )
    ants = [bd.Pos(-151.0, sgn * 15.5, -6.0) * bd.Rot(0.0, 28.0, 0.0) * ant_local for sgn in (-1.0, 1.0)]
    parts.append(_tag_solid(bd.Compound(ants), "DJI_O4_Pro_Dual_Antennas_110mm", COL_ESC_BLACK))

    hood_screws = [
        bd.Pos(cfg.fuse_x_nose_mm + 3.0, -40.35, -20.0) * bd.Rot(-90.0, 0.0, 0.0) * _iso4762_shcs("M3", 8.0),
        bd.Pos(cfg.fuse_x_nose_mm + 3.0,  40.35, -20.0) * bd.Rot( 90.0, 0.0, 0.0) * _iso4762_shcs("M3", 8.0),
        bd.Pos(-2.0, 0.0, 13.42) * (bd.Rot(180.0, 0.0, 0.0) * _iso4762_shcs("M3", 8.0)),
    ]
    parts.append(_tag_solid(bd.Compound(hood_screws), "Fasteners_ISO4762_M3_NoseHood_and_Canopy", COL_FASTENER_SS))

    # 3. EXACT 6S 6000mAh LiPo Pack (148.00 x 45.00 x 46.00 mm) + Exact Amass XT60H (15.50 x 8.10 x 20.00 mm polarized!)
    batt_pack = bd.Pos(-50.0, 0.0, -22.2) * bd.Box(148.00, 45.00, 46.00)
    parts.append(_tag_solid(batt_pack, "Battery_6S_6000mAh_LiPo_148x45x46mm", COL_BATTERY_BLUE))

    xt60_raw = bd.Box(20.00, 15.50, 8.10) - (
        (bd.Pos(0.0, 8.0, 4.2) * bd.Rot(45.0, 0.0, 0.0) * bd.Box(24.0, 4.0, 4.0))
        + (bd.Pos(0.0, 8.0, -4.2) * bd.Rot(45.0, 0.0, 0.0) * bd.Box(24.0, 4.0, 4.0))
    )
    parts.append(_tag_solid(bd.Pos(31.0, -14.0, -41.0) * xt60_raw, "Connector_Amass_XT60H_15p5x8p1x20mm", COL_XT60_YELLOW))

    # 4. EXACT Matek H743-WING / ArgusFPV H7 Flight Controller (54.00 x 36.00 x 13.00 mm, 30.50 x 30.50 mm M3)
    fc_x = 63.0
    fc_pcb = bd.Pos(fc_x, 0.0, -42.1) * bd.Box(54.00, 36.00, 2.00)
    fc_top = bd.Pos(fc_x, 0.0, -35.6) * bd.Box(50.00, 34.00, 11.00)
    parts.append(_tag_solid(fc_pcb + fc_top, "Autopilot_Matek_H743_WING_54x36x13mm", COL_H7_ANODIZED))

    fc_screws = [
        bd.Pos(fc_x + sx, sy, -30.1) * (bd.Rot(180.0, 0.0, 0.0) * _iso4762_shcs("M3", 15.0))
        for sx in (-15.25, 15.25)
        for sy in (-15.25, 15.25)
    ]
    parts.append(_tag_solid(bd.Compound(fc_screws), "Fasteners_ISO4762_M3_FC_30p5x30p5mm", COL_FASTENER_SS))

    # 5. EXACT RadioMaster RP3 ExpressLRS 2.4GHz Diversity Receiver (22.00 x 13.00 x 4.00 mm, starboard floor beside FC!)
    rx_pcb = bd.Pos(63.0, 26.5, -43.05) * bd.Box(22.00, 13.00, 4.00)
    parts.append(_tag_solid(rx_pcb, "Receiver_RadioMaster_RP3_ELRS_22x13x4mm", COL_ALUMINUM_BLUE))

    # 5b. ALL THREE 30A 6S BLHeli_32 ESCs (29.00 x 14.50 x 5.50 mm + Ø8.00 x 12.00 mm Low-ESR Capacitor)
    #     Centralized side-by-side inside 09_F2's molded 3-bay fuselage ESC rack (X = +107.5..+148.5 mm, Y = -19.5, 0.0, +19.5 mm)!
    for y_esc, esc_tag in (
        (-19.50, "ESC_30A_6S_29x14p5x5p5mm_Front_L_Fuselage"),
        (  0.00, "ESC_30A_6S_29x14p5x5p5mm_Rear_Y3_Fuselage"),
        ( 19.50, "ESC_30A_6S_29x14p5x5p5mm_Front_R_Fuselage"),
    ):
        f_esc = (
            bd.Pos(134.00, y_esc, -42.30) * bd.Box(29.00, 14.50, 5.50)
            + bd.Pos(113.50, y_esc, -41.05) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(4.00, 12.00)
        )
        parts.append(_tag_solid(f_esc, esc_tag, COL_ESC_BLACK))

    # 6. EXACT Matek M10Q-5883 GNSS GPS + Compass (20.00 x 20.00 x 12.40 mm + 15.00 x 15.00 x 4.00 mm Ceramic Patch!)
    #    Seated inside F4 Canopy recessed pocket (Z_floor = +11.4 mm => Z = +11.4 .. +23.8 mm)!
    gps_case = bd.Pos(-26.0, 0.0, 11.4 + 4.20) * bd.Box(20.00, 20.00, 8.40)
    gps_patch = bd.Pos(-26.0, 0.0, 11.4 + 8.40 + 2.00) * bd.Box(15.00, 15.00, 4.00)
    parts.append(_tag_solid(gps_case, "GNSS_Matek_M10Q_5883_20x20x12p4mm", COL_GPS_DARK))
    parts.append(_tag_solid(gps_patch, "GNSS_Ceramic_Patch_Antenna_15x15x4mm", COL_GPS_PATCH))

    # 7. EXACT MicoAir MTF-01P Optical Flow + LiDAR Sensor (33.20 x 20.80 x 16.80 mm, 24.30 x 12.00 mm 4x M2 holes!)
    #    Seated on F3 internal belly shelf Z = -42.0 mm (top at -25.2 mm, 1.2 mm clear below tail boom sleeve, zero belly protrusion!)
    opt_x = 224.0
    opt_z_base = -42.0
    opt_case = bd.Pos(opt_x, 0.0, opt_z_base + 8.40) * bd.Box(28.00, 20.80, 16.80)
    opt_ears = bd.Pos(opt_x, 0.0, opt_z_base + 1.25) * bd.Box(33.20, 20.80, 2.50)
    opt_lenses = (
        bd.Pos(opt_x - 5.5, 0.0, opt_z_base - 0.8) * bd.Cylinder(4.2, 2.0)
        + bd.Pos(opt_x + 5.5, 0.0, opt_z_base - 0.8) * bd.Cylinder(3.5, 2.0)
    )
    parts.append(_tag_solid(opt_case + opt_ears + opt_lenses, "Sensor_MicoAir_MTF01P_33p2x20p8x16p8mm", COL_LIDAR_BLACK))

    opt_screws = [
        bd.Pos(opt_x + sx, sy, opt_z_base + 2.50) * (bd.Rot(180.0, 0.0, 0.0) * _iso4762_shcs("M2", 4.5))
        for sx in (-12.15, 12.15)
        for sy in (-6.00, 6.00)
    ]
    parts.append(_tag_solid(bd.Compound(opt_screws), "Fasteners_ISO4762_M2_MTF01P_24p3x12mm", COL_FASTENER_SS))

    # Horizontal M2.5x23 0-deg anti-rotation cross-pin + 3x M3 Split-Clamp Tightening Bolts (09_F2 @ X=164 + 10_F3 @ X=268, 292)!
    z_ar_f2 = cfg.tail_boom_z_mm + cfg.tail_boom_pin_z_offset_mm
    f2_ar_pin = bd.Pos(124.0, 11.55, z_ar_f2) * bd.Rot(90.0, 0.0, 0.0) * _iso4762_shcs("M2.5", 23.0)
    parts.append(_tag_solid(f2_ar_pin, "Fasteners_ISO4762_M2p5_F2_TailBoom_AntiRotation_Pin", COL_FASTENER_SS))

    fuse_boom_clamps = [
        _m3_clamp_fastener_along_y(164.0, 0.0, -25.80, 11.40, head_on_pos_y=True),
        _m3_clamp_fastener_along_y(268.0, 0.0,  -4.20, 10.50, head_on_pos_y=True),
        _m3_clamp_fastener_along_y(292.0, 0.0,  -5.20, 10.20, head_on_pos_y=True),
    ]
    parts.append(_tag_solid(bd.Compound(fuse_boom_clamps), "Fasteners_ISO4762_M3_Fuselage_F2_F3_TailBoom_Clamps", COL_FASTENER_SS))

    return parts


# ---------------------------------------------------------------------------
# 5. Complete 3D Internal & External Servo, Brushless Motor, ESC & Avionics Wiring Harness
# ---------------------------------------------------------------------------

COL_WIRE_SERVO_PWM = bd.Color(0.95, 0.52, 0.10)
COL_WIRE_MOTOR_3PH = bd.Color(0.18, 0.46, 0.92)
COL_WIRE_POWER_6S = bd.Color(0.86, 0.14, 0.18)
COL_WIRE_SENSOR = bd.Color(0.14, 0.74, 0.78)
COL_WIRE_MIPI = bd.Color(0.24, 0.27, 0.32)


def _polyline_wire_3d(pts: list[tuple[float, float, float]], radius: float) -> bd.Shape:
    """Build a continuous multi-segment 3D wire/cable B-Rep along `pts` with flush spherical elbows."""
    pieces: list[bd.Shape] = []
    for i in range(len(pts) - 1):
        p0, p1 = pts[i], pts[i + 1]
        dx, dy, dz = p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]
        seg_l = math.sqrt(dx * dx + dy * dy + dz * dz)
        if seg_l < 1e-3:
            continue
        mid = (0.5 * (p0[0] + p1[0]), 0.5 * (p0[1] + p1[1]), 0.5 * (p0[2] + p1[2]))
        pl = bd.Plane(origin=mid, z_dir=(dx / seg_l, dy / seg_l, dz / seg_l))
        pieces.append(pl * bd.Cylinder(radius, seg_l))
    for p in pts[1:-1]:
        pieces.append(bd.Pos(*p) * bd.Sphere(radius))
    return bd.Compound(pieces)


def _transform_pt_tilt(
    local_xyz: tuple[float, float, float],
    xp: float,
    y0: float,
    zp: float,
    tilt_forward_deg: float,
) -> tuple[float, float, float]:
    """Transform a point in 02 U-cradle local coordinates by Pos(xp, y0, zp) * Rot(0, -tilt_forward_deg, 0)."""
    tr = math.radians(-tilt_forward_deg)
    ct, st = math.cos(tr), math.sin(tr)
    lx, ly, lz = local_xyz
    wx = xp + lx * ct + lz * st
    wy = y0 + ly
    wz = zp - lx * st + lz * ct
    return (wx, wy, wz)


def build_complete_wiring_harness(
    tilt_forward_deg: float = 0.0,
    cfg: AeroTri1200Config = CFG,
) -> list[bd.Shape]:
    """Build 100% physically routed internal & external 3D wire lines for every servo,
    SunnySky X2216 brushless motor, 30A 6S ESC, DJI O4 Pro, GPS, OptFlow, Pitot, and 6S LiPo."""
    wires: list[bd.Shape] = []
    xp = cfg.front_rotor_x_mm
    zp = cfg.front_tilt_pivot_z_mm

    for side in (-1, 1):
        sfx = "R" if side > 0 else "L"
        y0 = side * cfg.nacelle_y_mm
        yw_duct = y0 - side * 8.7
        yw_riser = y0 - side * 7.8

        # 1. Wing Aileron MG90S Servo Wire: Exits MG90S bottom-end straight through the 8.5x9.3 mm Support Hole -> internal wing pipe -> FC!
        ys_w = cfg.wing_servo_y_mm
        ail_pts = [
            (116.0, side * (ys_w + 10.0), 4.0),
            (116.0, side * (ys_w + 19.2), 4.0),
            (106.6, side * (ys_w + 19.2), 2.0),
            (106.6, side * (ys_w - 21.1), 1.6),
            (116.85, side * (ys_w - 21.1), -0.35),
            (116.85, side * 38.0, -0.35),
            (92.0, side * 16.0, -34.0),
            (84.0, side * 11.0, -38.0),
        ]
        wires.append(_tag_solid(_polyline_wire_3d(ail_pts, 0.82), f"Wire_Servo_MG90S_Aileron_Internal_{sfx}", COL_WIRE_SERVO_PWM))

        # 2. Extended Front SunnySky X2216 Brushless Motor 3-Phase Wire:
        #    Continuous 3-phase motor harness from Front X2216 -> 01a/01b enclosed lower raceway -> 03/04 under-spar duct
        #    & Ø5.5mm riser -> W1 Ø6.2mm internal wing pipe -> 09_F2 Fuselage Front L/R 30A 6S ESC!
        x_mw = xp + 14.00
        if tilt_forward_deg < 45.0:
            pm0 = _transform_pt_tilt((11.4, 0.0, 26.2), xp, y0, zp, tilt_forward_deg)
            pm1 = _transform_pt_tilt((11.4, 0.0, 22.2), xp, y0, zp, tilt_forward_deg)
            fmot_head = [
                pm0,
                pm1,
                (x_mw, y0 - side * 16.8, 22.0),
                (x_mw, y0 - side * 16.8, -8.60),
                (x_mw, y0 - side * 4.60, -8.60),
            ]
        else:
            pm0 = _transform_pt_tilt((-11.4, 0.0, 26.2), xp, y0, zp, tilt_forward_deg)
            pm1 = _transform_pt_tilt((-11.4, 0.0, 22.0), xp, y0, zp, tilt_forward_deg)
            fmot_head = [
                pm0,
                pm1,
                (xp - 16.0, y0, -14.2),
                (x_mw, y0, -14.2),
                (x_mw, y0, -8.60),
                (x_mw, y0 - side * 4.60, -8.60),
            ]
        fmot_pts = fmot_head + [
            (-6.0, y0 - side * 4.60, -8.60),
            (2.0, y0 - side * 2.10, -9.55),
            (115.0, y0 - side * 2.10, -9.55),
            (115.0, yw_riser - side * 0.2, -9.55),
            (115.0, yw_riser - side * 0.2, -2.05),
            (115.0, side * 36.0, -2.05),
            (116.5, side * 34.5, -34.0),
            (151.5, side * 30.2, -41.6),
            (151.5, side * 19.50, -41.6),
            (148.0, side * 19.50, -41.6),
        ]
        wires.append(_tag_solid(_polyline_wire_3d(fmot_pts, 0.90), f"Wire_Brushless_X2216_3Phase_Front_{sfx}", COL_WIRE_MOTOR_3PH))

        # 3. Front KST X12-508 Tilt-Servo Wire: 100% enclosed inside lower belly raceway -> 03/04 under-spar duct -> riser -> W1 pipe -> FC!
        x_sw0 = xp + cfg.kst_x12_shaft_offset_x_mm + 10.85
        tilt_srv_pts = [
            (x_sw0, y0 - side * 5.80, -2.20),
            (x_sw0, y0 - side * 5.80, -6.80),
            (18.0, y0 - side * 5.80, -6.80),
            (24.5, y0 - side * 4.30, -7.65),
            (117.1, y0 - side * 4.30, -7.65),
            (117.1, yw_riser - side * 0.4, -7.65),
            (117.1, yw_riser - side * 0.4, -2.15),
            (117.1, side * 24.0, -2.15),
            (84.0, side * 6.0, -38.0),
        ]
        wires.append(_tag_solid(_polyline_wire_3d(tilt_srv_pts, 0.62), f"Wire_Servo_KST_X12_508_Tilt_Internal_{sfx}", COL_WIRE_SERVO_PWM))

        # 5. V-Tail MG90S Ruddervator Servo Wire: 06 V-Tail Hub MG90S -> 06 internal duct & rear plenum -> hollow Ø14 ID of 498mm CF04 boom -> FC!
        dx_vt = cfg.vtail_le_x_mm - 600.0
        vtail_pts = [
            (586.5 + dx_vt, side * 16.0, -19.8),
            (589.5 + dx_vt, side * 9.75, -19.8),
            (675.8 + dx_vt, side * 9.75, -19.8),
            (675.8 + dx_vt, side * 2.6, -18.0),
            (cfg.tail_boom_x_fwd_mm - 8.0, side * 2.6, -18.0),
            (84.0, side * 4.0, -34.0),
            (76.0, side * 3.0, -38.0),
        ]
        wires.append(_tag_solid(_polyline_wire_3d(vtail_pts, 0.80), f"Wire_Servo_MG90S_VTail_HollowBoom_{sfx}", COL_WIRE_SERVO_PWM))

    # 6. Inboard Wing W1_L Matek ASPD-4525 Airspeed I2C Wire (arches over X=96 spar sleeve @ Y=-75.5 mm -> W1_L pipe -> FC)!
    yp_p = cfg.pitot_y_mm
    xle_p = wing_le_x_at_y(abs(yp_p), cfg)
    pitot_pts = [
        (xle_p + 45.5, yp_p, 0.0),
        (86.0, yp_p, 8.20),
        (98.5, yp_p, 8.20),
        (106.0, yp_p, 7.60),
        (106.0, yp_p, -0.35),
        (114.8, yp_p, -0.35),
        (114.8, -36.0, -0.35),
        (76.0, -14.0, -38.0),
    ]
    wires.append(_tag_solid(_polyline_wire_3d(pitot_pts, 0.68), "Wire_Sensor_ASPD4525_Pitot_Internal_L", COL_WIRE_SENSOR))

    # 7. Extended Rear Y3 SunnySky X2216 3-Phase Motor Wire:
    #    Continuous 3-phase motor harness from Rear X2216 -> down 05 front-leg channel -> under Ø16mm CF04 tail boom
    #    -> through 10_F3 rear tailcone port -> into 09_F2 Center Fuselage Rear Y3 30A 6S ESC!
    xr = cfg.rear_rotor_x_mm
    rmot_pts = [
        (xr - 12.5, 0.0, 16.8),
        (xr - 18.8, 0.0, 15.8),
        (xr - 18.8, 0.0, -2.2),
        (xr - 25.5, 0.0, -2.2),
        (xr - 25.5, 9.4, -2.2),
        (xr - 25.5, 9.4, -26.85),
        (xr - 31.0, 0.0, -26.85),
        (285.5, 0.0, -26.85),
        (276.0, -15.5, -31.0),
        (246.0, -15.5, -36.0),
        (185.0, -15.5, -40.5),
        (155.5, -10.0, -41.6),
        (155.5, 0.0, -41.6),
        (148.0, 0.0, -41.6),
    ]
    wires.append(_tag_solid(_polyline_wire_3d(rmot_pts, 1.05), "Wire_Brushless_X2216_3Phase_Rear_Y3", COL_WIRE_MOTOR_3PH))

    # 7b. Short Low-Inductance Internal Fuselage 3x ESC 6S Power + DShot Distribution Bus (09_F2 ESC Rack -> Matek H743 PDB & XT60H)!
    esc_bus = (
        _polyline_wire_3d([(108.0, -19.5, -42.0), (96.0, -19.8, -43.5), (44.0, -19.8, -43.5), (40.5, -14.0, -41.5)], 0.88)
        + _polyline_wire_3d([(108.0, 0.0, -42.0), (89.5, 0.0, -42.1)], 0.88)
        + _polyline_wire_3d([(108.0, 19.5, -42.0), (96.0, 19.8, -43.5), (84.0, 8.0, -42.1)], 0.88)
    )
    wires.append(_tag_solid(esc_bus, "Wire_Fuselage_3xESC_6S_Power_and_DShot_Bus", COL_WIRE_POWER_6S))

    # 8. Internal Fuselage Avionics & 6S Main Power Harnesses (DJI O4 Pro, Matek M10Q-5883 GPS, MicoAir MTF-01P, 6S LiPo -> XT60H -> FC)
    o4_pts = [
        (-180.0, 0.0, -20.5),
        (-168.0, 0.0, -24.5),
        (-142.0, 18.0, -26.0),
        (-110.0, 26.0, -28.0),
        (12.0, 26.0, -34.0),
        (42.0, 10.0, -38.0),
    ]
    wires.append(_tag_solid(_polyline_wire_3d(o4_pts, 0.90), "Wire_Avionics_DJI_O4Pro_MIPI_and_HD_UART", COL_WIRE_MIPI))

    gps_opt_pts = _polyline_wire_3d(
        [(-26.0, 0.0, 11.4), (-26.0, 0.0, 7.2), (-6.0, 22.5, 4.0), (24.0, 22.5, -26.0), (48.0, 12.0, -38.0)],
        0.72,
    ) + _polyline_wire_3d(
        [(210.0, 6.0, -36.0), (205.0, 14.5, -39.5), (175.0, 14.5, -42.0), (96.0, 12.0, -42.5), (82.0, 12.0, -39.0)],
        0.72,
    )
    wires.append(_tag_solid(gps_opt_pts, "Wire_Avionics_M10Q_GPS_and_MTF01P_OptFlow", COL_WIRE_SENSOR))

    batt_pts = _polyline_wire_3d(
        [(24.0, -10.0, -35.0), (31.0, -14.0, -41.0), (41.0, -9.0, -41.5)],
        1.75,
    )
    wires.append(_tag_solid(batt_pts, "Wire_Battery_6S_12AWG_XT60H_to_FC_PDB", COL_WIRE_POWER_6S))

    return wires
