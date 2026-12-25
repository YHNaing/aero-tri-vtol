# Aero-Tri 1200 (`1200.0 mm` Wingspan) — 100% Regular PETG STL & Carbon Build Guide

Complete 1:1 3D-printable STL part suite and full assembled digital-twin STLs for the **Aero-Tri 1200** (`1200.0 mm` projected wingspan, Y3 vectored tilt-rotor VTOL UAV with `110°` V-tail, Whitcomb blended winglets, and flush fixed-camera nose dome).

---

## 1. Directory Layout

```text
cad/stl_1200mm/
├── assembled/
│   ├── AeroTri_1200_Complete_Drone_Hover.stl         # Unified watertight 1:1 drone in VTOL Hover mode
│   ├── AeroTri_1200_Complete_Drone_Cruise.stl        # Unified watertight 1:1 drone in 90-deg Cruise + folded rear prop
│   └── AeroTri_1200_Structural_Skeleton_Hover.step   # OpenCASCADE B-Rep STEP of structural clamps + carbon skeleton
├── structural_petg/                                  # 8 multi-wall structural PETG parts (4-5 walls, 45-50% gyroid)
│   ├── 01a_Front_Tilt_Servo_Hinge_Mount_L.stl        # Print 1x (Left 35kg servo pocket + opposite M4 hinge ear)
│   ├── 01b_Front_Tilt_Servo_Hinge_Mount_R.stl        # Print 1x (Right 35kg servo pocket + opposite M4 hinge ear)
│   ├── 02_Front_Motor_Direct_Hinge_Cradle_x2.stl     # Print 2x (Direct 25T disc-horn + M4 double-shear motor U-cradle)
│   ├── 03_Nacelle_Spar_Boom_Gear_Clamp_L.stl         # Print 1x (Left wing-faired spar + 12x12 boom + OD 8 gear clamp)
│   ├── 04_Nacelle_Spar_Boom_Gear_Clamp_R.stl         # Print 1x (Right wing-faired spar + 12x12 boom + OD 8 gear clamp)
│   ├── 05_Rear_Motor_Boom_Mount_x1.stl               # Print 1x (Rear folding motor mount on 14x14 tail boom)
│   ├── 06_VTail_110deg_Boom_Hub_x1.stl               # Print 1x (110-deg V-tail root clamp + tail skid + 4mm joiners)
│   └── 07_Landing_Gear_Foot_x2.stl                   # Print 2x (Shock-dispersing skid feet for OD 8 mm front legs)
├── singlewall_petg/                                  # 20 ribbed 0.42 mm single-wall Regular PETG skin parts (all <= 180 mm!)
│   ├── 08_Fuselage_F1_FixedCam_NoseDome.stl          # 115.0 mm tall (-10 deg flush camera viewport + damper shelf)
│   ├── 09_Fuselage_F2_Center_WingSpar_Bay.stl        # 148.0 mm tall (Flush wing saddle, spar/boom sockets, battery deck)
│   ├── 10_Fuselage_F3_Aft_Tailcone.stl               #  97.0 mm tall (Aft boat-tail + 25x15 mm belly TF-Luna LiDAR window)
│   ├── 11_Fuselage_F4_Canopy_GPS_Hatch.stl           #  59.2 mm tall (Forward battery hatch + flat M10 GPS pedestal)
│   ├── 12_Wing_W1_Inboard_L.stl                      # 134.0 mm tall (Y = -45..-179 mm)
│   ├── 13_Wing_W1_Inboard_R.stl                      # 134.0 mm tall (Y = +45..+179 mm)
│   ├── 14_Wing_W2_MidServo_L.stl                     # 180.0 mm tall (Y = -211..-391 mm, ES08MD II bay + aileron cove)
│   ├── 15_Wing_W2_MidServo_R.stl                     # 180.0 mm tall (Y = +211..+391 mm, ES08MD II bay + aileron cove)
│   ├── 16_Wing_W3_Outboard_L.stl                     # 139.0 mm tall (Y = -391..-530 mm, blind spar stop at Y=-420 mm)
│   ├── 17_Wing_W3_Outboard_R.stl                     # 139.0 mm tall (Y = +391..+530 mm, blind spar stop at Y=+420 mm)
│   ├── 18_Wing_W4_Blended_Winglet_L.stl              #  70.6 mm tall (Y = -530..-600 mm, <= 43 deg support-free rise)
│   ├── 19_Wing_W4_Blended_Winglet_R.stl              #  70.6 mm tall (Y = +530..+600 mm, <= 43 deg support-free rise)
│   ├── 20_Aileron_Inboard_L.stl                      # 125.0 mm tall (Beveled V-hinge + horn slot + OD 2.2 mm pin bore)
│   ├── 21_Aileron_Outboard_L.stl                     # 125.0 mm tall
│   ├── 22_Aileron_Inboard_R.stl                      # 125.0 mm tall
│   ├── 23_Aileron_Outboard_R.stl                     # 125.0 mm tall
│   ├── 24_VTail_Fin_L.stl                            # 180.0 mm tall (One-piece NACA 0010 fin + 4mm spar socket)
│   ├── 25_VTail_Fin_R.stl                            # 180.0 mm tall
│   ├── 26_VTail_Ruddervator_L.stl                    # 152.0 mm tall (30% chord beveled ruddervator + horn slot)
│   └── 27_VTail_Ruddervator_R.stl                    # 152.0 mm tall
└── renders/
    ├── AeroTri_1200_Assembled_4View.png              # 4-view Hover, Cruise, Top Planform & Side Elevation render
    └── AeroTri_1200_Internal_Cutaway_and_TiltPod.png # Internal wing rib cutaway & dual-bearing tilt hardware render
```

---

## 2. Slicer Settings (`100%` Regular PETG on Stock `0.4 mm` Brass Nozzle)

Every STL is **pre-oriented flat on `Z = 0`** with a maximum Z height of **`180.0 mm`** (`<= 185 mm`) and requires **zero slicer supports (`Supports = OFF`)**.

| Folder | Line Width | Perimeters / Walls | Infill | Top / Bottom Layers | Nozzle / Bed Temp | Notes |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| `singlewall_petg/` | **`0.42 mm`** | **`1` Perimeter ONLY** | **`0%`** | `0` Top · `4` Bottom (`0.8 mm`) | `242 °C` / `75 °C` | Enable **Arachne** perimeter generator; internal `0.46 mm` CAD shear webs & `45°` ring ribs provide all stiffness! |
| `structural_petg/` | `0.42 mm` | **`4–5` Perimeters (`1.8 mm`)** | **`45–50%` Gyroid** | `5` Top · `5` Bottom | `240 °C` / `75 °C` | Pre-oriented so continuous filament loops wrap around bearing seats & carbon-tube clamps. |

---

## 3. Carbon-Fibre Tube & Hardware Cut-List (`1200 mm` Span)

All primary rotor, wing-bending, and landing loads transfer directly onto **3K Roll-Wrapped** carbon-fibre tubes:

| ID | Cross-Section (3K Roll-Wrapped) | Cut Length | Qty | Aircraft Location (`Origin = Wing Root LE`) |
| :--- | :--- | :--- | :--- | :--- |
| **CF-01** | `Ø12 mm OD × Ø10 mm ID` Round CF Tube | **`840 mm`** | `1` | Main wing spar at `X = +52.0 mm, Z = 0.0 mm` (`Y = -420..+420 mm`) |
| **CF-03** | `Ø6 mm OD` Round CF Tube / Rod | **`450 mm`** | `1` | Rear anti-rotation wing pin at `X = +118.0 mm, Z = -0.5 mm` (`Y = -225..+225 mm`) |
| **CF-04** | `14×14 mm OD (12×12 ID)` Square CF Tube | **`553 mm`** | `1` | Central tail boom at `Y = 0, Z = -15.5 mm` (`X = +35..+588 mm`) |
| **CF-05** | `12×12 mm OD (10×10 ID)` Square CF Tube | **`150 mm`** | `2` | Front tilt-rotor booms at `Y = ±195.0 mm, Z = -13.5 mm` (`X = -65..+85 mm`, behind tilt servo) |
| **CF-06** | `Ø8 mm OD × Ø6 mm ID` Round CF Tube | **`140 mm`** | `2` | Vertical front landing-gear struts under nacelle clamps (`51 mm` cruise prop clearance) |
| **CF-07** | `Ø4 mm OD` Carbon Joiner Rods | **`105 mm`** | `2` | `110°` V-tail hub-to-fin joiner spars (`±35°` dihedral) |
| **CF-08** | `Ø1.8–2.0 mm` Carbon Rod / PETG Filament | `250 mm` / `152 mm` | `4` | Aileron & V-tail ruddervator hinge pins (`Ø2.20 mm` CAD bores) |
| **TLT-01** | `25–35 kg·cm` Standard MG Servo (`40×20×38 mm`) + `Ø20 mm` `25T` Disc Horn + `M4×16 mm` Bolt & Nyloc Nut | — | `2 sets` | Direct-drive + coaxial opposite-side `M4` double-shear hinge at `X = -96.0 mm, Y = ±195.0 mm, Z = -1.5 mm` (zero bearings, shafts, collars, or pushrods!) |

---

## 4. Target Balance & Y3 Propulsion Geometry

* **Target Center of Gravity (`CG`):** **`X = +49.0 mm`** aft of Wing Root Leading Edge (`3.0 mm` ahead of main carbon spar center, yielding `~11.7% MAC` static margin).
* **Y3 Equal-Thrust Rotor Coordinates (`3×` identical `2216` or `2814` motors + `9×5"` props on `4S`):**
  * **Front Right (`Motor 1 / SERVO5 = 33`):** `X = -96.0 mm, Y = +195.0 mm` (`d_front = 145.0 mm` ahead of CG)
  * **Front Left (`Motor 2 / SERVO6 = 34`):** `X = -96.0 mm, Y = -195.0 mm` (`d_front = 145.0 mm` ahead of CG)
  * **Rear Folding Lift (`Motor 4 / SERVO7 = 36`, *skip Motor 3!*):** `X = +339.0 mm, Y = 0.0 mm` (`d_rear = 290.0 mm = 2.0 × d_front` aft of CG; clears `X = +515 mm` V-tail LE by `61.7 mm`)
