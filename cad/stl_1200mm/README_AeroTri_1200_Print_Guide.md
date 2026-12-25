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
│   ├── 01a_Front_Tilt_Servo_Hinge_Mount_L.stl        # Print 1x (Compact inline KST X12-508 boom + sealed belly 3-phase wire raceway)
│   ├── 01b_Front_Tilt_Servo_Hinge_Mount_R.stl        # Print 1x (Compact inline KST X12-508 boom + sealed belly 3-phase wire raceway)
│   ├── 02_Front_Motor_Direct_Hinge_Cradle_x2.stl     # Print 2x (Slim 40.4mm U-yoke w/ recessed 25T horn slot & coaxial pin)
│   ├── 03_Nacelle_Spar_Boom_Skid_Clamp_L.stl         # Print 1x (Sculpted airfoil C-cuff + spar + OD 12x10 round boom + OD 8 gear clamp)
│   ├── 04_Nacelle_Spar_Boom_Skid_Clamp_R.stl         # Print 1x (Sculpted airfoil C-cuff + spar + OD 12x10 round boom + OD 8 gear clamp)
│   ├── 05_Rear_Y3_Motor_Boom_Mount_x1.stl            # Print 1x (Open-arch rear motor mount on OD 16x14 round tail boom)
│   ├── 06_VTail_313mm_Boom_Hub_TailSkid_x1.stl       # Print 1x (Streamlined V-tail hub + NACA 0012 ventral fin & teardrop skid)
│   └── 07_Conformal_Landing_Skid_Foot_x2.stl         # Print 2x (NACA teardrop landing skid feet for OD 8 mm front legs)
├── parts/ (single-wall 0.42 mm ribbed PETG skins)
│   ├── 08a_DJI_O4_Panoramic_Nose_Hood.stl            #  65.5 mm tall (Panoramic DJI O4 Pro camera + VTX nose hood)
│   ├── 08b_Fuselage_F1_Forward_6S_O4_Bay.stl         # 154.5 mm tall (Forward 6S 6000mAh LiPo bay + 360-deg double-wall nose slot)
│   ├── 09_Fuselage_F2_Center_SweptWing_H7_Bay.stl    # 178.0 mm tall (Center wing root, H7 FC standoffs + molded 3-bay 30A 6S ESC rack!)
│   ├── 10_Fuselage_F3_Aft_Tailcone_OptFlow.stl       # 145.5 mm tall (Aft tailcone + MicoAir MTF-01P belly window + rear 3-phase wire port)
│   ├── 11_Fuselage_F4_Canopy_GPS_Hatch.stl           #  59.2 mm tall (Forward battery hatch + flat M10 GPS pedestal)
│   ├── 12_Wing_W1_Inboard_L.stl                      # 134.0 mm tall (Y = -45..-179 mm)
│   ├── 13_Wing_W1_Inboard_R.stl                      # 134.0 mm tall (Y = +45..+179 mm)
│   ├── 14_Wing_W2_MidServo_L.stl                     # 180.5 mm tall (Y = -221..-396 mm, MG90S bay @ Y=-367.2 + flat hinge-rod end-wall & knuckle)
│   ├── 15_Wing_W2_MidServo_R.stl                     # 180.5 mm tall (Y = +221..+396 mm, MG90S bay @ Y=+367.2 + flat hinge-rod end-wall & knuckle)
│   ├── 16_Wing_W3_Outboard_L.stl                     # 143.8 mm tall (Y = -396..-535 mm + 4.8mm male winglet spigot & pipe, flat aileron end-wall)
│   ├── 17_Wing_W3_Outboard_R.stl                     # 143.8 mm tall (Y = +396..+535 mm + 4.8mm male winglet spigot & pipe, flat aileron end-wall)
│   ├── 18_Wing_W4_Blended_Winglet_L.stl              #  65.0 mm tall (Y = -535..-600 mm, flat root w/ 5.15mm female airfoil slot & pipe socket, G1 rise)
│   ├── 19_Wing_W4_Blended_Winglet_R.stl              #  65.0 mm tall (Y = +535..+600 mm, flat root w/ 5.15mm female airfoil slot & pipe socket, G1 rise)
│   ├── 20_Aileron_SinglePiece_L.stl                  # 164.0 mm tall (1-piece connected 20%-chord aileron, centered horn @ Y=-383.0 mm)
│   ├── 21_Aileron_SinglePiece_R.stl                  # 164.0 mm tall (1-piece connected 20%-chord aileron, centered horn @ Y=+383.0 mm)
│   ├── 22_VTail_313mm_Fin_L.stl                      # 179.0 mm tall (One-piece NACA 00105 fin + flat ruddervator end-walls + 4mm spar socket)
│   ├── 23_VTail_313mm_Fin_R.stl                      # 179.0 mm tall
│   ├── 24_VTail_Ruddervator_L.stl                    # 151.0 mm tall (30% chord beveled ruddervator + horn slot)
│   └── 25_VTail_Ruddervator_R.stl                    # 151.0 mm tall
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
| **CF-01** | `Ø12 mm OD × Ø10 mm ID` Round CF Tube | **`830 mm`** | `1` | Main wing spar at `X = +96.0 mm, Z = 0.0 mm` (`Y = -415..+415 mm`) |
| **CF-03** | `Ø6 mm OD` Round CF Tube / Rod | **`476 mm`** | `1` | Rear anti-rotation wing pin at `X = +152.0 mm, Z = -3.35 mm` (`Y = -238..+238 mm`) |
| **CF-04** | `Ø16 mm OD × Ø14 mm ID` Round CF Tube | **`498 mm`** (`<= 500 mm` std stock) | `1` | Shortened central hollow round tail boom at `Y = 0, Z = -15.5 mm` (`X = +100..+598 mm`, supported by 4-way F2/F3 dorsal/lateral/floor webs & locked by `7× M3` split-clamps + `3× M2.5` cross-pins @ `X = 124, 356, 556 mm`) |
| **CF-05** | `Ø12 mm OD × Ø10 mm ID` Round CF Tube | **`104 mm`** | `2` | Compact enclosed front tilt-rotor round spines at `Y = ±205.0 mm, Z = +2.4 mm` (`X = -16.5..+87.5 mm`, locked by `2× M3` underside screws) |
| **CF-06** | `Ø8 mm OD × Ø6 mm ID` Round CF Tube | **`72 mm`** | `2` | Conformal front landing-gear struts under nacelle clamps |
| **CF-07** | `Ø4 mm OD` Carbon Joiner Rods | **`104 mm`** | `2` | `110°` V-tail hub-to-fin joiner spars (`±35°` dihedral) |
| **CF-08** | `Ø2.0 mm` Carbon Rod | **`2× 177 mm` + `2× 161 mm`** | `4` | 1-piece Aileron & V-tail ruddervator hinge pins (`Ø2.20 mm` end-wall bearing sockets + mid-span knuckles) |
| **TLT-01** | **`KST X12-508 V8.0`** HV CNC-Aluminum Hardened-Steel-Gear Digital Servo (`23.0×12.0×27.5 mm`, `6.2 kgf·cm` @ `8.4V`) + Recessed Single-Arm `25T` Horn + `Ø3.0×11 mm` Stainless Coaxial Hinge Pin | — | `2 sets` | Compact inline tilt-boom direct drive at `X = -40.0 mm, Y = ±205.0 mm, Z = +2.4 mm` (all `3× 30A 6S ESC`s housed inside `09_F2` fuselage with extended `3`-phase motor wires!) |

---

## 4. Target Balance & Y3 Propulsion Geometry

* **Target Center of Gravity (`CG`):** **`X = +92.0 mm`** aft of Wing Root Leading Edge (`4.0 mm` ahead of main carbon spar center `X = +96.0 mm`).
* **Y3 Equal-Thrust Rotor Coordinates (`3×` identical `SunnySky X2216 V3` motors + `8×4.5"` props on `6S`):**
  * **Front Right (`Motor 1 / SERVO5 = 33`):** `X = -40.0 mm, Y = +205.0 mm` (`d_front = 132.0 mm` ahead of CG)
  * **Front Left (`Motor 2 / SERVO6 = 34`):** `X = -40.0 mm, Y = -205.0 mm` (`d_front = 132.0 mm` ahead of CG)
  * **Rear Folding Lift (`Motor 4 / SERVO7 = 36`, *skip Motor 3!*):** `X = +356.0 mm, Y = 0.0 mm` (`d_rear = 264.0 mm = 2.000 × d_front` exact equal-thrust aft of CG!)
