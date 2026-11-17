# Aero-Tri 1500 — Complete Mechanical, CAD, Wiring & Build Manual

**Vehicle Class:** `2.10 kg` Y3 Vectored Tiltrotor UAV (`3` Identical Open-Propeller Motors + `110°` V-Tail)  
**Target Use:** Mechanical Engineering University Capstone / Thesis (Simulation + Physical Prototype)

---

## 1. Master Reference Frame & All-Carbon Load Path

All CAD coordinates use a single aircraft datum so SolidWorks/Fusion 360, XFLR5, Gazebo, and workshop measurements match 1:1:
* **Origin (`X = 0, Y = 0, Z = 0`):** Centerline projection of the **Wing Root Leading Edge**.
* **Axes:** **`+X` Aft** (toward tail) · **`+Y` Right Wing** (starboard) · **`+Z` Up**.

> [!IMPORTANT]
> **Golden Structural Rule:** Foam never carries primary rotor bending or torsion loads. Every motor boom and landing gear leg clamps directly onto an **interlocking carbon-fiber skeleton** centered on the `Ø12 mm` main wing spar at `X = +58 mm`.

```mermaid
flowchart TD
    M1["Front Right Tilt Pod (2814 Motor, X = -107, Y = +240)"] --> B1["Right Sq CF Nacelle Boom (12x12 mm)"]
    M2["Front Left Tilt Pod (2814 Motor, X = -107, Y = -240)"] --> B2["Left Sq CF Nacelle Boom (12x12 mm)"]
    M4["Rear Folding Lift Motor (2814 Motor, X = +388, Y = 0)"] --> TB["Center Sq CF Tail Boom (14x14 mm)"]
    VT["110-Deg V-Tail (X = +545 to +660)"] --> TB
    B1 --> CL1["Right PETG-CF Spar/Gear Clamp (Y = +240, X = +58)"]
    B2 --> CL2["Left PETG-CF Spar/Gear Clamp (Y = -240, X = +58)"]
    TB --> CLC["Center Fuselage Bulkhead Clamp (Y = 0, X = +58)"]
    CL1 --> SP["Main Roll-Wrapped CF Wing Spar (Ø12x10 mm, L = 1140 mm)"]
    CL2 --> SP
    CLC --> SP
    SP --> W["Left & Right XPS Foam Wing Panels (Lift Load +/-3.8G)"]
```

---

## 2. Exact CAD Geometry & Carbon Cut-List (`mm`)

### 2.1 Aerodynamic Surfaces & Fuselage Pod

| Assembly | Parameter | Exact Specification | Engineering Rationale |
| :--- | :--- | :--- | :--- |
| **Main Wing** | Total Span ($b$) | `1500 mm` (`100 mm` center + `2× 700 mm` outer panels) | Detachable plug-in wings fit on any lab bench or car seat |
| | Chords ($c_r$ / $c_t$ / $\bar{c}$) | Root `235 mm` · Tip `160 mm` · MAC `200.0 mm` | Taper $\lambda = 0.68$ approximates elliptical lift ($e \approx 0.82$) |
| | Planform Area & AR | $S = 29.6\text{ dm}^2$ (`0.296 m²`) · $AR = 7.60$ | Wing loading `70.9 g/dm²` yields gentle `11.0 m/s` stall |
| | Airfoil & Incidence | **Clark Y (`11.7%` thick)** · **`+2.0°` root incidence** | Flat bottom simplifies foam jigging; `+2°` keeps fuselage level at `17 m/s` |
| | LE Sweep & Dihedral | `5.0°` LE sweep (`61 mm` tip setback) · `0°–1.5°` dihedral | Places MAC quarter-chord cleanly on the `X = +58 mm` spar line |
| **Ailerons** | Span & Chord | `Y = ±360 mm` to `±720 mm` (`360 mm` long) · `25%` local chord | Placed outboard of front rotor wake (`Y > 367 mm`) for clean roll control |
| **Fuselage Pod** | Outer Dimensions | Length `440 mm` (`X = -160` to `+280`) · `100 W × 85 H mm` | High-wing mount; long flat velcro battery tray from `X = -140` to `+40 mm` |
| **110° V-Tail** | Position & V-Angle | Root LE at `X = +545 mm` · `±35°` upward (`110°` included) | Clears `10×6"` rear folding prop (`trailing tip at X = +515 mm`) by `30 mm` |
| | Tail Sizing | `2× 235 mm` slant panels · Root `115 mm` / Tip `85 mm` · **NACA 0009** | `0.0°` incidence; `30%` chord ruddervators (`±20°` throw) |

### 2.2 Carbon-Fiber & Metal Stock Cut-List

| Part ID | Material & Cross-Section | Cut Length | Quantity | Location & Function |
| :--- | :--- | :--- | :--- | :--- |
| **CF-01** | `Ø12 mm OD × Ø10 mm ID` **Roll-Wrapped** 3K CF Tube | `1140 mm` | `1` | Main wing spar along `X = +58 mm` (`Y = -570` to `+570 mm`) |
| **CF-02** | `Ø14 mm OD × Ø12 mm ID` Thin-Wall Fiberglass/CF Sleeve | `525 mm` | `2` | Glued inside foam wings (`Y = ±50` to `±575`) as removable wing sockets |
| **CF-03** | `Ø6 mm OD` Solid/Hollow Carbon Rod | `260 mm` | `1` | Rear anti-rotation wing pin at `X = +165 mm` (`Y = -130` to `+130 mm`) |
| **CF-04** | `12×12 mm OD (10×10 ID)` Square 3K CF Tube | `235 mm` | `2` | Front left/right tilt booms at `Y = ±240 mm` (`X = +75` to `-160 mm`) |
| **CF-05** | `14×14 mm OD (12×12 ID)` Square 3K CF Tube | `620 mm` | `1` | Central tail boom along `Y = 0` (`X = +40` to `+660 mm`) |
| **CF-06** | `Ø8 mm OD × Ø6 mm ID` Carbon Tube | `145 mm` | `2` | Front vertical landing gear struts under nacelle clamps (`115 mm` prop clearance) |
| **SH-01** | `Ø6.00 mm (h6)` Ground 304 Stainless Steel Shaft | `44 mm` | `2` | Tilt-rotor pivot shafts (press-fit through dual `686ZZ` flanged bearings) |

> [!WARNING]
> **Never use cheap "pultruded" unidirectional carbon tube for `CF-01` (Main Spar).** Pultruded tubes split lengthwise under clamping and torsional loads. Always specify **3K Roll-Wrapped** carbon tube.

---

## 3. Dual-Bearing Tilt-Rotor Mechanism (CAD & Tolerances)

Each front nacelle (`Y = ±240 mm`) converts from **Vertical Hover (`0°` shaft vertical)** to **Forward Cruise (`92°` = `2°` down-thrust)** with zero load on the servo spline.

### 3.1 Mechanical Sub-Components (Per Pod)
1. **Boom Bearing Saddle (`PETG-CF`, `4` perimeters, `45%` gyroid infill, `28 g`):**
   * `12.15 × 12.15 mm` split clamp pocket slides `35 mm` onto `CF-04` boom; clamped by `2× M3×20 mm` SHCS + nyloc nuts.
   * Dual coaxial bearing seats (`Ø13.00 mm` bore, `24.0 mm` outer face-to-face width) centered at **`X = -107.0 mm`**.
   * Press in **`2× 686ZZ` (`6 mm ID × 13 mm OD × 5 mm W`) flanged steel ball bearings** from the outside faces so the flanges take axial side-loads.
2. **Rotating Motor Clevis Fork (`PETG-CF` or `2.5 mm` CNC Aluminum/CF Side Plates + Stand-offs, `22 g`):**
   * Straddles the outer faces of the two `686ZZ` bearings (`24.4 mm` inner fork spacing with `0.2 mm` shim washers so only the inner bearing races are clamped!).
   * Clamps onto the `Ø6×44 mm` stainless shaft (`SH-01`), retained axially by `2× Ø6 mm` aluminum set-screw collars with **blue Loctite 243**.
   * Top motor plate has standard `16×19 mm` M3 slots + `Ø9 mm` shaft clearance hole for the `2814` motor.
3. **Over-Center Four-Bar Pushrod Linkage:**
   * **Tilt Servo (`20 kg·cm` Metal-Gear Digital, e.g., *GDW DS290MG* or *DSSERVO DS3218MG*):** Mounted inverted in a boom cutout `65 mm` aft of the pivot shaft (`X = -42 mm`).
   * **Lever Arms:** Servo aluminum horn radius $r_s = 15.0\text{ mm}$ · Clevis lower bellcrank radius $r_c = 20.0\text{ mm}$ (`1.33×` torque multiplication, requiring `~118°` servo rotation for full `92°` pod travel).
   * **Over-Center Cruise Lock:** Orient the `15 mm` servo horn so that when the motor tilts forward to `92°` cruise, the servo horn and `M3` ball-link pushrod sit at a **`168°` near-straight toggle angle**. Forward propeller thrust then pushes almost straight through the servo main bearing rather than fighting servo holding current!
   * **Hard Mechanical Stop:** Mold a `4 mm` flat boss onto the bearing saddle so the clevis rests against a solid physical stop at `92°` cruise and `0°` hover (prevents vibration jitter).

---

## 4. Electrical System & SpeedyBee F405 WING Wiring Pinout

> [!CAUTION]
> **Critical ArduPilot Tricopter Rule (`Q_FRAME_CLASS = 7`):** ArduPilot assigns **Front Right = Motor 1 (`33`)**, **Front Left = Motor 2 (`34`)**, and **Rear Tail = Motor 4 (`36`)**. **Motor 3 (`35`) is intentionally skipped!** Assigning your rear ESC to `Motor 3` will prevent the rear motor from spinning.

### 4.1 Complete PWM Output & Parameter Mapping (`S1`–`S9`)

| FC Pin | Connected Hardware | Wire Run | `SERVOx_FUNCTION` | Exact Function Name & Notes |
| :--- | :--- | :--- | :--- | :--- |
| **`S1`** | Right Wing Aileron Servo (`ES08MD II`) | Wing plug (`MPX 6-pin`) | `4` | `Aileron` (or use `S1` + `S2` both set to `4` for dual aileron trim) |
| **`S2`** | Left Wing Aileron Servo (`ES08MD II`) | Wing plug (`MPX 6-pin`) | `4` | `Aileron` (independent sub-trim & differential) |
| **`S3`** | Left V-Tail Servo (`ES08MD II`) | Inside `14×14` tail boom | `79` | `VTailLeft` (mixes pitch + rudder automatically) |
| **`S4`** | Right V-Tail Servo (`ES08MD II`) | Inside `14×14` tail boom | `80` | `VTailRight` |
| **`S5`** | **Front Right ESC** (`45A` BLHeli_32) | Right boom (`CCW 10×6"`) | **`33`** | **`Motor1`** (Front Right Tilt Motor) |
| **`S6`** | **Front Left ESC** (`45A` BLHeli_32) | Left boom (`CW 10×6"`) | **`34`** | **`Motor2`** (Front Left Tilt Motor) |
| **`S7`** | **Rear Tail ESC** (`45A` BLHeli_32) | Tail boom (`10×6"` Folding) | **`36`** | **`Motor4`** (Rear Vertical Lift Motor — *Motor 3 skipped!*) |
| **`S8`** | **Front Left Tilt Servo** (`20 kg·cm`) | Left nacelle boom | **`75`** | **`TiltMotorFrontLeft`** (`0°` hover PWM to `92°` cruise PWM) |
| **`S9`** | **Front Right Tilt Servo** (`20 kg·cm`) | Right nacelle boom | **`76`** | **`TiltMotorFrontRight`** (vectored yaw differential ±12° in hover) |

### 4.2 Power Distribution, Wire Gauges & EMI Protection
* **Servo Rail BEC Jumper (`SpeedyBee F405 WING`):** Set the onboard Vx servo BEC jumper to **`6.0V`** (continuous `4.5A` / `8A` peak—plenty for `2× 20 kg·cm` tilt servos + `4×` micro servos).
* **Main Battery Leads:** `12 AWG` silicone wire (`< 120 mm` long) with **XT60H** connector feeding a `3-way` copper PDB / busbar inside the fuselage pod.
* **ESC Power Extensions:** Keep battery-to-ESC `16 AWG` power wires short, and solder a **`35V 470 µF` Low-ESR Panasonic FM electrolytic capacitor** across the input pads of **each** `45A` ESC to absorb voltage spikes from long boom wires!
* **Sensor Placement:**
  * **MS4525DO I2C Digital Pitot:** Mount at `Y = -430 mm` on the left wing (`190 mm` outboard of the left `10"` propeller tip!) with silicone pitot tubing `< 250 mm` long.
  * **M10 GPS + Compass:** Mount on top of the forward nose hatch (`X = -120 mm`), at least `100 mm` away from the `12 AWG` battery leads.

---

## 5. Thesis Validation Matrix (XFLR5 + ANSYS FEA + SITL)

Include these four engineering studies in your report to earn full analytical marks before flying hardware:

1. **XFLR5 Aerodynamic & Stability Analysis:**
   * Run Type-1/Type-2 viscous batch polars on **Clark Y** (`Re = 80,000` to `350,000`, `Ncrit = 9`) and **NACA 0009** (`Re = 50,000` to `220,000`).
   * Build the 3D Wing + `110°` V-Tail model (`VLM2` Ring Vortex method, `2.10 kg` point mass array), confirm Neutral Point at `X ≈ +82 mm`, and plot $C_m$ vs. $\alpha$ showing negative slope ($\partial C_m / \partial \alpha < 0$) about `CG = +58 mm`.
2. **ANSYS Static Structural Study #1 — Main Carbon Spar (`5.7G` Ultimate Pull-Up):**
   * Fix central `100 mm` fuselage clamp of `CF-01` (`Ø12×10 mm`, Orthotropic CFRP $E_x = 115\text{ GPa}$); apply Schrenk tapered upward distributed load totaling `58.7 N` per half-span. Verify peak root stress `< 220 MPa` (`FoS > 2.5`) and tip deflection `< 28 mm`.
3. **ANSYS Static Structural Study #2 — PETG-CF Tilt Clevis & `Ø6 mm` Shaft:**
   * Apply simultaneous `18 N` axial thrust + `0.85 N·m` gyroscopic precession moment at `45°` mid-transition tilt; verify `686ZZ` radial bearing reaction (`< 35 N` vs. `1080 N` dynamic rating) and clevis von-Mises stress `< 18 MPa`.
4. **ANSYS Modal Analysis — `620 mm` Rear Tail Boom + Motor Pod:**
   * Fix boom at `X = +58 mm` spar clamp with `135 g` point mass at `X = +388 mm` and `65 g` V-tail mass at `X = +580 mm`. Verify 1st vertical/lateral bending frequency (`~32–45 Hz`) sits well below hover motor `1P` excitation (`~125–140 Hz`).

---

## 6. Workshop Fabrication & 5-Stage Flight Commissioning

### 6.1 Foam & 3D-Printing Best Practices
* **Foam Wing Cutting & Skinning:** Cut cores from **`30–35 kg/m³` extruded polystyrene (XPS) or EPP foam**. Glue the `Ø14×12 mm` socket sleeve into the `27%` chord spar channel with **foaming polyurethane glue (Gorilla Glue)**, embed a `1×6 mm` flat carbon strip along the bottom trailing edge to keep ailerons stiff, and laminate the wing exterior with **`50 µm` hot-melt laminating film** (doubles torsional stiffness for only `~35 g`!).
* **3D-Print Layer Orientation:** Print the **Boom Bearing Saddle** on its side so the continuous filament perimeters wrap *around* both the `Ø13 mm` bearing bores and the `12×12 mm` boom clamp—never print clamping bolts pulling across Z-layer lines!

### 6.2 Staged Commissioning Protocol (Do Not Skip!)
1. **Stage 1 — Props-Off Bench & Tilt Verification:**
   * Load the exported `.param` file in Mission Planner. Switch flight modes between **`QSTABILIZE`** (both front pods snap vertical `0°`) and **`MANUAL`** (both front pods tilt smoothly forward `92°`).
   * In `QSTABILIZE`, yaw the nose **right** by hand: verify the **left pod tilts slightly forward** and **right pod tilts slightly backward** to oppose the rotation! *(Reversed yaw tilt is the #1 maiden-hover spin cause).*
2. **Stage 2 — Props-On Hover & Harmonic Notch Check (`1–2 m` altitude over grass):**
   * Take off in `QLOITER` / `QHOVER`. Hover for `60 seconds`, land, check motor/ESC temperatures (`< 50°C`), and inspect `.bin` log vibrations in **PlotJuggler** (`VIBE.VibeX/Y/Z < 15 m/s²`). Confirm actual hover throttle matches `Q_M_THST_HOVER ≈ 0.43`.
3. **Stage 3 — Tilt-Assisted Forward Creep (`Q_TILT_MAX = 45°`):**
   * Pitch forward gently in `QHOVER` and verify the drone accelerates smoothly without pitching nose-up or nose-down as the front pods vector forward to `45°`.
4. **Stage 4 — Full Automated Transition at Safe Altitude (`>= 45 m` AGL):**
   * Climb vertically to `45 m` in `QHOVER`, point into the wind, and switch to **`FBWA`**!
   * Both front pods ramp toward `92°` as airspeed passes `ARSPD_FBW_MIN = 14 m/s`; once airspeed exceeds `14 m/s`, the rear motor shuts off, its blades fold flat, and the front pods lock forward into quiet `4.3 A` fixed-wing flight!
5. **Stage 5 — Back-Transition & Thesis Data Comparison:**
   * Fly straight and level into the wind at `45 m`, switch **`FBWA` → `QLOITER`**, let airbraking slow the plane into a stationary hover, and descend vertically. Overlay your real `.bin` transition log against your **SITL / Gazebo** transition log in **PlotJuggler** for your final thesis chapter!
