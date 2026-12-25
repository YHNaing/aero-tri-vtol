# ROC VTOL Y3 RTF O4 (1200 mm) — 3D-Printable PETG `.STL` & SOLIDWORKS CAD Suite

## 1. Exact Manufacturer Datasheet COTS Dimensions & Mating Airframe Pockets

Every commercial COTS component 3D model **and** every mating airframe pocket, mounting flange seat, screw hole pattern, and counterbore are engineered to **100% exact official manufacturer datasheet dimensions**:

| COTS Item | Exact Manufacturer Datasheet Dimensions (Modeled 1:1) | Mating Airframe Pocket & Fastener Interface |
| :--- | :--- | :--- |
| **Front Tilt Servos (`2×`) — `DSSERVO DS3235MG`** | **`40.00 × 20.00 × 40.50 mm`** case, **`28.00 mm`** bottom-to-flange underside, **`54.50 × 20.00 × 2.50 mm`** mounting flanges, **`49.50 × 10.00 mm`** `4× M3` hole pitch, `+10.00 mm` shaft offset, `Ø14.0 × 1.5 mm` gear boss, `Ø5.95 × 4.0 mm` `25T` spline | `01a/01b` pocket **`40.50 × 20.40 × 28.50 mm`** (`u_seat = +9.00 mm`) + `4× Ø2.50 mm` `M3` lug bores on exact **`49.50 × 10.00 mm`** pitch + `4× ISO 4762 M3×10` SHCS |
| **`25T` Disc Horn & Coaxial Hinge (`2×`)** | **`Ø20.00 × 2.50 mm`** `25T` CNC aluminum round disc horn (`Ø9.0 × 3.5 mm` hub, **`14.00 mm` PCD `4× M3`**) + **`ISO 4762 M4 × 10.0 mm`** bolt + `ISO 7089 Ø9.0 × 0.8 mm` washer + `ISO 10511 M4` (`7.00 mm` AF) nyloc nut | `02` symmetric **`50.00 mm`** inner-span U-cradle (`Ø20.30 × 1.55 mm` pilot recess, `14.00 mm` PCD `4× M3` ports, `Ø7.0 mm` spline screw bore, `7.20 mm` AF captured `M4` hex-nut pocket; `M4×10` tip clears servo back by `0.30 mm`) |
| **Aileron & V-Tail Servos (`4×`) — `TowerPro MG90S`** | **`22.80 × 12.20 × 28.50 mm`** case (`16.50 mm` bottom-to-flange + `2.50 mm` tab + `9.50 mm` upper case = `28.50 mm` exact), **`32.20 × 12.20 × 2.50 mm`** tabs, **`27.50 mm` `2× M2` hole pitch**, `+5.30 mm` shaft offset, `Ø11.80 × 2.50 mm` boss, `Ø4.80 × 3.00 mm` spline (`34.00 mm` total height) | `W2` wings (`14/15`) & `06` V-tail hub pockets **`23.30 × 12.60 × 16.80 mm`** + `33.20 × 13.00 mm` tab seats + `2× Ø1.80 mm` `M2` pillars on exact **`27.50 mm`** pitch (`ISO 4762 M2×8` & `M2×5` screws) |
| **Brushless Motors (`3×`) — `SunnySky X2216 V3`** | **`Ø27.70 mm` outer diameter × `34.00 mm` can height**, **`16.00 × 19.00 mm`** `4× M3` stator base, `Ø16.0 × 3.5 mm` bolt-on prop adapter + **`M5` (`Ø5.00 × 12.50 mm`)** prop shaft + `M5` bullet spinner nut + **`8×4.5"` (`Ø203.20 mm`)** propellers | `02` U-cradles & `05` Open-Arch rear mount (`16.7 × 27.6 mm` open arch + Allen-driver grooves) with exact **`16.00 × 19.00 mm` `4× Ø3.20 mm`** ports + `Ø8.4 mm` circlip pockets + `12× ISO 4762 M3×8` SHCS |
| **Digital FPV Camera — `DJI O4 Air Unit Pro`** | **`25.55 × 20.00 × 23.30 mm`** magnesium housing + `155°` lens; **`2× M2` side holes per side spaced `16.00 mm` apart VERTICALLY (`Z_loc = ±8.00 mm`) at `7.50 mm` forward of rear face** | `08a` Panoramic Front + Open-Chin Ground-Viewing slot (**`20.30 mm`** width) with exact **`16.00 mm` vertical `M2` ports @ `7.50 mm` from back** (`-24°` & `0°` horizon options) + `Ø5.2 mm` exterior `ISO 4762 M2` counterbores |
| **Digital VTX & Antennas — `DJI O4 Air Unit Pro`** | **`33.50 × 33.50 × 13.00 mm`** VTX (`25.50 × 25.50 mm` `4× M2` mounting holes) + **`2× 110.0 mm`** dipole antennas (`35 mm` internal coax + `75 mm` external whip/sleeve) | `08a` ventilated cooling shelf with **`25.50 × 25.50 mm`** (& `20.00 × 20.00 mm`) `M2` ports + underside `Ø4.30 mm` counterbores + `+28°` aft-swept `Ø4.4 mm` dual antenna ports |
| **Flight Controller — `Matek H743-WING`** | **`54.00 × 36.00 × 13.00 mm`**, **`30.50 × 30.50 mm`** `4× M3` mounting pattern | `09` `F2` center bay `4×` raised `M3` standoffs (`Z_top = -43.1 mm`) on exact **`30.50 × 30.50 mm`** grid at `X = +63.0 mm` |
| **GNSS + Compass — `Matek M10Q-5883`** | **`20.00 × 20.00 × 12.40 mm`** (`8.40 mm` module + `15.00 × 15.00 × 4.00 mm` ceramic patch antenna) | `11` `F4` canopy hatch **`20.50 × 20.50 × 4.20 mm` top recessed pocket** (`Z_floor = +11.40 mm`) + `Ø5.0 mm` center cable hole |
| **Optical Flow + LiDAR — `MicoAir MTF-01P`** | **`33.20 × 20.80 × 16.80 mm`**, **`24.30 × 12.00 mm`** `4× M2` flange holes | `10` `F3` internal belly shelf (`Z = -42.0 mm`) with `18.0 × 12.0 mm` lens aperture + **`4× Ø1.80 mm` `M2` ports on exact `24.30 × 12.00 mm` pitch** |
| **Airspeed & Pitot — `Matek ASPD-4525`** | **`20.00 × 20.00 × 4.50 mm`** PCB + **`Ø4.00 × 66.00 mm`** static/dynamic Pitot tube & `Ø6.00 × 16.00 mm` collar | Mounted at port swept wing `W2` (`Y = -340.0 mm`) |
| **ELRS RX, ESCs, 6S LiPo & XT60H** | **`RadioMaster RP3`** (`22.0 × 13.0 × 4.0 mm`), **`3× 30A 6S ESC`** (`29.0 × 14.5 × 5.5 mm` + `Ø8×12 mm` cap), **`6S 6000mAh LiPo`** (`148.0 × 45.0 × 46.0 mm`), **`Amass XT60H`** (`15.5 × 8.1 × 20.0 mm` D-polarized) | `08b` `F1` `74 mm` wide battery tray & side rails; `12×12` / `14×14 mm` boom ESC pads |
| **Metric Fasteners — `ISO 4762 / 4032 / 10511`** | `M2` (`dk=3.8, k=2.0`), `M2.5` (`dk=4.5, k=2.5`), `M3` (`dk=5.5, k=3.0`, hex `5.50 mm` AF), `M4` (`dk=7.0, k=4.0`, nyloc `7.00 mm` AF) | Exact `Ø6.10 mm` `M3` socket counterbores + `5.70 mm` AF captured `M3` hex-nut pockets on all `14` split-clamp joints |

---

## 2. Interlocking Stepped Pipe Spigot-and-Slot Airframe Joints (`0.000 mm³` Interference)

Every segmented wing and fuselage joining station features a **flush-exterior telescoping male pipe spigot (`+4.5–6.0 mm` extra length at a stepped-down outer profile)** that plugs directly into a **double-walled female receiving slot (`0.20–0.28 mm` slip clearance)** — plus matching **reduced-OD tubular pipe spigots & counterbored circular pipe sockets** on the internal Main Spar, Wire Conduit, and Rear Anti-Rotation Pin sleeves:

| Joint Station | Male Spigot Part (Extra Length, Reduced OD/Profile) | Female Slot Part (Recessed Receiving Slot) | Engagement & Clearance |
| :--- | :--- | :--- | :--- |
| **`03/04` Nacelle Clamp `<->` `14/15` `W2` Wing (`\|Y\| = 221 mm`)** | `03/04` outboard **`+5.50 mm`** stepped airfoil collar (`0.90..1.90 mm` inset) + **`3×` reduced-OD pipe spigots** (`Spar OD 13.9`, `Wire Conduit OD 7.8`, `Rear Pin OD 7.8 mm`) | `14/15` `W2` inboard **`5.80 mm` deep** double-wall airfoil perimeter slot (`0.62..2.18 mm` inset) + **`3×` counterbored circular pipe socket slots** | **`5.50 mm` overlap**, `0.000 mm³` interference |
| **`12/13` `W1` Wing `<->` `03/04` Nacelle Clamp (`\|Y\| = 189 mm`)** | `12/13` `W1` outboard **`+5.50 mm`** stepped airfoil collar + **`3×` reduced-OD pipe spigots** | `03/04` inboard **`5.80 mm` deep** airfoil perimeter slot + **`3×` counterbored pipe socket slots** | **`5.50 mm` overlap**, `0.000 mm³` interference |
| **`09` `F2` Wing Root `<->` `12/13` `W1` Wing (`\|Y\| = 48 mm`)** | `09` `F2` left/right root **`+5.50 mm`** stepped airfoil collar + **`3×` reduced-OD pipe spigots** | `12/13` `W1` inboard **`5.80 mm` deep** double-wall airfoil slot + **`3×` counterbored pipe socket slots** | **`5.50 mm` overlap**, `0.000 mm³` interference |
| **`14/15` `W2` Wing `<->` `16/17` `W3` Wing (`\|Y\| = 396 mm`)** | `14/15` `W2` outboard **`+5.50 mm`** stepped airfoil collar + reduced-OD Main Spar pipe spigot | `16/17` `W3` inboard **`5.80 mm` deep** double-wall airfoil slot + Main Spar counterbored socket slot | **`5.50 mm` overlap**, `0.000 mm³` interference |
| **`18/19` `W4` Winglet `<->` `16/17` `W3` Wing (`\|Y\| = 535 mm`)** | `18/19` `W4` inboard **`+4.50 mm`** stepped airfoil collar | `16/17` `W3` tip **`4.80 mm` deep** double-wall airfoil receiving slot | **`4.50 mm` overlap**, `0.000 mm³` interference |
| **Fuselage `08a -> 08b_F1 -> 09_F2 <- 10_F3` (`X = -145, +4, +182 mm`)** | `08a` (`+6.00 mm`), `08b` `F1` aft (`+5.50 mm`), & `10` `F3` front (`+5.50 mm`) stepped fuselage collars | `08b` `F1` front (`6.40 mm` socket) & `09` `F2` front/aft (`5.80 mm` deep double-wall fuselage slots) | **`5.50–6.00 mm` overlap**, `0.000 mm³` interference |

- **Overall Airframe Envelope:** **`1200.0 × 917.0 × 198.1 mm`** (`313.2 mm` `110°` V-tail span, right-side-up `+3.4%` Clark-Y airfoil at `+1.8°` positive incidence).
- **3D Print Compatibility:** All `29` Regular PETG parts (`9` structural mounts + `20` `0.42 mm` single-wall ribbed skins) are **`100%` watertight** with max print height **`180.5 mm` (`<= 185 mm`)**.

## 3. Complete Molded Wire-Routing Channels & 3D Internal Wiring Harness (`0.000 mm³` Wall Collision)

Every servo, `SunnySky X2216 V3` brushless motor, `30A 6S ESC`, and sensor has both a **continuous physical molded wire channel / hollow-boom conduit** (zero carbon-boom drilling!) and a **modeled 3D B-Rep wire line** inside `10_SubAssy_Complete_3D_Internal_Wiring_Harness`:

| Circuit / Harness Component | Physical Molded Routing Channel & Conduit Path |
| :--- | :--- |
| **Wing Aileron `MG90S` (`2×`) & `ASPD-4525` Pitot** | Open-underside forward drop-in wire slot (`3.6 mm` wide along `X = 108.2 mm` in `W2`, bypassing the `M2` screw boss) `->` internal `Ø6.20 mm` telescoping wing pipe (`W2 -> 03/04 -> W1 -> F2`) `->` `Matek H743-WING` |
| **Front `SunnySky X2216` `3-Phase` Motor Wires (`2×`)** | `02` U-cradle 4-corner symmetric aft deck wire notch `->` flexible tilt service loop `->` `01a/01b` vertical `5.2 mm` bridge-gusset cable groove `->` Front `30A 6S ESC` |
| **Front `DS3235MG` Tilt Servos (`2×`) & `30A 6S ESCs` (`2×`)** | `01a/01b` molded `Ø3.7 mm` longitudinal clamp-cheek conduit (`u = -8.7 mm`) `->` `03/04` Nacelle Clamp inboard side-cheek `Ø5.50 mm` tunnel (passing under `CF01` main spar) + internal `Ø5.70 mm` vertical riser chimney `->` `W1` internal wing pipe `->` `09` `F2` `Matek H743-WING` & `XT60H` PDB |
| **Rear `SunnySky X2216` `3-Phase` & Rear `30A 6S ESC`** | `05` Rear Mount front-deck & front-leg `6.2 × 5.8 mm` U-channel down to Rear `30A ESC` `->` `10` `F3` Tailcone rear under-boom `5.8 × 4.0 mm` ESC wire entry port (`X = +322 mm`) `->` `F3 -> F2` floor `->` `Matek H743-WING` & `XT60H` |
| **V-Tail `MG90S` Ruddervator Servos (`2×`)** | `06` V-Tail Hub aft-lower `3.6 mm` drop-in wire relief slot (`3.7 mm` below `M2` screws) `->` `06` internal side wire ducts (`X = 555..677 mm`) & rear turnaround plenum (`X = 676 mm`) `->` **center of hollow `12×12 mm` ID `CF04` carbon tail boom (`X = 674 -> 72 mm`)** `->` `09` `F2` open front boom mouth `->` `Matek H743-WING` |
| **Internal Fuselage Avionics & `6S` Main Bus** | `DJI O4 Air Unit Pro` MIPI + HD UART (`08a -> F1 -> F2`), `Matek M10Q-5883` GPS cable through `11` `F4`'s `Ø5.0 mm` wire port, `MicoAir MTF-01P` UART (`F3 -> F2`), and `6S 6000mAh LiPo` `12AWG` leads `->` `Amass XT60H` `->` `Matek H743-WING` |

---

## 4. Carbon-Fibre Tube Cut List

| ID | Stock Profile | Cut Length | Qty | Function |
| :--- | :--- | :--- | :--- | :--- |
| **CF-01** | `OD 12 × ID 10 mm` Round CF Tube | **`830 mm`** | `1` | Continuous main wing spar (`X = +96.0 mm, Z = 0.0 mm`) |
| **CF-03** | `OD 6 mm` Round CF Tube/Rod | **`476 mm`** | `1` | Rear wing anti-rotation pin (`X = +152.0 mm, Z = -3.35 mm`) |
| **CF-04** | `14 × 14 × 12 mm` Square CF Tube | **`602 mm`** | `1` | Central fuselage-to-V-tail spine (`X = +72 .. +674 mm, Z = -15.5 mm`) |
| **CF-05** | `12 × 12 × 10 mm` Square CF Tube | **`179 mm`** | `2` | Left/Right front tilt-pod booms (`X = -47 .. +132 mm, Y = ±205 mm, Z = -13.5 mm`) |
| **CF-06** | `OD 8 mm` Round CF Tube | **`72 mm`** | `2` | Conformal under-nacelle landing skid struts (`X = +96 mm, Y = ±205 mm`) |
| **CF-07** | `OD 4 mm` Carbon Rod | **`104 mm`** | `2` | V-Tail hub-to-fin joiner spars (`M2` set-screw locked) |
| **CF-08** | `OD 2.0 mm` Carbon Rod | **`2× 254 mm` + `2× 151 mm`** | `4` | Aileron & V-tail ruddervator hinge pins |

---

## 5. SOLIDWORKS 2025 Usage (`cad/solidworks_1200mm/`)

1. **Single-File All-In-One Combined Solid (`1` standalone `.SLDPRT`, `128` components incl. full 3D internal wiring):**
   - Open `ROC_VTOL_Y3_O4_1200_EVERYTHING_Combined_SinglePart_Hover.step` or `ROC_VTOL_Y3_O4_1200_EVERYTHING_Combined_SinglePart_Cruise.step` directly in SOLIDWORKS 2025.
2. **Full 10-SubAssembly Hierarchical Master Assembly (`.SLDASM`):**
   - Open `ROC_VTOL_Y3_O4_1200_EVERYTHING_Master_Assembly_Hover.step` or `Cruise.step` in SOLIDWORKS (with *3D Interconnect* unchecked), or run `solidworks_native_kit/Save_Everything_Combined_SLDASM_and_Single_SLDPRT.swb` via `Tools -> Macro -> Run...`.
