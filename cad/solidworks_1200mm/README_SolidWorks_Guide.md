# Aero-Tri 1200 (`1200.0 mm` Wingspan) — Complete "Everything Combined" SOLIDWORKS CAD Suite

Complete true analytic / C2 NURBS B-Rep **SOLIDWORKS** CAD suite containing **all `88` flight-ready components** (Clark-Y airframe skins, structural clamps, carbon-fibre skeleton, **simplified Direct-Drive `25–35 kg·cm` Standard Metal-Gear Tilt Servos + `Ø20 mm` `25T` Aluminum Disc Horns + Coaxial Opposite-Side `M4` Steel Hinge Bolts & Captured Nyloc Nuts**, `4× ES08MD II` control servos + horns/pushrods, `3× 2814` motors, `3× 9×5"` 3D-twisted propellers, `3× 45A` ESCs, `4S 5000 mAh` LiPo battery + `XT60H`, `SpeedyBee F405 WING` flight controller, `RP3` ELRS receiver, fixed `4K` nose camera + optical lens + `5.8 GHz` VTX, `Matek M10Q-5883` GPS, `MS4525DO` left-wing Pitot tube, and `Benewake TF-Luna` belly LiDAR).

---

## 1. Two Combined Master Files Included (Pick Your Preferred SOLIDWORKS Workflow)

### A. Full Hierarchical SOLIDWORKS Master Assembly (`9` Sub-Assemblies · `88` Named & Colored Parts → `.SLDASM`)
* `AeroTri_1200_EVERYTHING_Master_Assembly_Hover.step`
* `AeroTri_1200_EVERYTHING_Master_Assembly_Cruise.step`

Opens in SOLIDWORKS with a clean **9-SubAssembly FeatureManager Design Tree** and RGB material colors:
1. `01_SubAssy_Carbon_Skeleton` (`CF-01`..`CF-06` carbon tubes — `CF-05` front booms `150 mm` ending behind tilt servo)
2. `02_SubAssy_Fuselage_Pod` (`F1` camera nose dome, `F2` center wing-spar bay, `F3` tailcone, `F4` GPS hatch)
3. `03_SubAssy_Avionics_Battery_and_Sensors` (`4S` LiPo, `XT60H`, `SpeedyBee F405 WING`, `RP3` RX, `4K` camera + lens + VTX, `M10` GPS, `TF-Luna` LiDAR)
4. `04_SubAssy_Left_Wing_and_Pitot` (`W1`–`W4`, nacelle clamp, `A1`–`A2` ailerons, `ES08MD II` servo + horn/pushrod, `MS4525DO` Pitot tube)
5. `05_SubAssy_Right_Wing` (`W1`–`W4`, nacelle clamp, `A1`–`A2` ailerons, `ES08MD II` servo + horn/pushrod)
6. `06_SubAssy_Front_TiltRotor_Pods_and_Linkages` (`L/R` direct-servo hinge mounts, `L/R` direct-drive motor U-cradles, `2× 35 kg·cm` standard MG servos, `2× Ø20 mm` `25T` aluminum disc horns + `M3` screws, `2×` coaxial `M4×16 mm` steel hinge bolts + washers + captured `M4` nyloc nuts, `2814` motors, `9×5"` props, `45A` ESCs, `M3` boom bolts)
7. `07_SubAssy_Rear_Lift_Propulsion` (rear boom mount, `2814` motor, open/folded `9×5"` prop, `45A` ESC)
8. `08_SubAssy_110deg_VTail_Empennage` (`110°` V-tail hub + skid, `L/R` fins, `L/R` ruddervators, `Ø4 mm` joiner spars, hinge pins, `2× ES08MD II` servos + pushrods)
9. `09_SubAssy_Landing_Gear` (`L/R` shock-dispersing landing skid feet)

### B. Single-File All-In-One Combined Solid (`1` Self-Contained File · `0` External Links → `.SLDPRT`)
* `AeroTri_1200_EVERYTHING_Combined_SinglePart_Hover.step`
* `AeroTri_1200_EVERYTHING_Combined_SinglePart_Cruise.step`

Contains **1 single STEP `PRODUCT` with `0` external assembly references** — SOLIDWORKS opens and saves it directly as **one single standalone `.SLDPRT` multi-body part file** (ideal when you want to share or submit **1 single file** without managing sub-part folders).

---

## 2. 1-Click Automated Native `.SLDASM` + Single-File `.SLDPRT` Macro

1. Open SOLIDWORKS and click **`Tools -> Macro -> Run...`**
2. Select **`solidworks_native_kit/Save_Everything_Combined_SLDASM_and_Single_SLDPRT.swb`**.
3. Automatically saves **BOTH**:
   * `native_sldprt_sldasm/AeroTri_1200_EVERYTHING_Master_Hover.SLDASM` *(and `_Cruise.SLDASM`)*
   * `native_sldprt_sldasm/AeroTri_1200_EVERYTHING_AllInOne_Hover.SLDPRT` *(and `_Cruise.SLDPRT` — using SOLIDWORKS `Save Assembly as Part -> All Components` with full colors preserved in 1 single `.SLDPRT` file!)*

*(Individual part `.step` files remain in `parts_step/`, and parametric Equations + `.sldcrv` curves remain in `solidworks_native_kit/`.)*
