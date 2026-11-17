# Aero-Tri 1500 — Y3 Vectored Tiltrotor VTOL UAV

Complete aerospace sizing workbench, mechanical CAD templates, autopilot configuration, and thesis documentation for the **Aero-Tri 1500** (`2.25 kg`, `1600 mm` wingspan, 3D-printed `LW-PLA/LW-ASA` + carbon-fiber **NACA 2412** Y3 V-Tail Tiltrotor UAV).

## Repository Structure

```text
aero-tri-vtol/
├── index.html                                  # 9-Tab Interactive Multi-Physics Sizing & Simulation Suite
├── docs/
│   └── AeroTri_1500_Engineering_Manual.md      # Complete CAD dimensions, S1-S9 wiring, ANSYS FEA & test plan
├── cad/
│   ├── VTOL_y3_TiltPod_Spar12mm.scad           # Parametric 3D-printable Dual-Bearing Tilt Pod & Spar Clamp
│   ├── LWPLA_WingSegment_naca2412_185mm.scad   # Parametric 3D-printable 185mm NACA 2412 LW-PLA wing segment
│   └── naca2412.dat                            # Selig-format NACA 2412 coordinates for XFLR5
├── autopilot/
│   └── ardupilot_y3_complete.param             # Ready-to-load ArduPilot QuadPlane Y3 parameter file
├── simulation/
│   └── gazebo_y3_digital_twin.sdf.xml          # Gazebo Harmonic 3D inertia tensor & LiftDrag plugin XML
└── firmware/
    └── VTOL_TiltPod_ThrustRig_Logger.ino       # Arduino/ESP32 HX711 automated 0-90 deg thrust-stand logger
```

## Quick Start

1. **Interactive Engineering Workbench:** Open `index.html` in any browser to adjust geometry, simulate ODE hover-to-cruise transitions, verify carbon spar FEA, check CG/inertia, and export updated `.DXF`, `.scad`, `.param`, and `.sdf.xml` files.
2. **3D-Print Structural & Wing Parts:** Open the `.scad` files inside `cad/` using [OpenSCAD](https://openscad.org/), press `F6` to render, and export `.STL` meshes for slicing (`PETG-CF` / `ASA` for tilt-pod hardware; active-foaming `LW-PLA` / `LW-ASA` for wing skins).
3. **Autopilot & SITL Simulation:** Load `autopilot/ardupilot_y3_complete.param` in **ArduPilot Mission Planner** (`Config -> Full Parameter List -> Load from file`).
