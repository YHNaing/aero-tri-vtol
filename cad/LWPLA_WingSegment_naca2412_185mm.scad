// 3D-Printable LW-PLA / LW-ASA Tapered Wing Root Segment (NACA 2412)
// Slicer Settings: Active Foaming LW-PLA (240 degC, 0.50 flow), 1 Perimeter (0.48mm), 3% Gyroid Infill
$fn = 64;
root_c  = 244.10;
seg_h   = 185;
taper_k = 0.9210;
spar_d  = 12.35; // Direct slip-fit tunnel for Ø12mm Roll-Wrapped CF Spar
pin_d   = 6.30;  // Rear Ø6mm CF anti-rotation pin tunnel
af_pts  = [
  [1.00000,0.00126],[0.98015,0.00497],[0.92190,0.01499],[0.82899,0.02928],[0.70771,0.04544],
  [0.56655,0.06065],[0.41582,0.07186],[0.26695,0.07570],[0.13180,0.06802],[0.03376,0.04262],
  [0.00000,0.00000],[0.03376,-0.02989],[0.13180,-0.04198],[0.26695,-0.04239],[0.41582,-0.03813],
  [0.56655,-0.03096],[0.70771,-0.02200],[0.82899,-0.01248],[0.92190,-0.00457],[0.98015,-0.00068],
  [1.00000,-0.00126]
];

module airfoil_2d(c) { scale([c, c]) polygon(points = af_pts); }

difference() {
  linear_extrude(height = seg_h, scale = taper_k) airfoil_2d(root_c);
  difference() {
    translate([0, 0, -0.1]) linear_extrude(height = seg_h + 0.2, scale = taper_k)
      offset(r = -0.9) airfoil_2d(root_c);
    linear_extrude(height = seg_h + 0.2, scale = taper_k) {
      translate([0.27 * root_c, 0.0170 * root_c]) circle(d = spar_d + 2.4);
      translate([0.70 * root_c, 0.0090 * root_c]) circle(d = pin_d + 2.2);
      for (rx = [0.16, 0.42, 0.56, 0.82]) translate([rx * root_c, -40]) square([1.0, 80]);
    }
  }
  translate([0.27 * root_c, 0.0170 * root_c, -1]) cylinder(d = spar_d, h = seg_h + 2);
  translate([0.70 * root_c, 0.0090 * root_c, -1]) cylinder(d = pin_d, h = seg_h + 2);
}
