// Parametric 3D-Printable VTOL Hardware Suite (Aero-Tri Y3)
// Open in free OpenSCAD -> Press F6 (Render) -> File -> Export as STL
// Recommended Print Material: PETG-CF or ASA (4 perimeters, 45% gyroid infill)
$fn = 72;
boom_sq = 12.15;   // Square carbon nacelle boom pocket (mm)
spar_od = 12.15;   // Main roll-wrapped carbon wing spar bore (mm)
shaft_d = 6.05;    // Pivot shaft diameter (mm)
brg_od  = 13.05;   // Flanged ball bearing OD (686ZZ, mm)
brg_w   = 5.0;     // Bearing width (mm)

// PART 1: Stationary Boom Dual-Bearing Tilt Saddle
module boom_bearing_saddle() {
  difference() {
    union() {
      translate([-18, -12, 0]) cube([36, 40, boom_sq + 8]);
      translate([0, -8, (boom_sq + 8)/2]) rotate([0, 90, 0]) cylinder(d = brg_od + 7, h = 26, center = true);
    }
    translate([-boom_sq/2, -2, 4]) cube([boom_sq, 35, boom_sq]);
    translate([-0.6, -2, -1]) cube([1.2, 35, boom_sq + 6]);
    for (y = [8, 22]) translate([-20, y, 2]) rotate([0, 90, 0]) cylinder(d = 3.2, h = 40);
    translate([0, -8, (boom_sq + 8)/2]) rotate([0, 90, 0]) cylinder(d = shaft_d + 0.6, h = 30, center = true);
    for (s = [-1, 1]) translate([s * (13 - brg_w/2 + 0.1), -8, (boom_sq + 8)/2]) rotate([0, 90, 0]) cylinder(d = brg_od, h = brg_w + 0.2, center = true);
  }
}

// PART 2: Rotating Motor Clevis + 20mm Over-Center Bellcrank Arm
module motor_tilt_clevis() {
  difference() {
    union() {
      for (x = [-16.5, 13.5]) {
        hull() {
          translate([x, 0, 0]) rotate([0, 90, 0]) cylinder(d = 15, h = 3);
          translate([x, 22, 14]) cube([3, 8, 4]);
        }
      }
      hull() {
        translate([13.5, 0, 0]) rotate([0, 90, 0]) cylinder(d = 14, h = 3.5);
        translate([13.5, 0, -20]) rotate([0, 90, 0]) cylinder(d = 8, h = 3.5);
      }
      translate([-16.5, 10, 15]) cube([33, 30, 4.5]);
    }
    rotate([0, 90, 0]) cylinder(d = shaft_d, h = 42, center = true);
    translate([12, 0, -20]) rotate([0, 90, 0]) cylinder(d = 3.0, h = 10);
    translate([0, 25, 13]) cylinder(d = 9.5, h = 10);
    for (a = [0, 180]) translate([0, 25, 13]) rotate([0, 0, a]) translate([8, 0, 0]) cylinder(d = 3.2, h = 10);
    for (a = [90, 270]) translate([0, 25, 13]) rotate([0, 0, a]) translate([9.5, 0, 0]) cylinder(d = 3.2, h = 10);
  }
}

// PART 3: Orthogonal Main Wing Spar (Ø12mm) to Square Nacelle Boom Clamp
module spar_boom_clamp() {
  difference() {
    cube([34, 34, boom_sq + spar_od + 10], center = true);
    translate([0, 0, -(boom_sq + 2)/2]) rotate([0, 90, 0]) cylinder(d = spar_od, h = 40, center = true);
    translate([-boom_sq/2, -20, 2]) cube([boom_sq, 40, boom_sq]);
    for (dx = [-12, 12], dy = [-12, 12]) translate([dx, dy, -25]) cylinder(d = 3.2, h = 50);
  }
}

boom_bearing_saddle();
translate([55, 0, 10]) motor_tilt_clevis();
translate([115, 12, 14]) spar_boom_clamp();
