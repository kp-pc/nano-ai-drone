// Parametric 5-inch Deadcat 4.0mm 3K Carbon Fiber Unibody Frame
// Native Raspberry Pi 5 (58x49mm) + Dual 30.5x30.5mm / 20x20mm FC Stack
// Export DXF: openscad -o unibody_50_pi5_usbc.dxf -D "EXPORT_2D=true" unibody_50_pi5_usbc.scad

EXPORT_2D = false;

plate_thickness = 4.0;      // 4.0mm 3K carbon fiber
wheelbase = 225.0;          // 225mm diagonal motor-to-motor
front_arm_sweep_deg = 12.0; // 12 deg deadcat sweep keeps 5" props out of camera FOV
arm_width = 14.0;
body_len = 145.0;
body_width = 62.0;

module rounded_rect(w, l, r) {
    offset(r = r) square([w - 2*r, l - 2*r], center = true);
}

module motor_mount(x, y) {
    translate([x, y]) {
        difference() {
            circle(d = 24.0, $fn = 48);
            // 16x16mm M3 motor pattern (2004 / 2205)
            for (a = [45, 135, 225, 315]) {
                rotate([0, 0, a]) translate([8.0, 0]) circle(d = 3.2, $fn = 24);
            }
            circle(d = 8.0, $fn = 32); // shaft clearance
        }
    }
}

module frame_2d() {
    half_wb = wheelbase / 2.0;
    front_ang = 45.0 - front_arm_sweep_deg;
    rear_ang = 45.0;

    fx = half_wb * sin(front_ang);
    fy = half_wb * cos(front_ang);
    rx = half_wb * sin(rear_ang);
    ry = -half_wb * cos(rear_ang);

    difference() {
        union() {
            rounded_rect(body_width, body_len, 6.0);
            // 4 arms
            hull() { translate([0, 20]) circle(d = arm_width); translate([ fx, fy]) circle(d = arm_width); }
            hull() { translate([0, 20]) circle(d = arm_width); translate([-fx, fy]) circle(d = arm_width); }
            hull() { translate([0, -20]) circle(d = arm_width); translate([ rx, ry]) circle(d = arm_width); }
            hull() { translate([0, -20]) circle(d = arm_width); translate([-rx, ry]) circle(d = arm_width); }
            motor_mount( fx, fy);
            motor_mount(-fx, fy);
            motor_mount( rx, ry);
            motor_mount(-rx, ry);
        }

        // Raspberry Pi 5 native 58x49mm M2.5 mounting holes
        for (x = [-24.5, 24.5], y = [-29.0, 29.0]) {
            translate([x, y]) circle(d = 2.7, $fn = 24);
        }

        // 30.5x30.5mm M3 FC stack holes
        for (x = [-15.25, 15.25], y = [-15.25, 15.25]) {
            translate([x, y]) circle(d = 3.2, $fn = 24);
        }

        // 20x20mm M2/M3 FC stack holes
        for (x = [-10.0, 10.0], y = [-10.0, 10.0]) {
            translate([x, y]) circle(d = 2.2, $fn = 24);
        }
    }
}

if (EXPORT_2D) {
    frame_2d();
} else {
    linear_extrude(height = plate_thickness) frame_2d();
}
