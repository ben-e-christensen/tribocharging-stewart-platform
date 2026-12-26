// Charge probe mount, simple version. One printed part:
// back plate, round hole for the AlphaLab probe, two heat-set inserts in the
// left side that the Statiron head bolts to.
//
// X = across the carriage, Y = out from the blue face (y=0), Z = up.
// z=0 is the bottom of the mount. With the screws near the bottom of the slots
// that is flush with the bottom of the blue part.
// Print as modeled, bottom down.

/* [View] */
view = "assembly";      // [assembly, print]

/* [Blue part] */
col_spacing = 33.5;     // bolt_sp in the old mount
row_pitch   = 15;       // slot rows in the old mount
blue_below  = 18;       // ESTIMATE from photo: bottom edge to lowest insert row.
                        // Slots have room for 14 or more, so it need not be exact.
carriage_w  = 55;       // ESTIMATE from photo: width of the front face

/* [Statiron head, 55 x 25 x 14, window facing down. From the old mount] */
win_end = 7.5;          // window center from the end opposite the cable (sensor_head)
hole_a  = 12;           // screw holes, from that same end (stat_bolt_dist2)
hole_b  = 37.5;         // 55 - stat_bolt_dist1
hole_up = 21;           // up from the window face: 4 mm below the top edge
stat_side = "A";        // [A:as drawn, B:mirrored to the other side]

/* [Sensors] */
sensor_drop = 5;        // both sensors stick out this far below the mount
bore_d      = 31.5;     // same as the hole in the gray mount

/* [Body] */
plate_t   = 8;
block_max = 25;         // height of the block around the probe (shrinks to clear the screws)
side_wall = 7.25;       // bore to Statiron; fits an insert without hitting the bore
fin_t     = 4;
blue_gap  = 1.5;          // Statiron to the side of the blue part

/* [Hardware: M3] */
m3_clear = 3.4;
washer_d = 7;
insert_d = 4.6;
insert_l = 6;

/* [Preview only] */
bed_gap = 0;            // show the scanned surface this far below the sensors, 0 = off

/* [Hidden] */
$fn = 96;
e = 0.01;
stat_l = 55; stat_h = 25; stat_t = 14;

// X: Statiron sits just outside the blue part, everything else inside its width
blk_l   = -carriage_w/2 - blue_gap;
probe_x = blk_l + side_wall + bore_d/2;
blk_r   = probe_x + bore_d/2 + insert_l + 3;
right   = carriage_w/2;
win_x   = blk_l - stat_t/2;

// Y: far enough out that the rear Statiron screw still lands in the block
hole_b_y = 6;
stat_y1  = max(hole_b_y + hole_b, plate_t + 4 + bore_d/2 + win_end);
probe_y  = stat_y1 - win_end;
front    = probe_y + bore_d/2 + 4;

// Z
stat_z0 = -sensor_drop;
k0 = 1;                                  // flush position uses insert rows 2 and 4
slot_extra = 4;                          // slots start this far below the flush position
flush_z = blue_below + k0*row_pitch;     // screw height when flush
slot_z0 = flush_z - slot_extra;
base_h  = min(block_max, slot_z0 - washer_d/2 - 0.5);
travel  = row_pitch + 1 + slot_extra;
plate_h = slot_z0 + 2*row_pitch + travel + 6;

echo(str("OFFSET, AlphaLab minus Statiron (dx,dy): ", [(probe_x - win_x)*(stat_side == "A" ? 1 : -1), probe_y - (stat_y1 - win_end)]));
echo(str("Flush position uses insert rows ", k0 + 1, " and ", k0 + 3, " counted from the bottom"));

assert(2*row_pitch - travel > m3_clear + 4, "Row pitch too small: slots nearly merge");
assert(side_wall >= insert_l + 1, "Statiron inserts would break into the bore");
assert(stat_z0 + hole_up > insert_d/2 + 1.5, "Statiron screws too close to the bottom");
assert(stat_z0 + hole_up < base_h - insert_d/2 - 1.5, "Statiron screws too close to the top of the block");
assert(-col_spacing/2 - washer_d/2 >= blk_l + fin_t, "Left washers hit the fin");

module rot_x() rotate([0, 90, 0]) children();
module rot_y() rotate([-90, 0, 0]) children();

module mount() difference() {
    union() {
        // back plate
        translate([blk_l, 0, 0]) cube([right - blk_l, plate_t, plate_h]);
        // block
        translate([blk_l, 0, 0]) cube([blk_r - blk_l, front, base_h]);
        // fin
        translate([blk_l, 0, 0]) rotate([90, 0, 90]) linear_extrude(fin_t)
            polygon([[0, 0], [front, 0], [front, base_h], [plate_t, plate_h], [0, plate_h]]);
    }
    // AlphaLab hole
    translate([probe_x, probe_y, -e]) cylinder(d = bore_d, h = base_h + 2*e);
    translate([probe_x, probe_y, base_h - 1]) cylinder(d1 = bore_d, d2 = bore_d + 2, h = 1 + e);
    // AlphaLab set screw, from the right
    translate([blk_r + e, probe_y, base_h/2]) rotate([0, -90, 0]) {
        cylinder(d = insert_d, h = insert_l + e);
        cylinder(d = m3_clear, h = blk_r - probe_x);
    }
    // Statiron inserts, in the left side
    for (h = [hole_a, hole_b]) translate([blk_l - e, stat_y1 - h, stat_z0 + hole_up])
        rot_x() cylinder(d = insert_d, h = insert_l + e);
    // slots to the blue part
    for (x = [-1, 1]*col_spacing/2, k = [0, 2]) hull() for (z = [0, travel])
        translate([x, -e, slot_z0 + k*row_pitch + z]) rot_y() cylinder(d = m3_clear, h = plate_t + 2*e);
}

// Stand-ins for real parts, never printed.
module probe() translate([probe_x, probe_y, -sensor_drop]) cylinder(d = bore_d - 0.1, h = 80);  // length is a guess
module head() difference() {
    translate([blk_l - stat_t, stat_y1 - stat_l, stat_z0]) cube([stat_t, stat_l, stat_h]);
    for (h = [hole_a, hole_b]) translate([blk_l - stat_t - 1, stat_y1 - h, stat_z0 + hole_up])
        rot_x() cylinder(d = 3.2, h = stat_t + 2);
}
module window() translate([win_x - 4, probe_y - 4, stat_z0 - 0.3]) cube([8, 8, 1]);
module cable() {
    y0 = stat_y1 - stat_l;
    p = [[win_x, y0, 8], [win_x, y0 - 14, 12], [win_x - 8, y0 - 20, 30], [win_x - 8, y0 - 20, 85]];
    for (i = [0:2]) hull() { translate(p[i]) sphere(d = 5, $fn = 24); translate(p[i+1]) sphere(d = 5, $fn = 24); }
}
module carriage() difference() {
    translate([-carriage_w/2, -25.05, 0]) cube([carriage_w, 25, 2*blue_below + 3*row_pitch]);
    for (x = [-1, 1]*col_spacing/2, r = [0:3])
        translate([x, -8, blue_below + r*row_pitch]) rot_y() cylinder(d = 4.2, h = 9);
}
module screws() {
    for (x = [-1, 1]*col_spacing/2, k = [0, 2])
        translate([x, plate_t, flush_z + k*row_pitch]) rot_y() cylinder(d = 5.5, h = 3);
    for (h = [hole_a, hole_b])
        translate([blk_l - stat_t - 3, stat_y1 - h, stat_z0 + hole_up]) rot_x() cylinder(d = 5.5, h = 3);
}

side_m = stat_side == "A" ? 0 : 1;
if (view == "print") mirror([side_m, 0, 0]) mount();
else if (view == "check") {              // should come out empty
    intersection() { mount(); union() { probe(); translate([-0.01, 0, 0]) head(); carriage(); translate([0, 0.01, 0]) screws(); } }
    intersection() { head(); union() { probe(); carriage(); } }
} else mirror([side_m, 0, 0]) {
    color("silver") mount();
    color("seagreen") head();
    color("white") window();
    color("dimgray") cable();
    color("orange") probe();
    color("dodgerblue") carriage();
    color("red") screws();
    if (bed_gap > 0) color("tan") translate([-75, -25, -sensor_drop - bed_gap - 5]) cube([130, 95, 5]);
}
