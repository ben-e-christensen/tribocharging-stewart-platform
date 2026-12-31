// Hanging boxes for the AlphaLab and Statiron meters, for 8020 extrusion.
// Open top, front and sides, plus an opening in the floor for cables.
// Meter slides in from the top. Top bolts sit above the meter, heads sunk. Print as modeled, floor down, no supports.
//
// X = width, Y = depth (back plate at y=0, 8020 is behind it), Z = up.

/* [Which one] */
part = "both";          // [alphalab, statiron, both]
show_meter = false;     // ghost of the meter, preview only

/* [Meters, measured: wide, deep, tall] */
alphalab = [100,   45, 150];
statiron = [115.5, 36, 104];

/* [Fit] */
gap = 1.5;              // loose on purpose: air on every side of the meter

/* [Box] */
wall    = 4;
floor_t = 4;
back_t  = 5;            // back plate
tab_h   = 26;           // back plate above the top of the meter, for the bolts
lip     = 10;           // front frame, how far it covers the face at the sides
lip_bot = 8;            // lip along the bottom, front and sides. Statiron has a
                        // feature 10.5 up from its bottom, so stay below that
post    = 9;            // corner posts, how far they wrap around the sides
ledge   = 7;            // floor left around the cable opening
front_h = 0.6;          // walls go this fraction of the way up the meter
r       = 4;            // outside corners

/* [8020 bolts] */
bolt_d = 6.8;           // clears 1/4-20, M6 and M5. 15 series (5/16) needs 8.4
head_d = 14;            // button head recess
head_h = 2;             // recess depth

$fn = 48;
eps = 0.01;

module bolt(x, z) translate([x, 0, z]) rotate([-90, 0, 0]) {
    translate([0, 0, -1]) cylinder(d = bolt_d, h = back_t + 2);
    translate([0, 0, back_t - head_h]) cylinder(d = head_d, h = head_h + 1);
}

module box(m) {
    iw = m[0] + 2*gap;  id = m[1] + 2*gap;
    ow = iw + 2*wall;   od = back_t + id + wall;
    wh = floor_t + m[2]*front_h;
    top = floor_t + m[2] + tab_h;

    difference() {
        union() {
            // tray
            difference() {
                linear_extrude(wh) hull() {
                    translate([-ow/2, 0]) square([ow, 1]);
                    for (s = [-1, 1]) translate([s*(ow/2 - r), od - r]) circle(r);
                }
                translate([-iw/2, back_t, floor_t]) cube([iw, od - wall - back_t, top]);
            }
            // back plate
            rotate([90, 0, 0]) translate([0, 0, -back_t]) linear_extrude(back_t) hull() {
                translate([-ow/2, 0]) square([ow, 1]);
                for (s = [-1, 1]) translate([s*(ow/2 - 6), top - 6]) circle(6);
            }
        }
        // front window, open at the top
        translate([-iw/2 + lip, back_t + id - 1, floor_t + lip_bot]) cube([iw - 2*lip, wall + 2, top]);
        // sides, open at the top, between the front and back corner posts
        translate([-ow/2 - 1, back_t + post - wall, floor_t + lip_bot]) cube([ow + 2, id - 2*(post - wall), top]);
        // cable opening in the floor
        translate([-iw/2 + ledge, back_t + ledge, -1]) cube([iw - 2*ledge, id - 2*ledge, floor_t + 2]);
        // bolts: outer two for a horizontal rail, middle two for a vertical one
        for (x = [-1, 0, 1]) bolt(x*iw*0.34, top - tab_h/2);
        bolt(0, floor_t + 30);
    }
    if (show_meter) %translate([-m[0]/2, back_t + gap, floor_t]) cube(m);
    echo(outside = [ow, od, top]);
}

if (part == "alphalab") box(alphalab);
if (part == "statiron") box(statiron);
if (part == "both") {
    translate([-65, 0, 0]) box(alphalab);
    translate([70, 0, 0]) box(statiron);
}
