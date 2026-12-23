"""Bench thrust rig for the A2217/8T 1100KV + 1045 digital twin.

Generates every 3D-printed part (STEP + STL), reference hardware, the full
colored assembly (STEP) and visualization meshes for the MATLAB app and the
Simscape Multibody model.

Frame: Z up, base-plate top at z = 0, thrust axis = X. The propeller runs as
a pusher (wash toward -X, away from the rig); thrust pushes the motor toward
+X, bending the vertical bar load cell about its sensitive X axis.

Run:  python -I rig_cad.py      (outputs next to this file)
"""
import json
import math
import os

import cadquery as cq

HERE = os.path.dirname(os.path.abspath(__file__))
OUT_PRINT_STEP = os.path.join(HERE, "print", "step")
OUT_PRINT_STL = os.path.join(HERE, "print", "stl")
OUT_ASM = os.path.join(HERE, "assembly")
OUT_VIZ = os.path.join(HERE, "viz")
for d in (OUT_PRINT_STEP, OUT_PRINT_STL, OUT_ASM, OUT_VIZ):
    os.makedirs(d, exist_ok=True)

# ---------------------------------------------------------------- key dims (mm)
M3, M4 = 3.4, 4.4                 # clearance holes
AXIS_Z = 175.0                    # motor axis height above base top
MOUNT_X = -12.0                   # motor mounting face (carriage -X face)
LC_W = 12.7                       # bar load cell section (X = sensitive axis)
LC_Z0, LC_Z1 = 60.0, 140.0        # load cell span (80 mm bar)
PROP_R = 127.0                    # 10 in prop
PROP_X = MOUNT_X - 46.0           # prop plane (x = -58)
GUARD_R_IN, GUARD_T = 140.0, 3.0  # shroud inner radius, wall
GUARD_X0, GUARD_X1 = -78.0, -46.0 # shroud axial span (grid on x0 face)
BASE = dict(x0=-90.0, x1=120.0, y0=-100.0, y1=100.0, t=8.0)


def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def cyl_x(r, x0, x1, y=0.0, z=AXIS_Z):
    return cq.Workplane("YZ").circle(r).extrude(x1 - x0).translate((x0, y, z))


def hole_x(r, x0, x1, y, z):
    return cyl_x(r, x0, x1, y, z)


def hole_z(r, x, y, z0, z1):
    return cq.Workplane("XY").circle(r).extrude(z1 - z0).translate((x, y, z0))


def hole_y(r, x, z, y0, y1):
    return cq.Workplane("XZ").circle(r).extrude(-(y1 - y0)).translate((x, y0, z))


# ============================================================== PRINTED PARTS
def base_plate():
    b = BASE
    p = box(b["x0"], b["x1"], b["y0"], b["y1"], -b["t"], 0).edges("|Z").fillet(8)
    # underside lightening pockets (ribbed grid, 3 mm skin on top)
    for i in range(6):
        for j in range(5):
            x0 = b["x0"] + 12 + i * 32
            y0 = b["y0"] + 12 + j * 36
            p = p.cut(box(x0, x0 + 26, y0, y0 + 30, -b["t"], -3.0))
    # bench clamp holes in corners
    for x in (b["x0"] + 10, b["x1"] - 10):
        for y in (b["y0"] + 10, b["y1"] - 10):
            p = p.cut(hole_z(3.25, x, y, -b["t"], 0))
    # load cell tower (M4)
    for x in (40.0, 65.0):
        for y in (-25.0, 25.0):
            p = p.cut(hole_z(M4 / 2, x, y, -b["t"], 0))
    # guard stand (M4)
    for x in (-72.0, -50.0):
        for y in (-88.0, 88.0):
            p = p.cut(hole_z(M4 / 2, x, y, -b["t"], 0))
    # electronics box (M3)
    for x in (6.0, 104.0):
        for y in (46.0, 89.0):
            p = p.cut(hole_z(M3 / 2, x, y, -b["t"], 0))
    # ESC cradle (M3)
    for y in (-26.0, 26.0):
        p = p.cut(hole_z(M3 / 2, 97.0, y, -b["t"], 0))
    # battery bay: rails + strap slots
    p = p.union(box(0, 110, -96, -93, 0, 5)).union(box(0, 110, -47, -44, 0, 5))
    for x in (25.0, 85.0):
        p = p.cut(box(x - 10, x + 10, -92, -89, -b["t"], 0)).cut(box(x - 10, x + 10, -51, -48, -b["t"], 0))
    # cable channel from tower to electronics box
    p = p.cut(box(20, 30, 30, 40, -2.0, 0))
    # engraved label
    p = p.cut(cq.Workplane("XY").text("A2217 TWIN RIG", 8, -0.8, halign="center")
              .translate((15, -20, 0)).rotate((15, -20, 0), (15, -20, 1), 0))
    return p


def load_cell_tower():
    wall = box(LC_W + 2.0, LC_W + 14.0, -20, 20, 0, 90)
    flange = box(LC_W + 2.0, 74.7, -30, 30, 0, 6)
    t = wall.union(flange)
    # gussets
    for y0 in (-20.0, 14.0):
        g = (cq.Workplane("XZ").polyline([(LC_W + 14.0, 6), (LC_W + 14.0, 80), (70.0, 6)]).close()
             .extrude(-6).translate((0, y0, 0)))
        t = t.union(g)
    # contact pad (only the fixed end of the bar touches the tower)
    t = t.union(box(LC_W, LC_W + 2.0, -8, 8, LC_Z0 - 2, LC_Z0 + 28))
    # bar bolts M4 at 5 / 20 mm from the bar end, counterbored on +X
    for z in (LC_Z0 + 5, LC_Z0 + 20):
        t = t.cut(hole_x(M4 / 2, LC_W - 1, LC_W + 15, 0, z))
        t = t.cut(hole_x(4.2, LC_W + 10.0, LC_W + 15, 0, z))
    # base bolts
    for x in (40.0, 65.0):
        for y in (-25.0, 25.0):
            t = t.cut(hole_z(M4 / 2, x, y, 0, 6)).cut(hole_z(4.2, x, y, 3.5, 6))
    # strain-gauge cable slot
    t = t.cut(box(LC_W + 1.0, LC_W + 15, -3, 3, 40, 52))
    return t


def motor_carriage():
    c = box(MOUNT_X, -2.0, -22, 22, 108, 202).edges("|X").fillet(3.0)
    c = c.union(box(-2.0, 0.0, -8, 8, LC_Z1 - 27, LC_Z1 + 2))          # contact pad on bar top end
    c = c.union(box(MOUNT_X, -2.0, -6, 6, 202, 232))                    # sensor mast
    c = c.union(box(-38.0, -2.0, -6, 6, 226, 232))                      # FC-51 arm
    c = c.union(box(-38.0, -35.0, -8, 8, 200, 232))                     # FC-51 tab
    c = c.union(box(MOUNT_X, 10.0, 22, 26, 150, 172))                   # MPU6050 wing (+Y side)
    # bar bolts (bar holes 5 / 20 mm from top end), counterbored on -X
    for z in (LC_Z1 - 20, LC_Z1 - 5):
        c = c.cut(hole_x(M4 / 2, MOUNT_X - 1, 1, 0, z)).cut(hole_x(4.2, MOUNT_X - 1, MOUNT_X + 4, 0, z))
    # motor: centre clearance + 4 radial M3 slots (fits 16 / 19 / 25 mm X-mount patterns)
    c = c.cut(hole_x(5.0, MOUNT_X - 1, 1, 0, AXIS_Z))
    for k in range(4):
        a = math.radians(45 + 90 * k)
        slot = (cq.Workplane("YZ").slot2D(7.0, M3, 0).extrude(12)
                .rotate((0, 0, 0), (1, 0, 0), math.degrees(a))
                .translate((MOUNT_X - 1, 10.5 * math.cos(a), AXIS_Z + 10.5 * math.sin(a))))
        c = c.cut(slot)
    # FC-51 adjustment slot (M3, vertical, sets the 3-6 mm gap to the bell)
    c = c.cut(cq.Workplane("YZ").slot2D(10.0, M3, 90).extrude(5).translate((-39.0, 0, 217)))
    # MPU6050 (GY-521) M3 holes, 15 mm pitch
    for x in (-6.0, 9.0):
        c = c.cut(hole_y(1.6, x - 4.0, 161, 21, 27))
    # sensor cable tie slots
    c = c.cut(box(-9, -5, -23, 23, 190, 193))
    return c


def guard_quadrant():
    """One of four identical shroud quadrants (spans -45..+45 deg about +Y)."""
    r0, r1 = GUARD_R_IN, GUARD_R_IN + GUARD_T
    L = GUARD_X1 - GUARD_X0
    ring = cyl_x(r1, GUARD_X0, GUARD_X1).cut(cyl_x(r0, GUARD_X0 - 1, GUARD_X1 + 1))
    # exhaust-side finger grid on the x0 face: 2 rings + spokes at +-22.5 deg
    grid = None
    for r in (60.0, 100.0):
        g = cyl_x(r + 1.5, GUARD_X0, GUARD_X0 + 2.5).cut(cyl_x(r - 1.5, GUARD_X0 - 1, GUARD_X0 + 4))
        grid = g if grid is None else grid.union(g)
    for ang in (-22.5, 22.5):
        s = (box(GUARD_X0, GUARD_X0 + 2.5, 22.0, r0 + 0.5, -1.5, 1.5)
             .rotate((0, 0, 0), (1, 0, 0), ang).translate((0, 0, AXIS_Z)))
        grid = grid.union(s)
    full = ring.union(grid)
    # keep the -45..45 deg wedge
    wedge = (cq.Workplane("YZ").polyline([(0, 0), (400, 400), (400, -400)]).close()
             .extrude(L + 10).translate((GUARD_X0 - 5, 0, AXIS_Z)))
    q = full.intersect(wedge)
    # joining ears (tangential M3 bolt) at both ends
    for sgn in (1, -1):
        # ear sits just inside the +-45 deg boundary; neighbours' ears meet face to face
        z0, z1 = (-5.0, 0.0) if sgn > 0 else (0.0, 5.0)
        ear = box(GUARD_X0 + 6, GUARD_X1 - 6, r1 - 1, r1 + 10, z0, z1)
        ear = ear.cut(hole_z(M3 / 2, (GUARD_X0 + GUARD_X1) / 2, r1 + 5, -6, 6))
        ear = ear.rotate((0, 0, 0), (1, 0, 0), 45 * sgn).translate((0, 0, AXIS_Z))
        q = q.union(ear)
    # stand-attachment hole (radial) at mid-quadrant
    q = q.cut(cq.Workplane("XZ").circle(M3 / 2).extrude(-12)
              .translate(((GUARD_X0 + GUARD_X1) / 2, r0 - 4, AXIS_Z)))
    return q


def guard_stand():
    s = box(-80.0, -42.0, -100, 100, 0, 6)
    xc = (GUARD_X0 + GUARD_X1) / 2
    r_out = GUARD_R_IN + GUARD_T
    for y in (-70.0, 0.0, 70.0):
        ztop = AXIS_Z - math.sqrt(r_out ** 2 - y ** 2) + 4
        post = box(xc - 6, xc + 6, y - 6, y + 6, 0, ztop)
        post = post.cut(cyl_x(r_out, GUARD_X0 - 1, GUARD_X1 + 1))      # saddle to the shroud
        s = s.union(post)
    for x in (-72.0, -50.0):
        for y in (-88.0, 88.0):
            s = s.cut(hole_z(M4 / 2, x, y, 0, 6))
    # radial M3 into the bottom quadrant
    s = s.cut(hole_z(M3 / 2, xc, 0, 0, 40))
    return s


def electronics_box():
    x0, x1, y0, y1, h, w = 0.0, 110.0, 40.0, 95.0, 35.0, 2.0
    b = box(x0, x1, y0, y1, 0, h).edges("|Z").fillet(3)
    b = b.cut(box(x0 + w, x1 - w, y0 + w, y1 - w, w, h + 1).edges("|Z").fillet(1.5))
    # mounting tabs
    for x in (6.0, 104.0):
        for y in (46.0, 89.0):
            b = b.cut(hole_z(M3 / 2, x, y, 0, w))
    # ESP32 DevKit standoffs (47.0 x 23.4 hole pitch)
    for dx in (0.0, 47.0):
        for dy in (0.0, 23.4):
            px, py = 22.0 + dx, 52.0 + dy
            b = b.union(hole_z(3.0, px, py, w, w + 6)).cut(hole_z(1.25, px, py, w, w + 6))
    # HX711 standoffs (29 x 17 pitch)
    for dx in (0.0, 29.0):
        for dy in (0.0, 17.0):
            px, py = 76.0 + dx - 5, 58.0 + dy
            b = b.union(hole_z(2.6, px, py, w, w + 5)).cut(hole_z(1.1, px, py, w, w + 5))
    # USB port (ESP32) on -X wall, cable glands on -Y wall
    b = b.cut(box(x0 - 1, x0 + w + 1, 59, 71, 8, 16))
    for x in (20.0, 45.0, 70.0, 95.0):
        b = b.cut(cq.Workplane("XZ").circle(3.5).extrude(-5).translate((x, y0 - 1, 20)))
    return b


def electronics_lid():
    x0, x1, y0, y1, w = 0.0, 110.0, 40.0, 95.0, 2.0
    lid = box(x0, x1, y0, y1, 35, 37).edges("|Z").fillet(3)
    lid = lid.union(box(x0 + w + 0.3, x1 - w - 0.3, y0 + w + 0.3, y1 - w - 0.3, 33, 35))
    lid = lid.cut(box(x0 + w + 2.3, x1 - w - 2.3, y0 + w + 2.3, y1 - w - 2.3, 32, 35))
    for i in range(8):
        lid = lid.cut(box(15 + i * 9, 19 + i * 9, 50, 85, 34, 38))            # vents
    # BME280 mast on the lid, far from motor heat and prop wash
    lid = lid.union(hole_z(4.0, 100.0, 86.0, 37, 62)).union(box(96, 104, 84, 88, 62, 75))
    lid = lid.cut(hole_y(1.25, 100.0, 70.0, 83, 89)).cut(hole_z(1.5, 100.0, 86.0, 30, 62))
    return lid


def esc_cradle():
    c = box(82.0, 112.0, -34, 34, 0, 12)
    c = c.cut(box(84.0, 110.0, -35, 35, 3, 13))
    for y in (-26.0, 26.0):
        c = c.cut(hole_z(M3 / 2, 97.0, y, 0, 3))
    for y in (-12.0, 12.0):
        c = c.cut(box(80, 114, y - 2, y + 2, 1, 3))                          # zip-tie channels
    return c


# ========================================================= REFERENCE HARDWARE
def load_cell():
    lc = box(0, LC_W, -LC_W / 2, LC_W / 2, LC_Z0, LC_Z1)
    lc = lc.cut(hole_y(5.0, LC_W / 2, (LC_Z0 + LC_Z1) / 2, -7, 7))           # bending window
    lc = lc.cut(hole_y(5.0, LC_W / 2, (LC_Z0 + LC_Z1) / 2 + 9, -7, 7))
    lc = lc.cut(hole_y(5.0, LC_W / 2, (LC_Z0 + LC_Z1) / 2 - 9, -7, 7))
    for z in (LC_Z0 + 5, LC_Z0 + 20, LC_Z1 - 20, LC_Z1 - 5):
        lc = lc.cut(hole_x(1.7, -1, LC_W + 1, 0, z))
    return lc


def x_mount():
    a = box(-1.5, 1.5, -20, 20, -3, 3).rotate((0, 0, 0), (1, 0, 0), 45)
    b = box(-1.5, 1.5, -20, 20, -3, 3).rotate((0, 0, 0), (1, 0, 0), -45)
    return a.union(b).union(cyl_x(9, -1.5, 1.5, 0, 0)).translate((MOUNT_X - 1.5, 0, AXIS_Z))


def rotor_local():
    """Rotating assembly in a local frame: rotation axis = +Z, origin on the
    motor mounting face, +Z pointing from the motor toward the propeller."""
    bell = cq.Workplane("XY").circle(14).extrude(33).translate((0, 0, 3))
    bell = bell.cut(cq.Workplane("XY").circle(11.5).extrude(28).translate((0, 0, 3)))
    for k in range(6):                                                        # cooling windows
        bell = bell.cut(box(-3, 3, 5, 15, 31, 37).rotate((0, 0, 0), (0, 0, 1), 60 * k))
    shaft = cq.Workplane("XY").circle(2).extrude(53).translate((0, 0, 3))
    adapter = cq.Workplane("XY").circle(4).extrude(16).translate((0, 0, 36))
    hub = cq.Workplane("XY").circle(7).extrude(8).translate((0, 0, 42))
    nut = cq.Workplane("XY").polygon(6, 11).extrude(5).translate((0, 0, 50))
    blades = None
    for side in (1, -1):
        wires = []
        for r, chord, twist, thk in ((8, 16, 32, 4.0), (40, 24, 22, 3.0), (90, 20, 13, 2.0), (126, 9, 8, 1.2)):
            t = math.radians(twist)
            wires.append(cq.Wire.makeEllipse(
                chord / 2, thk / 2, cq.Vector(side * r, 0, 46), cq.Vector(side, 0, 0),
                cq.Vector(0, math.cos(t), side * math.sin(t))))
        bl = cq.Workplane("XY").add(cq.Solid.makeLoft(wires, True))
        blades = bl if blades is None else blades.union(bl)
    marker = box(-3, 3, 13.9, 14.3, 10, 30)                                   # reflective tape for FC-51
    return dict(bell=bell, shaft=shaft.union(adapter).union(nut), hub=hub, blades=blades, marker=marker)


def place_rotor(shape, angle_deg=0.0):
    return (shape.rotate((0, 0, 0), (0, 0, 1), angle_deg)
            .rotate((0, 0, 0), (0, 1, 0), -90).translate((MOUNT_X, 0, AXIS_Z)))


def board(x0, y0, z0, lx, ly, t=1.6):
    return box(x0, x0 + lx, y0, y0 + ly, z0, z0 + t)


def hardware():
    h = {}
    h["load_cell"] = load_cell()
    h["x_mount"] = x_mount()
    h["esp32"] = board(15.5, 50.0, 8.0, 55, 28).union(box(40, 58, 54, 72, 9.6, 12.6))
    h["hx711"] = board(68.0, 54.0, 7.0, 36, 21)
    h["esc"] = box(84.5, 109.5, -30, 30, 3, 11)
    h["battery"] = box(3, 107, -92.5, -47.5, 0, 25).edges("|Y").fillet(3)
    # FC-51 PCB hangs on the tab, IR emitter/receiver pair at the lower end facing the bell
    h["fc51"] = (box(-35.0, -33.4, -7, 7, 193, 225)
                 .union(box(-33.4, -30.0, -6, -1, 193, 198))
                 .union(box(-33.4, -30.0, 1, 6, 193, 198)))
    h["mpu6050"] = box(-10.0, 11.0, 26.0, 27.6, 153, 169)
    h["bme280"] = box(96.5, 103.5, 88.0, 89.0, 64, 76)
    return h


# ================================================================== EXPORT
def export(shape, name, folder_step, folder_stl, tol=0.05):
    cq.exporters.export(shape, os.path.join(folder_step, name + ".step"))
    cq.exporters.export(shape, os.path.join(folder_stl, name + ".stl"), tolerance=tol, angularTolerance=0.15)


def main():
    printed = {
        "base_plate": (base_plate(), (0.20, 0.22, 0.26)),
        "load_cell_tower": (load_cell_tower(), (0.95, 0.45, 0.10)),
        "motor_carriage": (motor_carriage(), (0.95, 0.45, 0.10)),
        "guard_stand": (guard_stand(), (0.20, 0.22, 0.26)),
        "electronics_box": (electronics_box(), (0.30, 0.33, 0.38)),
        "electronics_lid": (electronics_lid(), (0.30, 0.33, 0.38)),
        "esc_cradle": (esc_cradle(), (0.30, 0.33, 0.38)),
    }
    gq = guard_quadrant()
    for name, (shape, _) in printed.items():
        export(shape, name, OUT_PRINT_STEP, OUT_PRINT_STL)
    export(gq, "guard_quadrant_x4", OUT_PRINT_STEP, OUT_PRINT_STL)

    hw = hardware()
    rot = rotor_local()
    hw_colors = {"load_cell": (0.75, 0.75, 0.78), "x_mount": (0.55, 0.55, 0.6), "esp32": (0.05, 0.25, 0.55),
                 "hx711": (0.1, 0.45, 0.15), "esc": (0.1, 0.1, 0.12), "battery": (0.85, 0.75, 0.1),
                 "fc51": (0.1, 0.3, 0.7), "mpu6050": (0.15, 0.35, 0.75), "bme280": (0.5, 0.1, 0.5)}
    rot_colors = {"bell": (0.75, 0.1, 0.1), "shaft": (0.7, 0.7, 0.72), "hub": (0.12, 0.12, 0.12),
                  "blades": (0.12, 0.12, 0.12), "marker": (0.98, 0.98, 0.98)}

    asm = cq.Assembly(name="A2217_twin_rig")
    manifest = {"axis_origin_mm": [MOUNT_X, 0, AXIS_Z], "axis_dir": [-1, 0, 0],
                "prop_plane_x_mm": PROP_X, "parts": []}
    for name, (shape, col) in printed.items():
        asm.add(shape, name=name, color=cq.Color(*col))
        cq.exporters.export(shape, os.path.join(OUT_VIZ, name + ".stl"), tolerance=0.2, angularTolerance=0.3)
        manifest["parts"].append({"name": name, "file": name + ".stl", "color": col, "group": "static", "printed": True})
    for k in range(4):
        q = gq.rotate((0, 0, AXIS_Z), (1, 0, AXIS_Z), 90 * k)
        asm.add(q, name=f"guard_quadrant_{k + 1}", color=cq.Color(0.95, 0.45, 0.10, 0.85))
        cq.exporters.export(q, os.path.join(OUT_VIZ, f"guard_quadrant_{k + 1}.stl"), tolerance=0.2, angularTolerance=0.3)
        manifest["parts"].append({"name": f"guard_quadrant_{k + 1}", "file": f"guard_quadrant_{k + 1}.stl",
                                  "color": (0.95, 0.45, 0.10), "group": "guard", "printed": True})
    for name, shape in hw.items():
        asm.add(shape, name=name, color=cq.Color(*hw_colors[name]))
        cq.exporters.export(shape, os.path.join(OUT_VIZ, name + ".stl"), tolerance=0.2, angularTolerance=0.3)
        manifest["parts"].append({"name": name, "file": name + ".stl", "color": hw_colors[name],
                                  "group": "load_cell" if name == "load_cell" else "static", "printed": False})
    for name, shape in rot.items():
        asm.add(place_rotor(shape), name="rotor_" + name, color=cq.Color(*rot_colors[name]))
        cq.exporters.export(shape, os.path.join(OUT_VIZ, "rotor_" + name + ".stl"), tolerance=0.1, angularTolerance=0.2)
        manifest["parts"].append({"name": "rotor_" + name, "file": "rotor_" + name + ".stl",
                                  "color": rot_colors[name], "group": "rotor_local", "printed": False})
    asm.export(os.path.join(OUT_ASM, "rig_assembly.step"))

    # rotor (local frame) as one STEP for Simscape Multibody
    r_all = cq.Workplane("XY").add(cq.Compound.makeCompound([v.val() for v in rot.values()]))
    cq.exporters.export(r_all, os.path.join(OUT_ASM, "rotor_local.step"))
    stat = cq.Workplane("XY").add(cq.Compound.makeCompound([sh.val() for sh, _ in printed.values()]))
    cq.exporters.export(stat, os.path.join(OUT_ASM, "rig_static_printed.step"))

    # Simscape Multibody bodies (one File Solid each, colored in Simulink)
    sm = os.path.join(OUT_ASM, "multibody")
    os.makedirs(sm, exist_ok=True)
    guard = cq.Workplane("XY").add(cq.Compound.makeCompound(
        [gq.rotate((0, 0, AXIS_Z), (1, 0, AXIS_Z), 90 * k).val() for k in range(4)]))
    groups = {
        "sm_frame": [printed[n][0] for n in ("base_plate", "guard_stand", "electronics_box", "electronics_lid", "esc_cradle")],
        "sm_tower_carriage": [printed["load_cell_tower"][0], printed["motor_carriage"][0]],
        "sm_guard": [guard],
        "sm_load_cell": [hw["load_cell"], hw["x_mount"]],
        "sm_electronics": [hw[n] for n in ("esp32", "hx711", "esc", "fc51", "mpu6050", "bme280")],
        "sm_battery": [hw["battery"]],
        "sm_rotor_bell": [rot["bell"], rot["marker"], rot["shaft"]],
        "sm_rotor_prop": [rot["hub"], rot["blades"]],
    }
    for name, shapes in groups.items():
        comp = cq.Workplane("XY").add(cq.Compound.makeCompound([s.val() for s in shapes]))
        cq.exporters.export(comp, os.path.join(sm, name + ".step"))
        cq.exporters.export(comp, os.path.join(sm, name + ".stl"), tolerance=0.15, angularTolerance=0.25)
    with open(os.path.join(OUT_VIZ, "manifest.json"), "w") as f:
        json.dump(manifest, f, indent=1)

    for name, (shape, _) in list(printed.items()) + [("guard_quadrant_x4", (gq, None))]:
        bb = shape.val().BoundingBox()
        print(f"{name:22s} {bb.xlen:6.1f} x {bb.ylen:6.1f} x {bb.zlen:6.1f} mm   "
              f"vol {shape.val().Volume() / 1000:6.1f} cm3")


if __name__ == "__main__":
    main()
