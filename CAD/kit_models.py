#!/usr/bin/env python3
"""NAFSAN ARM R1 - detailed, true-colour 3D models of the bought electronic parts.

These are for pictures only (the electronics kit photo and the animation). The fit tests in
check_fit.py use the simple boxes in arm_generator.py. Sizes follow the real parts:
DFRobot micro:Driver + BBC micro:bit V2 (from mb_hw.py), MG90S / SG90 servos, 2 x 18650 holder,
MP1584EN buck, KCD1 rocker, Dupont jumper wires, M3 screws and nuts. (The Arduino-era models - Uno,
Sensor Shield, HC-05, joysticks, IR, buzzer - are kept but no longer used.)

Every function returns a list of photo_render items in the part's own frame.
"""
import math

import numpy as np
from manifold3d import Manifold

import arm_generator as g
import mb_hw
from photo_render import prepare, tris_of, xf_item

box, cyl_z, cyl_x, cyl_y, union, extrude = g.box, g.cyl_z, g.cyl_x, g.cyl_y, g.union, g.extrude

# colours
PCB_BLUE = (14, 82, 170)
PCB_BLUE2 = (24, 104, 196)
PCB_GREEN = (22, 112, 66)
SILK = (236, 238, 240)
BLACK = (22, 22, 24)
DARKGREY = (52, 52, 56)
SILVER = (196, 199, 204)
TIN = (210, 212, 214)
GOLD = (222, 176, 70)
BRASS = (205, 168, 92)
COPPER = (196, 118, 66)
WIRE_BROWN, WIRE_RED, WIRE_ORANGE = (104, 62, 36), (205, 32, 30), (244, 140, 24)
WIRE_BLACK = (34, 34, 36)
SG90_BLUE = (38, 104, 214)
MG90S_BLACK = (34, 34, 37)
TT_YELLOW = (250, 196, 28)
CREAM = (238, 233, 218)
CELL_BLUE = (36, 78, 172)
HORN_WHITE = (246, 246, 242)


def I(m, col, mat="plastic", smooth=True, crease=38.0):
    if m is None:
        return None
    if isinstance(m, Manifold) and m.is_empty():
        return None
    return prepare(m, col, mat, smooth, crease)


def clean(items):
    return [it for it in items if it is not None]


def place(items, T, offset=None):
    return [xf_item(it, T, offset) for it in items]


def T_of(yaw=0.0, x=0.0, y=0.0, z=0.0, R=None):
    Rz = g.rot_z(yaw)
    if R is not None:
        Rz = Rz @ R
    return Rz, np.array([x, y, z], float)


def rot_x(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rot_y(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


# ---------------------------------------------------------------- helpers
def text_top(s, h, x, y, z, t=0.04, font="arialbd.ttf", rot=0.0, tracking=0.05):
    """Flat text on a top face (reads along +x, letters up = +y)."""
    try:
        return extrude(g._text_cs(s, h, font, x, y, rot, tracking), z, z + t)
    except (FileNotFoundError, ValueError, KeyError, TypeError):
        return None


def text_front(s, h, x, z, yface, t=0.04, font="arialbd.ttf", tracking=0.05):
    """Text on a face that looks towards -y (reads along +x, letters up = +z)."""
    try:
        cs = g._text_cs(s, h, font, x, z, 0.0, tracking)
    except (FileNotFoundError, ValueError, KeyError, TypeError):
        return None
    m = cs.extrude(t)                                         # (u, v, w)
    return m.transform(np.array([[1, 0, 0, 0], [0, 0, -1, yface], [0, 1, 0, 0.0]]))


def spline(ctrl, n=8):
    P = np.asarray(ctrl, float)
    P = np.vstack([2 * P[0] - P[1], P, 2 * P[-1] - P[-2]])
    out = []
    for i in range(1, len(P) - 2):
        p0, p1, p2, p3 = P[i - 1:i + 3]
        for t in np.linspace(0, 1, n, endpoint=False):
            out.append(0.5 * (2 * p1 + (-p0 + p2) * t + (2 * p0 - 5 * p1 + 4 * p2 - p3) * t * t +
                              (-p0 + 3 * p1 - 3 * p2 + p3) * t ** 3))
    out.append(P[-2])
    return np.array(out)


def tube(path, r, seg=10):
    sph = [Manifold.sphere(r, seg).translate(tuple(float(c) for c in p)) for p in path]
    return np.concatenate([tris_of(Manifold.batch_hull([a, b])) for a, b in zip(sph, sph[1:])])


def lateral(path):
    tan = np.gradient(path, axis=0)
    tan /= np.maximum(np.linalg.norm(tan, axis=1), 1e-9)[:, None]
    lat = np.cross([0, 0, 1.0], tan)
    ln = np.linalg.norm(lat, axis=1)
    lat[ln < 1e-6] = [0, 1.0, 0]
    lat /= np.maximum(np.linalg.norm(lat, axis=1), 1e-9)[:, None]
    return tan, lat


def ribbon(path, r, colours, mat="plastic", spacing=None):
    """Flat multi-core cable (cores side by side) along a path."""
    _, lat = lateral(path)
    sp = spacing or 2 * r + 0.05
    n = len(colours)
    out = []
    for k, c in enumerate(colours):
        off = (k - (n - 1) / 2) * sp
        out.append(prepare(tube(path + lat * off, r), c, mat, True, 50))
    return out


def dupont(path, pins, female=True):
    """Black Dupont housing on the end of a wire path (pins side by side across the path)."""
    tan, lat = lateral(path)
    t, l = tan[-1], lat[-1]
    w = pins * 2.54
    m = box(0, 14.0, -w / 2, w / 2, -1.27, 1.27)
    if female:
        for k in range(pins):
            yy = (k - (pins - 1) / 2) * 2.54
            m = m - box(13.6, 14.2, yy - 0.5, yy + 0.5, -0.5, 0.5)
    yaw = math.degrees(math.atan2(t[1], t[0]))
    T = (g.rot_z(yaw), path[-1] - t * 0.5)
    out = [xf_item(I(m, BLACK, "plastic"), T)]
    if not female:
        pinm = union([box(14.0, 20.0, (k - (pins - 1) / 2) * 2.54 - 0.32, (k - (pins - 1) / 2) * 2.54 + 0.32,
                          -0.32, 0.32) for k in range(pins)])
        out.append(xf_item(I(pinm, GOLD, "gold"), T))
    return out


def pin_row(n, pitch, x0, y, z0, z1, axis="x", w=0.64):
    """n square header pins along x (or y)."""
    ps = []
    for k in range(n):
        c = x0 + k * pitch
        if axis == "x":
            ps.append(box(c - w / 2, c + w / 2, y - w / 2, y + w / 2, z0, z1))
        else:
            ps.append(box(y - w / 2, y + w / 2, c - w / 2, c + w / 2, z0, z1))
    return union(ps)


def solder_dots(pts, z, r=0.75):
    return union([cyl_z(x, y, z, z + 0.45, r, 16) + cyl_z(x, y, z + 0.45, z + 0.8, r * 0.55, 12) for x, y in pts])


def pcb(x0, x1, y0, y1, z0, t=1.6, r=0.8, holes=()):
    m = extrude(g.rrect(x0, x1, y0, y1, r), z0, z0 + t)
    for hx, hy, hr in holes:
        m = m - cyl_z(hx, hy, z0 - 1, z0 + t + 1, hr, 24)
    return m


def hole_rings(holes, z, ring=0.9):
    return union([cyl_z(x, y, z, z + 0.04, r + ring, 28) - cyl_z(x, y, z - 1, z + 1, r, 24) for x, y, r in holes])


# ---------------------------------------------------------------- servos
def horn_items(ang=0.0):
    """White single-arm horn with its screw; top face at z = 0 (like arm_generator.horn_model)."""
    horn = g.horn_model(ang)
    a = math.radians(ang)
    for k in range(5):
        rr = 5.6 + k * 2.1
        horn = horn - cyl_z(rr * math.cos(a), rr * math.sin(a), -5, 1, 0.5, 12)
    scr = cyl_z(0, 0, 0, 0.7, 1.15, 24) - box(-1.4, 1.4, -0.18, 0.18, 0.35, 5) - box(-0.18, 0.18, -1.4, 1.4, 0.35, 5)
    return clean([I(horn, HORN_WHITE, "plastic"), I(scr, SILVER, "metal")])


def servo(kind="MG90S", cable=True, horn_ang=0.0, coil=True, horn=True):
    """MG90S (black, metal gears) or SG90 (blue). Servo frame of arm_generator: shaft = +z through
    (0, 0), case bottom at z = 0, case towards -x. The label faces -y."""
    hw = g.SV_W / 2
    mg = kind == "MG90S"
    case_c = MG90S_BLACK if mg else SG90_BLUE
    case_m = "plastic" if mg else "glossy"
    x0, x1 = g.CASE_X0, g.CASE_X1
    it = []
    # case in 3 pieces with seams
    segs = [(0.0, 3.6), (3.85, g.FL_Z), (g.FL_Z + g.FL_T, g.SV_H - 3.4), (g.SV_H - 3.15, g.SV_H)]
    shell = [box(x0, x1, -hw, hw, a, b) for a, b in segs]
    seam = box(x0 + 0.3, x1 - 0.3, -hw + 0.3, hw - 0.3, 0, g.SV_H)
    flange = box(g.FL_X0, g.FL_X1, -hw, hw, g.FL_Z, g.FL_Z + g.FL_T)
    for hx in g.FL_HOLES:
        flange = flange - cyl_z(hx, 0, 0, 30, 1.0, 20)
        sx = hx + (1 if hx > 0 else -1) * 2.5
        flange = flange - box(min(hx, sx), max(hx, sx), -0.45, 0.45, 0, 30)
    dome = cyl_z(0, 0, g.SV_H, g.DOME_TOP, g.DOME_R, 48) + cyl_z(-6.4, 0, g.SV_H, g.SV_H + 1.8, 3.2, 40)
    it += [I(union(shell + [flange, dome]), case_c, case_m), I(seam, (12, 12, 14) if mg else (20, 60, 140), "matte")]
    # bottom screws (visible from below) and the 4 case screws' heads
    it.append(I(union([cyl_z(x, y, -0.3, 0.0, 0.9, 16) for x in (x0 + 2.0, x1 - 2.0) for y in (-hw + 2, hw - 2)]),
                SILVER, "metal"))
    # spline + horn + horn screw
    spl = cyl_z(0, 0, g.DOME_TOP, g.HORN_TOP - g.HORN_HUB_H, g.SPLINE_R, 32)
    it.append(I(spl, BRASS if mg else CREAM, "metal" if mg else "plastic"))
    if horn:
        it += place(horn_items(horn_ang), (np.eye(3), np.array([0, 0, g.HORN_TOP])))
    # label on both long sides
    lz0, lz1 = 4.6, g.FL_Z - 0.8
    for sgn in (-1, 1):
        ya, yb = (hw - 0.01, hw + 0.05) if sgn > 0 else (-hw - 0.05, -hw + 0.01)
        lab = box(x0 + 1.0, x1 - 1.0, ya, yb, lz0, lz1)
        it.append(I(lab, (205, 207, 212) if mg else (236, 240, 246), "metal" if mg else "plastic"))
    cx = (x0 + x1) / 2
    tc = (20, 20, 22) if mg else (22, 60, 150)
    it.append(I(text_front(kind, 3.4, cx, (lz0 + lz1) / 2 + 1.5, -hw - 0.05, font="ariblk.ttf"), tc, "matte", False))
    it.append(I(text_front("METAL GEAR" if mg else "MICRO SERVO 9g", 1.3, cx, lz0 + 1.6, -hw - 0.05), tc, "matte",
                False))
    # cable grommet + 3 cores
    it.append(I(box(x0 - 1.2, x0, -2.4, 2.4, 0.7, 3.6), case_c, case_m))
    if cable:
        r = 0.55
        ex = x0 - 1.0
        if coil:
            ctrl = [(ex, 0, 2.2), (ex - 3, 0, 1.6), (ex - 7, 0.5, r + 0.05), (ex - 12, 3.5, r),
                    (ex - 15.5, 9.5, r), (ex - 13, 15.5, r), (ex - 6.5, 17.5, r), (ex - 1.5, 15, r + 1.25),
                    (ex - 1.0, 9, r + 1.25), (ex - 4, 3.8, 2.4), (ex - 10, 0.6, 2.6)]
            path = spline(ctrl, 7)
            it += ribbon(path, r, [WIRE_BROWN, WIRE_RED, WIRE_ORANGE])
            plug = box(0, 14, -3.8, 3.8, -1.27, 1.27)
            ang = math.degrees(math.atan2(-0.55, -0.85))
            it.append(xf_item(I(plug, BLACK), (g.rot_z(ang), np.array([ex - 10.5, 0.2, 2.6]))))
        else:
            path = np.array([(ex, 0, 2.2), (ex - 5, 0, 2.2)])
            it += ribbon(path, r, [WIRE_BROWN, WIRE_RED, WIRE_ORANGE])
    return clean(it)






# ---------------------------------------------------------------- HC-05 (ZS-040)
def hc05():
    """HC-05 on its ZS-040 carrier, lying flat. Right-angle 6-pin header towards -x. PCB underside z = 1.2."""
    z0, zt = 1.2, 2.8
    L, Wd = 37.3, 15.5
    it = [I(pcb(-L / 2, L / 2, -Wd / 2, Wd / 2, z0, 1.6, 0.8), PCB_BLUE, "pcb", True, 30)]
    # module
    mz = zt + 0.8
    it.append(I(box(-10.0, 17.0, -6.5, 6.5, zt, mz), PCB_BLUE2, "pcb"))
    pads = union([box(-9.0 + 1.5 * k, -8.2 + 1.5 * k, s * 6.5 - 0.6, s * 6.5 + 0.6, zt - 0.02, mz + 0.03)
                  for k in range(16) for s in (1, -1)])
    it.append(I(pads, GOLD, "gold", False))
    it.append(I(box(-7.5, -1.0, -3.2, 3.2, mz, mz + 1.0), BLACK))
    it.append(I(box(0.5, 5.5, -2.2, 2.2, mz, mz + 1.2), BLACK))
    it.append(I(box(6.5, 9.0, 1.0, 2.5, mz, mz + 0.8), SILVER, "metal"))
    ant = []
    for k in range(6):                                      # antenna meander
        x = 11.0 + k * 1.0
        ant.append(box(x, x + 0.35, -5.0, 5.0, mz, mz + 0.03))
        y = 5.0 if k % 2 == 0 else -5.0
        ant.append(box(x, x + 1.35, y - 0.35 if y > 0 else y, y if y > 0 else y + 0.35, mz, mz + 0.03))
    it.append(I(union(ant), GOLD, "gold", False))
    # header (right angle, pins sticking out past the -x edge)
    it.append(I(box(-L / 2 - 2.5, -L / 2 + 0.2, -7.62, 7.62, zt, zt + 2.5), BLACK))
    pins = union([box(-L / 2 - 8.5, -L / 2 + 1.5, (k - 2.5) * 2.54 - 0.32, (k - 2.5) * 2.54 + 0.32, zt + 0.93,
                      zt + 1.57) for k in range(6)])
    it.append(I(pins, GOLD, "gold"))
    for k, s in enumerate(["STATE", "RXD", "TXD", "GND", "VCC", "EN"]):
        it.append(I(text_top(s, 0.9, -L / 2 + 4.8, (k - 2.5) * 2.54, zt, tracking=0.02), SILK, "matte", False))
    # button + LED + regulator
    it.append(I(box(-12.0, -11.0 + 2.0, 3.2, 7.0, zt, zt + 1.4), SILVER, "metal"))
    it.append(I(cyl_z(-11.0, 5.1, zt + 1.4, zt + 1.9, 0.8, 16), BLACK))
    it.append(I(box(-12.0, -10.6, -6.6, -5.8, zt, zt + 0.6), (240, 60, 40), "glossy"))
    it.append(I(box(-12.0, -10.0, -4.0, -1.0, zt, zt + 1.1), BLACK))
    it.append(I(text_top("ZS-040", 1.1, -11.0, 0.8, zt, rot=90), SILK, "matte", False))
    return clean(it)


# ---------------------------------------------------------------- battery
def battery_holder(cells=True, wires=True):
    """2 x 18650 holder, open side up, length along x, bottom at z = 0."""
    bx, by, bz = max(g.BATT[:2]), min(g.BATT[:2]), g.BATT[2]
    holder = box(-bx / 2, bx / 2, -by / 2, by / 2, 0, bz)
    zc = 11.0
    for sy in (1, -1):
        yc = sy * 10.0
        holder = holder - cyl_x(yc, zc, -bx / 2 + 3.0, bx / 2 - 3.0, 9.6, 48) - \
            box(-bx / 2 + 3.0, bx / 2 - 3.0, yc - 7.6, yc + 7.6, zc, 40)
        holder = holder - box(-bx / 2 + 12, bx / 2 - 12, yc - 5, yc + 5, -1, 1.2)
    it = [I(holder, (26, 26, 28), "plastic")]
    for k, sy in enumerate((1, -1)):
        yc = sy * 10.0
        neg_x = -1 if k == 0 else 1                      # series: cells point opposite ways
        x_neg, x_pos = neg_x * (bx / 2 - 3.0), -neg_x * (bx / 2 - 3.0)
        it.append(I(cyl_x(yc, zc, -bx / 2 + 3.0, -bx / 2 + 3.6, 6.0, 32) + cyl_x(yc, zc, bx / 2 - 3.6, bx / 2 - 3.0, 6.0, 32),
                    SILVER, "metal"))
        spring = []
        for j in range(5):
            xx = x_neg - neg_x * (0.6 + j * 1.1)
            rr = 5.0 - j * 0.6
            spring.append(cyl_x(yc, zc, min(xx, xx - neg_x * 0.5), max(xx, xx - neg_x * 0.5), rr, 28) -
                          cyl_x(yc, zc, -100, 100, rr - 0.55, 28))
        it.append(I(union(spring), SILVER, "metal"))
        if cells:
            ca, cb = (x_neg - neg_x * 6.2, x_pos + neg_x * 1.6)
            x0, x1 = min(ca, cb), max(ca, cb)
            cell = cyl_x(yc, zc, x0, x1, 9.25, 64)
            it.append(I(cell, CELL_BLUE if k == 0 else (40, 140, 90), "glossy"))
            band = cyl_x(yc, zc, (x0 + x1) / 2 - 8, (x0 + x1) / 2 + 8, 9.3, 64) ^ box(-100, 100, -100, 100, zc + 2, 100)
            it.append(I(band, (230, 232, 236), "glossy"))
            pos_end = x1 if neg_x < 0 else x0
            nub = cyl_x(yc, zc, pos_end - 0.1, pos_end + 1.0, 2.6, 24) if neg_x < 0 else \
                cyl_x(yc, zc, pos_end - 1.0, pos_end + 0.1, 2.6, 24)
            it.append(I(nub, SILVER, "metal"))
            ring = cyl_x(yc, zc, pos_end - 0.15, pos_end + 0.15, 8.6, 48) - cyl_x(yc, zc, -100, 100, 3.2, 32)
            it.append(I(ring, (240, 240, 236), "plastic"))
    if wires:
        for dy, c in ((-3.0, WIRE_RED), (3.0, WIRE_BLACK)):
            p = spline([(bx / 2 - 1, dy, 3.0), (bx / 2 + 6, dy * 1.3, 1.2), (bx / 2 + 16, dy * 2.2 + 4, 0.9),
                        (bx / 2 + 26, dy * 2.6 + 12, 0.9)], 6)
            it.append(prepare(tube(p, 0.8), c, "plastic", True, 50))
    return clean(it)


# ---------------------------------------------------------------- MP1584EN buck
def buck(wires=True):
    """MP1584EN 5 V 3 A mini buck, 22 x 17 mm, components up, underside at z = 0."""
    L, Wd, t = 22.0, 17.0, 1.2
    holes = [(sx * (L / 2 - 1.6), sy * (Wd / 2 - 1.6), 0.6) for sx in (1, -1) for sy in (1, -1)]
    it = [I(pcb(-L / 2, L / 2, -Wd / 2, Wd / 2, 0, t, 0.4, holes), PCB_GREEN, "pcb", True, 30)]
    it.append(I(hole_rings(holes, t, 0.75), TIN, "metal"))
    ind = g.extrude(g.rrect(-5.0, 1.0, -1.0, 4.6, 1.2), t, t + 4.5)
    it.append(I(ind, (56, 56, 60), "plastic"))
    it.append(I(text_top("100", 1.4, -2.0, 1.8, t + 4.5), (200, 200, 200), "matte", False))
    it.append(I(box(2.0, 6.9, -6.0, -2.1, t, t + 1.5), BLACK))
    it.append(I(union([box(2.3 + k * 1.27, 2.7 + k * 1.27, y0, y1, t, t + 0.5) for k in range(4)
                       for y0, y1 in ((-6.6, -6.0), (-2.1, -1.5))]), TIN, "metal"))
    pot = box(3.0, 7.8, 0.6, 5.4, t, t + 3.6)
    it.append(I(pot, (40, 92, 206), "plastic"))
    it.append(I(cyl_z(5.4, 3.0, t + 3.6, t + 4.2, 1.1, 24) - box(4.0, 6.8, 2.85, 3.15, t + 3.9, t + 5), BRASS, "metal"))
    caps = [box(-8.6, -6.0, -6.5, -5.2, t, t + 1.2), box(-8.6, -6.0, 5.0, 6.3, t, t + 1.2),
            box(7.6, 9.4, -2.0, 0.0, t, t + 1.1), box(-3.0, 0.2, -6.6, -5.0, t, t + 1.2)]
    it.append(I(union(caps), (196, 160, 112), "plastic"))
    it.append(I(box(-4.0, 0.6, -4.2, -2.0, t, t + 2.0), BLACK))
    it.append(I(box(-0.2, 0.6, -4.2, -2.0, t + 2.0, t + 2.04), (200, 200, 200), "matte"))
    for (sx, sy), s in zip(((-1, 1), (-1, -1), (1, 1), (1, -1)), ("IN+", "IN-", "OUT+", "OUT-")):
        it.append(I(text_top(s, 0.9, sx * (L / 2 - 4.6), sy * (Wd / 2 - 1.6), t, tracking=0.0), SILK, "matte", False))
    if wires:
        for (sx, sy), c in zip(((-1, 1), (-1, -1), (1, 1), (1, -1)), (WIRE_RED, WIRE_BLACK, WIRE_RED, WIRE_BLACK)):
            x, y = sx * (L / 2 - 1.6), sy * (Wd / 2 - 1.6)
            p = spline([(x, y, t + 0.8), (x + sx * 3, y, t + 1.6), (x + sx * 9, y + sy * 1.5, 0.9),
                        (x + sx * 16, y + sy * 3.0, 0.9)], 6)
            it.append(prepare(tube(p, 0.7), c, "plastic", True, 50))
            it.append(I(cyl_z(x, y, t, t + 0.9, 1.0, 16), TIN, "metal"))
    return clean(it)


# ---------------------------------------------------------------- small parts
def rocker():
    """KCD1 mini rocker switch standing on its tabs."""
    it = [I(union([box(-0.4, 0.4, y - 2.4, y + 2.4, 0, 6.0) for y in (-3.6, 3.6)]), SILVER, "metal")]
    it.append(I(box(-6.5, 6.5, -9.5, 9.5, 6.0, 17.0), BLACK))
    it.append(I(box(-7.6, 7.6, -10.6, 10.6, 17.0, 19.0) - box(-5.8, 5.8, -8.6, 8.6, 18.0, 20), BLACK))
    rock = box(-5.6, 5.6, -8.4, 8.4, 17.5, 21.5).rotate((8, 0, 0)).translate((0, 0, -0.9))
    rock = rock ^ box(-10, 10, -10, 10, 18.0, 30)
    it.append(I(rock, (30, 30, 32), "glossy"))
    it.append(I(box(-0.5, 0.5, 3.0, 6.2, 22.0, 22.12).rotate((8, 0, 0)).translate((0, 0, -0.9)), SILK, "matte"))
    ring = cyl_z(0, -4.4, 20.1, 20.2, 1.5, 24) - cyl_z(0, -4.4, 20, 21, 1.0, 24)
    it.append(I(ring.rotate((8, 0, 0)).translate((0, 0, 0.0)), SILK, "matte", False))
    return clean(it)


def buzzer():
    it = [I(cyl_z(0, 0, 0, 1.4, 5.6, 40), PCB_GREEN, "pcb")]
    it.append(I(cyl_z(0, 0, 1.4, 9.0, 6.0, 48) - cyl_z(0, 0, 8.0, 10, 1.0, 20), BLACK))
    it.append(I(cyl_z(0, 0, 8.4, 8.5, 1.0, 20), (6, 6, 6), "matte"))
    it.append(I(text_top("+", 2.0, -3.6, 0.0, 9.0), SILK, "matte", False))
    return clean(it)


def transistor():
    """TO-92 lying on its back (flat face up), legs towards -y."""
    body = cyl_z(0, 0, 0, 4.8, 2.4, 40) ^ box(-5, 5, -5, 1.0, -1, 10)
    m_body = body.rotate((90, 0, 0))                           # flat face -> +z
    it = [I(m_body.translate((0, 0, 2.4)), BLACK)]
    legs = union([box(x - 0.23, x + 0.23, -14.0, 0.2, 2.2, 2.6) for x in (-1.27, 0, 1.27)])
    it.append(I(legs, TIN, "metal"))
    it.append(I(text_top("S8050", 0.75, 0, -2.4, 3.4, tracking=0.0, rot=90), SILK, "matte", False))
    return clean(it)


def axial(body_col, bands, r=1.2, L=6.3, lead=11.0, band_w=0.55, diode=False):
    z = r
    it = []
    if diode:
        it.append(I(cyl_x(0, z, -L / 2, L / 2, r, 32), BLACK))
    else:
        it.append(I(cyl_x(0, z, -L / 2 + 1.2, L / 2 - 1.2, r * 0.9, 32) + cyl_x(0, z, -L / 2, -L / 2 + 1.6, r, 32) +
                    cyl_x(0, z, L / 2 - 1.6, L / 2, r, 32), body_col))
    for xb, c in bands:
        it.append(I(cyl_x(0, z, xb - band_w / 2, xb + band_w / 2, (r if diode else r * 0.92) + 0.03, 32), c,
                    "metal" if diode else "plastic"))
    it.append(I(cyl_x(0, z, -L / 2 - lead, L / 2 + lead, 0.3, 12), TIN, "metal"))
    return clean(it)


BANDS = {"1k": [(165, 92, 42), BLACK, (210, 40, 30)], "2k": [(210, 40, 30), BLACK, (210, 40, 30)],
         "10k": [(165, 92, 42), BLACK, (240, 140, 20)]}


def resistor(val):
    c = BANDS[val]
    return axial((222, 196, 150), [(-2.0, c[0]), (-1.1, c[1]), (-0.2, c[2]), (2.0, (212, 172, 72))])


def diode():
    return axial(BLACK, [(2.3, (200, 200, 205))], r=1.35, L=5.2, lead=12.0, band_w=0.8, diode=True)


def screw_m3(L=10.0):
    """M3 pan-head screw lying on its side along +x (head at x = 0)."""
    zc = 2.75
    head = cyl_x(0, zc, -2.0, 0.0, 2.75, 40)
    head = head - box(-2.5, -1.2, -0.3, 0.3, -10, 10)
    head = head - box(-2.5, -1.2, -10, 10, zc - 0.3, zc + 0.3)
    shank = cyl_x(0, zc, 0, L, 1.3, 24)
    thr = union([cyl_x(0, zc, 0.25 + k * 0.5, 0.5 + k * 0.5, 1.5, 24) for k in range(int(L / 0.5) - 1)])
    return clean([I(head, SILVER, "metal"), I(shank + thr, SILVER, "metal")])


def nut_m3():
    m = cyl_z(0, 0, 0, 2.4, 3.15, 6) - cyl_z(0, 0, -1, 3, 1.5, 24)
    return clean([I(m.rotate((0, 0, 30)), SILVER, "metal", False)])


def jumpers(colours, length=110.0, spread=3.2, bend=18.0):
    """Bundle of F-F Dupont jumper wires lying on the table, along x."""
    it = []
    n = len(colours)
    for k, c in enumerate(colours):
        y = (k - (n - 1) / 2) * spread
        ctrl = [(-length / 2, y, 1.3), (-length / 4, y + bend * 0.6, 1.0), (0, y + bend * 0.2 + k * 0.6, 1.0),
                (length / 4, y - bend * 0.5, 1.0), (length / 2, y - bend * 0.1, 1.3)]
        p = spline(ctrl, 10)
        it.append(prepare(tube(p, 0.75, 10), c, "plastic", True, 50))
        it += dupont(p, 1)
        it += dupont(p[::-1].copy(), 1)
    return clean(it)


# ---------------------------------------------------------------- robot pictures / animation


# ---------------------------------------------------------------- Arduino Uno R3
UNO_L, UNO_W = 68.6, 53.3
UNO_TEAL = (0, 118, 146)


def uno():
    """Arduino Uno R3 in its own frame: board corner (USB / DC jack edge, power-header side) at the origin,
    length along +x, underside at z = 0 (the frame of arm_generator: corner = (UNO_X0, UNO_Y0, Z_UNO))."""
    L, Wd, t = UNO_L, UNO_W, 1.6
    holes = [(x, y, 1.6) for x, y in g.UNO_HOLES]
    outline = g.CrossSection([[(0, 0), (64.5, 0), (66.0, 1.5), (66.0, 3.8), (68.6, 6.3), (68.6, 37.9),
                               (66.0, 40.4), (66.0, 51.6), (64.4, 53.3), (0, 53.3)]])
    for hx, hy, hr in holes:
        outline = outline - g.circle(hx, hy, hr, 24)
    it = [I(g.extrude(outline, 0, t), UNO_TEAL, "pcb", True, 30)]
    it.append(I(hole_rings(holes, t, 1.1), TIN, "metal"))
    zt = t
    # USB-B and DC jack on the -x edge
    usb = box(-6.2, 10.1, 32.1, 44.1, zt, zt + 10.9) - box(-7, -5.6, 34.0, 42.2, zt + 2.0, zt + 9.0)
    it.append(I(usb, SILVER, "metal", False))
    it.append(I(box(-6.0, -1.0, 35.4, 40.8, zt + 3.4, zt + 7.6), (240, 240, 236), "plastic"))
    jack = box(-1.8, 11.9, 3.1, 12.1, zt, zt + 11.0) - cyl_x(7.6, zt + 6.5, -3, 6, 3.1, 32)
    it.append(I(jack, BLACK, "plastic"))
    it.append(I(cyl_x(7.6, zt + 6.5, -1.0, 6.0, 1.0, 16), SILVER, "metal"))
    # female headers: digital (top edge, 10 + 8), power (8) + analog (6) on the bottom edge
    def socket(x0, n, y):
        m = box(x0 - 1.27, x0 - 1.27 + n * 2.54, y - 1.27, y + 1.27, zt, zt + 8.5)
        holes_ = union([box(x0 + k * 2.54 - 0.45, x0 + k * 2.54 + 0.45, y - 0.45, y + 0.45, zt + 8.4, zt + 8.6)
                        for k in range(n)])
        return m - holes_
    heads = [socket(18.9, 10, 50.8), socket(45.0, 8, 50.8), socket(27.94, 8, 2.54), socket(50.8, 6, 2.54)]
    it.append(I(union(heads), (28, 28, 30), "plastic"))
    # ATmega328P DIP-28 in its socket, 16U2, crystal, regulator, caps, reset button, LEDs, ICSP
    it.append(I(box(31.0, 66.5, 17.0, 26.6, zt, zt + 1.6), (40, 40, 42), "plastic"))
    chip = box(31.8, 65.7, 18.0, 25.6, zt + 1.6, zt + 5.0)
    it.append(I(chip, BLACK, "plastic"))
    it.append(I(text_top("ATMEGA328P", 1.6, 48.0, 21.8, zt + 5.0, tracking=0.05), (150, 150, 150), "matte", False))
    it.append(I(union([box(33.3 + 2.54 * k - 0.3, 33.3 + 2.54 * k + 0.3, y0, y1, zt + 1.6, zt + 3.2) for k in range(14)
                       for y0, y1 in ((17.4, 18.0), (25.6, 26.2))]), TIN, "metal"))
    it.append(I(box(17.0, 24.0, 31.0, 38.0, zt, zt + 1.0).rotate((0, 0, 0)), BLACK))
    it.append(I(g.extrude(g.hull2(g.circle(19.0, 26.0, 1.6, 20), g.circle(26.0, 26.0, 1.6, 20)), zt, zt + 3.4), SILVER,
                "metal"))
    it.append(I(box(3.0, 9.5, 14.5, 18.5, zt, zt + 1.6) + box(3.6, 8.9, 18.5, 20.0, zt, zt + 0.3), BLACK))
    for cx, cy in ((12.5, 18.0), (12.5, 25.5)):
        it.append(I(cyl_z(cx, cy, zt, zt + 7.5, 3.0, 32), (40, 40, 44), "glossy"))
        it.append(I(cyl_z(cx, cy, zt + 7.5, zt + 7.55, 2.6, 32), SILVER, "metal"))
    it.append(I(box(3.0, 9.0, 46.0, 52.0, zt, zt + 1.5), SILVER, "metal"))
    it.append(I(cyl_z(6.0, 49.0, zt + 1.5, zt + 2.5, 1.5, 20), (200, 60, 40), "plastic"))
    it.append(I(union([box(26.0 + 2.6 * k, 27.6 + 2.6 * k, 44.0, 44.8, zt, zt + 0.6) for k in range(4)]),
                (250, 250, 236), "glossy"))
    it.append(I(box(62.0, 67.0, 24.0, 31.2, zt, zt + 2.5), BLACK))
    it.append(I(pin_row(3, 2.54, 25.1, 63.2, zt + 2.5, zt + 8.5, "y") + pin_row(3, 2.54, 25.1, 65.7, zt + 2.5,
                                                                                  zt + 8.5, "y"), GOLD, "gold"))
    it.append(I(text_top("UNO", 5.0, 50.0, 35.0, zt, font="ariblk.ttf"), SILK, "matte", False))
    it.append(I(text_top("ARDUINO", 2.0, 50.0, 40.6, zt), SILK, "matte", False))
    return clean(it)


# ---------------------------------------------------------------- Sensor Shield V5.0
SHIELD_BLUE = (24, 86, 176)
SV_COLS = [(240, 196, 30), (206, 36, 32), (30, 30, 32)]      # S, V, G


def sensor_shield(z0=0.0):
    """Sensor Shield V5.0 in the Uno frame (corner at the origin), PCB underside at z0. Each Arduino pin gets
    a G-V-S header (S yellow, V red, G black); a blue screw terminal feeds the servo V pins (SEL jumper off)."""
    L, Wd, t = UNO_L, UNO_W, 1.6
    zt = z0 + t
    holes = [(x, y, 1.6) for x, y in g.UNO_HOLES]
    it = [I(pcb(0, 66.0, 0, Wd, z0, t, 1.0, holes), SHIELD_BLUE, "pcb", True, 30)]
    it.append(I(hole_rings(holes, zt, 1.0), TIN, "metal"))
    # digital pins D0..D13: 3 rows along the top edge (S outermost)
    xs = [28.956 + 2.54 * k for k in range(6)] + [45.72 + 2.54 * k for k in range(8)]   # D13..D8, D7..D0
    names = [str(13 - k) for k in range(6)] + [str(7 - k) for k in range(8)]
    for row, c in enumerate(SV_COLS):
        y = 50.6 - row * 2.54
        it.append(I(union([box(x - 1.27, x + 1.27, y - 1.27, y + 1.27, zt, zt + 2.5) for x in xs]), c, "plastic"))
        it.append(I(union([box(x - 0.32, x + 0.32, y - 0.32, y + 0.32, zt + 2.5, zt + 8.5) for x in xs]), GOLD, "gold"))
    for k, x in enumerate(xs):
        it.append(I(text_top(names[k], 1.0, x, 42.6, zt, tracking=0.0), SILK, "matte", False))
    it.append(I(text_top("S V G", 1.0, 13.6, 48.1, zt, rot=-90, tracking=0.1), SILK, "matte", False))
    # analog A0..A5 on the bottom right
    ax = [50.8 + 2.54 * k for k in range(6)]
    for row, c in enumerate(SV_COLS):
        y = 2.6 + row * 2.54
        it.append(I(union([box(x - 1.27, x + 1.27, y - 1.27, y + 1.27, zt, zt + 2.5) for x in ax]), c, "plastic"))
        it.append(I(union([box(x - 0.32, x + 0.32, y - 0.32, y + 0.32, zt + 2.5, zt + 8.5) for x in ax]), GOLD, "gold"))
    it.append(I(text_top("A0 A1 A2 A3 A4 A5", 1.0, 57.2, 11.0, zt, tracking=0.02), SILK, "matte", False))
    # servo power screw terminal + SEL jumper
    term = box(1.0, 9.0, 2.0, 12.0, zt, zt + 10.0)
    it.append(I(term, (30, 120, 220), "plastic"))
    it.append(I(union([cyl_z(5.0, y, zt + 10.0, zt + 10.4, 1.6, 20) for y in (4.5, 9.5)]), SILVER, "metal"))
    it.append(I(text_top("SERVO PWR", 1.1, 5.0, 14.2, zt), SILK, "matte", False))
    it.append(I(box(11.5, 16.6, 4.5, 7.0, zt, zt + 2.5), BLACK))
    it.append(I(pin_row(2, 2.54, 12.8, 5.75, zt + 2.5, zt + 8.5, "x"), GOLD, "gold"))
    it.append(I(text_top("SEL", 1.0, 14.0, 9.0, zt), SILK, "matte", False))
    # Bluetooth / COM header, IIC, reset button, LED
    it.append(I(box(22.0, 37.2, 9.0, 11.6, zt, zt + 2.5), BLACK))
    it.append(I(pin_row(6, 2.54, 23.3, 10.3, zt + 2.5, zt + 8.5, "x"), GOLD, "gold"))
    it.append(I(text_top("BLUETOOTH", 1.0, 29.6, 13.6, zt), SILK, "matte", False))
    it.append(I(box(40.0, 46.0, 26.0, 32.0, zt, zt + 3.2), SILVER, "metal"))
    it.append(I(cyl_z(43.0, 29.0, zt + 3.2, zt + 4.0, 1.6, 20), BLACK))
    it.append(I(box(54.0, 55.6, 30.0, 30.8, zt, zt + 0.6), (230, 40, 30), "glossy"))
    it.append(I(text_top("SENSOR SHIELD V5.0", 2.0, 33.0, 21.0, zt), SILK, "matte", False))
    # the stacking pins under the board
    it.append(I(union([pin_row(n, 2.54, x0, y, z0 - 10.4, z0, "x") for x0, n, y in
                       ((18.9, 10, 50.8), (45.0, 8, 50.8), (27.94, 8, 2.54), (50.8, 6, 2.54))]), GOLD, "gold"))
    return clean(it)


# ---------------------------------------------------------------- KY-023 joystick
def ky023(tilt=(0.0, 0.0), cap=True):
    """KY-023 thumb joystick module, PCB underside at z = 0, stick at the origin, 5-pin header towards -x.
    tilt = (about x, about y) in degrees, to show the stick pushed."""
    t = 1.6
    it = [I(pcb(-21.0, 13.0, -13.0, 13.0, 0, t, 1.0, [(sx, sy, 1.6) for sx in (-17.0, 9.0) for sy in (-9.5, 9.5)]),
            (20, 20, 22), "pcb", True, 30)]
    zt = t
    base = box(-8.0, 8.0, -8.0, 8.0, zt, zt + 10.5)
    it.append(I(base, SILVER, "metal"))
    it.append(I(box(-8.4, 8.4, -6.0, 6.0, zt, zt + 5.0), (230, 230, 226), "plastic"))
    it.append(I(box(-6.0, 6.0, -8.4, 8.4, zt, zt + 5.0), (40, 40, 44), "plastic"))
    dome = cyl_z(0, 0, zt + 10.5, zt + 13.0, 7.0, 40)
    it.append(I(dome, (30, 30, 32), "plastic"))
    stick = cyl_z(0, 0, zt + 13.0, zt + 22.0, 2.0, 24)
    capm = cyl_z(0, 0, zt + 19.0, zt + 27.0, 9.5, 48) - (cyl_z(0, 0, zt + 25.6, zt + 30, 8.0, 48))
    ring = union([cyl_z(9.5 * math.cos(a), 9.5 * math.sin(a), zt + 19.5, zt + 26.5, 0.7, 10)
                  for a in np.linspace(0, 2 * math.pi, 24, endpoint=False)])
    R = rot_x(tilt[0]) @ rot_y(tilt[1])
    piv = np.array([0, 0, zt + 11.5])
    T = (R, piv - R @ piv)
    it.append(xf_item(I(stick, (30, 30, 32), "plastic"), T))
    if cap:
        it.append(xf_item(I(capm, (26, 26, 28), "plastic"), T))
        it.append(xf_item(I(ring, (40, 40, 42), "plastic"), T))
    it.append(I(box(-21.0, -18.5, -6.35, 6.35, zt, zt + 2.5), BLACK))
    pins = union([box(-27.0, -18.0, (k - 2) * 2.54 - 0.32, (k - 2) * 2.54 + 0.32, zt + 0.93, zt + 1.57) for k in range(5)])
    it.append(I(pins, GOLD, "gold"))
    for k, s in enumerate(["GND", "+5V", "VRx", "VRy", "SW"]):
        it.append(I(text_top(s, 1.0, -15.4, (k - 2) * 2.54, zt, tracking=0.0), SILK, "matte", False))
    return clean(it)


# ---------------------------------------------------------------- KY-022 IR receiver
def ky022(bent=False):
    """KY-022 IR receiver module lying flat: PCB 19 x 15 mm, 3 pins towards -x. The VS1838B looks towards +x,
    or (bent=True, as fitted in the base) its legs are bent so it lies on the board and looks up (+z)."""
    t = 1.6
    it = [I(pcb(-9.5, 9.5, -7.5, 7.5, 0, t, 0.8, [(-6.5, 4.5, 1.5)]), (20, 20, 22), "pcb", True, 30)]
    zt = t
    if bent:
        head = box(-0.5, 5.5, -3.0, 3.0, zt + 0.3, zt + 3.6) + cyl_z(2.5, 0, zt + 3.6, zt + 4.6, 2.4, 32)
    else:
        head = box(4.0, 10.0, -3.0, 3.0, zt + 1.0, zt + 7.5)
        head = head + (cyl_x(0, zt + 5.0, 9.8, 11.6, 2.4, 32) ^ box(0, 20, -5, 5, zt + 1.0, zt + 9.0))
    it.append(I(head, (24, 24, 26), "glossy"))
    it.append(I(union([box(5.8 + k * 1.27 - 0.25, 5.8 + k * 1.27 + 0.25, -0.25, 0.25, zt, zt + 1.2) for k in range(3)]),
                TIN, "metal"))
    it.append(I(box(-4.0, -2.4, -6.0, -4.6, zt, zt + 0.6), (230, 40, 30), "glossy"))
    it.append(I(box(-0.5, 2.0, -6.2, -4.2, zt, zt + 0.5), (196, 160, 112), "plastic"))
    it.append(I(box(-9.5, -7.0, -3.81, 3.81, zt, zt + 2.5), BLACK))
    pins = union([box(-15.0, -6.0, (k - 1) * 2.54 - 0.32, (k - 1) * 2.54 + 0.32, zt + 0.93, zt + 1.57) for k in range(3)])
    it.append(I(pins, GOLD, "gold"))
    it.append(I(text_top("-   +   S", 1.1, -4.6, 0.0, zt, rot=-90, tracking=0.0), SILK, "matte", False))
    return clean(it)


# ---------------------------------------------------------------- 17-key IR remote
REMOTE_KEYS = [("^", 0, 26), ("<", -1, 18), ("OK", 0, 18), (">", 1, 18), ("v", 0, 10),
               ("1", -1, 0), ("2", 0, 0), ("3", 1, 0), ("4", -1, -8), ("5", 0, -8), ("6", 1, -8),
               ("7", -1, -16), ("8", 0, -16), ("9", 1, -16), ("*", -1, -24), ("0", 0, -24), ("#", 1, -24)]


def ir_remote():
    """The common slim 17-key IR remote (86 x 40 x 7 mm), lying face up, IR LED towards +y."""
    body = g.extrude(g.rrect(-20.0, 20.0, -43.0, 43.0, 4.0), 0, 6.2)
    it = [I(body, (30, 30, 34), "plastic")]
    it.append(I(g.extrude(g.rrect(-18.5, 18.5, -41.5, 41.5, 3.0), 6.2, 6.4), (44, 44, 50), "matte"))
    it.append(I(cyl_y(0, 3.0, 42.5, 43.6, 2.2, 24) ^ box(-5, 5, 42, 46, 0, 6.2), (60, 50, 60), "glossy"))
    for s, cx, cy in REMOTE_KEYS:
        x, y = cx * 11.0, cy - 2.0
        r = 4.2 if s == "OK" else 3.6
        col = (210, 40, 36) if s == "OK" else (236, 236, 232)
        it.append(I(cyl_z(x, y, 6.4, 7.6, r, 32), col, "plastic"))
        if s in "^v<>":
            ang = {"^": 90, "<": 180, "v": 270, ">": 0}[s]
            tri = g.CrossSection([[(1.3, 0), (-0.9, 1.2), (-0.9, -1.2)]]).rotate(ang).translate((x, y))
            tm = g.extrude(tri, 7.6, 7.64)
        else:
            tm = text_top(s, 2.6 if len(s) == 1 else 2.2, x, y, 7.6)
        it.append(I(tm, (240, 240, 240) if s == "OK" else (30, 30, 34), "matte", False))
    return clean(it)


# ---------------------------------------------------------------- the arm's electronics in place (robot coordinates)
def T_xyz(x, y, z, R=None):
    return (np.eye(3) if R is None else R), np.array([x, y, z], float)


MB_MAT = {"mdrv_pcb": "pcb", "mdrv_pins": "plastic", "mdrv_term": "plastic", "mdrv_black": "plastic",
          "microbit": "pcb", "mb_leds": "plastic", "mb_buttons": "plastic", "mb_gold": "metal"}


def microbit_driver(with_microbit=True):
    """micro:Driver (+ the micro:bit standing in its socket), PCB underside at z = 0 (mb_hw board frame)."""
    col = mb_hw.colours()
    return [prepare(m, col[k], MB_MAT[k], False) for k, m in mb_hw.local_parts().items()
            if with_microbit or not (k.startswith("mb") or k == "microbit")]


def microbit_flat():
    """BBC micro:bit V2 lying on its back, display up, bottom face at z = 0."""
    col = mb_hw.colours()
    parts = {k: m.rotate((-90, 0, 0)) for k, m in mb_hw.local_parts().items() if k.startswith("mb") or k == "microbit"}
    b = parts["microbit"].bounding_box()
    return [prepare(m.translate((-(b[0] + b[3]) / 2, -(b[1] + b[4]) / 2, -b[2])), col[k], MB_MAT[k], False)
            for k, m in parts.items()]


def board_robot():
    """micro:Driver + micro:bit as fitted in the base."""
    col = mb_hw.colours()
    return [prepare(m, col[k], MB_MAT[k], False) for k, m in mb_hw.parts(g.BOARD_CX, g.BOARD_CY, g.Z_BRD, g.MB_ROT)]


def uno_robot():
    return place(uno(), T_xyz(g.UNO_X0, g.UNO_Y0, g.Z_UNO))


def shield_robot():
    return place(sensor_shield(0.0), T_xyz(g.UNO_X0, g.UNO_Y0, g.Z_SHIELD))


def battery_robot():
    """Holder on the floor, long side along y."""
    return place(battery_holder(wires=False), T_xyz(g.BATT_X, 0.0, g.FLOOR_T, g.rot_z(90)))


def buck_robot():
    x, y = (g.BUCK[0] + g.BUCK[1]) / 2, (g.BUCK[2] + g.BUCK[3]) / 2
    return place(buck(wires=False), T_xyz(x, y, g.FLOOR_T))


def hc05_robot():
    x0, x1, y0, y1 = g.HC05
    return place(hc05(), T_xyz((x0 + x1) / 2 + 1.0, (y0 + y1) / 2, g.FLOOR_T - 1.2, g.rot_z(0)))


def buzzer_robot():
    x, y, r = g.BUZZER
    return place(buzzer(), T_xyz(x, y, g.FLOOR_T))


def rocker_robot():
    sx, sy, lx, ly = g.SWITCH
    return place(rocker(), T_xyz(sx, sy, g.TOP - 19.0, g.rot_z(90)))


def ir_robot():
    """KY-022 standing in the rails at the rear wall, the receiver looking out through the window."""
    xw = g.BX0 + g.WALL_T
    R = np.column_stack([[0, 0, 1.0], [0, 1.0, 0], [-1.0, 0, 0]])     # module x -> up (pins down), z -> -x (wall)
    # the bent receiver sits at module x = 2.5: put it in the window; board underside at xw + 2.8
    return place(ky022(bent=True), (R, np.array([xw + 2.8, g.IR_Y, g.IR_Z - 2.5])))


def servo_robot(kind="MG90S"):
    """Servo for the robot model (no cable): same frame as arm_generator.servo_body()."""
    return servo(kind, cable=False, horn=False)
