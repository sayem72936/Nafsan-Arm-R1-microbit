#!/usr/bin/env python3
"""
NAFSAN ARM R1 - parametric 3D model generator
=============================================
Desktop robot arm kit, micro:bit edition: BBC micro:bit V2 in a DFRobot micro:Driver (DFR0548),
5 hobby micro servos (MG90S for base, shoulder, elbow and wrist, SG90 for the gripper) on S1..S5,
Bluetooth built into the micro:bit (phone app), 2 x 18650 cells + 5 V buck converter, all in a
printed base box. The micro:bit stands at the back: its display and buttons look out of a window in
the rear wall and its top edge (with the USB socket) comes up through a slot in the lid.

Run:   python arm_generator.py           (writes CAD/build/*.stl and Images/*.png)
Then:  python check_fit.py               (fit / collision tests - must say ALL CHECKS PASSED)
       python bed_layouts.py             (200 x 200 mm print beds -> STL/)
Needs: pip install manifold3d numpy pillow

All dimensions in millimetres.  Coordinate system of the assembled arm:
  x = forward, y = left, z = up, z = 0 is the table (underside of the base).
  The base turns about the vertical axis at (YAW_X, 0). At base 90 deg the arm points along +x.

Joint values (as in MakeCode/robot.ts, 90 = the middle of every servo):
  base      0..180   90 = forward, more = turn left
  shoulder  0..180   = elevation of the upper arm (0 = reaching forward, 90 = straight up)
  elbow     0..180   90 = forearm at right angles to the upper arm, 180 = straight
  wrist     0..180   90 = hand in line with the forearm, more = hand tips up
  gripper   0..100 % open (0 = jaws touching)

Printed parts:
  base       - box with floor, walls, micro:Driver pads, battery bay, micro:bit window, switch-lever slot
  lid        - top of the base: base servo, bearing ring for the turntable, switch, cable hole, micro:bit slot
  turntable  - disc on the base servo horn + tower that holds the shoulder servo
  link x2    - upper arm and forearm are the SAME part (horn pocket at one end, servo window at the other)
  palm       - on the wrist servo horn; holds the gripper servo and the pivot post of jaw B
  jaw A, B   - geared jaws: A sits on the gripper servo horn, B turns on the post; the gears keep them symmetric
  cube       - optional 20 mm demo cube for pick and place
"""
import math
import os
import struct
import zlib
from functools import lru_cache

import numpy as np
from manifold3d import CrossSection, FillRule, JoinType, Manifold, OpType

import mb_hw
import text3d

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
STL_DIR = os.path.join(HERE, "build")
IMG_DIR = os.path.join(ROOT, "Images")

# ============================ PARAMETERS ===================================
SEG = 64

# ---- SG90 / MG90S micro servo (measure yours; typical TowerPro-style values) ----
SV_L = 22.8            # case length
SV_W = 12.2            # case width
SV_H = 22.7            # case height (bottom -> top of case, without the gear dome)
SV_SHAFT_END = 5.9     # shaft centre -> nearest end of the case
FL_L = 32.4            # flange (mounting ears) overall length
FL_T = 2.5             # flange thickness
FL_Z = 15.9            # case bottom -> underside of the flange
FL_HOLE = 27.8         # flange screw hole spacing
DOME_R, DOME_TOP = 5.9, 26.0       # round gear dome on top of the case
SPLINE_R = 2.4
HORN_TOP = 32.4        # case bottom -> top face of the fitted horn
HORN_T = 1.6           # single-arm horn: arm thickness
HORN_HUB_R, HORN_HUB_H = 3.6, 4.0
HORN_ARM = 15.0        # hub centre -> centre of the rounded arm tip
HORN_ROOT_W, HORN_TIP_W = 5.8, 4.0
HORN_FIT = 0.2         # clearance around the horn in the pockets
SV_FIT = 0.3           # clearance around a servo case
PILOT = 1.7            # pilot hole for the M2 self-tapping screws that come with the servo
M3, M3_TAP = 3.4, 2.6  # M3 clearance hole, M3 hole the screw cuts its own thread in

# ---- links (every link plate: horn pocket on its inner face, 5.2 mm thick) ----
PLATE_IN = HORN_T + 0.2                      # plate inner face below the horn top
PLATE_OUT = 3.4                              # plate outer face above the horn top
L1 = 75.0                                    # shoulder axis -> elbow axis
L2 = 75.0                                    # elbow axis -> wrist axis (same part as the upper arm)
RIB_D = 5.0                                  # stiffening ribs on the inner face
W_SV = PLATE_OUT - FL_Z                      # next servo's case bottom, link frame, when its ears sit on the OUTER face
W_SV_IN = -PLATE_IN + FL_Z                   # ... when its ears sit on the INNER face (shaft pointing back inward)

# ---- base box ----
BX0, BX1, BY, BR = -72.0, 68.0, 55.0, 10.0   # outline x0..x1, y -BY..BY, corner radius
FLOOR_T, WALL_T = 3.0, 3.0
WALL_H = 46.0                                # wall top = lid underside
LID_T = 4.0
TOP = WALL_H + LID_T                         # lid top (50)
YAW_X = 22.0                                 # base (yaw) axis
POSTS = [(-65.5, 48.5), (-65.5, -48.5), (61.5, 48.5), (61.5, -48.5)]       # lid screws
SWITCH = (-52.0, 34.0, 13.2, 19.2)           # KCD1 mini rocker cut-out in the lid (x, y, size x, size y)
CABLE_HOLE = (-41.0, -23.0, -8.0, 4.0)       # servo cables into the base (x0, x1, y0, y1)
BRAND, MODEL = "NAFSAN", "ARM R1"
ENGRAVE = 0.8

# ---- base servo + turntable ----
Z_S1 = WALL_H - FL_Z - FL_T                  # base servo case bottom (ears screwed UNDER the lid) = 27.6
Z_TT = Z_S1 + HORN_TOP                       # base horn top = turntable frame origin (60)
TT_R = 45.0                                  # turntable radius
RING_R0, RING_R1 = 36.0, 40.0                # bearing ring on the lid
TT_BOT, TT_TOPZ = Z_TT - PLATE_IN, Z_TT + PLATE_OUT
TOWER_Y = 17.3                               # tower plate -y face (shoulder servo ears sit on it)
TOWER_T = 4.0
Z_SH = 95.0                                  # shoulder axis height

# ---- palm and gripper ----
U5, V5 = 26.0, 9.0                           # gripper servo shaft in the palm frame (jaw A pivot)
GEAR_M, GEAR_Z = 1.0, 18                     # jaw gears: module 1, 18 teeth -> pitch radius 9
GEAR_RP = GEAR_M * GEAR_Z / 2
GEAR_BACKLASH = 0.25                         # mm at the pitch circle
PAD_U0, PAD_U1 = 22.0, 44.0                  # finger pad (jaw frame) along the finger
PAD_V = 8.85                                 # pad contact face from the jaw pivot (closed: 0.15 mm from the centre line)
PAD_DEPTH = 7.5                              # pads grow this far past the jaw plate (towards the palm)
POST_R = 4.0
GRIP_MAX = 35.0                              # jaw angle at 100 % open (each jaw, deg)
GRIP_MID = GRIP_MAX / 2                      # jaw angle with the gripper servo at 90 deg

# ---- electronics in the base (for the fit tests and pictures) ----
# micro:Driver on 4 printed pads at the back, turned so the micro:bit stands near the rear wall with
# its display facing BACKWARDS (out of the rear-wall window). rot -90: board -y -> robot -x.
BOARD_CX, BOARD_CY = -30.0, -18.0
MB_ROT = -90.0
PAD_HB = 4.0                                 # pad height above the floor
Z_BRD = FLOOR_T + PAD_HB                     # micro:Driver underside (7): micro:bit top at 55, 5 mm above the lid
BATT = (41.0, 77.0, 21.0)                    # 2 x 18650 holder: size x, y, z (long side along y)
BATT_X = 33.0
BUCK = (-40.0, -18.0, 30.0, 47.0)            # MP1584 / mini buck on the floor (x0, x1, y0, y1)

# ---- joystick pad (Arduino edition only: not printed for the micro:bit arm) ----
PAD_L, PAD_W, PAD_H = 140.0, 64.0, 24.0      # tray outline and height (lid plate on top)
PAD_TOP_T = 3.0
JOY_DX = 38.0                                # stick centres at x = +-JOY_DX
JOY_HOLE = 13.0                              # hole radius in the pad top
PEDESTAL_H = 8.0                             # module pedestals (KY-023 stuck on with foam tape)
CUBE = 20.0

# ---- derived ----
CASE_X0, CASE_X1 = -(SV_L - SV_SHAFT_END), SV_SHAFT_END
CASE_CX = (CASE_X0 + CASE_X1) / 2
FL_X0, FL_X1 = CASE_CX - FL_L / 2, CASE_CX + FL_L / 2
FL_HOLES = (CASE_CX - FL_HOLE / 2, CASE_CX + FL_HOLE / 2)
Y_U = TOWER_Y + FL_Z - HORN_TOP              # shoulder horn top (upper arm frame origin), y   = 0.8
JOINTS = ["base", "shoulder", "elbow", "wrist", "gripper"]
HOME = (90.0, 90.0, 90.0, 90.0, 50.0)

# ============================ HELPERS ======================================


def box(x0, x1, y0, y1, z0, z1):
    return Manifold.cube((x1 - x0, y1 - y0, z1 - z0)).translate((x0, y0, z0))


def cyl_z(x, y, z0, z1, r, seg=SEG):
    return Manifold.cylinder(z1 - z0, r, r, seg).translate((x, y, z0))


def cyl_y(x, z, y0, y1, r, seg=SEG):
    return Manifold.cylinder(y1 - y0, r, r, seg).rotate((-90, 0, 0)).translate((x, y0, z))


def cyl_x(y, z, x0, x1, r, seg=SEG):
    return Manifold.cylinder(x1 - x0, r, r, seg).rotate((0, 90, 0)).translate((x0, y, z))


def circle(x, y, r, seg=SEG):
    return CrossSection.circle(r, seg).translate((x, y))


def rrect(x0, x1, y0, y1, r):
    return CrossSection.square((x1 - x0, y1 - y0)).translate((x0, y0)).offset(-r, JoinType.Round).offset(
        r, JoinType.Round, circular_segments=SEG)


def hull2(*cs):
    return CrossSection.batch_hull(list(cs))


def extrude(cs, z0, z1):
    return cs.extrude(z1 - z0).translate((0, 0, z0))


def extrude_x(cs_yz, x0, x1):
    """Extrude a (y, z) cross-section along +x from x0 to x1."""
    m = cs_yz.extrude(x1 - x0)                    # (y, z, x)
    return m.transform(np.array([[0, 0, 1, x0], [1, 0, 0, 0], [0, 1, 0, 0.0]]))


def extrude_y(cs_xz, y0, y1):
    """Extrude an (x, z) cross-section along +y from y0 to y1."""
    m = cs_xz.extrude(y1 - y0)                    # (x, z, y)
    return m.transform(np.array([[1, 0, 0, 0], [0, 0, 1, y0], [0, 1, 0, 0.0]]))


def union(parts):
    parts = [p for p in parts if p is not None and not p.is_empty()]
    return Manifold.batch_boolean(parts, OpType.Add) if parts else Manifold()


def mat(R, t):
    return np.hstack([np.asarray(R, float), np.asarray(t, float).reshape(3, 1)])


def rot_z(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def rot_axis(axis, deg):
    """Rotation matrix about a unit axis (right hand)."""
    a = np.asarray(axis, float)
    a = a / np.linalg.norm(a)
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + s * K + (1 - c) * K @ K


def apply(m, T):
    """T = (R, t): x' = R x + t."""
    return m.transform(mat(*T))


def compose(A, B):
    """A after B."""
    return (A[0] @ B[0], A[0] @ B[1] + A[1])


def inv(T):
    R, t = T
    return R.T, -R.T @ t


def pt(T, p):
    return T[0] @ np.asarray(p, float) + T[1]


def flip_z(m):
    m = m.rotate((180, 0, 0))
    return m.translate((0, 0, -m.bounding_box()[2]))


def on_bed(m):
    return m.translate((0, 0, -m.bounding_box()[2]))


def save_stl(m, name, folder=None):
    mesh = m.to_mesh()
    v = np.asarray(mesh.vert_properties)[:, :3].astype(np.float32)
    t = np.asarray(mesh.tri_verts).astype(np.int64)
    tri = v[t]
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    ln = np.linalg.norm(n, axis=1, keepdims=True)
    n = (n / np.where(ln == 0, 1, ln)).astype(np.float32)
    rec = np.zeros(len(t), dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    rec["n"], rec["v"] = n, tri
    path = os.path.join(folder or STL_DIR, name)
    with open(path, "wb") as f:
        f.write(b"NAFSAN ARM R1 - " + name.encode()[:63].ljust(64, b" "))
        f.write(struct.pack("<I", len(t)))
        f.write(rec.tobytes())
    bb = m.bounding_box()
    print(f"  {name:46s} {len(t):7d} tris  {bb[3]-bb[0]:6.1f} x {bb[4]-bb[1]:6.1f} x {bb[5]-bb[2]:5.1f} mm"
          f"  {m.volume()/1000:5.1f} cm3")
    return path


def _text_cs(s, h, font, x0, y0, rot=0.0, tracking=0.0):
    """Text outline (reads along +x, letters up = +y), centred at (x0, y0), then rotated by rot deg."""
    cont, _ = text3d.text_outline(s, h, font, tracking)
    cs = CrossSection([[(u, v - h / 2) for u, v in c] for c in cont], FillRule.NonZero)
    return cs.rotate(rot).translate((x0, y0))


def text_cs(s, h, x0, y0, rot=0.0, font="arialbd.ttf", tracking=0.05):
    try:
        return _text_cs(s, h, font, x0, y0, rot, tracking)
    except (FileNotFoundError, ValueError, KeyError, TypeError):
        return None


# ============================ SERVO + HORN =================================

def horn_cs(grow=0.0, ang=0.0):
    """Single-arm SG90 horn outline (arm along +x before rotating by ang degrees)."""
    arm = hull2(circle(0, 0, HORN_ROOT_W / 2 + grow), circle(HORN_ARM, 0, HORN_TIP_W / 2 + grow))
    return (arm + circle(0, 0, HORN_HUB_R + grow)).rotate(ang)


def sg90(horn=False, horn_ang=0.0):
    """Servo in its own frame: shaft = +z through (0,0), case bottom at z = 0, case towards -x.
    Returns list of (name, Manifold)."""
    hw = SV_W / 2
    parts = [("case", box(CASE_X0, CASE_X1, -hw, hw, 0, SV_H)),
             ("flange", box(FL_X0, FL_X1, -hw, hw, FL_Z, FL_Z + FL_T)),
             ("dome", cyl_z(0, 0, SV_H, DOME_TOP, DOME_R)),
             ("spline", cyl_z(0, 0, DOME_TOP, HORN_TOP - HORN_HUB_H, SPLINE_R)),
             ("cable", box(CASE_X0 - 3.0, CASE_X0, -1.6, 1.6, 1.0, 4.0)),
             ("screws", union([cyl_z(x, 0, FL_Z + FL_T, FL_Z + FL_T + 1.4, 1.9) for x in FL_HOLES]))]
    if horn:
        parts.append(("horn", horn_model(horn_ang).translate((0, 0, HORN_TOP))))
    return parts


def horn_model(ang=0.0):
    """Fitted horn, top face at z = 0 (hub below it)."""
    return extrude(circle(0, 0, HORN_HUB_R), -HORN_HUB_H, 0) + extrude(horn_cs(0.0, ang), -HORN_T, 0)


@lru_cache(maxsize=None)
def servo_body():
    return union([m for n, m in sg90()])


# ============================ FRAMES =======================================
# Servo frame: shaft +z, case bottom z = 0, case body towards -x.
# Link frame: origin on the joint axis at the top face of the horn, w (= z) = the servo's shaft direction,
#             u (= x) = along the link, v = w x u.

def elev(a):
    """Unit vector in the arm plane at elevation a (deg): 0 = forward (+x of the arm), 90 = up."""
    r = math.radians(a)
    return np.array([math.cos(r), 0.0, math.sin(r)])


def angles(q):
    """Joint values (base, shoulder, elbow, wrist, gripper%) -> (yaw, shoulder elev, forearm elev,
    palm elev, jaw angle) in degrees."""
    b, s, e, w, g = q
    yaw = b - 90.0
    phi = s
    af = phi + e - 180.0
    ap = af + w - 90.0
    jaw = g / 100.0 * GRIP_MAX
    return yaw, phi, af, ap, jaw


def T_yaw(yaw):
    return rot_z(yaw), np.array([YAW_X, 0.0, 0.0])


def T_base_servo():
    """Base servo: shaft up, case towards the rear, ears screwed under the lid."""
    return np.eye(3), np.array([YAW_X, 0.0, Z_S1])


def T_turntable(yaw=0.0):
    """Turntable frame (robot z up) on the base horn top."""
    return rot_z(yaw), np.array([YAW_X, 0.0, Z_TT])


# shoulder servo in the turntable frame (before yaw): shaft -y, case body down, ears on the tower's -y face
R_S2 = np.column_stack([[0, 0, 1.0], [-1.0, 0, 0], [0, -1.0, 0]])       # columns: servo x, y, z in robot axes
T_S2_TT = (R_S2, np.array([0.0, TOWER_Y + FL_Z, Z_SH - Z_TT]))


def link_R(u, w):
    u, w = np.asarray(u, float), np.asarray(w, float)
    v = np.cross(w, u)
    return np.column_stack([u, v, w])


def T_upper(q):
    """Upper arm frame -> robot. q = joint values."""
    yaw, phi, af, ap, jaw = angles(q)
    Ry = rot_z(yaw)
    R = Ry @ link_R(elev(phi), [0, -1.0, 0])
    t = np.array([YAW_X, 0, 0]) + Ry @ np.array([0.0, Y_U, Z_SH])
    return R, t


# next servo in a link: shaft pointing back inward (-w), ears on the inner face, case towards the previous joint
R_IN = np.diag([1.0, -1.0, -1.0])
T_SV_LINK = (R_IN, np.array([L1, 0.0, W_SV_IN]))          # elbow servo in the upper arm (same in the forearm)


def T_fore(q):
    """Forearm frame -> robot."""
    yaw, phi, af, ap, jaw = angles(q)
    Ru, tu = T_upper(q)
    Ry = rot_z(yaw)
    R = Ry @ link_R(elev(af), [0, 1.0, 0])
    t = pt((Ru, tu), (L1, 0, W_SV_IN - HORN_TOP))
    return R, t


def T_palm(q):
    yaw, phi, af, ap, jaw = angles(q)
    Rf, tf = T_fore(q)
    Ry = rot_z(yaw)
    R = Ry @ link_R(elev(ap), [0, -1.0, 0])
    t = pt((Rf, tf), (L2, 0, W_SV_IN - HORN_TOP))
    return R, t


# gripper servo in the palm: shaft +w (outward), ears on the outer face, case towards the fingertips
R_S5 = np.column_stack([[-1.0, 0, 0], [0, -1.0, 0], [0, 0, 1.0]])
T_S5_P = (R_S5, np.array([U5, V5, W_SV]))
W_JAW = W_SV + HORN_TOP                       # jaw frame origin (horn top), palm frame w  (= 19.9)


def T_jaw(q, which="A"):
    """Jaw frame -> robot. Jaw A turns +jaw about the palm w axis, jaw B turns -jaw."""
    yaw, phi, af, ap, jaw = angles(q)
    Rp, tp = T_palm(q)
    if which == "A":
        Rl, tl = rot_z(jaw), np.array([U5, V5, W_JAW])
    else:
        Rl, tl = rot_z(-jaw), np.array([U5, -V5, W_JAW])
    return compose((Rp, tp), (Rl, tl))


TCP_PALM = np.array([PAD_U0 + U5 + 11.0, 0.0, W_JAW - PLATE_IN + (PLATE_IN + PLATE_OUT - PAD_DEPTH - PLATE_IN) / 2])


def tcp(q):
    return pt(T_palm(q), TCP_PALM)


def wrist_point(q):
    return pt(T_fore(q), (L2, 0, 0))


def elbow_point(q):
    return pt(T_upper(q), (L1, 0, 0))


# ============================ PRINTED PARTS ================================

def outline(shrink=0.0):
    return rrect(BX0 + shrink, BX1 - shrink, -BY + shrink, BY - shrink, max(BR - shrink, 1.0))


def floor_badge():
    """Underside of the floor: reads correctly from below."""
    cs = text_cs("NAFSAN ARM R1", 6.0, 0, 0, 0.0, tracking=0.15)
    return None if cs is None else cs.mirror((0, 1)).translate((-20.0, 0.0))


@lru_cache(maxsize=None)
def base():
    outer = extrude(outline(), 0, WALL_H)
    inner = extrude(outline(WALL_T), FLOOR_T, WALL_H + 1)
    c = outer - inner
    add = [union([cyl_z(x, y, FLOOR_T - 0.5, WALL_H, 3.2) for x, y in POSTS]) ^ outer]
    # micro:Driver pads (M3 screw or foam tape)
    for x, y in mb_hw.pad_points(BOARD_CX, BOARD_CY, MB_ROT):
        add.append(cyl_z(x, y, FLOOR_T - 0.5, Z_BRD, 4.0))
    # battery bay: low rails around the holder so it cannot slide (stick it down with foam tape)
    bx, by, bz = BATT
    for sy in (1, -1):
        y0, y1 = sorted((sy * (by / 2 + 0.4), sy * (by / 2 + 2.4)))
        add.append(box(BATT_X - bx / 2 - 2.4, BATT_X + bx / 2 + 2.4, y0, y1, FLOOR_T - 0.5, FLOOR_T + 6))
    for sx in (1, -1):
        x0, x1 = sorted((BATT_X + sx * (bx / 2 + 0.4), BATT_X + sx * (bx / 2 + 2.4)))
        add.append(box(x0, x1, -12, 12, FLOOR_T - 0.5, FLOOR_T + 6))
    c = union([c] + add)
    cut = [cyl_z(x, y, WALL_H - 12, WALL_H + 1, M3_TAP / 2) for x, y in POSTS]
    cut += [cyl_z(x, y, FLOOR_T, Z_BRD + 1, M3_TAP / 2, 24) for x, y in mb_hw.pad_points(BOARD_CX, BOARD_CY, MB_ROT)]
    cut.append(mb_window())                                                 # micro:bit display + buttons A / B
    cut.append(lever_slot())                                                # the micro:Driver's ON / OFF lever
    badge = floor_badge()
    if badge is not None:
        cut.append(extrude(badge, -1, ENGRAVE * 0.75))
    # rubber-feet recesses (optional 10 mm bumpers)
    for x, y in ((BX0 + 12, BY - 12), (BX0 + 12, -BY + 12), (BX1 - 12, BY - 12), (BX1 - 12, -BY + 12)):
        cut.append(cyl_z(x, y, -1, 0.6, 5.4, 40))
    return c - union(cut)


def mb_window():
    """Window in the rear wall in front of the micro:bit display and its buttons A / B."""
    return mb_hw.window_cutter(BOARD_CX, BOARD_CY, Z_BRD, MB_ROT, depth=30.0, margin=0.5)


def lever_slot():
    """Slot through the right wall: the micro:Driver's ON / OFF lever can be flicked with a pen tip."""
    x0, x1 = BOARD_CX - 10.6, BOARD_CX - 4.0
    return box(x0, x1, -BY - 1, -BY + WALL_T + 1, Z_BRD + 1.5, Z_BRD + 7.5)


def mb_slot():
    """Slot in the lid the micro:bit's top edge stands up through (USB from above)."""
    return mb_hw.slot_cutter(BOARD_CX, BOARD_CY, Z_BRD, MB_ROT, z_from=WALL_H - 1 - Z_BRD)


def lid_badge():
    a = text_cs(BRAND, 8.0, -28.0, 32.0, -90.0, "ariblk.ttf", 0.08)
    b = text_cs(MODEL, 6.0, -38.5, 32.0, -90.0, "arialbd.ttf", 0.3)
    if a is None or b is None:
        return None
    return a + b


@lru_cache(maxsize=None)
def lid():
    c = extrude(outline(), WALL_H, TOP)
    # bearing ring the turntable rests on (0.4 mm gap: it only touches when the arm leans)
    ring = extrude(circle(YAW_X, 0, RING_R1) - circle(YAW_X, 0, RING_R0), TOP - 0.5, TT_BOT - 0.4)
    c = union([c, ring])
    w = SV_W / 2 + SV_FIT
    cut = [box(YAW_X + CASE_X0 - SV_FIT, YAW_X + CASE_X1 + SV_FIT, -w, w, WALL_H - 1, TOP + 1)]   # base servo
    cut += [cyl_z(YAW_X + x, 0, WALL_H - 1, TOP - 1.0, PILOT / 2, 24) for x in FL_HOLES]           # ear screws (blind)
    cut += [cyl_z(x, y, WALL_H - 1, TOP + 1, M3 / 2, 24) for x, y in POSTS]
    cut += [cyl_z(x, y, TOP - 2.0, TOP + 1, 3.0, 32) for x, y in POSTS]                           # screw heads
    sx, sy, lx, ly = SWITCH
    cut.append(box(sx - lx / 2, sx + lx / 2, sy - ly / 2, sy + ly / 2, WALL_H - 1, TOP + 1))
    x0, x1, y0, y1 = CABLE_HOLE
    cut.append(extrude(rrect(x0, x1, y0, y1, 4.0), WALL_H - 1, TOP + 1))
    cut.append(mb_slot())
    badge = lid_badge()
    if badge is not None:
        cut.append(extrude(badge, TOP - ENGRAVE, TOP + 1))
    return c - union(cut)


def tower_profile():
    """Tower outline in the (x, z) plane of the turntable frame (x along the turntable's 0 deg, z up)."""
    zt = Z_SH - Z_TT
    return hull2(rrect(-20.0, 20.0, PLATE_OUT - 0.5, PLATE_OUT + 4.0, 1.0), circle(0, zt, 14.0),
                 circle(0, zt + 5.0, 12.5))


@lru_cache(maxsize=None)
def turntable():
    """Turntable in its own frame (origin = base horn top, z up). The tower holds the shoulder servo."""
    disc = extrude(circle(0, 0, TT_R), -PLATE_IN, PLATE_OUT)
    tower = extrude_y(tower_profile(), TOWER_Y, TOWER_Y + TOWER_T)
    zt = Z_SH - Z_TT
    gus = []
    for sx in (1, -1):                       # gussets: behind the tower (+y) and in front of it (-y)
        x0, x1 = sorted((sx * 11.0, sx * 14.0))
        gus.append(extrude_x(CrossSection([[(TOWER_Y + TOWER_T - 0.5, PLATE_OUT - 0.5), (TOWER_Y + 20.0, PLATE_OUT - 0.5),
                                             (TOWER_Y + TOWER_T - 0.5, zt - 6.0)]]), x0, x1))
        gus.append(extrude_x(CrossSection([[(TOWER_Y + 0.5, PLATE_OUT - 0.5), (TOWER_Y + 0.5, zt - 14.0),
                                             (12.0, PLATE_OUT - 0.5)]]), x0, x1))
    m = union([disc, tower] + gus)
    hw = SV_W / 2 + SV_FIT
    cut = [extrude(horn_cs(HORN_FIT), -PLATE_IN - 1, 0.0),                   # base horn pocket (underside)
           cyl_z(0, 0, -5, 5, 1.15), cyl_z(0, 0, 1.4, PLATE_OUT + 1, 2.9),   # horn screw + head
           box(-hw, hw, TOWER_Y - 1, TOWER_Y + TOWER_T + 1, zt + CASE_X0 - SV_FIT, zt + CASE_X1 + SV_FIT)]
    cut += [cyl_y(0, zt + x, TOWER_Y - 1, TOWER_Y + TOWER_T + 1, PILOT / 2, 24) for x in FL_HOLES]
    # 2 holes at the back of the tower for a zip tie that holds the arm's servo cables
    cut += [cyl_y(-14.5, zz, TOWER_Y - 1, TOWER_Y + TOWER_T + 1, 1.6, 20) for zz in (12.0, 18.0)]
    return m - union(cut)


def link_outline(L):
    return hull2(circle(0, 0, 11.0), rrect(L - 24.5, L + 12.5, -11.5, 11.5, 3.0))


@lru_cache(maxsize=None)
def link():
    """Upper arm = forearm. Link frame: origin = joint axis on the horn top face, u = along the link,
    w = the driving servo's shaft direction (outward). Horn pocket on the inner face (w < 0); the next
    servo is pushed in from the inner face (shaft pointing back inward) so its ears rest on the inner face."""
    L = L1
    m = extrude(link_outline(L), -PLATE_IN, PLATE_OUT)
    ribs = [box(13.0, L - 24.0, *sorted((sv * 7.0, sv * 10.0)), -PLATE_IN - RIB_D, -PLATE_IN + 0.5) for sv in (1, -1)]
    ribs.append(box(13.0, 16.0, -10.0, 10.0, -PLATE_IN - RIB_D, -PLATE_IN + 0.5))
    m = union([m] + ribs)
    w = SV_W / 2 + SV_FIT
    holes = [extrude(horn_cs(HORN_FIT), -PLATE_IN - 1, 0.0),
             cyl_z(0, 0, -5, 5, 1.15), cyl_z(0, 0, 1.4, PLATE_OUT + 1, 2.9),
             extrude(rrect(L + CASE_X0 - SV_FIT, L + CASE_X1 + SV_FIT, -w, w, 0.35), -20, 20),
             extrude(hull2(circle(22.0, 0, 3.0), circle(L - 30.0, 0, 3.0)), -20, 20)]   # lightening slot
    holes += [cyl_z(L + x, 0, -20, 20, PILOT / 2, 24) for x in FL_HOLES]
    return m - union(holes)


def palm_outline():
    return hull2(circle(0, 0, 11.0), rrect(U5 - 12.0, U5 + 24.5, -V5 - 6.0, V5 + 9.0, 3.0))


@lru_cache(maxsize=None)
def palm():
    """Palm in its frame (origin = wrist axis on the wrist horn top, w = wrist shaft direction).
    The gripper servo is pushed in from the inner side, ears on the outer face, shaft outward (+w)."""
    m = extrude(palm_outline(), -PLATE_IN, PLATE_OUT)
    post = cyl_z(U5, -V5, PLATE_OUT - 0.5, W_JAW - PLATE_IN - 0.3, POST_R) + \
        cyl_z(U5, -V5, PLATE_OUT - 0.5, PLATE_OUT + 3.0, POST_R + 2.0)
    m = m + post
    w = SV_W / 2 + SV_FIT
    holes = [extrude(horn_cs(HORN_FIT), -PLATE_IN - 1, 0.0),
             cyl_z(0, 0, -5, 5, 1.15), cyl_z(0, 0, 1.4, PLATE_OUT + 1, 2.9),
             extrude(rrect(U5 - CASE_X1 - SV_FIT, U5 - CASE_X0 + SV_FIT, V5 - w, V5 + w, 0.35), -20, 20),
             cyl_z(U5, -V5, PLATE_OUT, W_JAW, M3_TAP / 2, 24)]
    holes += [cyl_z(U5 - x, V5, -20, 20, PILOT / 2, 24) for x in FL_HOLES]
    return m - union(holes)


# ---------------------------------------------------------------- jaws and gears
def _inv(a):
    return math.tan(a) - a


@lru_cache(maxsize=None)
def tooth_cs():
    """One involute tooth (pressure angle 20 deg) centred on +x, from the root circle to the tip."""
    m, z = GEAR_M, GEAR_Z
    rp = m * z / 2
    rb = rp * math.cos(math.radians(20))
    ra = rp + m
    rf = rp - 1.25 * m
    half_p = math.pi / (2 * z) + _inv(math.radians(20)) - GEAR_BACKLASH / 2 / rp
    right = []
    for r in np.linspace(max(rb, rf), ra, 10):
        psi = half_p - _inv(math.acos(min(1.0, rb / r)))
        right.append((r * math.cos(psi), r * math.sin(psi)))
    psi_b = half_p - _inv(math.acos(min(1.0, rb / max(rb, rf))))
    pts = [((rf - 0.6) * math.cos(psi_b), (rf - 0.6) * math.sin(psi_b))] + right
    pts = pts + [(x, -y) for x, y in reversed(pts)]
    pts = [(x, -y) for x, y in pts]          # counter-clockwise
    return CrossSection([pts[::-1]], FillRule.NonZero) if CrossSection([pts]).area() <= 0 else CrossSection([pts])


def gear_cs(tooth_angles):
    rf = GEAR_RP - 1.25 * GEAR_M
    g = circle(0, 0, rf, 72)
    for a in tooth_angles:
        g = g + tooth_cs().rotate(a)
    return g


def finger_cs():
    """Jaw A outline without the gear (jaw frame, closed position): hub, finger, pad."""
    arm = hull2(circle(0, 0, 7.0), circle(7.0, 2.5, 6.5), circle(PAD_U0 + 2.0, -PAD_V + 4.0, 4.0))
    pad = rrect(PAD_U0, PAD_U1, -PAD_V, -PAD_V + 6.5, 1.5)
    tip = hull2(circle(PAD_U1 - 3.0, -PAD_V + 3.3, 3.2), circle(PAD_U1 + 1.0, -PAD_V + 1.2, 1.2))
    return arm + pad + tip


def jaw_teeth(which):
    """Tooth centre angles in the jaw frame (closed position). A: a gap faces jaw B; B: a tooth faces A."""
    if which == "A":
        return [-90.0 + 10.0 + 20.0 * k for k in range(-4, 3)]        # -150 .. -50 (gap at -90)
    return [90.0 + 20.0 * k for k in range(-3, 4)]                     # 30 .. 150 (tooth at +90)


@lru_cache(maxsize=None)
def jaw(which="A"):
    """Jaw in its frame (origin = pivot on the horn top face, w = outward = gripper shaft direction).
    Printed outer face down: pads and the horn pocket (A) face up."""
    fing = finger_cs()
    if which == "B":
        fing = fing.mirror((0, 1))
    shape = fing + gear_cs(jaw_teeth(which))
    m = extrude(shape, -PLATE_IN, PLATE_OUT)
    pad = rrect(PAD_U0, PAD_U1, -PAD_V, -PAD_V + 6.5, 1.5)
    if which == "B":
        pad = pad.mirror((0, 1))
    m = m + extrude(pad, -PLATE_IN - PAD_DEPTH, -PLATE_IN + 0.5)
    # grip ridges on the contact face
    s = 1 if which == "A" else -1
    ridges = [box(u - 0.5, u + 0.5, *sorted((s * -PAD_V, s * (-PAD_V - 0.0) + s * 0.6)), -PLATE_IN - PAD_DEPTH,
                  PLATE_OUT) for u in np.arange(PAD_U0 + 3.0, PAD_U1 - 1.0, 3.0)]
    m = m - union(ridges)
    if which == "A":
        holes = [extrude(horn_cs(HORN_FIT, -8.5), -PLATE_IN - 1, 0.0), cyl_z(0, 0, -5, 5, 1.15),
                 cyl_z(0, 0, 1.4, PLATE_OUT + 1, 2.9)]
    else:
        holes = [cyl_z(0, 0, -5, PLATE_OUT + 1, M3 / 2, 32), cyl_z(0, 0, 1.6, PLATE_OUT + 1, 3.0, 32)]
    return m - union(holes)


# ---------------------------------------------------------------- joystick pad + cube
@lru_cache(maxsize=None)
def pad_tray():
    """Joystick pad bottom (open top). Frame: centre of the pad, z = 0 on the table."""
    o = rrect(-PAD_L / 2, PAD_L / 2, -PAD_W / 2, PAD_W / 2, 12.0)
    i = rrect(-PAD_L / 2 + 2.5, PAD_L / 2 - 2.5, -PAD_W / 2 + 2.5, PAD_W / 2 - 2.5, 9.5)
    m = extrude(o, 0, PAD_H) - extrude(i, 2.5, PAD_H + 1)
    posts = [(sx * (PAD_L / 2 - 8.5), sy * (PAD_W / 2 - 8.5)) for sx in (1, -1) for sy in (1, -1)]
    add = [cyl_z(x, y, 2.0, PAD_H, 3.4) for x, y in posts]
    for sx in (1, -1):                                            # pedestals for the two KY-023 boards
        add.append(extrude(rrect(sx * JOY_DX - 13.0, sx * JOY_DX + 13.0, -9.0, 9.0, 2.0), 2.0, PEDESTAL_H))
    m = union([m] + add)
    cut = [cyl_z(x, y, 6.0, PAD_H + 1, M3_TAP / 2, 24) for x, y in posts]
    cut.append(extrude_y(rrect(-9.0, 9.0, 5.0, 14.0, 2.0), PAD_W / 2 - 4, PAD_W / 2 + 1))     # cable exit (rear)
    t = text_cs("NAFSAN ARM R1", 5.0, 0, 0, 0, tracking=0.15)
    if t is not None:
        cut.append(extrude(t.mirror((0, 1)), -1, 0.6))
    return m - union(cut)


@lru_cache(maxsize=None)
def pad_top():
    """Joystick pad top plate, in place (z = PAD_H .. PAD_H + PAD_TOP_T). Printed upside down."""
    o = rrect(-PAD_L / 2, PAD_L / 2, -PAD_W / 2, PAD_W / 2, 12.0)
    m = extrude(o, PAD_H, PAD_H + PAD_TOP_T)
    lip = extrude(rrect(-PAD_L / 2 + 2.8, PAD_L / 2 - 2.8, -PAD_W / 2 + 2.8, PAD_W / 2 - 2.8, 9.0) -
                  rrect(-PAD_L / 2 + 4.6, PAD_L / 2 - 4.6, -PAD_W / 2 + 4.6, PAD_W / 2 - 4.6, 7.0), PAD_H - 2.0, PAD_H + 0.5)
    m = m + lip
    posts = [(sx * (PAD_L / 2 - 8.5), sy * (PAD_W / 2 - 8.5)) for sx in (1, -1) for sy in (1, -1)]
    cut = [cyl_z(x, y, PAD_H - 3, PAD_H + 4, M3 / 2, 24) for x, y in posts]
    cut += [cyl_z(x, y, PAD_H - 3, PAD_H + 0.01, 4.6, 32) for x, y in posts]
    cut += [cyl_z(x, y, PAD_H + PAD_TOP_T - 1.6, PAD_H + 4, 3.0, 32) for x, y in posts]
    cut += [cyl_z(sx * JOY_DX, 0, PAD_H - 3, PAD_H + 4, JOY_HOLE, 64) for sx in (1, -1)]
    zt = PAD_H + PAD_TOP_T - 0.6
    labels = [("BASE  +  SHOULDER", -JOY_DX, -23.5), ("WRIST  +  ELBOW", JOY_DX, -23.5),
              ("PRESS: GRIP", -JOY_DX, 22.5), ("PRESS: REC / PLAY", JOY_DX, 22.5), ("NAFSAN", 0, 6.0),
              ("ARM R1", 0, -4.0)]
    for s, x, y in labels:
        h = 5.0 if s == "NAFSAN" else 4.0 if s == "ARM R1" else 3.2
        t = text_cs(s, h, x, y, 0, "ariblk.ttf" if s == "NAFSAN" else "arialbd.ttf", 0.08)
        if t is not None:
            cut.append(extrude(t, zt, zt + 2))
    return m - union(cut)


@lru_cache(maxsize=None)
def cube():
    c = CUBE
    m = box(-c / 2, c / 2, -c / 2, c / 2, 0, c)
    t = text_cs("N", 12.0, 0, 0, 0, "ariblk.ttf")
    if t is not None:
        m = m - extrude(t, c - 0.8, c + 1)
    # soften the edges a little (45 deg chamfers on the vertical edges)
    for sx in (1, -1):
        for sy in (1, -1):
            m = m - box(-1.2, 1.2, -1.2, 1.2, -1, c + 1).rotate((0, 0, 45)).translate((sx * c / 2, sy * c / 2, 0))
    return m


# ============================ HARDWARE (for tests and pictures) ============

@lru_cache(maxsize=None)
def hw_static():
    """Bought parts that do not move (base), robot coordinates: list of (group, Manifold)."""
    H = []
    bx, by, bz = BATT
    H.append(("battery", box(BATT_X - bx / 2, BATT_X + bx / 2, -by / 2, by / 2, FLOOR_T, FLOOR_T + bz)))
    H.append(("buck", box(BUCK[0], BUCK[1], BUCK[2], BUCK[3], FLOOR_T, FLOOR_T + 6.0)))
    H.append(("board", union([m for _g, m in mb_hw.parts(BOARD_CX, BOARD_CY, Z_BRD, MB_ROT)])))
    H.append(("plugs", mb_hw.envelope(BOARD_CX, BOARD_CY, Z_BRD, MB_ROT) -
              mb_hw.envelope(BOARD_CX, BOARD_CY, Z_BRD, MB_ROT, plugs=False)))
    sx, sy, lx, ly = SWITCH
    H.append(("switch", box(sx - lx / 2 + 0.3, sx + lx / 2 - 0.3, sy - ly / 2 + 0.3, sy + ly / 2 - 0.3, TOP - 17, TOP) +
              box(sx - lx / 2 - 1.5, sx + lx / 2 + 1.5, sy - ly / 2 - 1.5, sy + ly / 2 + 1.5, TOP, TOP + 2) +
              box(sx - 4, sx + 4, sy - 6, sy + 6, TOP + 2, TOP + 6)))
    H.append(("lid_screws", union([cyl_z(x, y, WALL_H - 10, TOP - 2.0, 1.5) + cyl_z(x, y, TOP - 2.0, TOP - 0.2, 2.75)
                                   for x, y in POSTS])))
    H.append(("baseservo", apply(servo_body(), T_base_servo())))
    return H


def arm_parts(q):
    """Moving parts in robot coordinates for joint values q: dict name -> Manifold."""
    yaw = angles(q)[0]
    Tt = T_turntable(yaw)
    Tu, Tf, Tp = T_upper(q), T_fore(q), T_palm(q)
    Ta, Tb = T_jaw(q, "A"), T_jaw(q, "B")
    P = {"turntable": apply(turntable(), Tt),
         "basehorn": apply(horn_model(0.0), Tt),
         "s2": apply(servo_body(), compose(Tt, T_S2_TT)),
         "upper": apply(link(), Tu), "s2horn": apply(horn_model(0.0), Tu),
         "s3": apply(servo_body(), compose(Tu, T_SV_LINK)),
         "fore": apply(link(), Tf), "s3horn": apply(horn_model(0.0), Tf),
         "s4": apply(servo_body(), compose(Tf, T_SV_LINK)),
         "palm": apply(palm(), Tp), "s4horn": apply(horn_model(0.0), Tp),
         "s5": apply(servo_body(), compose(Tp, T_S5_P)),
         "jawA": apply(jaw("A"), Ta), "s5horn": apply(horn_model(-8.5), Ta),
         "jawB": apply(jaw("B"), Tb),
         "jawscrew": apply(cyl_z(0, 0, -16.0, PLATE_OUT, 1.45) + cyl_z(0, 0, 1.6, PLATE_OUT + 0.5, 2.6), Tb)}
    return P


# ============================ RENDERING (quick previews) ===================

def mesh_arrays(m):
    mesh = m.to_mesh()
    return np.asarray(mesh.vert_properties)[:, :3].astype(np.float64), np.asarray(mesh.tri_verts)


LAST_VIEW = {}


def project(pts):
    """3D points -> pixel coordinates in the image written by the last render()."""
    v = LAST_VIEW
    p = np.atleast_2d(np.asarray(pts, float))
    x = (p @ v["r"]) * v["scale"] + v["off"][0]
    y = v["H"] - ((p @ v["u"]) * v["scale"] + v["off"][1])
    return np.stack([x, y], axis=-1)


def render(items, path, az=-35, el=28, W=1400, Hh=1000, bg=(244, 246, 250), fill=0.9, scale=None, centre=None,
           px_per_mm=None, margin=20):
    """items: list of (Manifold, rgb). Small z-buffer rasteriser -> PNG (no extra packages).
    scale (px/mm) and centre (3D point) fix the view; otherwise the picture is fitted.
    px_per_mm: draw to scale, the picture size follows the model (+ margin px). Returns (W, H)."""
    V, C = [], []
    for m, col in items:
        if m.is_empty():
            continue
        v, t = mesh_arrays(m)
        V.append(v[t])
        C.append(np.tile(np.array(col, float), (len(t), 1)))
    tri, col = np.concatenate(V), np.concatenate(C)
    a, e = math.radians(az), math.radians(el)
    d = np.array([math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)])
    up = np.array([0, 0, 1.0]) if abs(el) < 89.5 else np.array([-math.cos(a), -math.sin(a), 0.0])
    r = np.cross(up, d)
    r /= np.linalg.norm(r)
    u = np.cross(d, r)
    P = np.stack([tri @ r, tri @ u, tri @ d], axis=-1)
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    light = np.array([0.35, -0.45, 0.82]) + d * 0.6
    light /= np.linalg.norm(light)
    shade = 0.35 + 0.55 * np.abs(n @ light) + 0.10 * np.abs(n @ d)
    mn, mx = P[..., :2].reshape(-1, 2).min(0), P[..., :2].reshape(-1, 2).max(0)
    if px_per_mm:
        scale = px_per_mm
        W, Hh = int(math.ceil((mx[0] - mn[0]) * scale + 2 * margin)), int(math.ceil((mx[1] - mn[1]) * scale + 2 * margin))
    if scale is None:
        scale = fill * min(W / (mx[0] - mn[0]), Hh / (mx[1] - mn[1]))
    mid = (mn + mx) / 2 if centre is None else np.array([np.dot(centre, r), np.dot(centre, u)])
    off = np.array([W, Hh]) / 2 - mid * scale
    LAST_VIEW.update(r=r, u=u, d=d, scale=scale, off=off, W=W, H=Hh)
    S = P.copy()
    S[..., 0] = P[..., 0] * scale + off[0]
    S[..., 1] = Hh - (P[..., 1] * scale + off[1])
    zbuf = np.full((Hh, W), -1e9)
    img = np.zeros((Hh, W, 3))
    img[:] = bg
    for i in np.argsort(-S[..., 2].mean(1)):
        (x0, y0, z0), (x1, y1, z1), (x2, y2, z2) = S[i]
        xmin, xmax = int(max(0, math.floor(min(x0, x1, x2)))), int(min(W - 1, math.ceil(max(x0, x1, x2))))
        ymin, ymax = int(max(0, math.floor(min(y0, y1, y2)))), int(min(Hh - 1, math.ceil(max(y0, y1, y2))))
        if xmax < xmin or ymax < ymin:
            continue
        den = (y1 - y2) * (x0 - x2) + (x2 - x1) * (y0 - y2)
        if abs(den) < 1e-9:
            continue
        X, Y = np.meshgrid(np.arange(xmin, xmax + 1) + 0.5, np.arange(ymin, ymax + 1) + 0.5)
        w0 = ((y1 - y2) * (X - x2) + (x2 - x1) * (Y - y2)) / den
        w1 = ((y2 - y0) * (X - x2) + (x0 - x2) * (Y - y2)) / den
        w2 = 1 - w0 - w1
        inside = (w0 >= -1e-6) & (w1 >= -1e-6) & (w2 >= -1e-6)
        if not inside.any():
            continue
        z = w0 * z0 + w1 * z1 + w2 * z2
        sub = zbuf[ymin:ymax + 1, xmin:xmax + 1]
        upd = inside & (z > sub)
        if upd.any():
            sub[upd] = z[upd]
            img[ymin:ymax + 1, xmin:xmax + 1][upd] = col[i] * shade[i]
    edge = np.zeros_like(zbuf, bool)
    for dy, dx in ((0, 1), (1, 0)):
        edge |= np.abs(zbuf - np.roll(np.roll(zbuf, dy, 0), dx, 1)) > 2.5
    img[edge] *= 0.35
    img = np.clip(img, 0, 255).astype(np.uint8)
    raw = b"".join(b"\x00" + img[y].tobytes() for y in range(Hh))

    def chunk(tag, data):
        return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)
    with open(path, "wb") as f:
        f.write(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", W, Hh, 8, 2, 0, 0, 0)) +
                chunk(b"IDAT", zlib.compress(raw, 9)) + chunk(b"IEND", b""))
    print("  image", os.path.relpath(path, ROOT))
    return W, Hh


ORANGE, DARK, GREY, BLUE, BLACK, GREEN = (255, 120, 20), (55, 60, 72), (200, 205, 214), (40, 110, 200), \
    (35, 35, 38), (30, 140, 80)
YELLOW, SILVER, WHITE = (250, 200, 40), (190, 195, 200), (240, 240, 240)
HW_COL = {"battery": (60, 120, 200), "buck": GREEN, "board": (28, 30, 36), "plugs": (90, 90, 96),
          "switch": BLACK, "lid_screws": GREY, "baseservo": BLACK}


@lru_cache(maxsize=None)
def board_detail():
    """micro:Driver + micro:bit in true colours (pictures): list of (Manifold, rgb)."""
    col = mb_hw.colours()
    return [(m, col[g]) for g, m in mb_hw.parts(BOARD_CX, BOARD_CY, Z_BRD, MB_ROT)]
PART_COL = {"turntable": ORANGE, "upper": DARK, "fore": ORANGE, "palm": DARK, "jawA": ORANGE, "jawB": ORANGE,
            "s2": BLACK, "s3": BLACK, "s4": BLACK, "s5": BLUE, "jawscrew": GREY}


def assembly_items(q=HOME, lid_on=True, arm=True, hw_skip=()):
    items = [(base(), DARK)]
    if lid_on:
        items.append((lid(), ORANGE))
    for g, m in hw_static():
        if g in hw_skip or g == "plugs" or (not lid_on and g in ("switch", "lid_screws", "baseservo")):
            continue
        if g == "board":
            items += board_detail()
            continue
        items.append((m, HW_COL.get(g, BLUE)))
    if arm and lid_on:
        for n, m in arm_parts(q).items():
            items.append((m, PART_COL.get(n, WHITE)))
    return items


def ground(items, size=(420, 360), cx=60.0, cy=0.0):
    return [(box(cx - size[0] / 2, cx + size[0] / 2, cy - size[1] / 2, cy + size[1] / 2, -2, 0), (215, 222, 230))] + items


def ik(x, y, z, pitch=-90.0, grip=50.0):
    """Gripper centre (TCP) at robot (x, y, z) with the hand at elevation `pitch` -> joint values, or None.
    Takes the sideways offset of the gripper plane into account."""
    yl = pt(T_palm(HOME), TCP_PALM)[1] - 0.0          # sideways offset of the TCP from the arm's centre plane
    dx, dy = x - YAW_X, y
    rr = math.hypot(dx, dy)
    if rr < abs(yl) + 1:
        return None
    yaw = math.degrees(math.atan2(dy, dx) - math.asin(yl / rr))
    r = math.sqrt(rr * rr - yl * yl)
    p = math.radians(pitch)
    tw = TCP_PALM[0]
    wr, wz = r - tw * math.cos(p), z - Z_SH - tw * math.sin(p)
    d = math.hypot(wr, wz)
    if d > L1 + L2 - 0.5 or d < abs(L1 - L2) + 5:
        return None
    a = math.degrees(math.atan2(wz, wr))
    b = math.degrees(math.acos((L1 * L1 + d * d - L2 * L2) / (2 * L1 * d)))
    g = math.degrees(math.acos((L1 * L1 + L2 * L2 - d * d) / (2 * L1 * L2)))
    phi = a + b                                        # elbow up
    af = phi - (180.0 - g)
    q = (yaw + 90.0, phi, af - phi + 180.0, pitch - af + 90.0, grip)
    return q


def pad_items(x=0.0, y=0.0, yaw=0.0):
    """Joystick pad, assembled, for pictures (tray, top plate, the two sticks)."""
    T = (rot_z(yaw), np.array([x, y, 0.0]))
    sticks = []
    for sx in (1, -1):
        cx = sx * JOY_DX
        sticks.append(box(cx - 8, cx + 8, -8, 8, PEDESTAL_H + 1.6, PEDESTAL_H + 12.1))
        sticks.append(cyl_z(cx, 0, PEDESTAL_H + 12.1, PEDESTAL_H + 14.6, 7.0))
        sticks.append(cyl_z(cx, 0, PEDESTAL_H + 14.6, PEDESTAL_H + 21.0, 2.0))
        sticks.append(cyl_z(cx, 0, PEDESTAL_H + 20.6, PEDESTAL_H + 28.6, 9.5))
    return [(apply(pad_tray(), T), DARK), (apply(pad_top(), T), ORANGE), (apply(union(sticks), T), BLACK)]


PICK = (140.0, -50.0)                         # demo: the cube is picked up here ...
PLACE = (140.0, 55.0)                         # ... and put down here


def main():
    os.makedirs(STL_DIR, exist_ok=True)
    os.makedirs(IMG_DIR, exist_ok=True)
    print("Parts (print orientation):")
    save_stl(base(), "01_base.stl")
    save_stl(on_bed(lid()), "02_lid.stl")
    save_stl(on_bed(turntable()), "03_turntable.stl")
    save_stl(flip_z(link()), "04_link_x2.stl")
    save_stl(on_bed(palm()), "05_palm.stl")
    save_stl(flip_z(jaw("A")), "06_jaw_A.stl")
    save_stl(flip_z(jaw("B")), "07_jaw_B.stl")
    save_stl(cube(), "08_cube.stl")
    print("TCP at home:", np.round(tcp(HOME), 1), " reach from the base axis:", L1 + L2 + TCP_PALM[0])
    print("Pictures:")
    pictures()


def pictures():
    cube_pick = [(cube().translate((PICK[0], PICK[1], 0)), YELLOW)]
    full = assembly_items()
    gnd = dict(size=(330, 290), cx=45.0)
    render(ground(full + cube_pick, **gnd), os.path.join(IMG_DIR, "arm_iso.png"), az=-35, el=24)
    render(full, os.path.join(IMG_DIR, "arm_front.png"), az=0, el=8)
    render(full, os.path.join(IMG_DIR, "arm_side.png"), az=-90, el=6)
    render(full, os.path.join(IMG_DIR, "arm_top.png"), az=-90, el=90)
    render(assembly_items(lid_on=False), os.path.join(IMG_DIR, "arm_inside.png"), az=-140, el=48)
    grip = ik(PICK[0], PICK[1], 19.0, -90.0, 40.0)
    render(ground(assembly_items(grip) + cube_pick, **gnd), os.path.join(IMG_DIR, "arm_pick.png"), az=-62, el=20)
    reach = (60.0, 30.0, 150.0, 120.0, 80.0)
    render(ground(assembly_items(reach), size=(330, 330), cx=60.0), os.path.join(IMG_DIR, "arm_reach.png"),
           az=-120, el=16)
    render(full, os.path.join(IMG_DIR, "arm_rear.png"), az=180, el=10)


if __name__ == "__main__":
    main()
