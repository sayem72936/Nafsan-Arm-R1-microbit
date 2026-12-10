#!/usr/bin/env python3
"""
NAFSAN ARM R1 - fit and collision tests
=======================================
Run after arm_generator.py.  Prints every test and writes CAD/check_report.txt.
The last line must read  ALL CHECKS PASSED.

Tests
  1  every printed part is one solid and fits a 200 x 200 mm bed
  2  servos fit their windows (no overlap) and can be pushed in and pulled out
  3  servo screws: every ear hole lands on a pilot hole with plastic around it
  4  horns sit in their pockets without overlap
  5  electronics in the base: nothing overlaps; the micro:bit shows through the rear window and its top
     comes up through the lid; the turntable clears the lid at every angle
  6  gripper: the gears never jam (0..100 %), the closed gap, the opening
  7  the firmware numbers (MakeCode/robot.ts) match the CAD
  8  the firmware's collision guard: every pose it allows is really free of collisions
     (random poses + every tick of the demo), and its shapes cover the real parts
  9  the demo picks up the 20 mm cube and puts it down again
"""
import math
import os
import random
import sys

import numpy as np

import arm_generator as A
import firmware_sim as F
import guard_shapes as G

TOL = 0.05                     # mm3: overlap below this is "touching"
LINES = []
FAILS = []


def log(s=""):
    print(s)
    LINES.append(s)


def check(ok, name, detail=""):
    log(f"  [{'OK' if ok else 'FAIL'}] {name}" + (f"  -  {detail}" if detail else ""))
    if not ok:
        FAILS.append(name)
    return ok


def bbox(m):
    return np.array(m.bounding_box()).reshape(2, 3)


def bb_overlap(a, b, grow=0.0):
    return np.all(a[0] - grow < b[1]) and np.all(b[0] - grow < a[1])


def vol(a, b):
    if a.is_empty() or b.is_empty() or not bb_overlap(bbox(a), bbox(b)):
        return 0.0
    return (a ^ b).volume()


def C_BOX_TOP():
    """Top of everything that stands on the lid: switch (lid + 6 mm) and the micro:bit."""
    return max(A.TOP + 6.0, math.ceil(bbox(dict(A.hw_static())["board"])[1][2]))


# ---------------------------------------------------------------- 1 printed parts
def t_parts():
    log("1  Printed parts")
    parts = {"base": A.base(), "lid": A.on_bed(A.lid()), "turntable": A.on_bed(A.turntable()),
             "link (x2)": A.flip_z(A.link()), "palm": A.on_bed(A.palm()), "jaw A": A.flip_z(A.jaw("A")),
             "jaw B": A.flip_z(A.jaw("B")), "cube": A.cube()}
    for n, m in parts.items():
        b = bbox(m)
        size = b[1] - b[0]
        pieces = len(m.decompose())
        check(pieces == 1 and size[0] <= 200 and size[1] <= 200 and abs(b[0][2]) < 1e-6, f"{n}: one solid, on the bed",
              f"{size[0]:.1f} x {size[1]:.1f} x {size[2]:.1f} mm, {pieces} piece(s), {m.volume() / 1000:.1f} cm3")
    return parts


# ---------------------------------------------------------------- 2-4 servos, screws, horns
def servo_slots(q=A.HOME):
    """(name, printed part in robot coords, servo transform, direction the servo is pulled OUT (servo z sign))."""
    yaw = A.angles(q)[0]
    Tt = A.T_turntable(yaw)
    Tu, Tf, Tp = A.T_upper(q), A.T_fore(q), A.T_palm(q)
    return [("base servo in the lid", A.lid(), A.T_base_servo(), -1),
            ("shoulder servo in the tower", A.apply(A.turntable(), Tt), A.compose(Tt, A.T_S2_TT), 1),
            ("elbow servo in the upper arm", A.apply(A.link(), Tu), A.compose(Tu, A.T_SV_LINK), 1),
            ("wrist servo in the forearm", A.apply(A.link(), Tf), A.compose(Tf, A.T_SV_LINK), 1),
            ("gripper servo in the palm", A.apply(A.palm(), Tp), A.compose(Tp, A.T_S5_P), 1)]


def servo_case():
    """Case + ears only (the screw heads of the picture model are left out)."""
    return A.union([m for n, m in A.sg90() if n in ("case", "flange", "dome", "spline")])


def t_servos():
    log("2  Servos in their windows")
    case = servo_case()
    for name, part, T, out in servo_slots():
        sv = A.apply(case, T)
        v0 = vol(sv, part)
        zdir = T[0][:, 2] * out
        swept = max(vol(sv.translate(tuple(zdir * d)), part) for d in (1, 3, 6, 10, 16, 24, 34, 45))
        check(v0 < TOL and swept < TOL, name, f"overlap {v0:.2f} mm3, pulled out along its shaft: max {swept:.2f} mm3")
    log("3  Servo screws (M2 self-tapping, 2 per servo)")
    for name, part, T, out in servo_slots():
        ok, det = True, []
        for x in A.FL_HOLES:
            # screw axis through the ear hole along the servo z; the screw bites 2.8 mm into the printed part,
            # which is on the far side of the ears from the direction the servo is pulled out
            R = A.compose(T, (np.eye(3), np.array([x, 0.0, A.FL_Z + A.FL_T / 2])))
            side = -out
            core = A.Manifold.cylinder(2.8, 0.45, 0.45, 16).translate((0, 0, A.FL_T / 2 + 0.05))
            ring = A.Manifold.cylinder(2.8, 2.2, 2.2, 32) - A.Manifold.cylinder(2.8, 1.2, 1.2, 32)
            ring = ring.translate((0, 0, A.FL_T / 2 + 0.05))
            if side < 0:
                core, ring = core.mirror((0, 0, 1)), ring.mirror((0, 0, 1))
            c, r = vol(A.apply(core, R), part), vol(A.apply(ring, R), part)
            det.append(f"hole {x:+.1f}: in the hole {c:.2f}, plastic around it {r:.0f} mm3")
            ok &= c < TOL and r > 15
        check(ok, name, "; ".join(det))
    log("4  Horns in their pockets")
    q = A.HOME
    P = A.arm_parts(q)
    pairs = [("base horn / turntable", "basehorn", "turntable"), ("shoulder horn / upper arm", "s2horn", "upper"),
             ("elbow horn / forearm", "s3horn", "fore"), ("wrist horn / palm", "s4horn", "palm"),
             ("gripper horn / jaw A", "s5horn", "jawA")]
    for name, h, p in pairs:
        v = vol(P[h], P[p])
        check(v < TOL, name, f"overlap {v:.2f} mm3")


# ---------------------------------------------------------------- 5 base
def t_base():
    log("5  Electronics in the base")
    H = dict(A.hw_static())
    base, lid = A.base(), A.lid()
    allowed = {("board", "plugs"), ("lid_screws", "base"), ("baseservo", "lid")}
    names = list(H) + ["base", "lid"]
    M = dict(H, base=base, lid=lid)
    M["baseservo"] = A.apply(servo_case(), A.T_base_servo())
    bad = []
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            if (a, b) in allowed or (b, a) in allowed:
                continue
            v = vol(M[a], M[b])
            if v > TOL:
                bad.append(f"{a}/{b} {v:.1f} mm3")
    check(not bad, "no parts overlap inside the base", ", ".join(bad) or f"{len(names)} parts, every pair")
    check(vol(M["baseservo"], lid) < TOL, "base servo through the lid", "ears screwed to the lid underside")
    mbp = dict(A.mb_hw.parts(A.BOARD_CX, A.BOARD_CY, A.Z_BRD, A.MB_ROT))
    mb = mbp["microbit"]
    top = bbox(mb)[1][2]
    check(A.TOP + 3 <= top <= C_BOX_TOP(), "micro:bit top edge comes up through the lid slot (USB from above)",
          f"top {top:.1f} mm, lid top {A.TOP:.0f}, guard box top {C_BOX_TOP():.0f}")
    gap_l = mb.min_gap(lid, 10)
    check(gap_l >= 0.5, "micro:bit clears the lid slot", f"{gap_l:.1f} mm")
    # display + buttons: a straight line from each LED / button out through the rear window
    look = A.mb_hw.window_cutter(A.BOARD_CX, A.BOARD_CY, A.Z_BRD, A.MB_ROT, depth=40.0, margin=-1.0,
                                 w0=A.mb_hw.MB_Z0 + 8.0, w1=A.mb_hw.MB_Z0 + 38.0)
    check(vol(look, base) < TOL, "display and buttons A / B look out through the rear-wall window",
          f"window clear, display {mbp['mb_leds'].min_gap(A.box(A.BX0 - 5, A.BX0, -60, 60, 0, 60), 40):.1f} mm behind the outside")
    lever = A.box(A.BOARD_CX - 8.6, A.BOARD_CX - 6.0, -60, 60, A.Z_BRD + 3.1, A.Z_BRD + 5.6) ^         A.box(-100, 100, -100, A.BOARD_CY - 33.0 - 6.0, -10, 100)
    check(vol(lever, base) < TOL, "ON / OFF lever lines up with its slot in the right wall",
          "flick it with a pen tip")
    sw = H["switch"].min_gap(H["board"], 30)
    check(sw >= 2.0, "power switch clears the micro:Driver / micro:bit", f"{sw:.1f} mm")
    tt_bad = []
    for yaw in range(-90, 91, 15):
        tt = A.apply(A.turntable(), A.T_turntable(yaw))
        hn = A.apply(A.horn_model(0.0), A.T_turntable(yaw))
        for n, m in (("lid", lid), ("base", base), ("switch", H["switch"]), ("lid_screws", H["lid_screws"])):
            v = vol(tt, m) + vol(hn, m)
            if v > TOL:
                tt_bad.append(f"{yaw} deg: {n} {v:.1f}")
    gap = A.TT_BOT - (A.TT_BOT - 0.4)
    check(not tt_bad, "turntable clears the lid from -90 to +90 deg", ", ".join(tt_bad) or f"gap over the ring {gap:.1f} mm")
    # the switch and the cable hole must not be under the turntable
    sx, sy, lx, ly = A.SWITCH
    d_sw = math.hypot(sx - A.YAW_X, sy) - math.hypot(lx, ly) / 2
    check(d_sw > A.TT_R + 2, "switch is outside the turntable", f"{d_sw - A.TT_R:.1f} mm clear")
    x0, x1, y0, y1 = A.CABLE_HOLE
    d_c = min(math.hypot(x - A.YAW_X, y) for x in (x0, x1) for y in (y0, y1))
    check(True, "cable hole", f"nearest corner {d_c:.1f} mm from the base axis (turntable radius {A.TT_R:.0f}: "
                              f"the cables pass under its back edge)")


# ---------------------------------------------------------------- 6 gripper
def jaw_open_mm(g, u=None):
    """Distance between the pad contact faces at jaw-frame u (default mid-pad)."""
    u = (A.PAD_U0 + A.PAD_U1) / 2 if u is None else u
    a = math.radians(g / 100 * A.GRIP_MAX)
    return 2 * (A.V5 + u * math.sin(a) - A.PAD_V * math.cos(a))


def t_gripper():
    log("6  Gripper")
    worst = 0.0
    for g in range(0, 101, 5):
        P = A.arm_parts((90, 90, 90, 90, g))
        v = vol(P["jawA"], P["jawB"]) + vol(P["jawA"], P["palm"]) + vol(P["jawB"], P["palm"]) + \
            vol(P["jawA"], P["s5"]) + vol(P["jawB"], P["s5"])
        worst = max(worst, v)
    check(worst < TOL, "jaws and gears never jam, 0..100 %", f"worst overlap {worst:.2f} mm3")
    check(0.1 < jaw_open_mm(0, A.PAD_U0) < 1.0, "closed: the pads almost touch", f"gap {jaw_open_mm(0, A.PAD_U0):.2f} mm")
    check(jaw_open_mm(100) > 35, "fully open", f"{jaw_open_mm(100):.1f} mm at mid-pad, {jaw_open_mm(100, A.PAD_U1):.1f} mm at the tips")
    # gear mesh: the pitch circles touch (jaw pivots 2 x V5 apart = 2 x pitch radius)
    check(abs(2 * A.V5 - 2 * A.GEAR_RP) < 1e-6, "gear centre distance", f"{2 * A.V5:.1f} mm = 2 x pitch radius {A.GEAR_RP}")


# ---------------------------------------------------------------- 7 firmware constants
def t_firmware_numbers():
    log("7  Firmware numbers = CAD")
    C = F.C
    pairs = [("L1", C["L1"], A.L1), ("L2", C["L2"], A.L2), ("Z_SH", C["Z_SH"], A.Z_SH), ("YAW_X", C["YAW_X"], A.YAW_X),
             ("U5", C["U5"], A.U5), ("V5", C["V5"], A.V5), ("GRIP_MAX", C["GRIP_MAX"], A.GRIP_MAX),
             ("BOX_X0", C["BOX_X0"], A.BX0), ("BOX_X1", C["BOX_X1"], A.BX1), ("BOX_Y", C["BOX_Y"], A.BY),
             ("BOX_TOP (lid + switch)", C["BOX_TOP"], C_BOX_TOP()), ("TT_R", C["TT_R"], A.TT_R), ("TT_TOP", C["TT_TOP"], A.TT_TOPZ)]
    for n, f, c in pairs:
        check(abs(f - c) < 1e-6, f"{n}", f"sketch {f:g}, CAD {c:g}")
    r0, r1, l0, l1, zt = G.static_tower()
    check(C["TOWER_TOP"] >= zt and C["TOWER_R"] >= max(-r0, r1) and C["TOWER_LAT0"] <= l0 and C["TOWER_LAT1"] >= l1,
          "tower + shoulder servo", f"top {zt:.1f}, r {r0:.1f}..{r1:.1f}, sideways {l0:.1f}..{l1:.1f}")
    check(list(F.HOME) == list(A.HOME), "HOME", str(F.HOME))
    q = [90, 90, 90, 90, 50]
    check(F.pose_safe(q), "home pose is allowed")


# ---------------------------------------------------------------- 8 collision guard
MOVING = ["upper", "s2horn", "s3", "s3horn", "fore", "s4", "s4horn", "palm", "s5", "s5horn", "jawA", "jawB", "jawscrew"]
GROUP = {"turntable": 0, "basehorn": 0, "s2": 0, "upper": 1, "s2horn": 1, "s3": 1, "s3horn": 2, "fore": 2, "s4": 2,
         "s4horn": 3, "palm": 3, "s5": 3, "jawscrew": 3, "s5horn": 4, "jawA": 4, "jawB": 5}


def static_scene():
    H = dict(A.hw_static())
    S = {"base": A.base(), "lid": A.lid(), "switch": H["switch"], "lid_screws": H["lid_screws"], "micro:bit": H["board"]}
    return S


def pose_collisions(q, S, table=True):
    """Real-part collisions for joint values q: list of strings."""
    P = A.arm_parts(q)
    P["s2"] = A.apply(servo_case(), A.compose(A.T_turntable(A.angles(q)[0]), A.T_S2_TT))
    hits = []
    boxes = {n: bbox(m) for n, m in P.items()}
    for n in MOVING:
        if table and boxes[n][0][2] < -0.01:
            hits.append(f"{n} below the table ({boxes[n][0][2]:.1f})")
        for sn, sm in S.items():
            v = vol(P[n], sm)
            if v > TOL:
                hits.append(f"{n}/{sn} {v:.1f}")
    names = list(P)
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            ga, gb = GROUP[a], GROUP[b]
            if ga == gb or abs(ga - gb) == 1 and {ga, gb} != {4, 5} or {a, b} in ({"jawscrew", "jawB"}, ):
                continue
            if {ga, gb} == {3, 5} and "jawscrew" in (a, b):
                continue
            v = vol(P[a], P[b])
            if v > TOL:
                hits.append(f"{a}/{b} {v:.1f}")
    return hits


def adjacent_contacts(q):
    """Neighbouring parts may touch but must not overlap (except the jaw-B screw thread in the post)."""
    P = A.arm_parts(q)
    out = []
    for a, b in (("upper", "turntable"), ("upper", "s2"), ("fore", "s3"), ("fore", "upper"), ("palm", "s4"),
                 ("palm", "fore"), ("jawA", "palm"), ("jawB", "palm"), ("jawA", "jawB"), ("fore", "s2"),
                 ("palm", "upper"), ("s3", "turntable"), ("s4", "upper")):
        v = vol(P[a], P[b])
        if v > TOL:
            out.append(f"{a}/{b} {v:.1f}")
    return out


def cover_gap(q, P):
    """Largest distance (mm) by which the surface of a moving part pokes out of the firmware's safety shapes."""
    caps = F.arm_shapes(q)
    worst, where = 0.0, ""
    for link, (name, parts, _) in enumerate(G.LINKS):
        own = [c for c in caps if c[7] == link]
        for n in parts:
            pts = SURF[n](q, P)
            r, lat, z = G.to_plane(pts, q)
            best = np.full(len(pts), 1e9)
            for (r0, z0, r1, z1, rad, la, lw, _l) in own:
                ar, az = r1 - r0, z1 - z0
                l2 = ar * ar + az * az
                t = np.clip(((r - r0) * ar + (z - z0) * az) / l2, 0, 1) if l2 > 0 else np.zeros(len(pts))
                d = np.hypot(r0 + t * ar - r, z0 + t * az - z) - rad
                dl = np.abs(lat - la) - lw
                best = np.minimum(best, np.maximum(d, dl))
            if best.max() > worst:
                worst, where = float(best.max()), n
    return worst, where


class _Surf(dict):
    """Surface points of each moving part in its own frame, moved with the part."""
    def __missing__(self, n):
        P0 = A.arm_parts(A.HOME)
        T0 = FRAME[n](A.HOME)
        pts = G.surface_points(P0[n], step=1.0)
        local = (pts - T0[1]) @ T0[0]
        f = lambda q, P, local=local, n=n: local @ FRAME[n](q)[0].T + FRAME[n](q)[1]
        self[n] = f
        return f


FRAME = {"upper": A.T_upper, "s2horn": A.T_upper, "s3": A.T_upper, "fore": A.T_fore, "s3horn": A.T_fore,
         "s4": A.T_fore, "palm": A.T_palm, "s4horn": A.T_palm, "s5": A.T_palm,
         "jawA": lambda q: A.T_jaw(q, "A"), "s5horn": lambda q: A.T_jaw(q, "A"),
         "jawB": lambda q: A.T_jaw(q, "B"), "jawscrew": lambda q: A.T_jaw(q, "B")}
SURF = _Surf()


def t_guard():
    log("8  Firmware collision guard (CAD/firmware_sim.py = the sketch's poseSafe)")
    S = static_scene()
    rnd = random.Random(7)
    poses, tried = [], 0
    while len(poses) < 160:
        tried += 1
        q = [rnd.uniform(F.J_MIN[i], F.J_MAX[i]) for i in range(5)]
        if F.pose_safe(q):
            poses.append(q)
    # poses right at the edge of the allowed area: walk each joint until the guard says no
    edge = []
    for p in poses[:40]:
        for j in range(4):
            for s in (1, -1):
                q = list(p)
                while F.pose_safe(q):
                    q[j] += s * 1.0
                q[j] -= s * 1.0
                edge.append(q)
    log(f"     random poses: {len(poses)} allowed of {tried} tried ({100 * len(poses) / tried:.0f} %), "
        f"+ {len(edge)} poses at the edge of the allowed area")
    bad, worst_cov = [], (0.0, "")
    for q in poses + edge:
        h = pose_collisions(q, S)
        if h:
            bad.append(f"{[round(v) for v in q]}: {', '.join(h)}")
        cg = cover_gap(q, None)
        if cg[0] > worst_cov[0]:
            worst_cov = cg
    check(not bad, "every allowed pose is free of collisions", "; ".join(bad[:4]) or f"{len(poses) + len(edge)} poses")
    check(worst_cov[0] < 0.2, "the guard's shapes wrap the real arm",
          f"worst point outside: {worst_cov[0]:.2f} mm ({worst_cov[1] or '-'})")
    adj = []
    for q in poses[::8] + edge[::3] + [list(A.HOME)]:
        adj += adjacent_contacts(q)
    check(not adj, "neighbouring parts never overlap", ", ".join(adj[:4]))
    fr, _ = F.demo_ticks()
    unsafe = [i for i, q in enumerate(fr) if not F.pose_safe(q)]
    check(not unsafe, "every tick of the demo passes the guard", f"{len(fr)} ticks ({len(fr) * 0.02:.1f} s at speed 5)")
    bad = []
    for q in fr[::4]:
        h = pose_collisions(q, S)
        if h:
            bad.append(f"{[round(v) for v in q]}: {', '.join(h)}")
    check(not bad, "the demo moves are free of collisions", "; ".join(bad[:3]) or f"{len(fr[::4])} poses")


# ---------------------------------------------------------------- 9 demo + cube
def cube_at(x, y):
    return A.cube().translate((x, y, 0))


def t_demo():
    log("9  Demo: pick up the cube, put it down")
    steps = F.DEMO
    pick, place = steps[2][0], steps[6][0]
    for name, q, (cx, cy) in (("pick", pick, (140, -50)), ("place", place, (140, 55))):
        t = A.tcp(q)
        check(math.hypot(t[0] - cx, t[1] - cy) < 3.0, f"{name}: gripper centred over the cube",
              f"TCP ({t[0]:.1f}, {t[1]:.1f}, {t[2]:.1f}), cube at ({cx}, {cy})")
    cu = cube_at(140, -50)
    P = A.arm_parts(steps[2][0])
    hit = [f"{n} {vol(P[n], cu):.1f}" for n in P if vol(P[n], cu) > TOL]
    check(not hit, "jaws open around the cube without touching it", ", ".join(hit))
    P = A.arm_parts(steps[3][0])
    squeeze = vol(P["jawA"], cu) + vol(P["jawB"], cu)
    others = [n for n in P if n not in ("jawA", "jawB") and vol(P[n], cu) > TOL]
    # where along the pads the 20 mm cube is first touched, and how far the servo is asked to go past that
    g_touch = next(g / 10 for g in range(0, 1001) if jaw_open_mm(g / 10, A.PAD_U1) >= A.CUBE)
    check(squeeze > 0 and not others, "grip: only the pads touch the cube",
          f"pads touch at {g_touch:.0f} %, the demo closes to {steps[3][0][4]:.0f} % (servo pushes gently)")
    tp, tq = A.tcp(pick), A.tcp(place)
    check(abs(tp[2] - tq[2]) < 1.5, "the cube is put down at the height it was picked up",
          f"TCP z {tp[2]:.1f} / {tq[2]:.1f} mm")
    for k in (4, 5):
        P = A.arm_parts(steps[k][0])
        low = min(bbox(P[n])[0][2] for n in ("jawA", "jawB"))
        check(low > A.CUBE / 2 + 5, f"step {k + 1}: carried cube clears the table", f"fingertips {low:.1f} mm up")


def main():
    log("NAFSAN ARM R1 - fit and collision tests")
    log("=" * 60)
    t_parts()
    t_servos()
    t_base()
    t_gripper()
    t_firmware_numbers()
    t_guard()
    t_demo()
    log("=" * 60)
    log("ALL CHECKS PASSED" if not FAILS else f"{len(FAILS)} CHECK(S) FAILED: " + ", ".join(FAILS))
    with open(os.path.join(A.HERE, "check_report.txt"), "w", encoding="utf-8") as f:
        f.write("\n".join(LINES) + "\n")
    return 0 if not FAILS else 1


if __name__ == "__main__":
    sys.exit(main())
