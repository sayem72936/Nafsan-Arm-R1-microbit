"""
NAFSAN ARM R1 - firmware mirror in Python
=========================================
Reads the numbers straight out of MakeCode/robot.ts (geometry, joint limits, the demo table) and
repeats what the micro:bit program does:
  * arm_shapes() / pose_safe()  - the sketch's collision guard (capsules in the arm plane)
  * smooth moves (startMove + tick) and the demo sequence, tick by tick (50 Hz)

Used by check_fit.py (is the guard really safe for the printed parts?) and animate.py (the video plays the
same motion the arm will make).
"""
import math
import os
import re

HERE = os.path.dirname(os.path.abspath(__file__))
INO = os.path.join(os.path.dirname(HERE), "MakeCode", "robot.ts")


def _read():
    with open(INO, encoding="utf-8") as f:
        return f.read()


SRC = _read()


def _const(name):
    m = re.search(r"\b" + name + r"\s*=\s*(-?[0-9.]+)", SRC)
    if not m:
        raise KeyError(name)
    return float(m.group(1))


def _array(name):
    m = re.search(r"\bconst " + name + r"\s*=\s*\[([^\]]*)\]", SRC)
    if not m:
        raise KeyError(name)
    return [float(v) for v in m.group(1).split(",")]


C = {n: _const(n) for n in ("L1", "L2", "Z_SH", "YAW_X", "U5", "V5", "GRIP_MAX", "BOX_X0", "BOX_X1", "BOX_Y",
                            "BOX_TOP", "TT_R", "TT_TOP", "TOWER_R", "TOWER_TOP", "TOWER_LAT0", "TOWER_LAT1", "CLEAR",
                            "TICK_MS")}
J_MIN, J_MAX, HOME = _array("J_MIN"), _array("J_MAX"), _array("HOME")
DIR = _array("DIR")


def _demo():
    body = re.search(r"const DEMO = \[(.*?)\n\]", SRC, re.S).group(1)
    steps = []
    for row in re.findall(r"\[([^\[\]]*)\]", body):
        v = [float(x) for x in row.split(",")]
        steps.append((v[:5], int(v[5])))
    return steps


DEMO = _demo()


def _caps():
    body = re.search(r"const CAPS = \[(.*?)\n\]", SRC, re.S).group(1)
    out = []
    for row in re.findall(r"\[([^\[\]]*)\]", body):
        v = [float(x) for x in row.split(",")]
        out.append((int(v[0]),) + tuple(v[1:]))
    return out


CAPS = _caps()          # (link, u0, n0, u1, n1, rad, lat, latW)


# ---------------------------------------------------------------- safety guard (same maths as the sketch)
def seg_box(ax, ay, bx, by, x0, x1, y0, y1):
    t0, t1 = 0.0, 1.0
    p = (ax - bx, bx - ax, ay - by, by - ay)
    d = (ax - x0, x1 - ax, ay - y0, y1 - ay)
    for pi, di in zip(p, d):
        if pi == 0:
            if di < 0:
                return False
            continue
        t = di / pi
        if pi < 0:
            if t > t1:
                return False
            t0 = max(t0, t)
        else:
            if t < t0:
                return False
            t1 = min(t1, t)
    return True


def pt_seg2(px, pz, ax, az, bx, bz):
    dx, dz = bx - ax, bz - az
    l2 = dx * dx + dz * dz
    t = min(1.0, max(0.0, ((px - ax) * dx + (pz - az) * dz) / l2)) if l2 > 0 else 0.0
    ex, ez = ax + t * dx - px, az + t * dz - pz
    return ex * ex + ez * ez


def seg_seg2(a, b):
    ux, uz, vx, vz = a[2] - a[0], a[3] - a[1], b[2] - b[0], b[3] - b[1]
    d1 = vx * (a[1] - b[1]) - vz * (a[0] - b[0])
    d2 = vx * (a[3] - b[1]) - vz * (a[2] - b[0])
    d3 = ux * (b[1] - a[1]) - uz * (b[0] - a[0])
    d4 = ux * (b[3] - a[1]) - uz * (b[2] - a[0])
    if d1 * d2 < 0 and d3 * d4 < 0:
        return 0.0
    return min(pt_seg2(a[0], a[1], *b[:4]), pt_seg2(a[2], a[3], *b[:4]),
               pt_seg2(b[0], b[1], *a[:4]), pt_seg2(b[2], b[3], *a[:4]))


def arm_shapes(q):
    """Capsules (r0, z0, r1, z1, rad, lat, latW, link) in the arm plane."""
    d = math.radians
    a = [d(q[1]), d(q[1] + q[2] - 180), d(q[1] + q[2] + q[3] - 270)]
    jaw = d(q[4] / 100.0 * C["GRIP_MAX"])
    a += [a[2] + jaw, a[2] - jaw]
    ca, sa = [math.cos(x) for x in a], [math.sin(x) for x in a]
    L1, L2, U5, V5 = C["L1"], C["L2"], C["U5"], C["V5"]
    ox, oz = [0.0] * 5, [0.0] * 5
    ox[0], oz[0] = 0.0, C["Z_SH"]
    ox[1], oz[1] = L1 * ca[0], C["Z_SH"] + L1 * sa[0]
    ox[2], oz[2] = ox[1] + L2 * ca[1], oz[1] + L2 * sa[1]
    ox[3], oz[3] = ox[2] + U5 * ca[2] - V5 * sa[2], oz[2] + U5 * sa[2] + V5 * ca[2]
    ox[4], oz[4] = ox[2] + U5 * ca[2] + V5 * sa[2], oz[2] + U5 * sa[2] - V5 * ca[2]
    out = []
    for (l, u0, n0, u1, n1, rad, lat, lw) in CAPS:
        out.append((ox[l] + u0 * ca[l] - n0 * sa[l], oz[l] + u0 * sa[l] + n0 * ca[l],
                    ox[l] + u1 * ca[l] - n1 * sa[l], oz[l] + u1 * sa[l] + n1 * ca[l], rad, lat, lw, l))
    return out


def pose_safe(q):
    for i in range(5):
        if q[i] < J_MIN[i] - 0.01 or q[i] > J_MAX[i] + 0.01:
            return False
    c = arm_shapes(q)
    yaw = math.radians(q[0] - 90)
    cy, sy = math.cos(yaw), math.sin(yaw)
    CL = C["CLEAR"]
    for (r0, z0, r1, z1, rad, lat, lw, l) in c:
        m = rad + CL
        zlo = min(z0, z1)
        if zlo - rad < CL:
            return False
        if zlo < C["TT_TOP"] + m and seg_box(r0, z0, r1, z1, -C["TT_R"] - m, C["TT_R"] + m, -1, C["TT_TOP"] + m):
            return False
        if zlo < C["TOWER_TOP"] + m and lat + lw > C["TOWER_LAT0"] - CL and lat - lw < C["TOWER_LAT1"] + CL and \
                seg_box(r0, z0, r1, z1, -C["TOWER_R"] - m, C["TOWER_R"] + m, -1, C["TOWER_TOP"] + m):
            return False
        zl = C["BOX_TOP"] + m
        if zlo < zl:
            t0, t1 = 0.0, 1.0
            if z0 > zl:
                t0 = (zl - z0) / (z1 - z0)
            if z1 > zl:
                t1 = (zl - z0) / (z1 - z0)
            ra, rb = r0 + t0 * (r1 - r0), r0 + t1 * (r1 - r0)
            mb = rad + lw + CL
            if seg_box(C["YAW_X"] + ra * cy - lat * sy, ra * sy + lat * cy, C["YAW_X"] + rb * cy - lat * sy,
                       rb * sy + lat * cy, C["BOX_X0"] - mb, C["BOX_X1"] + mb, -C["BOX_Y"] - mb, C["BOX_Y"] + mb):
                return False
    for ci in c:
        if ci[7] < 2:
            continue
        for cj in c:
            if cj[7] > 1 or (cj[7] == 1 and ci[7] == 2):
                continue
            if abs(ci[5] - cj[5]) >= ci[6] + cj[6] + CL:
                continue
            dd = ci[4] + cj[4] + CL
            if seg_seg2(ci, cj) < dd * dd:
                return False
    return True


# ---------------------------------------------------------------- motion (startMove + tick)
def vmax(speed=5):
    return 0.4 + 0.3 * speed


def smooth(s):
    return s * s * (3 - 2 * s)


def smooth_move(cur, goal, speed=5):
    """Ticks of one synchronised smooth move (excluding the start pose)."""
    goal = [min(J_MAX[i], max(J_MIN[i], goal[i])) for i in range(5)]
    big = max(abs(goal[i] - cur[i]) * (0.4 if i == 4 else 1.0) for i in range(5))
    n = int(big / vmax(speed) * 1.5) + 1
    return [[cur[i] + (goal[i] - cur[i]) * smooth(k / n) for i in range(5)] for k in range(1, n + 1)]


def demo_ticks(speed=5, start=None, loops=1):
    """Joint values every tick (20 ms) for the demo, pauses included. Returns (frames, step index per frame)."""
    cur = list(start or HOME)
    out, idx = [], []
    tick = int(C["TICK_MS"])
    for _ in range(loops):
        for k, (q, pause) in enumerate(DEMO):
            mv = smooth_move(cur, q, speed)
            out += mv
            idx += [k] * len(mv)
            cur = list(mv[-1])
            hold = pause // tick + 1                  # holdTill = now + pause; next step on the tick after
            out += [list(cur)] * hold
            idx += [k] * hold
    return out, idx


if __name__ == "__main__":
    print("constants:", C)
    print("J_MIN", J_MIN, "J_MAX", J_MAX, "HOME", HOME, "DIR", DIR)
    for q, p in DEMO:
        print(q, p, "safe" if pose_safe(q) else "NOT SAFE")
    fr, _ = demo_ticks()
    bad = sum(1 for q in fr if not pose_safe(q))
    print(f"demo: {len(fr)} ticks = {len(fr) * C['TICK_MS'] / 1000:.1f} s, unsafe ticks: {bad}")
