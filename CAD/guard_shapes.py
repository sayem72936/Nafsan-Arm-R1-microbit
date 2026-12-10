#!/usr/bin/env python3
"""
NAFSAN ARM R1 - shapes for the firmware's collision guard
=========================================================
The micro:bit program keeps the arm out of the table, the base box, the turntable and itself. It does this
with a few capsules (round-ended bars) drawn in the arm's own plane, one or two per moving part. This script
measures the 3D model and works out how big each capsule must be to wrap its part completely, then writes the
table into MakeCode/robot.ts (between the "guard shapes" marker lines).

Run after changing the parts:   python guard_shapes.py   then   python check_fit.py
"""
import math
import os
import re

import numpy as np

import arm_generator as A

INO = os.path.join(A.ROOT, "MakeCode", "robot.ts")
MARGIN = 0.3          # mm added to every radius and half width
REF = (90.0, 60.0, 120.0, 100.0, 50.0)     # any pose works: the groups are rigid in their own frames

# link: 0 upper arm, 1 forearm, 2 hand, 3 jaw A, 4 jaw B.  Segments in the link's (u, n) plane:
# u = along the link from its joint, n = across it (90 deg further round in the arm plane).
LINKS = [("upper arm", ["upper", "s2horn", "s3"], [((0, 0), (45, 0)), ((57, 0), (80, 0))]),
         ("forearm", ["fore", "s3horn", "s4"], [((0, 0), (45, 0)), ((57, 0), (80, 0))]),
         ("hand", ["palm", "s4horn", "s5", "jawscrew"], [((0, 0), (0, 0)), ((23, 1.5), (42, 1.5))]),
         ("jaw A", ["jawA", "s5horn"], [((0, 0), (24, -4.85)), ((24, -5.6), (43, -5.6))]),
         ("jaw B", ["jawB"], [((0, 0), (24, 4.85)), ((24, 5.6), (43, 5.6))])]


def surface_points(m, step=0.7, seed=1):
    """Mesh vertices + points spread over every triangle (so long flat faces are covered too)."""
    v, t = A.mesh_arrays(m)
    tri = v[t]
    area = 0.5 * np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1)
    n = np.maximum(0, np.ceil(area / (step * step)).astype(int))
    rng = np.random.default_rng(seed)
    idx = np.repeat(np.arange(len(t)), n)
    a, b = rng.random(len(idx)), rng.random(len(idx))
    flip = a + b > 1
    a[flip], b[flip] = 1 - a[flip], 1 - b[flip]
    T = tri[idx]
    pts = T[:, 0] + a[:, None] * (T[:, 1] - T[:, 0]) + b[:, None] * (T[:, 2] - T[:, 0])
    return np.concatenate([v, pts])


def link_frames(q):
    """(r, z) origin and in-plane angle (deg) of each link for joint values q."""
    yaw, phi, af, ap, jaw = A.angles(q)
    def ch(p):
        r, lat, z = to_plane(np.array([p], float), q)
        return np.array([r[0], z[0]])
    sh = np.array([0.0, A.Z_SH])
    e, w = ch(A.elbow_point(q)), ch(A.wrist_point(q))
    Rp, tp = A.T_palm(q)
    ja, jb = ch(A.pt((Rp, tp), (A.U5, A.V5, 0))), ch(A.pt((Rp, tp), (A.U5, -A.V5, 0)))
    return [(sh, phi), (e, af), (w, ap), (ja, ap + jaw), (jb, ap - jaw)]


def to_plane(P, q):
    """Robot points -> r (along the arm), lat (sideways), z."""
    yaw = math.radians(A.angles(q)[0])
    cy, sy = math.cos(yaw), math.sin(yaw)
    dx, dy = P[:, 0] - A.YAW_X, P[:, 1]
    return dx * cy + dy * sy, -dx * sy + dy * cy, P[:, 2]


def to_link(P, q, k):
    r, lat, z = to_plane(P, q)
    (o, a) = link_frames(q)[k]
    ca, sa = math.cos(math.radians(a)), math.sin(math.radians(a))
    u = (r - o[0]) * ca + (z - o[1]) * sa
    n = -(r - o[0]) * sa + (z - o[1]) * ca
    return u, n, lat


def seg_dist(u, n, a, b):
    a, b = np.asarray(a, float), np.asarray(b, float)
    d = b - a
    l2 = d @ d
    t = np.clip(((u - a[0]) * d[0] + (n - a[1]) * d[1]) / l2, 0, 1) if l2 > 0 else np.zeros(len(u))
    return np.hypot(a[0] + t * d[0] - u, a[1] + t * d[1] - n)


def fit():
    P = A.arm_parts(REF)
    caps = []
    for k, (name, parts, segs) in enumerate(LINKS):
        pts = np.concatenate([surface_points(P[n]) for n in parts])
        u, n, lat = to_link(pts, REF, k)
        D = np.stack([seg_dist(u, n, a, b) for a, b in segs], 1)
        own = D.argmin(1)
        for i, (a, b) in enumerate(segs):
            m = own == i
            rad = D[m, i].max() + MARGIN
            l0, l1 = lat[m].min(), lat[m].max()
            caps.append((k, a[0], a[1], b[0], b[1], round(rad, 1), round((l0 + l1) / 2, 1),
                         round((l1 - l0) / 2 + MARGIN, 1), name))
    return caps


def static_tower():
    """Turntable + tower + shoulder servo case above the turntable top, in the arm plane: r range, lateral range.
    (The servo's gear dome and spline stick out into the upper arm's horn, which is part of the arm itself.)"""
    q = A.HOME
    T = A.compose(A.T_turntable(0), A.T_S2_TT)
    pts = np.concatenate([surface_points(A.apply(A.turntable(), A.T_turntable(0))),
                          surface_points(A.apply(A.union([m for n, m in A.sg90() if n in ("case", "flange", "cable")]), T))])
    r, lat, z = to_plane(pts, q)
    up = z > A.TT_TOPZ + 0.5
    return r[up].min(), r[up].max(), lat[up].min(), lat[up].max(), z.max()


def c_table(caps):
    rows = []
    for k, u0, n0, u1, n1, rad, lat, lw, name in caps:
        rows.append(f"    [{k}, {u0:.1f}, {n0:.2f}, {u1:.1f}, {n1:.2f}, {rad:.1f}, {lat:.1f}, {lw:.1f}],   // {name}")
    return "\n".join(rows)


def main():
    caps = fit()
    r0, r1, l0, l1, zt = static_tower()
    print("guard shapes (link, u0, n0, u1, n1, radius, lat, half width):")
    print(c_table(caps))
    print(f"tower + shoulder servo above the turntable: r {r0:.1f}..{r1:.1f}, lat {l0:.1f}..{l1:.1f}, top {zt:.1f}")
    with open(INO, encoding="utf-8") as f:
        s = f.read()
    a = s.index("// --- guard shapes (CAD/guard_shapes.py) ---")
    b = s.index("// --- end guard shapes ---")
    body = ("// --- guard shapes (CAD/guard_shapes.py) ---\n"
            "// link, u0, n0, u1, n1, radius, lat, half width\n"
            "const CAPS = [\n" + c_table(caps) + "\n]\n"
            f"const TOWER_R = {max(-r0, r1) + 0.3:.1f}        // tower + shoulder servo\n"
            f"const TOWER_TOP = {zt + 0.3:.1f}\n"
            f"const TOWER_LAT0 = {l0 - 0.3:.1f}     // ... sideways\n"
            f"const TOWER_LAT1 = {l1 + 0.3:.1f}\n")
    s = s[:a] + body + s[b:]
    with open(INO, "w", encoding="utf-8") as f:
        f.write(s)
    print("written to", os.path.relpath(INO, A.ROOT))


if __name__ == "__main__":
    main()
