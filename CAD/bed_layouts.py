#!/usr/bin/env python3
"""NAFSAN ARM R1 - combined print beds for a 200 x 200 mm printer bed.

  BED 1  base (open side up) + 2 links + palm + jaw A + jaw B + demo cube      (the arm)
  BED 2  lid (flat side down)
  BED 3  turntable

Every part is in its print orientation (no supports needed). Parts are at least GAP mm apart
(measured on the real shapes' bounding boxes) and the whole layout stays inside 190 x 190 mm
(5 mm margin). Also writes each single part to STL/single_parts/ for reprints, smaller beds,
or to leave the demo cube out.

Run: python bed_layouts.py   ->  ../STL/*.stl and ../Images/bed_*.png
"""
import os
import shutil

import arm_generator as g

BED, MARGIN, GAP = 200.0, 5.0, 8.0
OUT = os.path.join(g.ROOT, "STL")
SINGLE = os.path.join(OUT, "single_parts")


def place(m, x0, y0):
    bb = m.bounding_box()
    return m.translate((x0 - bb[0], y0 - bb[1], -bb[2]))


def size(m):
    bb = m.bounding_box()
    return bb[3] - bb[0], bb[4] - bb[1], bb[5] - bb[2]


def check(name, parts):
    for i in range(len(parts)):
        for j in range(i + 1, len(parts)):
            (na, a), (nb, b) = parts[i], parts[j]
            a, b = a.bounding_box(), b.bounding_box()
            gap = max(b[0] - a[3], a[0] - b[3], b[1] - a[4], a[1] - b[4])
            assert gap >= GAP - 0.01, f"{name}: {na} and {nb} only {gap:.1f} mm apart"
    allb = g.union([p for _, p in parts]).bounding_box()
    w, d, h = allb[3] - allb[0], allb[4] - allb[1], allb[5] - allb[2]
    assert w <= BED - 2 * MARGIN and d <= BED - 2 * MARGIN, f"{name}: {w:.0f} x {d:.0f} mm is too big"
    assert abs(allb[2]) < 1e-6, f"{name}: not on the bed"
    print(f"  {name}: {len(parts)} parts, layout {w:.0f} x {d:.0f} x {h:.0f} mm, parts >= {GAP:.0f} mm apart  OK")
    return w, d, h


def centre(parts):
    bb = g.union([p for _, p in parts]).bounding_box()
    dx, dy = -(bb[0] + bb[3]) / 2, -(bb[1] + bb[4]) / 2
    return [(n, p.translate((dx, dy, 0))) for n, p in parts]


def render_bed(parts, colours, path):
    plate = g.box(-BED / 2, BED / 2, -BED / 2, BED / 2, -1.2, -0.2)
    g.render([(plate, (95, 130, 175))] + [(p, colours[n.split()[0]]) for n, p in parts], path,
             az=-35, el=50, W=1200, Hh=900)


def print_parts():
    """Each printed part in its print orientation, standing on z = 0 (same as arm_generator's STL files)."""
    return {"base": g.base(), "lid": g.on_bed(g.lid()), "turntable": g.on_bed(g.turntable()),
            "link": g.flip_z(g.link()), "palm": g.on_bed(g.palm()), "jawA": g.flip_z(g.jaw("A")),
            "jawB": g.flip_z(g.jaw("B")), "cube": g.cube()}


SINGLE_NAMES = (("base", "ARM_01_base_x1.stl"), ("lid", "ARM_02_lid_x1.stl"),
                ("turntable", "ARM_03_turntable_x1.stl"), ("link", "ARM_04_link_x2.stl"),
                ("palm", "ARM_05_palm_x1.stl"), ("jawA", "ARM_06_jaw_A_x1.stl"), ("jawB", "ARM_07_jaw_B_x1.stl"),
                ("cube", "ARM_08_demo_cube_x1_optional.stl"))


def main():
    os.makedirs(SINGLE, exist_ok=True)
    P = print_parts()
    print("Single parts:")
    for n, fn in SINGLE_NAMES:
        g.save_stl(P[n], fn, SINGLE)

    half = (BED - 2 * MARGIN) / 2
    # ---- BED 1: base at the top left, palm + cube beside it; below: 2 links and the 2 jaws
    bw, bd, _ = size(P["base"])
    lw, ld, _ = size(P["link"])
    jw, jd, _ = size(P["jawA"])
    palm_r = P["palm"].rotate((0, 0, 90))
    pw, pd, _ = size(palm_r)
    y0 = -(bd + 2 * ld + 2 * GAP) / 2
    yb = y0 + 2 * (ld + GAP)
    bed1 = [("link 1", place(P["link"], -half, y0)),
            ("link 2", place(P["link"], -half, y0 + ld + GAP)),
            ("jaw A", place(P["jawA"], -half + lw + GAP, y0)),
            ("jaw B", place(P["jawB"], -half + lw + GAP, y0 + ld + GAP)),
            ("base", place(P["base"], -half, yb)),
            ("palm", place(palm_r, -half + bw + GAP, yb)),
            ("cube", place(P["cube"], -half + bw + GAP, yb + pd + GAP))]
    # ---- BED 2: the lid.  BED 3: the turntable (together they do not fit 200 x 200 mm)
    bed2 = [("lid", place(P["lid"], -half, -half))]
    bed3 = [("turntable", place(P["turntable"], -half, -half))]

    colours = {"base": g.DARK, "lid": g.ORANGE, "turntable": g.ORANGE, "link": g.DARK, "palm": g.DARK,
               "jaw": g.ORANGE, "padtray": g.DARK, "padtop": g.ORANGE, "cube": g.YELLOW}
    print("Print beds:")
    for name, parts, stl, png in (
            ("BED 1", bed1, "NAFSAN_ARM_BED_1_base_2links_palm_jaws_cube.stl", "bed_1_layout.png"),
            ("BED 2", bed2, "NAFSAN_ARM_BED_2_lid.stl", "bed_2_layout.png"),
            ("BED 3", bed3, "NAFSAN_ARM_BED_3_turntable.stl", "bed_3_layout.png")):
        parts = centre(parts)
        check(name, parts)
        g.save_stl(g.union([p for _, p in parts]), stl, OUT)
        render_bed(parts, colours, os.path.join(g.IMG_DIR, png))
        shutil.copy2(os.path.join(g.IMG_DIR, png), os.path.join(OUT, "preview_" + png))
    iso = os.path.join(g.IMG_DIR, "arm_iso.png")
    if os.path.exists(iso):
        shutil.copy2(iso, os.path.join(OUT, "preview_finished_robot.png"))


if __name__ == "__main__":
    main()
