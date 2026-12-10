#!/usr/bin/env python3
"""NAFSAN ARM R1 - step-by-step assembly pictures with labels (callouts) for the build guide.

Run: python assembly_guide.py   ->  ../Images/guide/*.png   (takes a few minutes)
     ONLY=guide_03 python assembly_guide.py   renders just the pictures whose name contains guide_03
"""
import os
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import arm_generator as g         # noqa: E402

OUT = os.path.join(g.IMG_DIR, "guide")
BG = (244, 246, 250)
INK = (38, 50, 56)
ACCENT = (230, 81, 0)
FONT_B = r"C:\Windows\Fonts\segoeuib.ttf"
FONT_R = r"C:\Windows\Fonts\segoeui.ttf"
SS = 2                      # supersampling


def font(path, size):
    try:
        return ImageFont.truetype(path, size)
    except OSError:
        return ImageFont.load_default()


F_TITLE, F_LAB, F_SUB = font(FONT_B, 30), font(FONT_B, 19), font(FONT_R, 16)


def shot(items, name, title, labels, az=-35, el=28, W=1100, H=820, margin=300):
    """Render items, then add a title and labels in the side margins with leader lines.
    labels: list of (text, xyz) or (text, xyz, 'L'/'R'). Text: 'Bold line|smaller line|...'."""
    only = os.environ.get("ONLY")
    if only and not any(k in name for k in only.split(",")):
        return
    tmp = os.path.join(OUT, "_tmp.png")
    g.render(items, tmp, az=az, el=el, W=W * SS, Hh=H * SS, bg=BG)
    img = Image.open(tmp).convert("RGB").resize((W, H), Image.LANCZOS)
    os.remove(tmp)
    top = 70
    canvas = Image.new("RGB", (W + 2 * margin, H + top + 20), BG)
    canvas.paste(img, (margin, top))
    d = ImageDraw.Draw(canvas)
    d.rectangle([0, 0, canvas.width, 8], fill=ACCENT)
    d.text((28, 22), title, font=F_TITLE, fill=INK)

    anchors = []
    for lab in labels:
        text, p = lab[0], lab[1]
        ax, ay = g.project([p])[0] / SS
        ax, ay = ax + margin, ay + top
        side = lab[2] if len(lab) > 2 else ("L" if ax < margin + W / 2 else "R")
        lines = text.split("|")
        hgt = 24 + 20 * (len(lines) - 1)
        anchors.append(dict(ax=ax, ay=ay, side=side, lines=lines, h=hgt))
    for side in "LR":
        grp = sorted([a for a in anchors if a["side"] == side], key=lambda a: a["ay"])
        y = top + 10
        for a in grp:                                   # push down so labels don't overlap
            a["ly"] = max(a["ay"] - a["h"] / 2, y)
            y = a["ly"] + a["h"] + 12
        ymax = canvas.height - 10
        for a in reversed(grp):                         # pull back up if we ran off the bottom
            if a["ly"] + a["h"] > ymax:
                a["ly"] = ymax - a["h"]
            ymax = a["ly"] - 12
    for a in anchors:
        left = a["side"] == "L"
        tx = margin - 22 if left else margin + W + 22
        ly_mid = a["ly"] + 12
        ex = margin - 12 if left else margin + W + 12
        d.line([(a["ax"], a["ay"]), (ex, ly_mid)], fill=ACCENT, width=2)
        d.line([(ex, ly_mid), (tx + (6 if left else -6), ly_mid)], fill=ACCENT, width=2)
        d.ellipse([a["ax"] - 5, a["ay"] - 5, a["ax"] + 5, a["ay"] + 5], fill=ACCENT, outline=(255, 255, 255), width=2)
        y = a["ly"]
        for i, ln in enumerate(a["lines"]):
            f = F_LAB if i == 0 else F_SUB
            w = d.textlength(ln, font=f)
            d.text((tx - w if left else tx, y), ln, font=f, fill=INK if i == 0 else (84, 110, 122))
            y += 24 if i == 0 else 20
    path = os.path.join(OUT, name)
    canvas.save(path, optimize=True)
    print("  picture", name)


# ------------------------------------------------------------------ building blocks
HW = dict(g.hw_static())
Q = g.HOME                               # home = calibration pose: arm straight up, forearm and hand level
HORN_W = (240, 240, 240)


def mv(m, d):
    return m.translate(tuple(float(v) for v in d))


def shift(items, d):
    return [(mv(m, d), c) for m, c in items]


def add(p, d):
    return tuple(np.asarray(p, float) + np.asarray(d, float))


def hwc(*names):
    out = []
    for n in names:
        if n == "board":
            out += g.board_detail()
        else:
            out.append((HW[n], g.HW_COL.get(n, g.BLUE)))
    return out


def axis(T):
    """World direction of a servo's shaft (its +z)."""
    return np.asarray(T[0], float)[:, 2]


AP = g.arm_parts(Q)
T_S1 = g.T_base_servo()
T_S2 = g.compose(g.T_turntable(0.0), g.T_S2_TT)
T_S3 = g.compose(g.T_upper(Q), g.T_SV_LINK)
T_S4 = g.compose(g.T_fore(Q), g.T_SV_LINK)
T_S5 = g.compose(g.T_palm(Q), g.T_S5_P)


def parts(*names, d=(0, 0, 0)):
    return [(mv(AP[n], d), g.PART_COL.get(n, HORN_W)) for n in names]


def base_open():
    return [(g.base(), g.DARK)] + hwc("battery", "buck", "board")


def base_closed():
    return g.assembly_items(Q, arm=False)


TOWER = ("turntable", "basehorn", "s2")
UPPER = ("upper", "s2horn", "s3")
FORE = ("fore", "s3horn", "s4")
HAND = ("palm", "s4horn", "s5", "jawA", "s5horn", "jawB", "jawscrew")


def main():
    os.makedirs(OUT, exist_ok=True)
    print("Building parts ...")
    g.base(), g.lid(), g.turntable(), g.link(), g.palm(), g.jaw("A"), g.jaw("B")
    bx, by, zb = g.BOARD_CX, g.BOARD_CY, g.Z_BRD
    mbx = bx + g.mb_hw.SOCKET_Y                   # micro:bit (board rot -90: socket line at cx + SOCKET_Y)
    mbt = zb + g.mb_hw.MB_TOP

    # ------------------------------------------------------------------ 0. parts map (exploded)
    LID, TT, UP, FO, HA = 55.0, 95.0, 30.0, 30.0, 30.0
    it = base_open() + shift([(g.lid(), g.ORANGE)] + hwc("switch", "lid_screws", "baseservo"), (0, 0, LID))
    it += parts(*TOWER, d=(0, 0, TT))
    a2, a3, a4 = axis(T_S2), axis(T_S3), axis(T_S4)
    d_up = np.array([0, 0, TT]) + a2 * UP
    d_fo = d_up + a3 * FO
    d_ha = d_fo + a4 * HA
    it += parts(*UPPER, d=d_up) + parts(*FORE, d=d_fo) + parts(*HAND, d=d_ha)
    el, wr = g.elbow_point(Q), g.wrist_point(Q)
    shot(it, "guide_00_parts_map.png", "Which part goes where", [
        ("Base box|printed, dark - electronics inside", (g.BX0 + 20, -g.BY, 25)),
        ("micro:Driver + micro:bit|on 4 pads at the back", (bx + 15, by + 10, zb + 14)),
        ("2 x 18650 holder", (g.BATT_X, -20, g.FLOOR_T + g.BATT[2])),
        ("Lid|printed, orange - switch + base servo", (-40, -40, g.TOP + LID)),
        ("Turntable + tower|on the base servo", add((g.YAW_X - 30, 0, g.Z_TT + 4), (0, 0, TT))),
        ("Shoulder servo MG90S|on the tower", add(g.pt(T_S2, (g.CASE_CX, 0, 10)), (0, 0, TT))),
        ("Upper arm|link 1", add(g.pt(g.T_upper(Q), (g.L1 * 0.4, 0, 0)), d_up)),
        ("Elbow servo MG90S", add(el, d_up)),
        ("Forearm|link 2 - the same part", add(g.pt(g.T_fore(Q), (g.L2 * 0.5, 0, 0)), d_fo)),
        ("Wrist servo MG90S", add(wr, d_fo)),
        ("Hand + geared gripper|SG90 inside", add(g.tcp(Q), d_ha)),
    ], az=-50, el=20, W=1150, H=980)

    # ------------------------------------------------------------------ 1. electronics in the base
    it = base_open()
    shot(it, "guide_01_electronics.png", "Step 1 - Electronics into the base", [
        ("micro:Driver on 4 pads|M3 x 6 screws or foam tape", (bx + 20, by - 20, zb + 2)),
        ("micro:bit in its socket|display to the BACK wall", (mbx, by, mbt)),
        ("Window|display + buttons A / B look out", (g.BX0, by + 20, zb + 30)),
        ("ON / OFF lever|in its slot in the right wall", (bx - 7, -g.BY, zb + 5)),
        ("2 x 18650 holder|between the rails, cells in later", (g.BATT_X + 10, 20, g.FLOOR_T + g.BATT[2])),
        ("5 V buck converter|foam tape - set to 5.0 V FIRST", ((g.BUCK[0] + g.BUCK[1]) / 2, (g.BUCK[2] + g.BUCK[3]) / 2,
                                                           g.FLOOR_T + 6)),
    ], az=-140, el=48)

    # ------------------------------------------------------------------ 2. lid: base servo + switch (from below)
    dn, up = 30.0, 26.0
    it = [(g.lid(), g.ORANGE)] + shift(hwc("baseservo"), (0, 0, -dn)) + shift(hwc("switch"), (0, 0, up))
    shot(it, "guide_02_lid.png", "Step 2 - Base servo and switch into the lid", [
        ("Base servo MG90S|shaft UP through the lid", add(g.pt(T_S1, (g.CASE_CX, 0, 8)), (0, 0, -dn))),
        ("Ears UNDER the lid|2 ear screws into the pilot holes", add(g.pt(T_S1, (g.FL_HOLES[0], 0, g.FL_Z)), (0, 0, -dn))),
        ("Rocker switch|clips in from the top", (g.SWITCH[0], g.SWITCH[1], g.TOP + up)),
        ("Cable hole|servo cables into the base", ((g.CABLE_HOLE[0] + g.CABLE_HOLE[1]) / 2, -10, g.WALL_H)),
        ("micro:bit slot|its top edge comes up here", (mbx, by - 20, g.TOP)),
    ], az=-130, el=-30)

    # ------------------------------------------------------------------ 3. wiring, upload, calibrate, lid on
    lift = 60.0
    it = base_open() + shift([(g.lid(), g.ORANGE)] + hwc("switch", "lid_screws", "baseservo"), (0, 0, lift))
    sx, sy = g.POSTS[0]
    shot(it, "guide_03_wiring.png", "Step 3 - Wire, flash, calibrate, close the lid", [
        ("Servo plugs S1..S5|base, shoulder, elbow, wrist, gripper|brown on G, orange on S",
         (bx - 5, by + 13, zb + 26)),
        ("Wiring diagram|Images/arm_wiring_diagram.png", (bx + 25, by - 20, zb + 12)),
        ("Flash the .hex, switch on|send K: every servo goes to 90 deg", (g.BATT_X, -20, g.FLOOR_T + g.BATT[2])),
        ("micro:bit top edge|guide it up through the lid slot", (mbx, by - 20, mbt + lift - 6)),
        ("Base servo cable|through the cable hole", add(g.pt(T_S1, (g.CASE_CX, 0, 4)), (0, 0, lift))),
        ("4 x M3 x 10|lid onto the corner posts", (sx, sy, g.TOP + lift)),
    ], az=-140, el=38)

    # ------------------------------------------------------------------ 4. turntable + shoulder servo
    up, side = 35.0, 28.0
    a1 = np.array([0, 0, 1.0])
    it = base_closed() + parts("basehorn") + parts("turntable", d=a1 * up) + parts("s2", d=a1 * up + np.array([0, -side, 0]))
    shot(it, "guide_04_turntable.png", "Step 4 - Turntable and shoulder servo (power ON)", [
        ("Base horn|in the turntable's pocket|tower on the LEFT, arm faces FORWARD",
         add((g.YAW_X, 0, g.Z_TT), a1 * up)),
        ("Turntable + tower|horn screw through the centre hole", add((g.YAW_X - 30, -10, g.Z_TT + 4), a1 * up)),
        ("Shoulder servo MG90S|shaft OUT (to the right)|ears on the tower, 2 ear screws",
         add(g.pt(T_S2, (g.CASE_CX, 0, g.SV_H)), a1 * up + np.array([0, -side, 0]))),
        ("Base horn on the servo|servo still at 90 deg", (g.YAW_X, 0, g.Z_TT)),
    ], az=-35, el=24)

    # ------------------------------------------------------------------ 5. servos into the two links
    upw = 26.0
    sv = g.apply(g.servo_body(), g.T_SV_LINK)
    it = [(g.link(), g.DARK), (mv(sv, (0, 0, -upw)), g.BLACK),
          (mv(g.link(), (0, 70, 0)), g.ORANGE), (mv(sv, (0, 70, -upw)), g.BLACK)]
    sh = g.pt(g.T_SV_LINK, (0, 0, g.SV_H))
    shot(it, "guide_05_links.png", "Step 5 - Elbow and wrist servos into the two links", [
        ("Upper arm (link 1)|+ elbow servo MG90S", (g.L1 * 0.45, 0, 0)),
        ("Forearm (link 2)|+ wrist servo MG90S|the links are the same part", (g.L1 * 0.45, 70, 0)),
        ("Shaft at the end of the link", add(sh, (0, 0, -upw))),
        ("Ears on the INNER face|ribs side, 2 ear screws each", (g.L1 + g.FL_HOLES[1], 0, g.W_SV_IN - upw)),
        ("Horn pocket|the other end", (0, 70, 0)),
    ], az=-60, el=-38, W=1000, H=760)

    # ------------------------------------------------------------------ 6. upper arm onto the shoulder
    off = a2 * 35
    it = base_closed() + parts(*TOWER) + parts(*UPPER, d=off)
    shot(it, "guide_06_upper_arm.png", "Step 6 - Upper arm onto the shoulder (power ON)", [
        ("Horn into the arm's pocket|push onto the shoulder shaft", add(g.pt(g.T_upper(Q), (0, 0, 0)), off)),
        ("Arm points STRAIGHT UP", add(el, off)),
        ("Horn screw|through the hole on the outside", add(g.pt(g.T_upper(Q), (0, 0, g.PLATE_OUT)), off)),
        ("Off by a bit?|move the horn 1 spline tooth", g.pt(T_S2, (g.CASE_CX, 0, 0))),
    ], az=-35, el=18)

    # ------------------------------------------------------------------ 7. forearm onto the elbow
    off = a3 * 35
    it = base_closed() + parts(*TOWER, *UPPER) + parts(*FORE, d=off)
    shot(it, "guide_07_forearm.png", "Step 7 - Forearm onto the elbow", [
        ("Horn in the forearm's pocket|push onto the elbow shaft", add(el, off)),
        ("Forearm points FORWARD|level with the table", add(wr, off)),
        ("Horn screw", add(g.pt(g.T_fore(Q), (0, 0, g.PLATE_OUT)), off)),
        ("Elbow servo|in the upper arm", g.pt(T_S3, (g.CASE_CX, 0, 6))),
    ], az=-35, el=18)

    # ------------------------------------------------------------------ 8. gripper
    a5 = axis(T_S5)
    it = parts("palm", "s4horn") + parts("s5", d=-a5 * 30) + parts("jawA", "s5horn", d=a5 * 26) \
        + parts("jawB", d=a5 * 26) + parts("jawscrew", d=a5 * 52)
    Tp = g.T_palm(Q)
    shot(it, "guide_08_gripper.png", "Step 8 - The gripper (send K first: servo at 90 deg)", [
        ("Gripper servo SG90|into the hand, 2 ear screws", add(g.pt(T_S5, (g.CASE_CX, 0, 6)), -a5 * 30)),
        ("Jaw A|horn in its pocket, onto the servo", add(g.pt(g.T_jaw(Q, "A"), (8, 0, 0)), a5 * 26)),
        ("Jaw B|turns on the M3 pivot screw", add(g.pt(g.T_jaw(Q, "B"), (8, 0, 0)), a5 * 26)),
        ("Mesh the gears|jaws half open, symmetric", add(g.pt(Tp, (g.U5, 0, g.W_JAW)), a5 * 26)),
        ("M3 pivot screw|snug, NOT tight", add(g.pt(g.T_jaw(Q, "B"), (0, 0, g.PLATE_OUT)), a5 * 52)),
        ("Hand (palm)|horn pocket for the wrist", g.pt(Tp, (0, 0, 0))),
    ], az=-50, el=36, W=1000, H=760)

    # ------------------------------------------------------------------ 9. hand onto the wrist
    off = a4 * 55
    it = base_closed() + parts(*TOWER, *UPPER, *FORE) + parts(*HAND, d=off)
    shot(it, "guide_09_hand.png", "Step 9 - Hand onto the wrist", [
        ("Horn in the hand's pocket|push onto the wrist shaft", add(wr, off)),
        ("Hand LEVEL|in line with the forearm", add(g.tcp(Q), off)),
        ("Horn screw", add(g.pt(g.T_palm(Q), (0, 0, g.PLATE_OUT)), off)),
        ("Tidy the cables|zip ties, loose at the joints", g.pt(g.T_upper(Q), (g.L1 * 0.5, 0, 0))),
    ], az=-8, el=16)

    # ------------------------------------------------------------------ 10. finished
    cube_pick = [(g.cube().translate((g.PICK[0], g.PICK[1], 0)), g.YELLOW)]
    it = g.ground(g.assembly_items(Q) + cube_pick, size=(260, 230), cx=50.0)
    shot(it, "guide_10_finished.png", "Finished - switch on, connect the app, press DEMO", [
        ("Power switch", (g.SWITCH[0], g.SWITCH[1], g.TOP + 4)),
        ("micro:bit|USB on top, display at the back", (mbx, by - 15, mbt)),
        ("Base|turns left / right", (g.YAW_X + 35, -25, g.Z_TT - 2)),
        ("Shoulder", g.pt(g.T_upper(Q), (0, 0, g.PLATE_OUT))),
        ("Elbow", el),
        ("Wrist", wr),
        ("Gripper|picks up the 20 mm cube", g.tcp(Q)),
        ("Demo cube|put it here for DEMO", (g.PICK[0], g.PICK[1], g.CUBE)),
    ], az=-35, el=20, W=1100, H=860)


if __name__ == "__main__":
    main()
