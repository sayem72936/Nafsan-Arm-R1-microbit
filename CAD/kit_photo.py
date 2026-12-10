#!/usr/bin/env python3
"""NAFSAN ARM R1 - "photo" of the electronics kit (all the bought electronic parts laid out on a desk).

Run:  python kit_photo.py   -> ../Images/arm_electronics_kit.png
Rendered from the detailed models in kit_models.py (true colours and sizes of the real parts).
"""
import os
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import arm_generator as g      # noqa: E402
import kit_models as k         # noqa: E402
import photo_render as pr      # noqa: E402

OUT = os.path.join(g.IMG_DIR, "arm_electronics_kit.png")
DESK = (232, 226, 216)
FONT_B = r"C:\Windows\Fonts\segoeuib.ttf"
FONT_R = r"C:\Windows\Fonts\segoeui.ttf"
AZ, EL = -90.0, 58.0
OPT = (176, 92, 20)            # label colour of the optional parts


def desk(x0, x1, y0, y1):
    m = g.box(x0, x1, y0, y1, -3.0, 0.0)
    return pr.prepare(m, DESK, "matte", False)


def layout():
    """(items, labels). labels: (text, sub, anchor point under the part, optional?)."""
    items, labels = [], []

    def add(its, yaw, x, y, z=0.0, R=None):
        items.extend(k.place(its, k.T_of(yaw, x, y, z, R)))

    # back row: boards and modules
    yb = 112
    items.extend(k.place(k.microbit_driver(False), k.T_of(0, -186, yb - 4)))
    labels.append(("micro:Driver", "DFR0548 expansion board", (-186, yb - 40), False))
    items.extend(k.place(k.microbit_flat(), k.T_of(0, -110, yb - 4)))
    labels.append(("BBC micro:bit V2", "Bluetooth + speaker built in", (-110, yb - 40), False))
    add(k.buck(), 0, 28, yb)
    labels.append(("5 V buck", "MP1584EN", (28, yb - 34), False))
    add(k.rocker(), 0, 70, yb + 4)
    labels.append(("Switch", "KCD1 rocker", (70, yb - 34), False))
    add(k.battery_holder(), 0, 164, yb - 4)
    labels.append(("2 × 18650 + holder", "7.4 V", (164, yb - 34), False))
    # middle row: 4 MG90S + 1 SG90 (labels towards the camera)
    for j, x in enumerate((-178, -138, -98, -58)):
        add(k.servo("MG90S", horn_ang=90 if j % 2 else 0), 0, x, 30)
    labels.append(("4 × MG90S servo", "base, shoulder, elbow, wrist", (-130, 2), False))
    add(k.servo("SG90", horn_ang=90), 0, -14, 30)
    labels.append(("SG90 servo", "gripper", (-24, 2), False))
    # front row: wires and small parts
    add(k.jumpers([(205, 32, 30), (34, 34, 36), (244, 196, 30), (40, 150, 70), (40, 100, 210), (236, 236, 236)],
                  length=100, bend=8), 0, -150, -40)
    labels.append(("Jumper wires", "Dupont F-F", (-150, -62), False))
    for j in range(4):
        add(k.screw_m3(10), 0, 6, -24 - j * 7)
    for j in range(2):
        add(k.screw_m3(16), 0, 36, -24 - j * 8)
    for j in range(2):
        add(k.nut_m3(), 0, 66, -26 - j * 10)
    labels.append(("M3 screws + nuts", "lid, board, jaw B", (40, -62), False))
    return items, labels


def make_image(W, H, title=True):
    items, labels = layout()
    items.append(desk(-500, 500, -400, 400))
    scale = W / 450.0
    centre = np.array([0.0, 22.0, 0.0])
    img = pr.render(items, AZ, EL, scale, centre, W, H, ss=2, light=(-0.35, -0.45, 0.85), shadow_res=0.25,
                    shadow_soft=1.4, bg_top=DESK, bg_bot=DESK, exposure=1.05)
    yy, xx = np.mgrid[0:H, 0:W]
    v = 1 - 0.14 * (((xx - W / 2) / (W / 2)) ** 2 + ((yy - H / 2) / (H / 2)) ** 2)
    im = Image.fromarray(np.clip(img.astype(float) * v[..., None], 0, 255).astype(np.uint8))
    d = ImageDraw.Draw(im)
    fs = W / 1100
    fb = ImageFont.truetype(FONT_B, int(15 * fs))
    fr = ImageFont.truetype(FONT_R, int(12.5 * fs))
    ft = ImageFont.truetype(FONT_B, int(26 * fs))
    for text, sub, p, opt in labels:
        x, y = pr.project([(p[0], p[1], 0.0)], AZ, EL, scale, centre, W, H)[0]
        d.text((x, y), text, font=fb, fill=OPT if opt else (38, 50, 56), anchor="mt")
        if sub:
            d.text((x, y + 17 * fs), sub + ("  (optional)" if opt else ""), font=fr,
                   fill=OPT if opt else (96, 110, 120), anchor="mt")
    if title:
        d.text((24 * fs, 18 * fs), "NAFSAN ARM R1  -  electronics kit", font=ft, fill=(38, 50, 56))
        d.text((W - 24 * fs, H - 16 * fs), "rendered to scale from the real part sizes", font=fr,
               fill=(110, 110, 110), anchor="rb")
    return im


def main(test=False):
    W, H = (1100, 640) if test else (2200, 1280)
    im = make_image(W, H)
    path = os.path.join(g.IMG_DIR, "_dev", "kit_test.png") if test else OUT
    os.makedirs(os.path.dirname(path), exist_ok=True)
    im.save(path, optimize=True)
    print("wrote", path)


if __name__ == "__main__":
    main("--test" in sys.argv)
