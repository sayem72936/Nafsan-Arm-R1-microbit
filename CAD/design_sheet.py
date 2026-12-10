#!/usr/bin/env python3
"""NAFSAN ARM R1 - 2D design sheet: top / side / front / rear views to scale with dimensions,
plus an inside view (lid removed), with every part numbered.

Run:  python design_sheet.py      (needs manifold3d, numpy, pillow and Google Chrome or Edge for PNG export)
Writes Images/arm_2D_design_sheet.svg and .png, plus each view as its own PNG (Images/2D/).
"""
import base64
import os
import subprocess

import numpy as np
from PIL import Image

import arm_generator as g

IMG = g.IMG_DIR
VIEWS = os.path.join(IMG, "2D")
S = 2.4            # pixels per mm in the 2D views
M = 20             # margin around each view (px)
SHEET_W = 2800
BG = (255, 255, 255)
CHROME = [r"C:\Program Files\Google\Chrome\Application\chrome.exe",
          r"C:\Program Files (x86)\Google\Chrome\Application\chrome.exe",
          r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe"]
J_MIN = (0, 5, 30, 5, 0)
J_MAX = (180, 175, 178, 175, 100)


def main():
    os.makedirs(VIEWS, exist_ok=True)
    print("Building assembly ...")
    q = g.HOME
    full = g.assembly_items(q)
    inside = g.assembly_items(lid_on=False)
    bb = g.union([m for m, _ in full]).bounding_box()      # xmin ymin zmin xmax ymax zmax
    x0, y0, z0, x1, y1, z1 = bb
    L, Wd, H_all = x1 - x0, y1 - y0, z1 - z0
    print(f"Overall {L:.0f} x {Wd:.0f} x {H_all:.0f} mm")

    print("Rendering 2D views ...")
    views = {
        "top":    (full, dict(az=-90, el=89.95)),     # gripper to the right, left side up
        "side":   (full, dict(az=-90, el=0)),         # left-hand side, gripper to the right
        "front":  (full, dict(az=0, el=0)),
        "rear":   (full, dict(az=180, el=0)),
        "inside": (inside, dict(az=-90, el=89.95)),   # lid and arm removed
    }
    size, cam = {}, {}
    for name, (items, v) in views.items():
        size[name] = g.render(items, os.path.join(VIEWS, f"arm_2D_{name}.png"), bg=BG, px_per_mm=S, margin=M, **v)
        cam[name] = dict(g.LAST_VIEW)
    iso_w, iso_h = 1000, 720
    g.render(full, os.path.join(VIEWS, "arm_2D_iso.png"), az=-40, el=22, W=iso_w, Hh=iso_h, bg=BG, fill=0.92)

    # ---------------------------------------------------------------- layout
    row1 = 150
    col2 = 110 + max(size["side"][0], size["top"][0]) + 110
    pos = {"side": (110, row1)}
    row2 = row1 + size["side"][1] + 110
    pos["top"] = (110, row2)
    pos["inside"] = (col2, row2)
    pos["front"] = (col2 + 20, row1 + size["side"][1] - size["front"][1])
    pos["rear"] = (pos["front"][0] + size["front"][0] + 110, pos["front"][1])
    ISO = (SHEET_W - iso_w - 60, 100)
    list_y = row2 + max(size["top"][1], size["inside"][1]) + 100
    SHEET_H = list_y + 320

    out = []
    e = out.append

    def t(x, y, s, size=16, anchor="middle", weight="normal", fill="#263238"):
        e(f'<text x="{x:.1f}" y="{y:.1f}" font-family="Segoe UI, Arial" font-size="{size}" '
          f'font-weight="{weight}" fill="{fill}" text-anchor="{anchor}" dominant-baseline="middle">{s}</text>')

    def dim_h(xa, xb, y, label, ext_from=None, w=92):
        if ext_from is not None:
            for x in (xa, xb):
                e(f'<line x1="{x:.1f}" y1="{ext_from:.1f}" x2="{x:.1f}" y2="{y + (6 if y > ext_from else -6):.1f}" '
                  f'stroke="#90a4ae" stroke-width="1" stroke-dasharray="4 3"/>')
        e(f'<line x1="{xa:.1f}" y1="{y:.1f}" x2="{xb:.1f}" y2="{y:.1f}" stroke="#e65100" stroke-width="1.8" '
          f'marker-start="url(#a)" marker-end="url(#a)"/>')
        e(f'<rect x="{(xa + xb) / 2 - w / 2:.1f}" y="{y - 12:.1f}" width="{w}" height="24" fill="#fff"/>')
        t((xa + xb) / 2, y, label, 17, weight="bold", fill="#e65100")

    def dim_v(ya, yb, x, label, ext_from=None, h=88):
        if ext_from is not None:
            for y in (ya, yb):
                e(f'<line x1="{ext_from:.1f}" y1="{y:.1f}" x2="{x + (6 if x > ext_from else -6):.1f}" y2="{y:.1f}" '
                  f'stroke="#90a4ae" stroke-width="1" stroke-dasharray="4 3"/>')
        e(f'<line x1="{x:.1f}" y1="{ya:.1f}" x2="{x:.1f}" y2="{yb:.1f}" stroke="#e65100" stroke-width="1.8" '
          f'marker-start="url(#a)" marker-end="url(#a)"/>')
        hh = min(h, abs(yb - ya) - 14)
        e(f'<rect x="{x - 14:.1f}" y="{(ya + yb) / 2 - hh / 2:.1f}" width="28" height="{hh:.1f}" fill="#fff"/>')
        e(f'<text x="{x:.1f}" y="{(ya + yb) / 2:.1f}" font-family="Segoe UI, Arial" font-size="17" font-weight="bold" '
          f'fill="#e65100" text-anchor="middle" dominant-baseline="middle" '
          f'transform="rotate(-90 {x:.1f} {(ya + yb) / 2:.1f})">{label}</text>')

    def P(view, x, y, z):
        """Robot point (mm) -> sheet pixel, exact for every view."""
        c = cam[view]
        p = np.array([x, y, z], float)
        px, py = pos[view]
        return (px + float(p @ c["r"]) * c["scale"] + c["off"][0],
                py + c["H"] - (float(p @ c["u"]) * c["scale"] + c["off"][1]))

    def centre_line(xa, ya, xb, yb):
        e(f'<line x1="{xa:.1f}" y1="{ya:.1f}" x2="{xb:.1f}" y2="{yb:.1f}" stroke="#1e88e5" stroke-width="1" '
          f'stroke-dasharray="10 4 2 4"/>')

    e(f'<svg xmlns="http://www.w3.org/2000/svg" width="{SHEET_W}" height="{SHEET_H}" viewBox="0 0 {SHEET_W} {SHEET_H}">')
    e('<defs><marker id="a" viewBox="0 0 10 10" refX="5" refY="5" markerWidth="9" markerHeight="9" '
      'orient="auto-start-reverse"><path d="M0,1 L10,5 L0,9 z" fill="#e65100"/></marker></defs>')
    e(f'<rect width="{SHEET_W}" height="{SHEET_H}" fill="#fff"/>')
    e(f'<rect x="12" y="12" width="{SHEET_W - 24}" height="{SHEET_H - 24}" fill="none" stroke="#37474f" stroke-width="2"/>')
    t(40, 54, "NAFSAN ARM R1 — 2D Design Sheet", 36, "start", "bold", "#e65100")
    t(40, 92, "4-axis desktop robot arm + geared gripper · micro:bit V2 + micro:Driver · 4× MG90S + SG90 · "
              f"Bluetooth phone app   —   views drawn to scale (1 mm = {S} px), home pose, "
              "all dimensions in mm, numbers = parts list", 18, "start", "normal", "#546e7a")

    def b64(name):
        with open(os.path.join(VIEWS, f"arm_2D_{name}.png"), "rb") as f:
            return "data:image/png;base64," + base64.b64encode(f.read()).decode()

    for name, (px, py) in pos.items():
        w, h = size[name]
        e(f'<image href="{b64(name)}" x="{px}" y="{py}" width="{w}" height="{h}"/>')
    e(f'<image href="{b64("iso")}" x="{ISO[0]}" y="{ISO[1]}" width="{iso_w}" height="{iso_h}"/>')

    cap = {"top": "TOP VIEW   (gripper ▶)", "inside": "INSIDE THE BASE — LID AND ARM REMOVED   (front ▶)",
           "side": "SIDE VIEW   (gripper ▶)", "pad": "JOYSTICK PAD (optional)",
           "front": "FRONT VIEW", "rear": "REAR VIEW"}
    for name, (px, py) in pos.items():
        w, h = size[name]
        gap = 50 if name in ("side", "front", "rear", "top") else (64 if name == "pad" else 24)
        t(px + w / 2, py + h + gap, cap[name], 19, weight="bold")
    t(ISO[0] + iso_w / 2, ISO[1] + iso_h + 10, "3D VIEW", 19, weight="bold")

    # ---- SIDE view dimensions
    sx0, sz1 = P("side", x0, 0, z1)
    sx1, sz0 = P("side", x1, 0, 0)
    dim_v(sz1, sz0, sx0 - 34, f"{H_all:.0f}", ext_from=sx0 + 40)
    e(f'<line x1="{sx0 - 10:.1f}" y1="{sz0:.1f}" x2="{sx1 + 10:.1f}" y2="{sz0:.1f}" stroke="#78909c" stroke-width="1.5"/>')
    t(sx1 + 6, sz0 + 14, "table", 13, "end", fill="#78909c")
    dim_h(sx0, sx1, sz0 + 32, f"{L:.0f}")
    yx, _ = P("side", g.YAW_X, 0, 0)
    centre_line(yx, sz0 + 8, yx, sz1 - 10)
    t(yx + 6, sz1 - 18, "base axis", 13, "start", fill="#1e88e5")
    sh = g.pt(g.T_upper(q), (0, 0, 0))
    el = g.elbow_point(q)
    wr = g.wrist_point(q)
    tc = g.tcp(q)
    shx, shz = P("side", sh[0], 0, sh[2])
    _, bz = P("side", 0, 0, g.TOP)
    dim_v(shz, sz0, sx1 + 34, f"shoulder {g.Z_SH:.0f}", ext_from=shx, h=120)
    elx, elz = P("side", el[0], 0, el[2])
    wrx, wrz = P("side", wr[0], 0, wr[2])
    dim_v(elz, shz, shx - 46, f"{g.L1:.0f}", ext_from=shx, h=40)
    dim_h(elx, wrx, elz - 46, f"{g.L2:.0f}", ext_from=elz, w=44)
    tcx, tcz = P("side", tc[0], 0, tc[2])
    dim_h(wrx, tcx, wrz + 58, f"{g.TCP_PALM[0]:.0f}", ext_from=wrz, w=40)
    for (xx, zz) in ((shx, shz), (elx, elz), (wrx, wrz)):
        e(f'<circle cx="{xx:.1f}" cy="{zz:.1f}" r="5" fill="none" stroke="#1e88e5" stroke-width="2"/>')
    e(f'<path d="M{tcx - 7:.1f},{tcz:.1f} h14 M{tcx:.1f},{tcz - 7:.1f} v14" stroke="#d81b60" stroke-width="2.2"/>')
    t(tcx + 10, tcz + 16, "grip point", 13, "start", fill="#d81b60")

    # ---- TOP view dimensions
    tx0, ty0 = P("top", g.BX0, g.BY, g.TOP)
    tx1, ty1 = P("top", g.BX1, -g.BY, g.TOP)
    dim_v(ty0, ty1, tx0 - 34, f"{2 * g.BY:.0f}", ext_from=tx0)
    dim_h(tx0, tx1, ty1 + 34, f"base {g.BX1 - g.BX0:.0f}", ext_from=ty1, w=100)
    yx, _ = P("top", g.YAW_X, 0, g.TOP)
    centre_line(yx, ty0 - 10, yx, ty1 + 10)
    rx, _ = P("top", g.YAW_X + g.TT_R, 0, g.TOP)
    _, ry = P("top", g.YAW_X, 0, g.TOP)
    e(f'<line x1="{yx:.1f}" y1="{ry:.1f}" x2="{rx:.1f}" y2="{ry:.1f}" stroke="#e65100" stroke-width="1.6" '
      f'marker-end="url(#a)"/>')
    t((yx + rx) / 2, ry + 14, f"R{g.TT_R:.0f}", 14, weight="bold", fill="#e65100")

    # ---- FRONT / REAR view dimensions
    fx0, _ = P("front", 0, y1, 0)
    fx1, fz0 = P("front", 0, y0, 0)
    dim_h(fx0, fx1, fz0 + 32, f"{Wd:.0f}", ext_from=fz0 - 10)
    rxa, rz0 = P("rear", 0, -g.BY, 0)
    _, rzt = P("rear", 0, -g.BY, g.TOP)
    dim_v(rzt, rz0, rxa - 30, f"{g.TOP:.0f}", ext_from=rxa, h=40)


    # ---- numbered balloons (parts list below)
    def balloon(n, view, p, dx, dy):
        tx, ty = P(view, *p)
        bxx, byy = tx + dx, ty + dy
        e(f'<line x1="{tx:.1f}" y1="{ty:.1f}" x2="{bxx:.1f}" y2="{byy:.1f}" stroke="#fff" stroke-width="5"/>')
        e(f'<line x1="{tx:.1f}" y1="{ty:.1f}" x2="{bxx:.1f}" y2="{byy:.1f}" stroke="#37474f" stroke-width="1.8"/>')
        e(f'<circle cx="{tx:.1f}" cy="{ty:.1f}" r="4.5" fill="#37474f" stroke="#fff" stroke-width="1.5"/>')
        e(f'<circle cx="{bxx:.1f}" cy="{byy:.1f}" r="16" fill="#fff" stroke="#e65100" stroke-width="2.6"/>')
        t(bxx, byy + 1, str(n), 17, weight="bold", fill="#e65100")

    up = lambda u, w=g.PLATE_OUT: tuple(g.pt(g.T_upper(q), (u, 0, w)))          # noqa: E731
    fo = lambda u, w=g.PLATE_OUT: tuple(g.pt(g.T_fore(q), (u, 0, w)))           # noqa: E731
    pa = lambda u, v=0.0, w=0.0: tuple(g.pt(g.T_palm(q), (u, v, w)))            # noqa: E731
    mbx, mbt = g.BOARD_CX + g.mb_hw.SOCKET_Y, g.Z_BRD + g.mb_hw.MB_TOP
    PARTS = [
        (1, "Base box (printed, dark)", [("side", (g.BX0 + 20, 0, 22), -40, 40),
                                         ("inside", (g.BX0 + 1.5, -20, g.WALL_H), -45, 0)]),
        (2, "Lid (printed, orange)", [("top", (-30, -30, g.TOP), -40, 60)]),
        (3, "Turntable + shoulder tower (printed)", [("side", (g.YAW_X - 30, 0, g.Z_TT + 4), -60, -20),
                                                     ("top", (g.YAW_X - 34, 16, g.Z_TT + 5), -60, -60)]),
        (4, "Arm link ×2 (upper arm + forearm)", [("side", up(g.L1 * 0.5), -50, -10),
                                                  ("side", fo(g.L2 * 0.45), -10, 75)]),
        (5, "Hand / palm (printed)", [("side", pa(14, 0, 0), 30, -80)]),
        (6, "Jaw A + jaw B (geared)", [("top", pa(g.TCP_PALM[0] + 6, 10, 10), 50, -50),
                                       ("front", pa(g.TCP_PALM[0], -12, g.TCP_PALM[2]), -70, 30)]),
        (7, "Base servo MG90S (under the lid)", [("rear", (g.YAW_X, 0, g.Z_S1 + 6), 70, -70)]),
        (8, "Shoulder / elbow / wrist MG90S", [("side", tuple(wr), 25, 80), ("front", (g.YAW_X + 10, g.TOWER_Y + 10, g.Z_SH - 10), 70, 40)]),
        (9, "Gripper servo SG90", [("top", pa(g.U5, g.V5, 26), -20, -70)]),
        (10, "micro:Driver + micro:bit V2", [("inside", (g.BOARD_CX + 15, g.BOARD_CY + 15, g.Z_BRD + 12), -20, 80),
                                              ("rear", (g.BX0, g.BOARD_CY, g.Z_BRD + 30), 60, -40)]),
        (11, "2 × 18650 battery holder", [("inside", (g.BATT_X, 20, g.FLOOR_T + g.BATT[2]), 60, -60)]),
        (12, "5 V 3 A buck converter", [("inside", ((g.BUCK[0] + g.BUCK[1]) / 2, (g.BUCK[2] + g.BUCK[3]) / 2,
                                                    g.FLOOR_T + 6), -40, -60)]),
        (13, "micro:bit window (rear wall)", [("rear", (g.BX0, g.BOARD_CY - 20, g.Z_BRD + 20), -60, 40)]),
        (14, "Rocker switch (lid)", [("top", (g.SWITCH[0], g.SWITCH[1], g.TOP + 6), -50, -40)]),
        (15, "micro:bit slot (lid) · USB from above", [("top", (mbx, g.BOARD_CY - 15, mbt), 60, 40)]),
        (16, "ON / OFF lever slot (right wall)", [("inside", (g.BOARD_CX - 7, -g.BY, g.WALL_H), 40, 50)]),
        (17, "M3 × 10 lid screws ×4", [("top", (g.POSTS[2][0], g.POSTS[2][1], g.TOP), 50, -30)]),
    ]
    for n, _name, spots in PARTS:
        for view, p, dx, dy in spots:
            balloon(n, view, p, dx, dy)

    # ---- parts list (bottom left)
    lx, ly = 110, list_y
    rows_per_col = 7
    ncol = (len(PARTS) + rows_per_col - 1) // rows_per_col
    e(f'<rect x="{lx}" y="{ly - 30}" width="{ncol * 360 + 20}" height="215" rx="8" fill="#f5f7f9" stroke="#cfd8dc" stroke-width="1.5"/>')
    t(lx + 18, ly - 10, "PARTS LIST  (demo cube 20 mm is printed too)", 16, "start", "bold", "#37474f")
    for i, (n, name, _s) in enumerate(PARTS):
        col, row = divmod(i, rows_per_col)
        ccx, cyy = lx + 30 + col * 360, ly + 20 + row * 23
        e(f'<circle cx="{ccx:.1f}" cy="{cyy:.1f}" r="9.5" fill="#fff" stroke="#e65100" stroke-width="1.8"/>')
        t(ccx, cyy + 1, str(n), 11.5, weight="bold", fill="#e65100")
        t(ccx + 18, cyy, name, 14.5, "start", "normal", "#37474f")

    # ---- notes / title block (bottom right)
    nx, ny = lx + ncol * 360 + 80, list_y - 30
    nw = SHEET_W - 60 - nx
    reach = g.L1 + g.L2 + g.TCP_PALM[0]
    rows = [("Overall size", f"{L:.0f} × {Wd:.0f} × {H_all:.0f} mm at home (L × W × H)"),
            ("Base box", f"{g.BX1 - g.BX0:.0f} × {2 * g.BY:.0f} × {g.TOP:.0f} mm, lid on 4 screws"),
            ("Arm", f"links {g.L1:.0f} + {g.L2:.0f} mm, shoulder {g.Z_SH:.0f} mm above the table"),
            ("Reach", f"{reach:.0f} mm from the base axis to the grip point"),
            ("Gripper", f"geared jaws, opens {2 * g.GRIP_MAX:.0f}°, holds a {g.CUBE:.0f} mm cube"),
            ("Joint limits", "base 0–180°, shoulder 5–175°, elbow 30–178°, wrist 5–175°")]
    e(f'<rect x="{nx}" y="{ny}" width="{nw}" height="110" rx="8" fill="#fff8f2" stroke="#ffcc80" stroke-width="1.5"/>')
    for i, (kk, v) in enumerate(rows):
        col = 0 if i < 3 else 1
        rx = nx + 20 + col * (nw / 2)
        ry = ny + 24 + (i % 3) * 31
        t(rx, ry, kk, 15, "start", "bold", "#5d4037")
        t(rx + 112, ry, v, 15, "start", "normal", "#37474f")

    bx0, by0 = nx, ny + 125
    e(f'<rect x="{bx0}" y="{by0}" width="{nw}" height="150" rx="8" fill="#fff8f2" stroke="#ffcc80" stroke-width="1.5"/>')
    t(bx0 + 18, by0 + 20, "PIN MAP  ·  NOTES", 16, "start", "bold", "#e65100")
    notes = ["Servos on the micro:Driver headers: base S1 · shoulder S2 · elbow S3 · wrist S4 · gripper S5.",
             "Bluetooth and the speaker are built into the micro:bit V2: no modules to wire.",
             "Power: 5 V buck (3 A) into the micro:Driver power terminal. micro:bit display looks out at the back.",
             "Both links are the same part. The firmware refuses poses that would hit the table, the base or the arm."]
    for i, s in enumerate(notes):
        t(bx0 + 22, by0 + 50 + i * 27, "•  " + s, 15, "start", "normal", "#37474f")
    e("</svg>")

    svg_path = os.path.join(IMG, "arm_2D_design_sheet.svg")
    with open(svg_path, "w", encoding="utf-8") as f:
        f.write("\n".join(out))
    print("  wrote", os.path.basename(svg_path), f"({SHEET_W} x {SHEET_H})")

    # ---------------------------------------------------------------- PNG via headless browser
    exe = next((c for c in CHROME if os.path.exists(c)), None)
    if not exe:
        print("  (no Chrome/Edge found - open the SVG in a browser instead)")
        return
    html = os.path.join(IMG, "_sheet.html")
    with open(html, "w", encoding="utf-8") as f:
        f.write(f"<html><body style='margin:0'><img src='arm_2D_design_sheet.svg' "
                f"width='{SHEET_W}' height='{SHEET_H}'></body></html>")
    tmp = os.path.join(IMG, "_sheet_full.png")
    subprocess.run([exe, "--headless=new", "--disable-gpu", "--hide-scrollbars", "--force-device-scale-factor=1",
                    "--allow-file-access-from-files", f"--window-size={SHEET_W + 40},{SHEET_H + 200}",
                    f"--screenshot={tmp}", "file:///" + html.replace("\\", "/")],
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=120)
    Image.open(tmp).convert("RGB").crop((0, 0, SHEET_W, SHEET_H)).save(
        os.path.join(IMG, "arm_2D_design_sheet.png"), optimize=True)
    os.remove(tmp)
    os.remove(html)
    print("  wrote arm_2D_design_sheet.png")


if __name__ == "__main__":
    main()
