#!/usr/bin/env python3
"""Wiring diagram generator shared by the NAFSAN micro:bit robots.

Draws the DFRobot micro:Driver (DFR0548) from above, to scale, with its pins in their real places
(from DFRobot's board drawing), the micro:bit standing in its socket, and the parts of one robot:
servos on S1..S8, TT motors on M1..M4, the HC-SR04P on the P-headers, line sensors, the battery,
the switch and the 5 V buck converter.  Same drawing style as the original Arduino diagrams
(wiring_parts.py).

A robot's CAD/<robot>_wiring.py calls draw(cfg, svg_path, png_path).
cfg keys:
  title           "NAFSAN SPIDER V1"
  servos          [("S1", "FRONT-LEFT hip"), ...]          header + label, in header order
  extra_servo     ("P8", "NECK", "neck servo")              optional 9th servo on a P header
  motors          [("M1", ["LEFT front", "LEFT middle"]), ...]   TT motors per channel
  sonar           "HC-SR04P (eyes)" or None                 TRIG -> P1, ECHO -> P2
  line            [("P13", "LEFT"), ...]                     TCRT5000 modules (3.3 V)
  buck            "5 V buck converter (3 A or more)"
  map_title, map_lines    the "which servo is which" panel (text lines)
  notes           extra lines for the IMPORTANT panel
"""
import math
import os
import subprocess

import wiring_parts as wp

wp.DY = 0
from wiring_parts import (BG, C, Ln, Part, R, battery, darker, e, rocker, sr04, svg, tcrt, text,  # noqa: E402
                          tt_motor, wire)

CHROME = [r"C:\Program Files\Google\Chrome\Application\chrome.exe",
          r"C:\Program Files (x86)\Google\Chrome\Application\chrome.exe",
          r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe"]
W, H = 2000, 1560

BAT, V5, GND, V33 = "#d32f2f", "#fb8c00", "#263238", "#e91e63"
SV_G, SV_V, SV_S = "#6d4c41", "#e53935", "#ff9800"
TRIG, ECHO = "#3949ab", "#26a69a"
LINE_COL = ["#43a047", "#1e88e5", "#8e24aa", "#00acc1"]
M_RED, M_BLK = "#e53935", "#212121"

# ---------------------------------------------------------------- micro:Driver pin map (mm, board top-left)
# picture orientation of DFRobot's drawing: motor terminals at the top, micro:bit socket at the bottom,
# power input / DC jack / switch on the right, micro:bit I/O header on the left.
IO_ORDER = ["P0", "P1", "P2", "P8", "P12", "P13", "P14", "P15", "P16"]      # bottom -> top
IO_V = {p: 41.4 - i * 2.594 for i, p in enumerate(IO_ORDER)}
IO_U = {"G": 1.2, "3V3": 3.8, "P": 6.4}
SV_V_ROW = {f"S{i}": 41.4 - (i - 1) * 2.6 for i in range(1, 9)}           # S1 bottom .. S8 top
SV_U = {"G": 13.2, "VIN": 15.6, "S": 18.1}
MOT_U = {"M4-": 11.1, "M4+": 16.2, "M3-": 21.3, "M3+": 26.4, "M2-": 31.5, "M2+": 36.6, "M1-": 41.7,
         "M1+": 46.8}
MOT_V = 3.4
PWR = {"-": (50.8, 13.2), "+": (50.8, 18.6)}


def board(P):
    """micro:Driver from above. Sets P.p(name) -> page point. Names: 'S3.S', 'P1.3V3', 'M1+', 'PWR+'."""
    P.open()
    R(0, 0, 58, 63, "url(#gMdrv)", 2.5, "#000", 0.3)
    for u, v in ((3.8, 3.3), (54.2, 3.3), (3.8, 59.2), (54.2, 59.2)):
        C(u, v, 2.7, "#c9a227", "#8d6e00", 0.2)
        C(u, v, 1.6, BG)
    # motor terminals
    R(9.0, -1.0, 40.0, 7.6, "url(#gTermG)", 0.6, "#1b5e20", 0.25)
    for u in MOT_U.values():
        C(u, MOT_V - 0.6, 1.7, "url(#gSilverR)", "#616161", 0.15)
        Ln(u - 1.2, MOT_V - 1.1, u + 1.2, MOT_V - 0.1, "#424242", 0.35)
    # power terminal + DC jack + switch
    R(47.5, 10.4, 7.6, 11.0, "url(#gTermG)", 0.6, "#1b5e20", 0.25)
    for u, v in PWR.values():
        C(u + 1.4, v, 1.7, "url(#gSilverR)", "#616161", 0.15)
    R(46.5, 22.0, 13.0, 9.8, "#9e9e9e", 0.8, "#616161", 0.25)
    C(53.5, 26.9, 2.6, "#424242")
    R(46.5, 33.5, 11.3, 11.4, "#e0e0e0", 0.6, "#9e9e9e", 0.2)
    R(57.6, 37.3, 4.8, 2.8, "#424242", 0.4)
    # I/O header (G 3V3 P) and I2C
    for p, v in IO_V.items():
        for c, u in IO_U.items():
            fill = {"G": "#9e9e9e", "3V3": "#c62828", "P": "#2e7d32"}[c]
            R(u - 1.1, v - 1.1, 2.2, 2.2, fill, 0.2)
            C(u, v, 0.4, "#ffca28")
    for i, n in enumerate("DCGV"):
        for u in (1.2, 3.8):
            R(u - 1.1, 9.9 + i * 2.6 - 1.1, 2.2, 2.2, "#424242", 0.2)
            C(u, 9.9 + i * 2.6, 0.4, "#ffca28")
    # servo header (G VIN S)
    for s, v in SV_V_ROW.items():
        for c, u in SV_U.items():
            fill = {"G": "#9e9e9e", "VIN": "#c62828", "S": "#2e7d32"}[c]
            R(u - 1.1, v - 1.1, 2.2, 2.2, fill, 0.2)
            C(u, v, 0.4, "#ffca28")
    # chips
    R(24.5, 39.5, 7.0, 10.5, "#1d1d1d", 0.4)
    R(24.5, 18.5, 5.0, 5.0, "#1d1d1d", 0.3)
    R(32.0, 18.5, 5.0, 5.0, "#1d1d1d", 0.3)
    # micro:bit socket + micro:bit seen edge-on
    R(0.5, 48.4, 57.0, 7.4, "#111", 0.6)
    R(3.2, 51.2, 51.6, 1.6, "url(#gMb)", 0.3, "#000", 0.15)
    for i in range(5):
        R(19.2 + i * 3.9, 50.4, 1.2, 0.8, "#ff3d00")
    for u in (7.2, 44.4):
        R(u - 3.0, 49.2, 6.0, 2.0, "#333", 0.3)
    P.close()
    for c, u in IO_U.items():
        P.silk(u, 44.5, c, 1.35, "#cfd8dc", rot=-90, anchor="end")
    for p, v in IO_V.items():
        P.silk(8.4, v, p, 1.5, "#ffffff", "start")
    for c, u in SV_U.items():
        P.silk(u, 44.5, c, 1.35, "#cfd8dc", rot=-90, anchor="end")
    for s, v in SV_V_ROW.items():
        P.silk(20.2, v, s, 1.5, "#ffffff", "start")
    for n, u in MOT_U.items():
        P.silk(u, 7.6, n, 1.25, "#ffffff")
    for m in ("M4", "M3", "M2", "M1"):
        P.silk((MOT_U[m + "-"] + MOT_U[m + "+"]) / 2, 9.6, m, 1.5, "#ffca28")
    P.silk(45.0, 13.2, "−", 2.2, "#ffffff")
    P.silk(45.0, 18.6, "+", 2.2, "#ffffff")
    P.silk(41.5, 16.0, "3.5–5.5 V", 1.4, "#ffca28", rot=-90)
    P.silk(52.0, 46.6, "ON / OFF", 1.3, "#cfd8dc")
    P.silk(52.0, 30.0, "DC jack", 1.2, "#424242")
    P.silk(29.0, 58.6, "micro:Driver  (DFRobot DFR0548)", 2.0, "#ffffff")
    P.silk(29.0, 61.0, "micro:bit stands in this socket - display facing out", 1.3, "#ffca28", weight="normal")
    P.silk(3.8, 8.4, "I2C", 1.3, "#cfd8dc")

    def p(name):
        if name.startswith("PWR"):
            u, v = PWR[name[3:]]
            return P.pt(u + 1.4, v)
        if name.startswith("M"):
            return P.pt(MOT_U[name], MOT_V - 0.6)
        hdr, col = name.split(".")
        if hdr.startswith("S"):
            return P.pt(SV_U[col], SV_V_ROW[hdr])
        return P.pt(IO_U[col], IO_V[hdr])
    P.p = p


def plug(x, y, w, h):
    """Black housing of a Dupont / servo plug sitting on header pins."""
    e(f'<rect x="{x:.1f}" y="{y:.1f}" width="{w:.1f}" height="{h:.1f}" rx="2" fill="#1c1c1c" stroke="#000" '
      f'stroke-width="0.8" fill-opacity="0.92"/>')


def dot(x, y, col):
    e(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="3.6" fill="{col}" stroke="#fff" stroke-width="1"/>')


def sg90(P):
    """SG90 seen from the horn side: shaft at (0, 0), case towards +v, cable out of the +v end."""
    P.open()
    R(-6.1, -10.7, 12.2, 32.4, "#1565c0", 1.0, "#0d3c78", 0.3)
    for v in (-8.4, 19.4):
        C(0, v, 1.0, BG, "#0d3c78", 0.2)
    R(-6.1, -5.9, 12.2, 22.8, "url(#gServo)", 0.8, "#0d3c78", 0.3)
    C(0, 0, 5.9, "#1e88e5", "#0d47a1", 0.3)
    C(-0.2, 7.0, 2.6, "#1e88e5", "#0d47a1", 0.25)
    e('<path d="M-2.9,0 L-2.0,-15 A2,2 0 0 1 2.0,-15 L2.9,0 Z" fill="#fafafa" stroke="#9e9e9e" stroke-width="0.25"/>')
    C(0, 0, 3.6, "#fafafa", "#9e9e9e", 0.25)
    C(0, 0, 1.0, "#9e9e9e")
    P.close()
    P.silk(0, 12.5, "SG90", 2.0, "#e3f2fd")
    P.cable = P.pt(0, 22.0)


def buck(P, amps):
    P.open()
    R(0, 0, 43, 21, "url(#gBuck)", 1.0, "#1b5e20", 0.3)
    R(14, 4.5, 12, 12, "#1f1f1f", 0.8)
    for i in range(8):
        Ln(15.5 + i * 1.3, 6, 15.5 + i * 1.3, 15, "#616161", 0.35)
    R(6, 11.5, 4.5, 6, "#1565c0", 0.4)
    C(8.25, 14.5, 1.4, "#d4a017", "#8d6e00", 0.2)
    for u, v in ((2.2, 4), (2.2, 17), (40.8, 4), (40.8, 17)):
        C(u, v, 1.6, "#cfd8dc", "#78909c", 0.25)
        C(u, v, 0.7, "#90a4ae")
    P.close()
    P.silk(4.6, 4.0, "IN+", 1.5, "#ffffff", "start")
    P.silk(4.6, 17.0, "IN−", 1.5, "#ffffff", "start")
    P.silk(38.4, 4.0, "OUT+", 1.5, "#ffffff", "end")
    P.silk(38.4, 17.0, "OUT−", 1.5, "#ffffff", "end")
    P.silk(21.5, 19.3, f"set to 5.0 V · {amps}", 1.25, "#c8e6c9", "middle", "normal")
    P.pin = {"IN+": P.pt(2.2, 4), "IN-": P.pt(2.2, 17), "OUT+": P.pt(40.8, 4), "OUT-": P.pt(40.8, 17)}


def microbit_front(P):
    """BBC micro:bit V2 seen from the front (display side)."""
    P.open()
    R(0, 0, 51.6, 42.0, "url(#gMb)", 2.5, "#000", 0.3)
    for u in (5.4, 46.2):
        C(u, 38.0, 3.2, BG, "#c9a227", 0.6)
    for i in range(5):
        for j in range(5):
            R(17.1 + i * 3.9, 11.6 + j * 3.9, 1.2, 1.8, "#ff3d00", 0.2)
    for u, s in ((7.2, "A"), (44.4, "B")):
        R(u - 3.0, 18.0, 6.0, 6.0, "#424242", 0.6)
        C(u, 21.0, 1.8, "#212121", "#757575", 0.2)
    R(23.0, 3.0, 5.6, 3.6, "#c9a227", 1.8, None)
    R(0.6, 36.4, 50.4, 5.6, "#c9a227", 0.3)
    for i in range(26):
        R(1.2 + i * 1.94, 36.6, 1.1, 5.2, "#e0b84a")
    P.close()
    P.silk(7.2, 26.8, "A", 2.4, "#ffffff")
    P.silk(44.4, 26.8, "B", 2.4, "#ffffff")
    P.silk(25.8, 8.6, "touch logo", 1.4, "#cfd8dc", weight="normal")
    P.silk(25.8, 33.6, "speaker + microphone on the back · USB on the top edge", 1.25, "#cfd8dc", weight="normal")


def offset_path(pts, d):
    out = []
    n = len(pts)
    for i in range(n):
        segs = []
        if i > 0:
            segs.append((pts[i - 1], pts[i]))
        if i < n - 1:
            segs.append((pts[i], pts[i + 1]))
        nrm = []
        for (x0, y0), (x1, y1) in segs:
            L = math.hypot(x1 - x0, y1 - y0) or 1
            nrm.append(((y1 - y0) / L, -(x1 - x0) / L))
        if len(nrm) == 1:
            nx, ny = nrm[0]
            out.append((pts[i][0] + nx * d, pts[i][1] + ny * d))
        else:
            (ax, ay), (bx, by) = nrm
            mx, my = ax + bx, ay + by
            k = d / max(1e-9, (mx * ax + my * ay))
            out.append((pts[i][0] + mx * k, pts[i][1] + my * k))
    return out


def servo_cable(path, offs=(-5.2, 0.0, 5.2), cols=(SV_G, SV_V, SV_S)):
    for d, c in zip(offs, cols):
        wire(offset_path(path, d), c, w=4.2, r=9)


def panel(x0, y0, w, h, title):
    e(f'<rect x="{x0}" y="{y0}" width="{w}" height="{h}" rx="10" fill="#ffffff" stroke="#cfd8dc" stroke-width="2"/>')
    text(x0 + 20, y0 + 28, title, 17, "start", "bold", "#e65100")


def draw(cfg, svg_path, png_path):
    svg.clear()
    e(f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}">')
    e(wp.DEFS)
    e("""<defs>
<linearGradient id="gMdrv" x1="0" y1="0" x2="1" y2="1"><stop offset="0" stop-color="#2b2f36"/><stop offset="1" stop-color="#121418"/></linearGradient>
<linearGradient id="gMb" x1="0" y1="0" x2="1" y2="1"><stop offset="0" stop-color="#3a3f47"/><stop offset="1" stop-color="#16181c"/></linearGradient>
<linearGradient id="gTermG" x1="0" y1="0" x2="0" y2="1"><stop offset="0" stop-color="#66bb6a"/><stop offset="1" stop-color="#2e7d32"/></linearGradient>
<linearGradient id="gServo" x1="0" y1="0" x2="1" y2="0"><stop offset="0" stop-color="#1976d2"/><stop offset=".5" stop-color="#42a5f5"/><stop offset="1" stop-color="#1565c0"/></linearGradient>
<linearGradient id="gBuck" x1="0" y1="0" x2="1" y2="1"><stop offset="0" stop-color="#43a047"/><stop offset="1" stop-color="#1b5e20"/></linearGradient>
</defs>""")
    e(f'<rect width="{W}" height="{H}" fill="{BG}"/>')
    text(40, 38, f"{cfg['title']} (micro:bit) — Wiring Diagram", 30, "start", "bold", "#e65100")
    text(40, 70, "Parts drawn from above, pins in their real places. Black plugs = Dupont / servo plug on header pins "
         "· grey dots = wires soldered together · wires that only cross are not connected", 15, "start", "normal",
         "#546e7a")

    K = 9.0
    BX, BY = 590, 560
    B = Part(BX, BY, K)
    board(B)
    used = []

    # ------------------------------------------------------------------ servos on S1..S8
    servos = cfg.get("servos", [])
    n = len(servos)
    if n:
        lane0 = BX + 22.0 * K
        lanes = {s: lane0 + (8 - int(s[1:])) * 2.3 * K for s, _ in servos}           # S8 nearest, S1 farthest
        xs0, xs1 = 150, 1300 if not cfg.get("motors") else 960
        order = sorted(servos, key=lambda t: lanes[t[0]])                           # left -> right
        step = (xs1 - xs0) / max(1, n - 1) if n > 1 else 0
        sx = {s: (xs0 + i * step if n > 1 else (xs0 + xs1) / 2) for i, (s, _) in enumerate(order)}
        ytop = 225
        left = [s for s, _ in order if sx[s] <= lanes[s]]
        right = [s for s, _ in order if sx[s] > lanes[s]]
        lev = {}
        y_hi, y_lo = 372, BY - 30
        for grp, rev in ((left, True), (right, False)):
            seq = sorted(grp, key=lambda s: lanes[s], reverse=rev)                    # inner first = highest
            for i, s in enumerate(seq):
                lev[s] = y_hi + i * (y_lo - y_hi) / max(1, max(len(left), len(right)) - 0.5)
        for s, lab in servos:
            S = Part(sx[s], ytop, 4.6)
            sg90(S)
            text(sx[s], ytop - 118, lab[0], 15, "middle", "bold", "#263238")
            if len(lab) > 1 and lab[1]:
                text(sx[s], ytop - 100, lab[1], 13, "middle", "normal", "#546e7a")
            e(f'<circle cx="{sx[s] + 30:.1f}" cy="{ytop - 40:.1f}" r="13" fill="#263238"/>')
            text(sx[s] + 30, ytop - 39.5, s, 12, "middle", "bold", "#fff")
            cx, cy = S.cable
            gx, gy = B.p(f"{s}.G")
            sx_, _ = B.p(f"{s}.S")
            plug(gx - 1.6 * K, gy - 1.3 * K, (sx_ - gx) + 3.2 * K, 2.6 * K)
            path = [(cx, cy), (cx, lev[s]), (lanes[s], lev[s]), (lanes[s], gy), (sx_ + 1.4 * K, gy)]
            # the three wires end on G / VIN / S: draw the cable, then the contacts
            servo_cable(path, offs=(5.2, 0.0, -5.2) if sx[s] <= lanes[s] else (-5.2, 0.0, 5.2),
                        cols=(SV_G, SV_V, SV_S))
            for col, c in (("G", SV_G), ("VIN", SV_V), ("S", SV_S)):
                dot(*B.p(f"{s}.{col}"), c)
            used.append(s)

    # ------------------------------------------------------------------ TT motors on M1..M4
    motors = cfg.get("motors", [])
    if motors:
        mx0 = 1100
        y = 112
        idx = 0
        order = sorted(motors, key=lambda m: -MOT_U[m[0] + "+"])                       # M1 (right) first
        for k, (ch, labels) in enumerate(order):
            pp, pn = B.p(ch + "+"), B.p(ch + "-")
            lv = BY - 26 - k * 30
            xr = mx0 - 40 - k * 14
            for j, lab in enumerate(labels):
                Pm = Part(mx0 + 40, y, 3.0)
                tt_motor(Pm)
                text(mx0 + 40 + 66 * 3.0 + 12, y + 22, lab, 14, "start", "bold", "#263238")
                text(mx0 + 40 + 66 * 3.0 + 12, y + 40, f"{ch}{' (parallel)' if len(labels) > 1 else ''}", 12.5,
                     "start", "normal", "#546e7a")
                a, b = Pm.pin["+"], Pm.pin["-"]
                if j == 0:
                    wire([pp, (pp[0], lv), (xr, lv), (xr, a[1]), a], M_RED, "bare", None, w=4.2)
                    wire([pn, (pn[0], lv + 12), (xr - 8, lv + 12), (xr - 8, b[1]), b], M_BLK, "bare", None, w=4.2)
                    first = (xr, a[1]), (xr - 8, b[1])
                else:
                    wire([first[0], (xr, a[1]), a], M_RED, None, None, w=4.2)
                    wire([first[1], (xr - 8, b[1]), b], M_BLK, None, None, w=4.2)
                    wp.joint(*first[0])
                    wp.joint(*first[1])
                    first = (xr, a[1]), (xr - 8, b[1])
                y += 92
                idx += 1
            used.append(ch)

    # ------------------------------------------------------------------ HC-SR04P on P1 / P2 (+ 3V3 / GND)
    if cfg.get("sonar"):
        Ps = Part(70, 640, 5.0)
        sr04(Ps)
        text(70 + 22.5 * 5, 596, cfg["sonar"], 16, "middle", "bold", "#263238")
        text(70 + 22.5 * 5, 616, "3.3 V version: HC-SR04P or RCWL-1601", 12.5, "middle", "normal", "#546e7a")
        conn = [("VCC", "P8.3V3", V33), ("TRIG", "P1.P", TRIG), ("ECHO", "P2.P", ECHO), ("GND", "P0.G", GND)]
        for i, (pin, dst, col) in enumerate(conn):
            a = Ps.pin[pin]
            b = B.p(dst)
            yk = 790 + i * 0 + (3 - i) * 0
            lx = BX - 24 - (i * 14)
            y_row = b[1]
            pts = [a, (a[0], 800 + i * 16), (lx, 800 + i * 16), (lx, y_row), (b[0], y_row)]
            wire(pts, col, "dup", None, w=4.2)
            dot(*b, col)
        used += ["P1", "P2"]

    # ------------------------------------------------------------------ line sensors
    for i, (pin, lab) in enumerate(cfg.get("line", [])):
        Pt = Part(60, 940 + i * 92, 4.2)
        tcrt(Pt)
        text(60 + 16 * 4.2, 940 + i * 92 - 12, f"TCRT5000 {lab}", 13.5, "middle", "bold", "#263238")
        col = LINE_COL[i % len(LINE_COL)]
        b = B.p(f"{pin}.P")
        a = Pt.pin["OUT"]
        lx = BX - 80 - i * 14
        wire([a, (lx, a[1]), (lx, b[1]), b], col, "dup", None, w=4.0)
        dot(*b, col)
        g3 = B.p(f"{pin}.3V3")
        gg = B.p(f"{pin}.G")
        dot(*g3, V33)
        dot(*gg, GND)
        a2, a3 = Pt.pin["VCC"], Pt.pin["GND"]
        wire([a2, (a2[0] + 18, a2[1])], V33, "dup", None, w=3.6)
        wire([a3, (a3[0] + 18, a3[1])], GND, "dup", None, w=3.6)
        text(a2[0] + 24, a2[1], f"3V3 / GND from the {pin} row", 11.5, "start", "normal", "#546e7a")
        used.append(pin)

    # ------------------------------------------------------------------ extra servo on a P header
    if cfg.get("extra_servo"):
        pin, lab, sub = cfg["extra_servo"]
        S = Part(270, 1015, 4.6, rot=180)
        sg90(S)
        text(270, 1135, lab, 15, "middle", "bold", "#263238")
        text(270, 1153, sub, 12.5, "middle", "normal", "#546e7a")
        cx, cy = S.cable
        b = B.p(f"{pin}.P")
        wire([(cx + 5, cy), (cx + 5, 960), (BX - 120, 960), (BX - 120, b[1] + 0), b], SV_S, None, "dup", w=4.2)
        dot(*b, SV_S)
        used.append(pin)
        S.cable_rv = (cx, cy), (cx - 5, cy)

    # ------------------------------------------------------------------ power
    Pb = Part(60, 1305, 3.0)
    battery(Pb)
    text(60 + 38.5 * 3, 1305 + 41 * 3 + 24, "Battery holder 2 × 18650 (7.4 V)", 16, "middle", "bold", "#263238")
    bp = (60 + 77 * 3, 1305 + 10.6 * 3)
    bn = (60 + 77 * 3, 1305 + 29.6 * 3)
    top_tab, bot_tab = rocker(440, 1235)
    text(372, 1235, "power", 14, "end", "bold", "#263238")
    text(372, 1253, "switch", 14, "end", "bold", "#263238")
    Pk = Part(700, 1340, 5.0)
    buck(Pk, cfg.get("buck_amps", "3 A"))
    text(700 + 21.5 * 5, 1340 - 18, cfg.get("buck", "5 V buck converter (3 A or more)"), 15, "middle", "bold",
         "#263238")
    wire([bp, (bp[0] + 40, bp[1]), (bp[0] + 40, bot_tab[1] + 40), (bot_tab[0], bot_tab[1] + 40), bot_tab], BAT,
         None, None)
    wire([top_tab, (top_tab[0], top_tab[1] - 26), (600, top_tab[1] - 26), (600, Pk.pin["IN+"][1]),
          Pk.pin["IN+"]], BAT, None, None)
    wp.tag(600, 1240, "7.4 V switched", BAT)
    wire([bn, (bn[0] + 60, bn[1]), (bn[0] + 60, 1500), (650, 1500), (650, Pk.pin["IN-"][1]), Pk.pin["IN-"]], GND,
         None, None)
    op, on = Pk.pin["OUT+"], Pk.pin["OUT-"]
    pp, pn = B.p("PWR+"), B.p("PWR-")
    xr = BX + 58 * K + 58
    wire([op, (xr, op[1]), (xr, pp[1]), pp], V5, None, "bare")
    wire([on, (xr + 18, on[1]), (xr + 18, pn[1]), pn], GND, None, "bare")
    wp.tag(xr + 9, 1000, "5 V in", V5)
    if cfg.get("extra_servo"):
        (c_s, c_v) = S.cable_rv
        jx, jy = xr, 1180
        wire([c_v, (c_v[0], 1180), (jx, 1180)], SV_V, None, None, w=4.2)
        wire([c_s, (c_s[0], 1196), (jx + 18, 1196)], SV_G, None, None, w=4.2)
        wp.joint(jx, 1180)
        wp.joint(jx + 18, 1196)
        text(c_v[0] + 14, 1170, f"{lab} servo red / brown → 5 V / GND (solder to the buck output wires)", 12,
             "start", "normal", "#546e7a")

    # micro:bit front view
    Pm = Part(1222, 1215, 4.4)
    microbit_front(Pm)
    text(1222 + 25.8 * 4.4, 1195, "BBC micro:bit V2 (front)", 16, "middle", "bold", "#263238")
    text(1222 + 25.8 * 4.4, 1215 + 42 * 4.4 + 22, "plugs into the socket,", 12.5, "middle", "normal", "#546e7a")
    text(1222 + 25.8 * 4.4, 1215 + 42 * 4.4 + 40, "display facing away from the board", 12.5, "middle", "normal",
         "#546e7a")

    # ------------------------------------------------------------------ panels (right column)
    px, pw = 1480, 490
    y = 100
    ylist = cfg.get("map_lines", [])
    if ylist:
        h = 50 + 23 * len(ylist)
        panel(px, y, pw, h, cfg.get("map_title", "WHICH PIN IS WHICH"))
        for i, ln in enumerate(ylist):
            text(px + 20, y + 60 + i * 23, ln, 13.5, "start", "normal", "#37474f")
        y += h + 18
    rows = [(BAT, "7.4 V battery + (after the switch)"), (GND, "GND / battery − / motor −"),
            (V5, "5 V buck OUT+ → micro:Driver power +"), (V33, "3.3 V from the P-header (sensors)")]
    if servos or cfg.get("extra_servo"):
        rows += [(SV_G, "servo brown → G"), (SV_V, "servo red → VIN"), (SV_S, "servo orange → S")]
    if cfg.get("sonar"):
        rows += [(TRIG, "HC-SR04P TRIG ← P1"), (ECHO, "HC-SR04P ECHO → P2")]
    if motors:
        rows += [(M_RED, "motor red → M+"), (M_BLK, "motor black → M−")]
    for i, (pin, lab) in enumerate(cfg.get("line", [])):
        rows.append((LINE_COL[i % len(LINE_COL)], f"line sensor {lab} OUT → {pin}"))
    h = 50 + 26 * len(rows)
    panel(px, y, pw, h, "WIRE COLOURS")
    for i, (c, txt) in enumerate(rows):
        x, yy = px + 22, y + 58 + i * 26
        e(f'<line x1="{x}" y1="{yy}" x2="{x + 34}" y2="{yy}" stroke="{darker(c)}" stroke-width="7" stroke-linecap="round"/>')
        e(f'<line x1="{x}" y1="{yy}" x2="{x + 34}" y2="{yy}" stroke="{c}" stroke-width="4" stroke-linecap="round"/>')
        text(x + 46, yy, txt, 13, "start", "normal", "#37474f")
    y += h + 18
    notes = ["1. Set the buck converter to 5.0 V with a multimeter BEFORE",
             "    connecting it. Its output goes to the micro:Driver power",
             "    terminal (3.5–5.5 V only!): it feeds servos, motors, micro:bit.",
             "2. Servo plugs: brown on G, red on VIN, orange on S.",
             "3. Sensors run on 3V3 from the P-header: micro:bit pins take",
             "    3.3 V only - never 5 V.",
             "4. Leave the board's own ON / OFF switch on ON.",
             "5. Flash the .hex over USB (micro:bit top edge)."]
    notes += cfg.get("notes", [])
    h = 50 + 22 * len(notes)
    panel(px, y, pw, h, "IMPORTANT")
    for i, ln in enumerate(notes):
        text(px + 20, y + 60 + i * 22, ln, 13, "start", "normal", "#37474f")
    e("</svg>")
    with open(svg_path, "w", encoding="utf-8") as f:
        f.write("\n".join(svg))
    print("wrote", svg_path)
    to_png(svg_path, png_path)


def to_png(svg_path, png_path):
    exe = next((c for c in CHROME if os.path.exists(c)), None)
    if not exe:
        print("(no Chrome/Edge found - PNG not updated)")
        return
    d = os.path.dirname(svg_path)
    html = os.path.join(d, "_wiring.html")
    with open(html, "w", encoding="utf-8") as f:
        f.write(f"<html><body style='margin:0'><img src='{os.path.basename(svg_path)}' width='{W}' height='{H}'>"
                "</body></html>")
    tmp = os.path.join(d, "_wiring_full.png")
    subprocess.run([exe, "--headless=new", "--disable-gpu", "--hide-scrollbars", "--force-device-scale-factor=1",
                    "--allow-file-access-from-files", f"--window-size={W + 40},{H + 200}",
                    f"--screenshot={tmp}", "file:///" + html.replace("\\", "/")],
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=120)
    from PIL import Image
    Image.open(tmp).crop((0, 0, W, H)).convert("RGB").save(png_path, optimize=True)
    os.remove(tmp)
    os.remove(html)
    print("wrote", png_path)
