#!/usr/bin/env python3
"""Shared 3D model of the micro:bit electronics used by every NAFSAN micro:bit robot.

    DFRobot micro:Driver - "Micro:bit Driver Expansion Board" (SKU DFR0548) + BBC micro:bit V2

The board (58 x 63 mm, 4 x M3 corner holes) has the micro:bit standing upright in an edge-connector
socket along one 58 mm edge, LED display facing OUT of the board.  Board frame used here:

    x : across the board (-29 .. +29)      socket edge at y = -31.5, motor terminals at y = +31.5
    y : along the board  (-31.5 .. +31.5)  power terminal, DC jack and ON/OFF switch on the +x edge
    z : 0 = underside of the PCB            micro:bit top edge at z = MB_TOP

Every function takes a placement (cx, cy, z, rot): the board centre in robot coordinates, the height
of the PCB underside and a rotation about z in degrees (rot = 0: display faces -y).

Positions come from DFRobot's board drawing (wiki DFR0548).  Clones of this board (same pinout,
"micro:bit Driver Expansion Board") vary by a millimetre or two, so the printed parts hold the board
on 4 corner pads with an M3 screw or foam tape, never in a tight pocket.
"""
import math

import numpy as np
from manifold3d import Manifold, OpType

BOARD_W, BOARD_D, PCB_T = 58.0, 63.0, 1.6            # DFR0548 outline (x, y) and PCB thickness
HOLES = [(sx * 25.2, sy * 27.9) for sx in (-1, 1) for sy in (-1, 1)]   # M3 holes (from the drawing)
SOCKET_Y = -20.1                                       # centre line of the micro:bit socket slot
SOCKET = (57.0, 7.0, 10.0)                             # socket body: length, width, height above PCB
MB_W, MB_H, MB_PCB = 51.6, 42.0, 1.6                   # BBC micro:bit outline (width, height), PCB
MB_INSERT = 5.6                                        # edge connector inside the socket
MB_Z0 = PCB_T + SOCKET[2] - MB_INSERT                  # micro:bit bottom edge, from the PCB underside
MB_TOP = MB_Z0 + MB_H                                  # micro:bit top edge (about 48 mm)
MB_FRONT = 3.6                                         # buttons A / B stick out this far at the front
MB_BACK = 5.0                                          # USB socket / battery plug at the back
LED_PITCH, LED_W = 3.9, 1.2                            # 5 x 5 LED matrix
LED_CW = 21.5                                          # LED matrix centre, height above micro:bit bottom
BTN_U, BTN_W = 18.6, 21.5                              # buttons A (u = -18.6) and B (u = +18.6)
USB_U = -3.0                                           # micro-USB, on the back, top edge
SERVO_TOP = 24.0                                       # servo plugs on the pin headers: top above PCB
TERM_TOP = 12.0                                        # screw terminals / DC jack: top above PCB


def _box(x0, x1, y0, y1, z0, z1):
    return Manifold.cube((x1 - x0, y1 - y0, z1 - z0)).translate((x0, y0, z0))


def _cyl_z(x, y, z0, z1, r, seg=24):
    return Manifold.cylinder(z1 - z0, r, r, seg).translate((x, y, z0))


def _union(parts):
    parts = [p for p in parts if p is not None and not p.is_empty()]
    return Manifold.batch_boolean(parts, Manifold.OpType.Add) if hasattr(Manifold, "OpType") else \
        _reduce(parts)


def _reduce(parts):
    out = parts[0]
    for p in parts[1:]:
        out = out + p
    return out


def _place(m, cx, cy, z, rot):
    return m.rotate((0, 0, rot)).translate((cx, cy, z))


def local_parts():
    """Board + micro:bit in the board frame: dict group -> Manifold (colour groups for the pictures)."""
    hw = BOARD_W / 2, BOARD_D / 2
    pcb = _box(-hw[0], hw[0], -hw[1], hw[1], 0, PCB_T)
    for hx, hy in HOLES:
        pcb = pcb - _cyl_z(hx, hy, -1, PCB_T + 1, 1.6)
    chips = [_box(-6, 2, -8, 4, PCB_T, PCB_T + 1.6),                     # PCA9685
             _box(-1, 5, 8, 14, PCB_T, PCB_T + 1.2), _box(7, 13, 8, 14, PCB_T, PCB_T + 1.2)]   # 2 x HR8833
    pins = [_box(-29, -20.6, -11.5, 12.0, PCB_T, PCB_T + 8.5),           # micro:bit I/O header P0..P16 (G 3V3 P)
            _box(-29, -24.0, 12.5, 23.5, PCB_T, PCB_T + 8.5),            # I2C header
            _box(-17.6, -9.0, -11.5, 10.0, PCB_T, PCB_T + 8.5)]          # servo header S1..S8 (G VIN S)
    term = [_box(-20.5, 20.5, 25.5, 32.6, PCB_T, PCB_T + 10.0),          # motor screw terminals M1..M4
            _box(17.5, 29.0, 10.8, 21.0, PCB_T, PCB_T + 10.0)]           # power input screw terminal
    black = [_box(17.0, 30.2, -0.5, 9.6, PCB_T, PCB_T + 11.0),           # DC jack
             _box(18.0, 29.0, -13.3, -1.8, PCB_T, PCB_T + 5.0),          # slide switch
             _box(29.0, 33.0, -8.6, -6.0, PCB_T + 1.5, PCB_T + 4.0),     # its lever
             _box(-SOCKET[0] / 2, SOCKET[0] / 2, SOCKET_Y - SOCKET[1] / 2, SOCKET_Y + SOCKET[1] / 2,
                  PCB_T, PCB_T + SOCKET[2])]                             # micro:bit socket
    y0 = SOCKET_Y - MB_PCB / 2
    mb = _box(-MB_W / 2, MB_W / 2, y0, y0 + MB_PCB, MB_Z0, MB_TOP)
    for sx in (-1, 1):                                                   # the two big round holes ("rings")
        mb = mb - Manifold.cylinder(MB_PCB + 2, 3.4, 3.4, 24).rotate((-90, 0, 0)).translate(
            (sx * 20.5, y0 - 1, MB_Z0 + 3.4 + 0.8))
    leds = []
    for i in range(5):
        for j in range(5):
            u = (i - 2) * LED_PITCH
            w = LED_CW + (j - 2) * LED_PITCH
            leds.append(_box(u - LED_W / 2, u + LED_W / 2, y0 - 0.6, y0, MB_Z0 + w - 0.9, MB_Z0 + w + 0.9))
    btn = [_box(su * BTN_U - 3.0, su * BTN_U + 3.0, y0 - 2.0, y0, MB_Z0 + BTN_W - 3.0, MB_Z0 + BTN_W + 3.0)
           for su in (-1, 1)]
    caps = [Manifold.cylinder(MB_FRONT - 2.0, 1.7, 1.7, 20).rotate((90, 0, 0)).translate(
        (su * BTN_U, y0 - 2.0, MB_Z0 + BTN_W)) for su in (-1, 1)]
    back = [_box(USB_U - 4.0, USB_U + 4.0, y0 + MB_PCB, y0 + MB_PCB + 3.0, MB_TOP - 5.5, MB_TOP),   # micro-USB
            _box(10.0, 16.0, y0 + MB_PCB, y0 + MB_PCB + MB_BACK, MB_TOP - 7.5, MB_TOP - 1.0),       # battery plug
            _box(-8.0, 6.0, y0 + MB_PCB, y0 + MB_PCB + 1.2, MB_Z0 + 12, MB_Z0 + 26)]                 # chips
    gold = _box(-MB_W / 2 + 1, MB_W / 2 - 1, y0 - 0.05, y0 + MB_PCB + 0.05, MB_Z0 + 0.5, MB_Z0 + MB_INSERT)
    return {"mdrv_pcb": _union([pcb] + chips), "mdrv_pins": _union(pins), "mdrv_term": _union(term),
            "mdrv_black": _union(black), "microbit": _union([mb] + back), "mb_leds": _union(leds),
            "mb_buttons": _union(btn + caps), "mb_gold": gold}


def colours():
    return {"mdrv_pcb": (28, 30, 36), "mdrv_pins": (25, 25, 28), "mdrv_term": (40, 150, 75),
            "mdrv_black": (35, 35, 38), "microbit": (30, 32, 38), "mb_leds": (235, 40, 30),
            "mb_buttons": (60, 60, 64), "mb_gold": (215, 170, 60)}


def parts(cx, cy, z, rot=0.0):
    """Board + micro:bit placed in robot coordinates: list of (group, Manifold)."""
    return [(g, _place(m, cx, cy, z, rot)) for g, m in local_parts().items()]


def envelope(cx, cy, z, rot=0.0, plugs=True):
    """Space the electronics need (with the servo plugs and the micro:bit) - for fit tests."""
    hw = BOARD_W / 2, BOARD_D / 2
    m = [_box(-hw[0], hw[0], -hw[1], hw[1], 0, PCB_T + TERM_TOP),
         _box(-MB_W / 2 - 0.5, MB_W / 2 + 0.5, SOCKET_Y - MB_PCB / 2 - MB_FRONT,
              SOCKET_Y + MB_PCB / 2 + MB_BACK, 0, MB_TOP)]
    if plugs:
        m.append(_box(-29, -9, -11.5, 12.0, PCB_T, PCB_T + SERVO_TOP))
    return _place(_union(m), cx, cy, z, rot)


def to_robot(u, v, w, cx, cy, z, rot=0.0):
    """A point of the board frame in robot coordinates."""
    a = math.radians(rot)
    return np.array([cx + u * math.cos(a) - v * math.sin(a), cy + u * math.sin(a) + v * math.cos(a), z + w])


def window_cutter(cx, cy, z, rot=0.0, depth=40.0, w0=None, w1=None, margin=1.5):
    """A box that cuts a viewing window in front of the micro:bit (display, buttons A / B and logo).

    It starts at the front face of the micro:bit and goes `depth` mm out (towards -y of the board).
    w0 / w1: window bottom / top, measured from the PCB underside (default: socket top .. micro:bit top).
    """
    w0 = PCB_T + SOCKET[2] + 1.0 if w0 is None else w0
    w1 = MB_TOP + 1.0 if w1 is None else w1
    y_face = SOCKET_Y - MB_PCB / 2 - MB_FRONT
    m = _box(-MB_W / 2 - margin, MB_W / 2 + margin, y_face - depth, y_face + 0.5, w0, w1)
    return _place(m, cx, cy, z, rot)


def slot_cutter(cx, cy, z, rot=0.0, z_from=None, z_to=None, gap=1.0):
    """A vertical slot the micro:bit can stand up through (roof / lid), with room for the buttons
    in front and the USB plug behind."""
    z_from = MB_Z0 if z_from is None else z_from
    z_to = MB_TOP + 60 if z_to is None else z_to
    y0 = SOCKET_Y - MB_PCB / 2 - MB_FRONT - gap
    y1 = SOCKET_Y + MB_PCB / 2 + MB_BACK + gap
    m = _box(-MB_W / 2 - gap, MB_W / 2 + gap, y0, y1, z_from, z_to)
    return _place(m, cx, cy, z, rot)


def usb_cutter(cx, cy, z, rot=0.0, z_to=None):
    """Hole above the micro:bit's USB socket, so a cable plugs in from above."""
    y0 = SOCKET_Y + MB_PCB / 2 - 1.0
    m = _box(USB_U - 7.0, USB_U + 7.0, y0 - 1.0, y0 + 9.0, MB_TOP - 6.0, (z_to or MB_TOP + 60) - z)
    return _place(m, cx, cy, z, rot)


def pad_points(cx, cy, rot=0.0):
    """Robot xy of the 4 corner holes (pads / screws go here)."""
    return [tuple(to_robot(hx, hy, 0, cx, cy, 0, rot)[:2]) for hx, hy in HOLES]


if __name__ == "__main__":
    for g, m in parts(0, 0, 0):
        b = m.bounding_box()
        print(f"{g:12s} vol {m.volume():8.0f}  bbox {np.round(b, 1)}")
    print("micro:bit top above PCB underside:", MB_TOP)
