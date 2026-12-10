#!/usr/bin/env python3
"""Builds NafsanArm_Controller.html - the phone app of NAFSAN ARM R1 (micro:bit edition).

Web Bluetooth app: open it in Chrome on Android (or Bluefy on iPhone), tap CONNECT, pick your
"BBC micro:bit". Drag a slider and the arm follows; when you let go, the sliders follow the arm
(home, demo, play) from the telemetry line "T,base,shoulder,elbow,wrist,gripper,poses,mode".
Run:  python build_app.py
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "Common"))
import mb_app  # noqa: E402

T = lambda t, c, cls="purple", st=None: {"text": t, "tap": c, "cls": cls, "status": st}  # noqa: E731


def joint(i, label, lo, hi, cmd, show="#°"):
    return ("slider", {"id": i, "label": label, "min": lo, "max": hi, "value": 90 if i != "grip" else 50,
                       "cmd": cmd + "#", "show": show, "throttle": True})


CFG = {
    "title": "NAFSAN ARM R1", "sub": "3D-printed robot arm · micro:bit edition", "accent": "#ff6d00",
    "tele": "Drag a slider: the arm follows",
    "byeCmd": "X",
    "teleParse": {"prefix": "T", "sliders": ["base", "shoulder", "elbow", "wrist", "grip"],
                  "text": "Poses recorded: {5}  ·  {6}",
                  "names": {"6": {"M": "manual", "P": "playing", "D": "demo", "T": "joint test"}}},
    "items": [
        ("sec", "Joints"),
        joint("base", "Base", 0, 180, "b"),
        joint("shoulder", "Shoulder", 5, 175, "s"),
        joint("elbow", "Elbow", 30, 178, "e"),
        joint("wrist", "Wrist", 5, 175, "w"),
        joint("grip", "Gripper", 0, 100, "g", "# %"),
        ("slider", {"id": "spd", "label": "Speed", "min": 1, "max": 9, "value": 5, "cmd": "v#", "sendOnConnect": True}),
        ("row", [T("HOME", "H", "big acc"), T("OPEN", "O", "big green"), T("CLOSE", "C", "big green")]),
        ("sec", "Record and play"),
        ("row", [T("RECORD POSE", "R", st="Pose recorded"), T("PLAY / STOP", "P"), T("CLEAR POSES", "Z")]),
        ("sec", "Demo and setup"),
        ("row", [T("DEMO", "D", "cyan", "Pick-and-place demo (cube on its spot!)"),
                 T("JOINT TEST", "T", "grey", "Joint test: base left, shoulder back, elbow up, wrist up, gripper opens"),
                 T("STOP", "X", "red", "Stopped")]),
        ("row", [T("CALIBRATE", "K", "grey", "Calibrate: every servo to 90° (for fitting the horns)")]),
    ],
    "note": "Every move is checked by the arm first: a pose that would hit the table, the base or the arm "
            "itself is refused with a low beep.<br>Android: Chrome · iPhone: Bluefy browser.<br>"
            "micro:bit buttons: A = home · B = demo · A+B = record pose",
}

if __name__ == "__main__":
    out = os.path.join(HERE, "NafsanArm_Controller.html")
    mb_app.build(CFG, out)
    mb_app.screenshot(out, os.path.join(HERE, "..", "Images", "phone_app.png"), 1300)
