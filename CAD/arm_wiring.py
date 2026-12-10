#!/usr/bin/env python3
"""Draws Images/arm_wiring_diagram.svg and .png - NAFSAN ARM R1, micro:bit edition.

Run:  python arm_wiring.py      (the PNG needs Chrome or Edge, the SVG does not)
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import mb_wiring  # noqa: E402

ROOT = os.path.dirname(HERE)
CFG = {
    "title": "NAFSAN ARM R1",
    "servos": [("S1", ("BASE", "MG90S")), ("S2", ("SHOULDER", "MG90S")), ("S3", ("ELBOW", "MG90S")),
               ("S4", ("WRIST", "MG90S")), ("S5", ("GRIPPER", "SG90"))],
    "buck_amps": "3 A",
    "map_title": "WHICH SERVO IS WHICH",
    "map_lines": ["S1 base       - under the lid, turns the turntable",
                  "S2 shoulder   - on the tower of the turntable",
                  "S3 elbow      - at the end of the upper arm",
                  "S4 wrist      - at the end of the forearm",
                  "S5 gripper    - in the hand (geared jaws)",
                  "Servo plugs: brown → G, red → VIN, orange → S.",
                  "No sensors to wire: Bluetooth and the speaker",
                  "are built into the micro:bit V2."],
}

if __name__ == "__main__":
    mb_wiring.draw(CFG, os.path.join(ROOT, "Images", "arm_wiring_diagram.svg"),
                   os.path.join(ROOT, "Images", "arm_wiring_diagram.png"))
