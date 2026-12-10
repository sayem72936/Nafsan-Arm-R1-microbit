#!/usr/bin/env python3
"""NAFSAN ARM R1 - 3D animation video (electronics kit, assembly, joint tour, pick-and-place demo).

The joints are driven by firmware_sim.py, a line-by-line Python copy of MakeCode/robot.ts (same smooth
moves, same speed, same 50 Hz tick, same demo table), so the video shows what the real arm does.
The demo cube is picked up and put down by the gripper.

Run:  python animate.py              -> ../Images/arm_animation.mp4 + arm_animation_preview.gif
      python animate.py --test       -> a few still frames in ../Images/_dev/anim_test/
Needs manifold3d, numpy, pillow and ffmpeg on the PATH.
"""
import math
import multiprocessing as mp
import os
import shutil
import subprocess
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import arm_generator as g          # noqa: E402
import firmware_sim as fw          # noqa: E402
import kit_models as km            # noqa: E402
import photo_render as pr          # noqa: E402

FPS = 30
W, H = 1280, 720
RS = 1.5                               # render at 1.5 x size, then scale down (anti-aliasing)
OUT_MP4 = os.path.join(g.IMG_DIR, "arm_animation.mp4")
OUT_GIF = os.path.join(g.IMG_DIR, "arm_animation_preview.gif")
FRAMES = os.path.join(g.HERE, "_frames")
BG_TOP, BG_BOT = np.array([226, 233, 242.0]), np.array([246, 248, 251.0])
TILE = 100.0
TILE_A, TILE_B = (212, 218, 226), (236, 238, 242)
ACCENT = (230, 81, 0)
INK = (38, 50, 56)
GREY = (84, 110, 122)
FONT_B = r"C:\Windows\Fonts\segoeuib.ttf"
FONT_R = r"C:\Windows\Fonts\segoeui.ttf"
TICK = fw.C["TICK_MS"] / 1000.0
KIT_T = 4.0                            # the video opens with the electronics kit for this long
KIT_PNG = os.path.join(g.HERE, "_kit_frame.png")
ASSY_T = 5.0                           # assembly fly-in (the arm at home)
FLY_DUR = 0.8
HOME = list(fw.HOME)


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def ease_io(s):
    s = clamp(s, 0, 1)
    return s * s * (3 - 2 * s)


# ============================================================================ timeline (firmware copy)
TOUR = [("b", "Base", "turns the whole arm left and right", [(0, 140), (0, 40), (0, 90)]),
        ("s", "Shoulder", "tips the upper arm forward and back", [(1, 130), (1, 60), (1, 90)]),
        ("e", "Elbow", "bends the forearm up and down", [(2, 135), (2, 55), (2, 90)]),
        ("w", "Wrist", "tips the hand", [(3, 150), (3, 35), (3, 90)]),
        ("g", "Gripper", "the geared jaws open and close", [(4, 100), (4, 0), (4, 50)])]


def simulate():
    """Joint values per tick + captions + where the cube is."""
    q = list(HOME)
    ticks, caps = [], []

    def hold(n, **kw):
        for _ in range(n):
            ticks.append(dict(q=list(q), **kw))

    hold(int(ASSY_T / TICK) + 15, scene="assembly")
    for key, name, sub, moves in TOUR:
        caps.append((len(ticks) * TICK, key, name, sub))
        for j, v in moves:
            goal = list(q)
            goal[j] = v
            if not fw.pose_safe(goal):
                print("  WARNING: tour pose not safe:", goal)
            for qq in fw.smooth_move(q, goal, 5):
                q = qq
                ticks.append(dict(q=list(q), scene="tour"))
            hold(8, scene="tour")
        hold(12, scene="tour")
    caps.append((len(ticks) * TICK, "D", "Pick and place demo", "one key - the arm moves the cube and comes home"))
    hold(25, scene="demo")
    fr, idx = fw.demo_ticks(5, start=q)
    for qq, k in zip(fr, idx):
        ticks.append(dict(q=list(qq), scene="demo", step=k))
    q = list(fr[-1])
    caps.append((len(ticks) * TICK, None, None, None))
    hold(int(4.0 / TICK), scene="end")

    # cube: on the table at PICK, held by the gripper between closing (step 3) and opening (step 7)
    cube_T = (np.eye(3), np.array([g.PICK[0], g.PICK[1], 0.0]))
    rel = None
    for tk in ticks:
        st = tk.get("step", -1)
        if rel is None and st == 3 and tk["q"][4] <= 45:
            rel = g.compose(g.inv(g.T_palm(tk["q"])), cube_T)
        if rel is not None and st == 7 and tk["q"][4] > 45:
            Tc = g.compose(g.T_palm(tk["q"]), rel)
            cube_T = (Tc[0], Tc[1] * np.array([1, 1, 0]))     # put down: back flat on the table
            rel = None
        tk["cube"] = g.compose(g.T_palm(tk["q"]), rel) if rel is not None else cube_T
    return ticks, caps


# camera key frames: (time s, azimuth deg, elevation deg, px per mm, sideways shift mm: the robot moves
# to the right of the picture while a title card is up)
CAM = [(0.0, -70, 26, 1.9, 110), (3.5, -45, 20, 2.3, 110), (5.4, -35, 16, 2.4, 0), (12.0, -60, 14, 2.4, 0),
       (20.0, -25, 18, 2.4, 0), (25.0, -50, 22, 2.5, 0), (29.4, -70, 24, 2.5, 0), (31.0, -45, 20, 2.4, 110),
       (34.0, -30, 16, 2.4, 110)]
CENTRE = np.array([55.0, 0.0, 88.0])


def cam_at(t):
    for (t0, a0, e0, s0, h0), (t1, a1, e1, s1, h1) in zip(CAM, CAM[1:]):
        if t <= t1:
            s = ease_io((t - t0) / (t1 - t0))
            return a0 + (a1 - a0) * s, e0 + (e1 - e0) * s, s0 + (s1 - s0) * s, h0 + (h1 - h0) * s
    return CAM[-1][1:]


# ============================================================================ model
class Model:
    def __init__(self):
        P = pr.prepare
        hw = dict(g.hw_static())
        mg, sg = km.servo_robot("MG90S"), km.servo_robot("SG90")
        self.base = [P(g.base(), g.DARK, "print")]
        self.inside = km.battery_robot() + km.buck_robot() + km.board_robot()
        self.lid = [P(g.lid(), g.ORANGE, "print"), P(hw["lid_screws"], km.SILVER, "metal")] + km.rocker_robot() + \
            km.place(mg, g.T_base_servo())
        self.tt = [P(g.turntable(), g.ORANGE, "print")] + km.horn_items(0.0)
        self.link_d = [P(g.link(), g.DARK, "print")] + km.horn_items(0.0)
        self.link_o = [P(g.link(), g.ORANGE, "print")] + km.horn_items(0.0)
        self.palm = [P(g.palm(), g.DARK, "print")] + km.horn_items(0.0)
        self.jawA = [P(g.jaw("A"), g.ORANGE, "print")] + km.horn_items(-8.5)
        self.jawB = [P(g.jaw("B"), g.ORANGE, "print"),
                     P(g.cyl_z(0, 0, -16.0, g.PLATE_OUT, 1.45) + g.cyl_z(0, 0, 1.6, g.PLATE_OUT + 0.5, 2.6),
                       km.SILVER, "metal")]
        self.mg, self.sg = mg, sg
        self.cube = [P(g.cube(), (250, 196, 28), "print")]

    def items(self, q, t=None, cube_T=None):
        yaw = g.angles(q)[0]
        Tt = g.T_turntable(yaw)
        Tu, Tf, Tp = g.T_upper(q), g.T_fore(q), g.T_palm(q)
        Ta, Tb = g.T_jaw(q, "A"), g.T_jaw(q, "B")
        fly = t is not None and t < ASSY_T

        def o(vec, t0):
            if not fly:
                return None
            return np.asarray(vec, float) * (1 - ease_io((t - t0) / FLY_DUR))
        up = np.array([0, 0, 1.0])
        out = km.place(self.base, (np.eye(3), np.zeros(3)), o(np.zeros(3), 0))
        if fly and t < 2.4:
            out += km.place(self.inside, (np.eye(3), np.zeros(3)), o(up * 140, 0.4))
        out += km.place(self.lid, (np.eye(3), np.zeros(3)), o(up * 160, 1.4))
        a_tt = o(up * 170, 2.0)
        out += km.place(self.tt, Tt, a_tt) + km.place(self.mg, g.compose(Tt, g.T_S2_TT), a_tt)
        a_up = o(up * 120 + np.array([0, -120, 0]), 2.6)
        out += km.place(self.link_d, Tu, a_up) + km.place(self.mg, g.compose(Tu, g.T_SV_LINK), a_up)
        a_fo = o(up * 120 + np.array([0, -160, 0]), 3.0)
        out += km.place(self.link_o, Tf, a_fo) + km.place(self.mg, g.compose(Tf, g.T_SV_LINK), a_fo)
        a_ha = o(up * 100 + np.array([90, -160, 0]), 3.4)
        out += km.place(self.palm, Tp, a_ha) + km.place(self.sg, g.compose(Tp, g.T_S5_P), a_ha)
        out += km.place(self.jawA, Ta, a_ha) + km.place(self.jawB, Tb, a_ha)
        if cube_T is not None:
            out += km.place(self.cube, cube_T, o(up * 120, 3.9))
        return out


# ============================================================================ overlays
def font(path, size):
    try:
        return ImageFont.truetype(path, size)
    except OSError:
        return ImageFont.load_default()


F_BIG, F_MID, F_SUB, F_CHIP, F_SMALL = (font(FONT_B, 62), font(FONT_B, 34), font(FONT_R, 22), font(FONT_B, 26),
                                        font(FONT_R, 18))


def overlay(img, t, tk, caps, t_end):
    im = img.convert("RGBA")
    lay = Image.new("RGBA", im.size, (0, 0, 0, 0))
    d = ImageDraw.Draw(lay)
    d.rectangle([0, 0, W, 6], fill=ACCENT + (255,))
    d.text((W - 24, H - 22), "NAFSAN ARM R1", font=F_SMALL, fill=GREY + (230,), anchor="rs")
    if t < ASSY_T or t > t_end - 3.6:                                 # title cards
        intro = t < ASSY_T
        a = int(255 * clamp(min((t - 0.2) / 0.6, (ASSY_T - 0.2 - t) / 0.4) if intro else (t - (t_end - 3.6)) / 0.6, 0, 1))
        if a > 0:
            y0 = H - 250 if intro else 36
            d.rounded_rectangle([40, y0, 640, y0 + 152 + (44 if intro else 0)], 16, fill=(255, 255, 255, int(a * 0.85)))
            d.text((70, y0 + 16), "NAFSAN", font=F_SUB, fill=ACCENT + (a,))
            d.text((66, y0 + 38), "ARM R1", font=F_BIG, fill=INK + (a,))
            sub = ("3D-printed micro:bit robot arm" if intro else
                   "micro:bit V2  ·  micro:Driver  ·  5 servos  ·  phone app")
            d.text((70, y0 + 114), sub, font=F_SUB if intro else F_SMALL, fill=GREY + (a,))
            if intro:
                b = int(a * clamp((t - 0.9) / 0.4, 0, 1))
                d.text((70, y0 + 152), "9 printed parts  ·  3 beds of 200 × 200 mm  ·  no supports",
                       font=F_SMALL, fill=INK + (b,))
    else:
        cur = None
        for c in caps:
            if t >= c[0]:
                cur = c
        if cur and cur[2]:
            a = int(255 * clamp((t - cur[0]) / 0.35, 0, 1))
            x = 40
            wid = (d.textlength(cur[1], font=F_CHIP) + 46) + d.textlength(cur[2], font=F_MID)
            wid = max(wid, d.textlength(cur[3], font=F_SUB))
            d.rounded_rectangle([26, 28, 54 + wid, 146], 14, fill=(255, 255, 255, int(a * 0.8)))
            tw = d.textlength(cur[1], font=F_CHIP)
            d.rounded_rectangle([x, 40, x + tw + 30, 92], 10, fill=ACCENT + (a,))
            d.text((x + 15, 66), cur[1], font=F_CHIP, fill=(255, 255, 255, a), anchor="lm")
            d.text((x + tw + 46, 66), cur[2], font=F_MID, fill=INK + (a,), anchor="lm")
            d.text((40, 112), cur[3], font=F_SUB, fill=GREY + (a,))
        # joint read-out, like the phone app
        q = tk["q"]
        names = ("base", "shoulder", "elbow", "wrist", "grip %")
        x0, y0 = W - 560, H - 96
        d.rounded_rectangle([x0, y0, W - 170, H - 34], 12, fill=(38, 50, 56, 215))
        for i, (n, v) in enumerate(zip(names, q)):
            cx = x0 + 42 + i * 78
            d.text((cx, y0 + 20), n, font=F_SMALL, fill=(176, 190, 197, 255), anchor="mm")
            d.text((cx, y0 + 44), f"{v:.0f}", font=F_CHIP, fill=(255, 255, 255, 255), anchor="mm")
    return Image.alpha_composite(im, lay).convert("RGB")


# ============================================================================ frames
_M = _TICKS = _CAPS = _KIT = None
LIGHT = (0.30, -0.50, 0.81)


def _init(ticks, caps):
    global _M, _TICKS, _CAPS, _KIT
    _M, _TICKS, _CAPS = Model(), ticks, caps
    _KIT = Image.open(KIT_PNG).convert("RGB") if os.path.exists(KIT_PNG) else None


def sim_frame(t):
    k = min(int(round(t / TICK)), len(_TICKS) - 1)
    tk = _TICKS[k]
    az, el, sc, sh = cam_at(t)
    a = math.radians(az)
    centre = CENTRE - np.array([-math.sin(a), math.cos(a), 0.0]) * sh
    items = _M.items(tk["q"], t=t, cube_T=tk["cube"])
    img = pr.render(items, az, el, sc * RS, centre, int(W * RS), int(H * RS), ss=1, light=LIGHT, shadow_res=0.45,
                    shadow_soft=2.2, bg_top=BG_TOP, bg_bot=BG_BOT, shadow_samples=7,
                    floor=dict(a=TILE_A, b=TILE_B, tile=TILE, reach=1100.0))
    return Image.fromarray(img).resize((W, H), Image.LANCZOS), tk


def kit_frame(tv):
    """Slow zoom over the electronics kit picture."""
    z = 1.0 + 0.05 * tv / KIT_T
    w, h = W / z, H / z
    x0, y0 = (W - w) / 2, (H - h) / 2 + 10 * tv / KIT_T
    im = _KIT.resize((W, H), Image.LANCZOS, box=(x0, y0, x0 + w, y0 + h))
    lay = Image.new("RGBA", im.size, (0, 0, 0, 0))
    d = ImageDraw.Draw(lay)
    a = int(255 * clamp(tv / 0.5, 0, 1))
    d.rectangle([0, 0, W, 6], fill=ACCENT + (255,))
    d.rounded_rectangle([26, H - 126, 760, H - 24], 14, fill=(255, 255, 255, int(a * 0.88)))
    d.text((44, H - 118), "The electronics kit", font=F_MID, fill=INK + (a,))
    d.text((46, H - 68), "micro:bit V2 + micro:Driver  ·  5 servos  ·  2 × 18650  ·  5 V buck", font=F_SUB,
           fill=GREY + (a,))
    return Image.alpha_composite(im.convert("RGBA"), lay).convert("RGB")


def render_frame(args):
    fi, path = args
    tv = fi / FPS
    t_end = len(_TICKS) * TICK
    if _KIT is not None and tv < KIT_T:
        out = kit_frame(tv)
        if tv > KIT_T - 0.6:                                    # cross-fade into the first robot frame
            im, tk = sim_frame(0.0)
            out = Image.blend(out, overlay(im, 0.0, tk, _CAPS, t_end), (tv - (KIT_T - 0.6)) / 0.6)
        out.save(path)
        return fi
    t = tv - (KIT_T if _KIT is not None else 0.0)
    im, tk = sim_frame(t)
    overlay(im, t, tk, _CAPS, t_end).save(path)
    return fi


def main():
    test = "--test" in sys.argv
    print("Simulating the firmware ...")
    ticks, caps = simulate()
    t_end = len(ticks) * TICK
    bad = sum(1 for tk in ticks if not fw.pose_safe(tk["q"]))
    print(f"  {t_end:.1f} s of motion, unsafe ticks: {bad}")
    for c in caps:
        print(f"  {c[0]:5.1f} s  {c[2]}")
    nf = int((t_end + KIT_T) * FPS)
    if not os.path.exists(KIT_PNG):
        print("Rendering the electronics kit picture ...")
        import kit_photo
        kit_photo.make_image(W, H, title=False).save(KIT_PNG)
    if test:
        out = os.path.join(g.IMG_DIR, "_dev", "anim_test")
        os.makedirs(out, exist_ok=True)
        sel = [float(s) for s in sys.argv[sys.argv.index("--test") + 1:]] or [1.5, 3.2, 4.6, 8.0, 14.0, 22.0, 28.0,
                                                                                31.0, 34.0, 37.0, t_end - 1.0]
        jobs = [(int(round((s + KIT_T) * FPS)), os.path.join(out, f"t_{s:05.1f}s.png")) for s in sel]
    else:
        shutil.rmtree(FRAMES, ignore_errors=True)
        os.makedirs(FRAMES)
        jobs = [(f, os.path.join(FRAMES, f"f_{f:05d}.png")) for f in range(nf)]
    print(f"Rendering {len(jobs)} frames ...")
    with mp.Pool(max(1, os.cpu_count() - 1), initializer=_init, initargs=(ticks, caps)) as pool:
        for n, _ in enumerate(pool.imap_unordered(render_frame, jobs, chunksize=4)):
            if n % 60 == 0:
                print(f"  {n}/{len(jobs)}", flush=True)
    if test:
        return
    print("Encoding ...")
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-framerate", str(FPS), "-i", os.path.join(FRAMES, "f_%05d.png"),
                    "-c:v", "libx264", "-preset", "slow", "-crf", "20", "-pix_fmt", "yuv420p", "-movflags", "+faststart",
                    OUT_MP4], check=True)
    # short GIF preview (the pick-and-place demo) for the README
    t_demo = next(c[0] for c in caps if c[1] == "D")
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-ss", f"{t_demo + KIT_T + 0.4:.1f}", "-t", "7.0", "-i", OUT_MP4,
                    "-vf", "fps=12,scale=560:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=96[p];[b][p]paletteuse",
                    OUT_GIF], check=True)
    shutil.rmtree(FRAMES, ignore_errors=True)
    os.remove(KIT_PNG)
    print("wrote", OUT_MP4, f"({os.path.getsize(OUT_MP4) / 1e6:.1f} MB)")
    print("wrote", OUT_GIF, f"({os.path.getsize(OUT_GIF) / 1e6:.1f} MB)")


if __name__ == "__main__":
    main()
