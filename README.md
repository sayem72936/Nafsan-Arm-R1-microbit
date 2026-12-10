# NAFSAN ARM R1 – 3D-printed micro:bit robot arm

![NAFSAN ARM R1](Images/arm_iso.png)

A desktop robot arm with **4 axes and a geared gripper** that picks up small things and puts them
down. It turns on its base, lifts with its shoulder, bends at the elbow, tips its hand at the wrist
and opens and closes two geared jaws. It runs on a **BBC micro:bit V2** in a **DFRobot micro:Driver
(DFR0548)** expansion board, moves on **5 micro servos** (4 × MG90S + 1 × SG90) and is driven from a
**phone over Bluetooth** (built into the micro:bit, no extra module). It can learn a sequence of poses
and play it back, and it has a built-in pick-and-place demo.

The micro:bit stands at the back of the base: its **LED display and buttons A / B look out of a window
in the back wall**, and its top edge (with the USB socket) comes up through a slot in the lid, so you
can reflash it without opening anything. No soldering on the boards: the 5 servos plug straight into
the micro:Driver.

Every move is checked by the micro:bit before the arm makes it. A pose that would hit the table, the
base or the arm itself is refused with a low beep.

![The pick-and-place demo (from the animation)](Images/arm_animation_preview.gif)

**▶ Watch the 3D animation:** [Images/arm_animation.mp4](Images/arm_animation.mp4). It starts with the
electronics kit and puts the arm together. Then it moves each joint in turn and runs the pick-and-place
demo. The joints are driven by a copy of the micro:bit program, so the arm in the video moves exactly as the
real one does.

| Folder | What's inside |
|---|---|
| `STL/` | **The print files: 3 beds for a 200 × 200 mm printer**, already laid out in print orientation, plus previews. `STL/single_parts/` has each part alone, for reprints or smaller printers. |
| `CAD/` | Parametric source (Python). `arm_generator.py` = the parts, `check_fit.py` = fit and collision tests, `guard_shapes.py` = the collision shapes the program uses, `firmware_sim.py` = a Python copy of the program's motion and guard, `bed_layouts.py` = print beds, `kit_models.py` = true-colour models of the electronics, `animate.py` = the 3D animation. `check_report.txt` = the latest test result. |
| `MakeCode/` | **`NafsanArm_microbit.hex`: drag it onto the micro:bit.** `robot.ts` is the program (MakeCode TypeScript), `main.ts` the shared micro:Driver + Bluetooth code. |
| `PhoneApp/NafsanArm_Controller.html` | The phone app: one web page using Web Bluetooth (Android Chrome, iPhone Bluefy). `build_app.py` regenerates it. |
| `Images/` | Rendered views, the electronics kit (`arm_electronics_kit.png`), bed previews, the 2D design sheet (`arm_2D_design_sheet.png` / `.svg`), the wiring diagram (`arm_wiring_diagram.png` / `.svg`), the step-by-step assembly pictures (`guide/`) and the 3D animation (`arm_animation.mp4`). |
| `Nafsan Arm robot kit R1 (microbit) - Build Guide.pdf` | **This guide as a printable PDF**, with all the pictures. `CAD/build_guide_pdf.py` rebuilds it after you edit this README. |

---

## 1. How it works

The arm has 5 servos. The 4 that carry weight are MG90S servos with metal gears.

| Joint | Servo | micro:Driver | Moves |
|---|---|---|---|
| **Base** | MG90S, under the lid, shaft up | S1 | turns the turntable and everything on it, 0–180° |
| **Shoulder** | MG90S, on the tower of the turntable | S2 | tips the upper arm forward and back |
| **Elbow** | MG90S, at the end of the upper arm | S3 | bends the forearm |
| **Wrist** | MG90S, at the end of the forearm | S4 | tips the hand up and down |
| **Gripper** | SG90 (or MG90S), in the hand | S5 | turns jaw A. Jaw B follows through the gears, so both jaws close evenly. |

The upper arm and the forearm are **the same printed part** (75 mm between the axes). Every joint
is a servo horn pressed into a pocket in the next part and held by the horn screw. There are no
bearings or extra screws to buy. The arm reaches **209 mm** from the base axis to the grip point.
Its shoulder is 95 mm above the table.

| Picking up the cube | Reaching out |
|---|---|
| ![pick](Images/arm_pick.png) | ![reach](Images/arm_reach.png) |

| Side | Inside the base (lid removed) |
|---|---|
| ![side](Images/arm_side.png) | ![inside](Images/arm_inside.png) |

| From the back: the micro:bit display and buttons in their window |
|---|
| ![rear](Images/arm_rear.png) |

**Main sizes:**

- **Base box:** 140 × 110 × 50 mm, lid included. The micro:Driver, the battery and all the electronics are inside; the micro:bit's top edge sticks up 5 mm through the lid.
- **Whole arm at home:** 241 × 110 × 190 mm (L × W × H).

**Collision guard.** The micro:bit program has its own simple model of the arm: a few capsules around each link
and the jaws, plus boxes for the base, the turntable and the shoulder tower. Before any move, from the
app, the buttons or a recorded pose, it checks that model against the table, the
base and the arm itself. `CAD/guard_shapes.py` fits the capsules to the real printed parts and writes
them into `MakeCode/robot.ts`. `CAD/check_fit.py` then tests 480 poses and the whole demo against the real 3D
parts.

### 2D design sheet

All views are drawn to scale with the main dimensions, and every part is numbered. The file is
`Images/arm_2D_design_sheet.png`; open the `.svg` to zoom in or print it sharp.

![2D design sheet](Images/arm_2D_design_sheet.png)

## 2. Parts list

All the electronics, drawn to scale with the colours and markings of the real parts:

![The electronics kit](Images/arm_electronics_kit.png)

| Qty | Part | Notes |
|---|---|---|
| 1 | **BBC micro:bit V2** (V2.2 is fine) | V2 needed: Bluetooth + speaker for the beeps. Comes with a micro-USB cable in the "Go" kit. |
| 1 | **DFRobot micro:Driver (DFR0548)** expansion board | 8 servo headers S1–S8 (5 used), 4 motor outputs, P-pin headers. 58 × 63 mm. |
| 4 | **MG90S** metal-gear micro servo, with its single-arm horn and screws | Base, shoulder, elbow, wrist. **Do not use SG90 here:** their plastic gears strip under the arm's weight. |
| 1 | SG90 micro servo (or a 5th MG90S) | Gripper |
| 1 | 2 × 18650 battery holder + 2 × 18650 cells | 7.4 V |
| 1 | 5 V buck converter, **3 A or more** (MP1584EN 3 A mini, a 5 V 3 A UBEC, or an XL4015) | Powers everything. The micro:Driver takes 3.5–5.5 V only: never wire the battery straight to it. |
| 1 | KCD1 mini rocker switch (cut-out 19 × 13 mm) | In the lid |
| 1 | 470–1000 µF / 10 V capacitor | Across the 5 V output, stops resets |
| 4 | M3 × 10 screws | Lid onto the 4 corner posts (they cut their own thread) |
| 4 | M3 × 6 screws (or foam tape) | micro:Driver onto its 4 printed pads |
| 1 | M3 × 16 screw | Pivot of jaw B (cuts its own thread in the hand) |
| 10 + 5 | M2 self-tapping ear screws + horn screws | Included with the servos |
| — | Double-sided foam tape, thin hook-up wire, heat-shrink, a few zip ties | |

## 3. Printing

Three jobs. The files are in `STL/`, laid out for a **200 × 200 mm bed**, every part in its print orientation:

| File | On the bed | Layout | Supports |
|---|---|---|---|
| `NAFSAN_ARM_BED_1_base_2links_palm_jaws_cube.stl` | Base box (open side up) + 2 links + hand + both jaws + demo cube | 181 × 172 × 46 mm | none |
| `NAFSAN_ARM_BED_2_lid.stl` | Lid | 140 × 110 × 12 mm | none |
| `NAFSAN_ARM_BED_3_turntable.stl` | Turntable with the shoulder tower | 90 × 90 × 54 mm | none |

| Bed 1 | Bed 2 | Bed 3 |
|---|---|---|
| ![bed 1](Images/bed_1_layout.png) | ![bed 2](Images/bed_2_layout.png) | ![bed 3](Images/bed_3_layout.png) |

**Settings:** PLA or PETG, 0.2 mm layers, 3 walls, 25 % infill. Use 40 % for the links, the hand and the jaws
if your slicer allows per-object settings. No supports, no brim needed.

- The horn pockets are on the bed side of the links and the hand. Turn on elephant-foot compensation
  (or use a light first-layer squish) so the pockets keep their size.
- Print 2 links: one dark (upper arm), one orange (forearm), or both in the same colour.
- The "NAFSAN / ARM R1" lettering is engraved 0.8 mm into the lid. Fill it with white paint or a paint marker.
- The window for the micro:bit in the back wall has a flat top (the lid closes it), so the base prints without supports.
- Smaller printer? Use `STL/single_parts/`. The biggest parts, the base and the lid, are 140 × 110 mm.

## 4. Measure first (2 minutes with calipers)

Servos and horns differ slightly between makers. The defaults are typical SG90 / MG90S sizes. If
yours differ, change the number at the top of `CAD/arm_generator.py`, then run the scripts again (section 10).

| Parameter | Default | What it is |
|---|---|---|
| `SV_L`, `SV_W` | 22.8, 12.2 | Servo case length and width |
| `FL_Z` | 15.9 | Case bottom to the underside of the mounting ears |
| `FL_HOLE` | 27.8 | Distance between the 2 ear screw holes |
| `HORN_ARM` | 15.0 | Horn centre to the centre of the rounded arm tip |
| `HORN_ROOT_W`, `HORN_TIP_W`, `HORN_T` | 5.8, 4.0, 1.6 | Horn arm width at the hub, at the tip, and thickness |
| `HORN_FIT`, `SV_FIT` | 0.2, 0.3 | Clearances. Raise them if the horn or the servo is too tight. |

Quick test: print one link first (10 g). Press a horn into its pocket and push a servo into its
window. If both fit, print everything.

## 5. Wiring

![Wiring diagram](Images/arm_wiring_diagram.png)

For a sharp version you can zoom or print, open `Images/arm_wiring_diagram.svg` (regenerated by
`CAD/arm_wiring.py`).

**Power**

```
 BATTERY + ──► lid SWITCH ──► BUCK IN+        BUCK OUT+ (5.0 V) ──► micro:Driver power terminal +
 BATTERY – ─────────────────► BUCK IN–        BUCK OUT– ─────────► micro:Driver power terminal –
                                              + 470–1000 µF capacitor across OUT+ / OUT–
```

- **Set the buck to 5.0 V with a multimeter BEFORE you connect it.** The micro:Driver takes 3.5–5.5 V only.
- The power terminal feeds the servo headers (VIN) and the micro:bit.
- Leave the board's own ON / OFF lever on **ON** (you can reach it through the slot in the right wall
  with a pen tip). The lid switch does the switching.
- The buck needs 3 A or more. Five servos starting together pull more than 2 A for a moment.

**Signals.** Every connection is a servo plug on the micro:Driver.

| Servo | To (micro:Driver header) | Note |
|---|---|---|
| Base | **S1** | Servo plugs: brown = G, red = VIN, orange = S |
| Shoulder | **S2** | |
| Elbow | **S3** | |
| Wrist | **S4** | |
| Gripper | **S5** | |

Bluetooth and the speaker are built into the micro:bit V2. There is nothing else to wire.

## 6. Assembly

**Tools:** small Phillips screwdriver, soldering iron, side cutters, multimeter.

### Which part goes where

| Part | Where it goes | Fixed with |
|---|---|---|
| Base box (printed, dark) | On the table. All the electronics are inside. | — |
| micro:Driver + micro:bit | On the 4 printed pads at the back, micro:bit display facing the back-wall window | 4 × M3 × 6 (or foam tape) |
| 2 × 18650 holder | Between the rails at the front of the floor | Foam tape |
| Buck converter | On the floor at the left wall | Foam tape |
| Lid (printed, orange) | On the base. Base servo underneath, switch on top. | 4 × M3 × 10 into the corner posts |
| Base servo (MG90S) | Under the lid, shaft up through the lid | 2 ear screws |
| Turntable + tower (printed) | On the base servo's horn | Horn screw |
| Shoulder servo (MG90S) | On the tower, shaft pointing to the right | 2 ear screws |
| Upper arm, forearm (printed links) | On the shoulder and elbow horns | Horn screws |
| Elbow, wrist servos (MG90S) | At the end of each link, ears on the inner face | 2 ear screws each |
| Hand (printed) | On the wrist horn | Horn screw |
| Gripper servo (SG90) | In the hand | 2 ear screws |
| Jaw A / jaw B (printed) | Jaw A on the gripper horn, jaw B on its pivot screw, gears meshed | Horn screw / M3 × 16 |

![Which part goes where](Images/guide/guide_00_parts_map.png)

### Step 1: Electronics into the base

![Step 1: electronics](Images/guide/guide_01_electronics.png)

1. Push the micro:bit into the micro:Driver's socket.
2. Set the micro:Driver on the 4 pads at the back of the base: the micro:bit stands near the back wall
   with its **display facing the window**, and the board's ON / OFF lever sits in the slot in the right
   wall. Fix it with 4 × M3 × 6 (or foam tape on the pads).
3. **Battery holder:** between the rails at the front.
4. **Buck converter:** foam tape, near the left wall. **Set it to 5.0 V first.**

### Step 2: Base servo and switch into the lid

![Step 2: lid](Images/guide/guide_02_lid.png)

From underneath, push the base servo's shaft up through the lid, ears **under** the lid, and fix it
with its 2 ear screws into the pilot holes. Clip the rocker switch into its cut-out from the top.

### Step 3: Wire, flash, calibrate, close the lid

![Step 3: wiring](Images/guide/guide_03_wiring.png)

1. **Wire everything** as in section 5. The base servo's cable goes through the cable hole in the
   lid. Plug the other 4 servos in now too, even though they are still loose: base S1, shoulder S2,
   elbow S3, wrist S4, gripper S5 (brown wire on **G**, orange on **S**).
2. **Flash the program** (section 7). Switch on. All 5 servos go to their home position (the
   middle, 90°) and the arm beeps twice. Send **K** (or tap **CALIBRATE** in the app) any time to bring
   them back there.
3. Put the lid on, guiding the micro:bit's top edge up through its slot, and fix it with
   4 × M3 × 10 into the corner posts. Leave the power on for steps 4–9.

### Step 4: Turntable and shoulder servo (power ON)

![Step 4: turntable](Images/guide/guide_04_turntable.png)

1. Press a horn into the pocket under the turntable.
2. Push the turntable onto the base servo, **tower on the left, arm facing forward**.
3. Fix it with the horn screw through the centre hole.
4. Screw the shoulder servo onto the tower with its 2 ear screws, shaft pointing **out to the right**.

### Step 5: Elbow and wrist servos into the two links

![Step 5: links](Images/guide/guide_05_links.png)

Push one servo into the window at the end of each link, with its ears on the **inner face** (the
side with the ribs). Fix each with 2 ear screws. Both links are the same. The dark one becomes the
upper arm (with the elbow servo), the orange one the forearm (with the wrist servo).

### Step 6: Upper arm onto the shoulder (power ON)

![Step 6: upper arm](Images/guide/guide_06_upper_arm.png)

Press a horn into the pocket of the upper arm and push it onto the shoulder shaft so the arm points
**straight up**. Turn the horn one spline tooth at a time until it is as close as possible. Fix it
with the horn screw.

### Step 7: Forearm onto the elbow

![Step 7: forearm](Images/guide/guide_07_forearm.png)

Press a horn into the forearm's pocket and push it onto the elbow shaft so the forearm points
**straight forward**, level with the table. Fix it with the horn screw.

### Step 8: The gripper

![Step 8: gripper](Images/guide/guide_08_gripper.png)

1. Push the SG90 into the hand and fix it with its 2 ear screws.
2. Send **K** so the gripper servo sits at 90°.
3. Press the horn into jaw A and push jaw A onto the servo.
4. Put jaw B on its pivot so the gears mesh with the **jaws half open and symmetric**.
5. Screw the M3 × 16 through jaw B into the hand: **snug, not tight**, jaw B must turn freely.
6. Fix jaw A with the horn screw.
7. Send **O** and **C**: the jaws open and close together.

### Step 9: Hand onto the wrist

![Step 9: hand](Images/guide/guide_09_hand.png)

Press a horn into the pocket of the hand and push it onto the wrist shaft so the hand is **level**,
in line with the forearm. Fix it with the horn screw. Run the servo cables along the links with a
few zip ties. Leave a loose loop at every joint so nothing pulls when the arm moves.

![Finished robot](Images/guide/guide_10_finished.png)

**Finally, run the joint test and trim the servos** (section 8).

## 7. The micro:bit program (MakeCode)

**Flash the ready-made file (easiest):**

1. Plug the micro:bit into the computer with a micro-USB **data** cable (the socket is on the top
   edge that sticks out of the lid). A drive called **MICROBIT** appears.
2. Drag **`MakeCode/NafsanArm_microbit.hex`** onto it. The yellow LED flashes, and the program starts when it stops.

**Open it in the editor to change it:**

1. Go to **https://makecode.microbit.org**.
2. Choose **Import → Import File**, then pick the `.hex` file.
3. The Bluetooth extension is included. Edit, then **Download** and drag the new `.hex` onto MICROBIT.

**Settings at the top of `robot.ts`:** `TRIM` (servo trims, section 8), `DIR` (servo directions), `HOME`
and the `DEMO` table. The collision shapes between the "guard shapes" lines are written by
`CAD/guard_shapes.py`: don't edit them by hand.

The project is set to **"No pairing required"**: any phone can connect without a PIN.

**Behaviour**

- **Smooth moves:** every joint eases in and out. All joints of one move arrive together. The speed is 1–9 (default 5).
- **Collision guard:** every target is checked first. A refused move beeps low, and the arm stays where it is.
- **Record and play:** move the arm to a pose and send `R` (or press A+B on the micro:bit). It stores up to
  30 poses until you switch off. `P` plays them in a loop. `Z` clears them.
- **Demo:** `D` (or button B) runs the pick-and-place demo. Put the printed cube 118 mm in front of the turntable's
  centre and 50 mm to the right (the finished picture shows the spot). The arm carries it to the left
  and comes home.
- **Failsafe:** if the phone disconnects, the arm freezes where it is.
- **Telemetry:** every 300 ms the arm sends `T,base,shoulder,elbow,wrist,gripper,poses,mode`. The app shows
  it and its sliders follow the arm.
- **micro:bit display** (seen through the back window): a sleeping face = waiting, a tick = connected,
  a diamond = demo, a roller-skate = playing your poses, a target = joint test.
- **micro:bit buttons:** **A** = home, **B** = demo on / off, **A+B** = record this pose. These work without a phone.

**Commands** (text over the Bluetooth UART, each line ends with a newline). A number command takes the
digits that follow it.

| Command | Action | Command | Action |
|---|---|---|---|
| `b###` | base 0–180 (90 = forward, more = left) | `s###` | shoulder 5–175 (90 = straight up) |
| `e###` | elbow 30–178 (90 = right angle) | `w###` | wrist 5–175 (90 = in line) |
| `g###` | gripper 0–100 % open | `v#` | speed 1–9 |
| `H` | home | `O` / `C` | open / close the gripper |
| `R` | record this pose | `P` | play the recorded poses / stop |
| `Z` | clear the recorded poses | `X` | stop (freeze) |
| `D` | pick-and-place demo / stop | `T` | joint test |
| `K` | calibrate: every servo to 90° | | |

## 8. Joint test and trimming (after assembly)

**1. Joint test.** Send `T` (or tap **JOINT TEST**). Each joint in turn moves 20° from home and back,
with a beep: base, shoulder, elbow, wrist, then the gripper opens.

- The **base** must turn **left**.
- The **shoulder** must tip the upper arm **back**.
- The **elbow** must lift the forearm **up**.
- The **wrist** must tip the hand **up**.

If one moves the wrong way, flip its sign in `DIR` in `robot.ts` and flash again. The defaults
(`1, 1, -1, 1, 1`) are right for MG90S / SG90 servos mounted as described.

**2. Calibrate.** Send `K` (or tap **CALIBRATE**). Every servo goes to 90°:

- The turntable faces forward.
- The upper arm points straight up.
- The forearm and the hand are level.
- The jaws are half open.

A spline tooth is about 15–17°, so some joints will be a few degrees off. Correct them in `robot.ts` with
`TRIM` (degrees, in the order base, shoulder, elbow, wrist, gripper), then flash again.

**3. Demo.** Put the cube on its spot (section 7) and send `D`. The jaws should close centred on the
cube. If the arm misses by a few millimetres, check the trims again.

## 9. Phone app

![Phone app](Images/phone_app.png)

The app is one web page, `PhoneApp/NafsanArm_Controller.html`. It uses Web Bluetooth to talk to
the micro:bit directly.

1. **Put it on the phone.** Copy the file to the phone and open it in **Chrome** (Android), or host
   the `PhoneApp` folder on any https site, for example GitHub Pages. On an iPhone or iPad, open it
   in the free **Bluefy** browser, because Safari has no Web Bluetooth. Chrome or Edge on a laptop
   also work.
2. Switch the arm on. Tap **CONNECT** and pick **"BBC micro:bit [xxxxx]"**. On Android, allow
   Bluetooth / "Nearby devices" when asked.
3. Chrome menu → **Add to Home screen** makes it open like an app.

The screen has:

- **5 sliders:** base, shoulder, elbow, wrist and gripper. Drag one and the arm follows. When you
  let go, the sliders follow the arm again (home, demo, play).
- **Speed slider** (1–9).
- **HOME, OPEN, CLOSE.**
- **RECORD POSE, PLAY / STOP, CLEAR POSES.**
- **DEMO, JOINT TEST, STOP, CALIBRATE** (all servos to 90°, for fitting the horns).
- **Live readout:** the mode and the number of recorded poses.

## 10. Changing the design

```
cd CAD
pip install manifold3d numpy pillow
python arm_generator.py        # parts + pictures (CAD/build, Images)
python guard_shapes.py         # fits the collision shapes and writes them into MakeCode/robot.ts
python check_fit.py            # must end with "ALL CHECKS PASSED"
python bed_layouts.py          # print beds -> STL/
python design_sheet.py         # 2D design sheet -> Images/
python arm_wiring.py           # wiring diagram -> Images/
python assembly_guide.py       # step-by-step pictures -> Images/guide/ (a few minutes)
python kit_photo.py            # electronics kit picture -> Images/arm_electronics_kit.png
python animate.py              # 3D animation -> Images/arm_animation.mp4 + .gif (needs ffmpeg)
python build_guide_pdf.py      # this README -> "Nafsan Arm robot kit R1 (microbit) - Build Guide.pdf" (needs Chrome or Edge)
cd ../PhoneApp
python build_app.py            # phone app -> NafsanArm_Controller.html
cd ../../Common
python build_firmware.py       # MakeCode/robot.ts -> .hex (needs Node.js + pxt, see Common/)
```

**What `check_fit.py` tests (65 checks, all passing, see `CAD/check_report.txt`):**

- **Printed parts:** every part is one solid piece and lies flat on the bed.
- **Servos:** all 5 servos fit their windows (0.3 mm clearance) and come out along their shaft. Every ear screw lines up with a solid pilot hole.
- **Horns:** each of the 5 horns fits its pocket.
- **Base:** the parts inside fit without touching: the micro:Driver with the micro:bit and the servo plugs, the battery, the buck, the switch, the lid screws and the base servo. The micro:bit's top edge comes up through the lid slot, its display and buttons look out through the back window, the ON / OFF lever lines up with its wall slot. The turntable clears the lid from –90° to +90°.
- **Gripper:**
  - The jaws and gears never jam from 0 to 100 %.
  - Closed, the pads almost touch (0.3 mm).
  - Fully open, they are 41 mm apart.
- **Program:** the geometry and joint limits in `robot.ts` are the same as the 3D model.
- **Collision guard:**
  - 480 poses that the program allows are all free of collisions in the real 3D model (micro:bit included).
  - The guard's capsules wrap the real parts.
  - Every tick of the demo passes the guard.
- **Demo:**
  - The gripper is centred over the cube when it picks it up and when it puts it down.
  - Only the pads touch the cube.
  - The carried cube clears the table.

## 11. Troubleshooting

| Problem | Fix |
|---|---|
| No MICROBIT drive | Use a data cable (some are charge-only). Try another USB port. |
| Phone doesn't find the micro:bit | Use Chrome on Android or Bluefy on iPhone. Switch the phone's Bluetooth and location on. Make sure the display shows the sleeping face (program running). Close any other app connected to it. |
| The micro:bit resets when the arm moves, servos twitch | The buck must give 5 V at 3 A or more, with the capacitor. Check that all grounds are joined. Charge the cells. |
| Nothing moves at all | Check the micro:Driver's ON / OFF lever (right-wall slot) is on ON, and the buck output is 5 V. |
| A joint moves the wrong way | Run the joint test (`T`) and flip that joint's `DIR` sign (section 8). |
| A move beeps and nothing happens | The collision guard refused it: the pose would hit the table, the base or the arm. Move another joint first (for example lift the shoulder). |
| The arm sags or shakes | Use MG90S servos for base, shoulder, elbow and wrist. Lower the speed. Check the battery. |
| The gripper misses the cube | Check the trims (section 8). Put the cube exactly on its spot. |
| The jaws do not close together | Re-mesh jaw B one tooth (step 8). Loosen the pivot screw a little. |
| Recorded poses are gone | They are kept in the micro:bit's memory only until you switch off. |

## Licence

© 2026 NAFSAN ROBOTICS. The whole project (3D designs, STL files, pictures, this guide and all code
in `CAD/`, `MakeCode/` and `PhoneApp/`) is licensed **CC BY-NC-SA 4.0**: free to build, change and
share for **non-commercial** use, with credit, under the same licence. Selling printed parts, kits
or robots made from these files needs written permission. See [LICENSE](LICENSE).

BBC micro:bit is a trademark of the Micro:bit Educational Foundation. NAFSAN ROBOTICS is not connected with or endorsed by the Foundation.
