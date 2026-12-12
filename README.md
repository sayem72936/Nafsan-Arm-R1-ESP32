# NAFSAN ARM R1 – 3D-printed ESP32 robot arm

![NAFSAN ARM R1](Images/arm_iso.png)

A desktop robot arm with **4 axes and a geared gripper** that picks up small things and puts them
down. It turns on its base, lifts with its shoulder, bends at the elbow, tips its hand at the wrist
and opens and closes two geared jaws. It can learn a sequence of poses and play it back, and it has a built-in pick-and-place demo.

- **Moves on** 5 micro servos (4 × MG90S + 1 × SG90).
- **Brain:** an ESP32 NodeMCU-32S (USB-C) with a PCA9685 servo board.
- **Phone control:**
  - Android: an App Inventor app over Bluetooth.
  - iPhone, iPad, or anything with a browser: the arm makes its own Wi-Fi hotspot and serves its controller page at **http://192.168.4.1**.

This is the third brain for the same arm, next to the Arduino and BBC micro:bit editions. The arm itself is unchanged. What's different in the ESP32 edition:

- **The ESP32 deck.** A small printed plate carries the ESP32 (lying pins-up in a cradle, so Dupont wires plug straight onto it) and the PCA9685. It's screwed onto 4 pads at the back of the base.
- **A USB-C hole in the back wall** replaces the micro:bit window and the lid slot. You can reprogram the arm without opening it, or upload **over Wi-Fi**.
- **A passive buzzer** beeps.

Every move is checked by the program before the arm makes it. A pose that would hit the table, the
base or the arm itself is refused with a low beep.

![The pick-and-place demo (from the animation)](Images/arm_animation_preview.gif)

**▶ Watch the 3D animation:** [Images/arm_animation.mp4](Images/arm_animation.mp4). It starts with the
electronics kit and puts the arm together. Then it moves each joint in turn and runs the pick-and-place
demo. The joints are driven by a copy of the robot program, so the arm in the video moves exactly as the
real one does.

| Folder | What's inside |
|---|---|
| `STL/` | **The print files: 3 beds for a 200 × 200 mm printer**, already laid out in print orientation, plus previews. `STL/single_parts/` has each part alone, for reprints or smaller printers. |
| `CAD/` | Parametric source (Python). `arm_generator.py` = the parts, `check_fit.py` = fit and collision tests, `guard_shapes.py` = the collision shapes the program uses, `firmware_sim.py` = a Python copy of the program's motion and guard, `bed_layouts.py` = print beds, `kit_models.py` = true-colour models of the electronics, `animate.py` = the 3D animation. `check_report.txt` = the latest test result. |
| `Firmware/` | The ESP32 program: the Arduino sketch **`NafsanArm_ESP32/`**, plus ready-made **`NafsanArm_ESP32_full.bin`** (first flash, no Arduino IDE needed) and **`NafsanArm_ESP32.bin`** (Wi-Fi updates). |
| `PhoneApp/` | **`NafsanArm_Android.aia`** (MIT App Inventor project, Bluetooth) and **`NafsanArm_WiFi_iPhone.html`** (the Wi-Fi page; the arm serves it itself). `build_app.py` regenerates both. |
| `Images/` | Rendered views, the electronics kit (`arm_electronics_kit.png`), bed previews, the 2D design sheet (`arm_2D_design_sheet.png` / `.svg`), the wiring diagram (`arm_wiring_diagram.png` / `.svg`), the step-by-step assembly pictures (`guide/`) and the 3D animation (`arm_animation.mp4`). |
| `Nafsan Arm robot kit R1 (ESP32) - Build Guide.pdf` | **This guide as a printable PDF**, with all the pictures. `CAD/build_guide_pdf.py` rebuilds it after you edit this README. |

---

## 1. How it works

The arm has 5 servos. The 4 that carry weight are MG90S servos with metal gears.

| Joint | Servo | PCA9685 output | Moves |
|---|---|---|---|
| **Base** | MG90S, under the lid, shaft up | 0 (S1) | turns the turntable and everything on it, 0–180° |
| **Shoulder** | MG90S, on the tower of the turntable | 1 (S2) | tips the upper arm forward and back |
| **Elbow** | MG90S, at the end of the upper arm | 2 (S3) | bends the forearm |
| **Wrist** | MG90S, at the end of the forearm | 3 (S4) | tips the hand up and down |
| **Gripper** | SG90 (or MG90S), in the hand | 4 (S5) | turns jaw A. Jaw B follows through the gears, so both jaws close evenly. |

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

| From the back: the USB-C hole in the back wall |
|---|
| ![rear](Images/arm_rear.png) |

**Main sizes:**

- **Base box:** 140 × 110 × 50 mm, lid included. The ESP32 deck, the battery and all the electronics are inside.
- **Whole arm at home:** 241 × 110 × 190 mm (L × W × H).

**Collision guard.** The program has its own simple model of the arm: a few capsules around each link
and the jaws, plus boxes for the base, the turntable and the shoulder tower. Before any move, from the
app, the buttons or a recorded pose, it checks that model against the table, the
base and the arm itself. `CAD/guard_shapes.py` fits the capsules to the real printed parts and writes
them into the sketch `Firmware/NafsanArm_ESP32/NafsanArm_ESP32.ino`. `CAD/check_fit.py` then tests 480 poses and the whole demo against the real 3D
parts.

### Studs that fit LEGO® bricks: 2 × 4 on top, 2 × 4 underneath

- **On top: 8 studs** (2 × 4), standard 4.8 mm studs on the standard 8 mm brick grid, on the lid, at the back right (clear of the turntable). Click on a 2 × 4 LEGO® brick or plate, or any bigger plate, and build on it.
- **Underneath: 8 sockets** (2 × 4), under the floor, below the battery. They take the studs of a 2 × 4 brick or plate from below. (Studs pointing down can't print, because the floor lies on the print bed.) Push a 2 × 4 brick into them and plug the arm onto a LEGO® baseplate, so the base can't slide when the arm lifts something.
- Eight points hold far better than two, so the mount carries bigger builds: a rider, a sensor holder, a flag, a cargo box, a trailer hitch or your own add-on.
- Too tight or too loose with your bricks? Change `STUD_D` (studs) or `SOCKET_D` (sockets) in `CAD/lego.py` and re-run the generator; the notes at the top of that file say which way to go. `check_fit.py` checks that both spots are flat and solid and that a 2 × 4 brick on them stays clear of everything that moves.

### 2D design sheet

All views are drawn to scale with the main dimensions, and every part is numbered. The file is
`Images/arm_2D_design_sheet.png`; open the `.svg` to zoom in or print it sharp.

![2D design sheet](Images/arm_2D_design_sheet.png)

## 2. Parts list

All the electronics, drawn to scale with the colours and markings of the real parts:

![The electronics kit](Images/arm_electronics_kit.png)

| Qty | Part | Notes |
|---|---|---|
| 1 | **ESP32 NodeMCU-32S, USB-C** (38 pins, ESP-32S / WROOM-32 module) | 25.5 × 51.5 mm, pin rows 22.9 mm (0.9") apart. The cradle has 0.4 mm play; check that yours matches before printing. |
| 1 | **PCA9685** 16-channel 12-bit PWM / servo board (Adafruit-style, 62.5 × 25.4 mm) | The servo outputs. Address 0x40: leave the address pads open. |
| 1 | Passive buzzer (module or bare) | The horn and the beeps, on GPIO 25 |
| 4 | **M3 × 8 countersunk** screws | ESP32 deck onto its 4 pads |
| 2 | M2.5 × 6 self-tapping screws | PCA9685 onto the deck's 2 inner posts |
| — | Dupont jumper wires **female–female** (about 15) and a USB-C **data** cable | |
| 4 | **MG90S** metal-gear micro servo, with its single-arm horn and screws | Base, shoulder, elbow, wrist. **Do not use SG90 here:** their plastic gears strip under the arm's weight. |
| 1 | SG90 micro servo (or a 5th MG90S) | Gripper |
| 1 | 2 × 18650 battery holder + 2 × 18650 cells | 7.4 V |
| 1 | 5 V buck converter, **3 A or more** (MP1584EN 3 A mini, a 5 V 3 A UBEC, or an XL4015) | Powers everything. Never wire the 7.4 V battery straight to a board. |
| 1 | KCD1 mini rocker switch (cut-out 19 × 13 mm) | In the lid |
| 1 | 470–1000 µF / 10 V capacitor | Across the 5 V output, stops resets |
| 4 | M3 × 10 screws | Lid onto the 4 corner posts (they cut their own thread) |
| 1 | M3 × 16 screw | Pivot of jaw B (cuts its own thread in the hand) |
| 10 + 5 | M2 self-tapping ear screws + horn screws | Included with the servos |
| — | Double-sided foam tape, thin hook-up wire, heat-shrink, a few zip ties | |

## 3. Printing

Three jobs. The files are in `STL/`, laid out for a **200 × 200 mm bed**, every part in its print orientation:

| File | On the bed | Layout | Supports |
|---|---|---|---|
| `NAFSAN_ARM_BED_1_base_2links_palm_jaws_cube.stl` | Base box (open side up) + 2 links + hand + both jaws + demo cube | 181 × 172 × 46 mm | none |
| `NAFSAN_ARM_BED_2_lid.stl` | Lid | 140 × 110 × 12 mm | none |
| `NAFSAN_ARM_BED_3_turntable_deck.stl` | Turntable with the shoulder tower + **ESP32 deck** | 156 × 90 × 54 mm | none |

| Bed 1 | Bed 2 | Bed 3 |
|---|---|---|
| ![bed 1](Images/bed_1_layout.png) | ![bed 2](Images/bed_2_layout.png) | ![bed 3](Images/bed_3_layout.png) |

**Settings:** PLA or PETG, 0.2 mm layers, 3 walls, 25 % infill. Use 40 % for the links, the hand and the jaws
if your slicer allows per-object settings. No supports, no brim needed.

- The horn pockets are on the bed side of the links and the hand. Turn on elephant-foot compensation
  (or use a light first-layer squish) so the pockets keep their size.
- Print 2 links: one dark (upper arm), one orange (forearm), or both in the same colour.
- The "NAFSAN / ARM R1" lettering is engraved 0.8 mm into the lid. Fill it with white paint or a paint marker.
- The USB-C hole in the back wall bridges fine, so the base prints without supports.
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
`CAD/arm_wiring.py`). The ESP32 is drawn as you see it in the robot: from below, pins up, with each pin's name next to it.

**Power**

```
 BATTERY + ──► lid SWITCH ──► BUCK IN+        BUCK OUT+ (5.0 V) ──► PCA9685 V+ terminal
 BATTERY – ─────────────────► BUCK IN–        BUCK OUT– ─────────► PCA9685 – terminal
                                              + 470–1000 µF capacitor across OUT+ / OUT–
 PCA9685 left header V+ ──► ESP32 5V pin
```

- **Set the buck to 5.0 V with a multimeter BEFORE you connect it.**
- The V+ terminal feeds the servo headers. The jumper from the left header's V+ feeds the ESP32.
- The buck needs 3 A or more. Five servos starting together pull more than 2 A for a moment.

**Signals**

| From | To | Note |
|---|---|---|
| ESP32 **GPIO 21 / GPIO 22** | PCA9685 **SDA / SCL** (right header) | I²C |
| ESP32 **3V3 / GND** | PCA9685 **VCC / GND** (right header) | Logic power for the PCA9685 |
| **Base** servo | PCA9685 **0** (= S1) | Servo plugs: brown on GND (board edge), red on V+, orange on PWM |
| **Shoulder** | 1 (S2) | |
| **Elbow** | 2 (S3) | |
| **Wrist** | 3 (S4) | |
| **Gripper** | 4 (S5) | |
| Buzzer **+ / −** | **GPIO 25** / GND | |

## 6. Assembly

**Tools:** small Phillips screwdriver, soldering iron, side cutters, multimeter.

### Which part goes where

| Part | Where it goes | Fixed with |
|---|---|---|
| Base box (printed, dark) | On the table. All the electronics are inside. | — |
| ESP32 deck (printed) + ESP32 + PCA9685 | On the 4 printed pads at the back, ESP32 USB-C socket at the back-wall hole | 4 × M3 × 8 countersunk |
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

1. Put a strip of foam tape on each of the deck cradle's 2 ledges. Press the **ESP32** in **pins up** (its metal module facing down), with the USB-C socket at the cradle's open end. Screw the **PCA9685** onto its posts with 2 × M2.5 self-tapping screws in the inner posts.
2. Screw the deck onto the 4 pads at the back of the base with 4 × M3 × 8 countersunk screws, with the ESP32's **USB-C socket at the hole in the back wall**. Stick the buzzer on the floor beside it.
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
   elbow S3, wrist S4, gripper S5 = PCA9685 outputs 0–4 (brown wire on **GND** at the board edge, orange on **PWM**).
2. **Flash the program** (section 7). Switch on. All 5 servos go to their home position (the
   middle, 90°) and the arm chirps. Send **K** (or tap **CALIBRATE** in the app) any time to bring
   them back there.
3. Put the lid on and fix it with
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

## 7. The ESP32 program

**Option A – flash the ready-made file (no Arduino IDE needed):**

1. Plug the ESP32 into the computer with a USB-C **data** cable. If no serial port appears, install the CP210x or CH340 USB driver (whichever chip your board has).
2. Open the Espressif web flasher **https://espressif.github.io/esptool-js/** in Chrome or Edge. Set the baud rate to 460800, click **Connect** and pick the port.
3. Add **`Firmware/NafsanArm_ESP32_full.bin`** at flash address **0x0**, then click **Program**. If it can't connect, hold the board's **BOOT** button while it starts.
4. Press **EN** (reset). The blue LED on the ESP32 blinks briefly every 2 seconds: the robot is waiting for a phone.

**Option B – Arduino IDE (to change the program):**

1. Install the **esp32 by Espressif Systems** board package (version 3.x) in the Boards Manager.
2. Open `Firmware/NafsanArm_ESP32/NafsanArm_ESP32.ino`. `nafsan_esp32.h` comes with it.
3. Choose these settings, then **Upload**. No extra libraries are needed.
   - Board: **ESP32 Dev Module**
   - Partition Scheme: **Minimal SPIFFS (1.9MB APP with OTA/190KB SPIFFS)**
4. The settings are at the top of the sketch: `TRIM` (servo trims, section 8), `DIR` (servo directions), `HOME` and the `DEMO` table. The collision shapes between the "guard shapes" lines are written by `CAD/guard_shapes.py`: don't edit them by hand.

**Updates over Wi-Fi (no cable):**

1. Join the robot's Wi-Fi (phone apps section) and open **http://192.168.4.1/update**.
2. Pick **`NafsanArm_ESP32.bin`** (the small file, not `_full`).
3. To make your own, use Arduino IDE **Sketch → Export Compiled Binary**.

**Names:** the robot calls itself **NAFSAN-ARM-xxxx** on Bluetooth and on Wi-Fi. xxxx comes from the ESP32's own chip number, so a class full of robots never mixes them up. The Wi-Fi password is **nafsan123**. The serial monitor (115200 baud) prints both names at start-up and accepts the same commands.

**Blue LED on the ESP32:**

- Short blink every 2 s: waiting.
- Steady: a phone is connected.
- Double blink: auto mode.
- Fast blink: a show is running.

**Behaviour**

- **Smooth moves:** every joint eases in and out. All joints of one move arrive together. The speed is 1–9 (default 5).
- **Collision guard:** every target is checked first. A refused move beeps low, and the arm stays where it is.
- **Record and play:** move the arm to a pose and send `R`. It stores up to
  30 poses until you switch off. `P` plays them in a loop. `Z` clears them.
- **Demo:** `D` runs the pick-and-place demo. Put the printed cube 118 mm in front of the turntable's
  centre and 50 mm to the right (the finished picture shows the spot). The arm carries it to the left
  and comes home.
- **Failsafe:** if the phone disconnects, the arm freezes where it is.
- **Telemetry:** every 300 ms the arm sends `T,base,shoulder,elbow,wrist,gripper,poses,mode`. The app shows
  it and its sliders follow the arm.

**Commands** (text, each line ends with a newline; the same over Bluetooth, Wi-Fi and USB serial). A number command takes the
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

If one moves the wrong way, flip its sign in `DIR` in the sketch and upload again. The defaults
(`1, 1, -1, 1, 1`) are right for MG90S / SG90 servos mounted as described.

**2. Calibrate.** Send `K` (or tap **CALIBRATE**). Every servo goes to 90°:

- The turntable faces forward.
- The upper arm points straight up.
- The forearm and the hand are level.
- The jaws are half open.

A spline tooth is about 15–17°, so some joints will be a few degrees off. Correct them in the sketch with
`TRIM` (degrees, in the order base, shoulder, elbow, wrist, gripper), then upload again (USB or Wi-Fi).

**3. Demo.** Put the cube on its spot (section 7) and send `D`. The jaws should close centred on the
cube. If the arm misses by a few millimetres, check the trims again.

## 9. Phone apps

![Phone app](Images/phone_app.png)

**Android – App Inventor app over Bluetooth (`PhoneApp/NafsanArm_Android.aia`)**

1. Open **https://ai2.appinventor.mit.edu**, sign in and choose **Projects → Import project (.aia) from my computer**.
2. Then **Build → Android App (.apk)** and install it on the phone. To try it straight away instead, use the **MIT AI2 Companion** app with **Connect → AI Companion**.
3. Pair the phone with **NAFSAN-ARM-xxxx** once, in the phone's Bluetooth settings.
4. Open the app, tap **CONNECT** and pick the robot. Allow "Nearby devices" when asked.

**iPhone / iPad (and any phone, tablet or laptop) – Wi-Fi**

iPhones can't use the ESP32's Bluetooth Classic, so the robot also makes its own Wi-Fi hotspot.

1. Switch the robot on. In the phone's Wi-Fi settings, join **NAFSAN-ARM-xxxx** (password **nafsan123**). Stay connected even if the phone says "No internet".
2. Open **http://192.168.4.1** in Safari or Chrome. The controller page loads from the robot itself, so nothing needs installing.
3. **Share → Add to Home Screen** makes it open like an app.

`PhoneApp/NafsanArm_WiFi_iPhone.html` is a copy of that page.

Both apps have:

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
python guard_shapes.py         # fits the collision shapes and writes them into the sketch
python check_fit.py            # must end with "ALL CHECKS PASSED"
python bed_layouts.py          # print beds -> STL/
python design_sheet.py         # 2D design sheet -> Images/
python arm_wiring.py           # wiring diagram -> Images/
python assembly_guide.py       # step-by-step pictures -> Images/guide/ (a few minutes)
python kit_photo.py            # electronics kit picture -> Images/arm_electronics_kit.png
python animate.py              # 3D animation -> Images/arm_animation.mp4 + .gif (needs ffmpeg)
python build_guide_pdf.py      # this README -> "Nafsan Arm robot kit R1 (ESP32) - Build Guide.pdf" (needs Chrome or Edge)
cd ../PhoneApp
python build_app.py            # phone apps -> NafsanArm_Android.aia + NafsanArm_WiFi_iPhone.html
cd ../../Common
python build_firmware.py "Nafsan Arm robot kit R1 (ESP32)"   # sketch -> .bin files (needs arduino-cli + the esp32 core)
```

**What `check_fit.py` tests (72 checks, all passing, see `CAD/check_report.txt`):**

- **Printed parts:** every part is one solid piece and lies flat on the bed.
- **Servos:** all 5 servos fit their windows (0.3 mm clearance) and come out along their shaft. Every ear screw lines up with a solid pilot hole.
- **Horns:** each of the 5 horns fits its pocket.
- **Base:** the parts inside fit without touching: the ESP32 deck with its Dupont and servo plugs, the battery, the buck, the switch, the lid screws and the base servo. The deck stays under the lid, and a USB-C plug reaches the ESP32 through the back-wall hole. The turntable clears the lid from –90° to +90°.
- **Gripper:**
  - The jaws and gears never jam from 0 to 100 %.
  - Closed, the pads almost touch (0.3 mm).
  - Fully open, they are 41 mm apart.
- **Program:** the geometry and joint limits in the sketch are the same as the 3D model.
- **Collision guard:**
  - 480 poses that the program allows are all free of collisions in the real 3D model (ESP32 deck included).
  - The guard's capsules wrap the real parts.
  - Every tick of the demo passes the guard.
- **Demo:**
  - The gripper is centred over the cube when it picks it up and when it puts it down.
  - Only the pads touch the cube.
  - The carried cube clears the table.

## 11. Troubleshooting

| Problem | Fix |
|---|---|
| Nothing happens at power-on | Check that the buck converter gives 5.0 V and is wired to the PCA9685's V+ terminal the right way round. Then check the jumper from the PCA9685 left header V+ to the ESP32 5V pin. The ESP32's red power LED must be on. |
| The serial monitor says "PCA9685 not found" | Check the 4 I²C jumpers: SDA → 21, SCL → 22, VCC → 3V3, GND → GND. Leave the PCA9685's address pads open (0x40). |
| The computer doesn't see the ESP32 | Use a USB-C **data** cable (not charge-only) and install the CP210x / CH340 driver. To upload, hold **BOOT** while the upload starts. |
| Android can't find the robot | Pair it first in the phone's Bluetooth settings (NAFSAN-ARM-xxxx). Turn the robot off and on, and make sure no other phone is connected to it. |
| iPhone: the page doesn't load | Check that the phone is still on the NAFSAN-ARM Wi-Fi (it may jump back to your home Wi-Fi). Type **http://** in front of 192.168.4.1. Turn off mobile data, or iOS's "Private Relay", if it keeps trying the internet. |
| The ESP32 resets when the servos or motors move | The buck converter is too weak or set too low. Use the size in the parts list, set to 5.0 V, and charge the cells. Don't run it from USB power alone. |
| Servos twitch when the arm moves | The buck must give 5 V at 3 A or more, with the capacitor. Check that all grounds are joined. Charge the cells. |
| A joint moves the wrong way | Run the joint test (`T`) and flip that joint's `DIR` sign (section 8). |
| A move beeps and nothing happens | The collision guard refused it: the pose would hit the table, the base or the arm. Move another joint first (for example lift the shoulder). |
| The arm sags or shakes | Use MG90S servos for base, shoulder, elbow and wrist. Lower the speed. Check the battery. |
| The gripper misses the cube | Check the trims (section 8). Put the cube exactly on its spot. |
| The jaws do not close together | Re-mesh jaw B one tooth (step 8). Loosen the pivot screw a little. |
| Recorded poses are gone | They are kept in memory only until you switch off. |

## Licence

© 2026 NAFSAN ROBOTICS. The whole project (3D designs, STL files, pictures, this guide and all code
in `CAD/`, `Firmware/` and `PhoneApp/`) is licensed **CC BY-NC-SA 4.0**: free to build, change and
share for **non-commercial** use, with credit, under the same licence. Selling printed parts, kits
or robots made from these files needs written permission. See [LICENSE](LICENSE).

ESP32 is a trademark of Espressif Systems (Shanghai) Co., Ltd. NAFSAN ROBOTICS is not connected with or endorsed by Espressif. App Inventor is a project of MIT. LEGO® is a trademark of the LEGO Group, which does not sponsor or endorse this project.
