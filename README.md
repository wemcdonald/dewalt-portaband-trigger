# DEWALT DCS374B Rotary Variable-Speed Trigger Actuator

Turn your **DEWALT 20V MAX XR Deep Cut Band Saw (DCS374B)** in a mini table (like a SWAG Off Road portaband table) into a hands-free stationary saw. This quick-detach rotary actuator clamps onto the left side of the handle so you can dial in any blade speed and keep **both hands on your workpiece**.

**3D Model Downloads:** [Printables](https://www.printables.com/model/1962434-dewalt-dcs374b-portaband-rotary-trigger-actuator-p) · [Thingiverse](https://www.thingiverse.com/thing:7453677)

| Mounted on SWAG Portaband Table | Front Close-Up (ASA + PETG) |
| :---: | :---: |
| ![Mounted on SWAG Table](docs/photos/02_mounted_table_closeup.jpg) | ![Front Close-Up](docs/photos/01_closeup_front.jpg) |

| Full Stationary Saw Setup | Quick-Detach Clamshell & Plunger |
| :---: | :---: |
| ![Full Stationary Saw Setup](docs/photos/03_full_table_setup.jpg) | ![Open Clamshell Detail](docs/photos/04_clamshell_open.jpg) |

### How It Works
* **Push-to-Turn Safety Lock (`OFF` at 12 o'clock):** When off, the red knob pops out into a locking notch so an accidental bump can't start the saw.
* **Hands-Free Variable Speed:** Push the knob in and turn **clockwise** — up to half a turn (`MAX` at 6 o'clock) for full speed. Let go and the built-in friction clutch holds whatever speed you choose.
* **Instant One-Motion Shutoff:** Twist or slap the red wing **counterclockwise** back to `OFF`. No pushing required — the spring pops the knob right back out into the safety lock.
* **Quick-Detach & Safety-Friendly:** Clamps on and off in seconds with a single thumbknob, and leaves DeWalt's built-in trigger lock-off button completely clear on both sides.

![Full Exploded View](docs/images/01_exploded.png)

---

## Hardware & Tools Needed

*The links below aren't necessarily the cheapest — they're just the assortment packs I bought since I like to have plenty of hardware on hand.*

### Screws
* [**M4 Hex Head Bolts**](https://www.amazon.com/dp/B0DC4TPB7B)
  * **1× M4 × 45 mm** — Center axle shaft
  * **2× M4 × 60 mm** — Rear hinge pin (1×) and quick-detach clamp knob (1×)
* [**M4 Button Head Cap Screws** *(kit also includes hex nuts & flat washers)*](https://www.amazon.com/dp/B0B38YSGD7)
  * **1× M4 × 10 mm** — Trigger bumper screw (inside the plunger)
  * **2× M4 × 16 mm** — Rear chassis plate screws
  * **4× M4 × 20 mm** — Front locking bezel screws

### Nuts, Washers & Springs
| Qty | Part | Where It Goes |
| :---: | :--- | :--- |
| **7** | [**M4 Standard Hex Nuts**](https://www.amazon.com/dp/B0B38YSGD7) | 4× left clamp corners, 2× chassis plate tail, 1× right clamp |
| **4** | [**M4 Nyloc Locknuts**](https://www.amazon.com/dp/B0DFC5TLL2) | 1× rear hinge, 1× plunger bumper, 1× friction clutch, 1× outer knob |
| **3** | [**M4 Flat Washers**](https://www.amazon.com/dp/B0B38YSGD7) | 2× on either end of the compression spring, 1× under outer knob Nyloc |
| **1** | [**M4 Belleville Disc Spring**](https://www.amazon.com/dp/B07CSQDS7F) *(or M4 wave washer)* | Keeps smooth, vibration-proof tension on the friction clutch |
| **1** | [**0.7 × 7 × 20 mm (10-lap) Compression Spring**](https://www.amazon.com/dp/B0BVTMNTN7) | Pops the red knob back out into the `OFF` safety lock |

*(The two friction washers `09a` and `09b` are 3D-printed parts included in the files — thin cork or leather washers also work great.)*

### Tools & Supplies
* **7 mm deep socket** *(1/4" drive)* or **7 mm hollow-shaft nut driver** — required to reach the recessed friction-clutch Nyloc nut over the center bolt (a shallow socket will bottom out on the bolt threads) and to tighten the recessed outer knob nut.
* **2.5 mm hex (Allen) key** — for the M4 button-head cap screws *(or matching driver for your screws)*.
* **7 mm wrench or pliers** — to hold the rear hinge bolt while tightening its Nyloc nut.
* **Superglue** — holds the captive nut in `01 Right Clamp` and bolt head in `08 Clamp Knob`.
* **Painter's tape** *(optional)* — handy for holding the back hardware in place during Step 1.

---

## Printing Guide

All `.stl` and `.3mf` files in [`output/stl/`](output/stl/) are already pre-oriented flat on the build plate.

![Print-Bed Orientations](docs/images/02_print_orientations.png)

### Recommended Settings & Materials
* **Tested Filament Combo:** **ASA** for the clamp, chassis, cam, plunger, and bezel + **PETG** for the high-vis red knobs and contrasting `OFF` / `MAX` text worked great. All-PETG, ABS, or PA-CF also work well. *(Avoid standard PLA — saw vibration and shop heat can cause PLA to creep under clutch tension.)*
* **Friction Washers (`09a`, `09b`):** Print in **TPU** or **PETG**.
* **Strength:** **4–5 walls**, **35–45% gyroid infill**, **0.20 mm layer height**.
* **Supports:** **None** on `01`–`06`, `08`, or `09`. For **`07_wing_knob`**, you can use **OrcaSlicer's overhang settings** instead of supports (or use small tree supports touching the build plate only under its 3 small side lugs).
* **Multicolor `OFF` / Speed-Ramp / `MAX` Legends (Optional):**
  * Drop **`output/stl/03_chassis_plate_multicolor.3mf`** into OrcaSlicer, Bambu Studio, or PrusaSlicer and assign a contrasting filament (like yellow or white) to the text inlay. Because the plate prints face-down, it only takes **3 filament swaps**.
  * Single-color printer? Just print **`03_chassis_plate.stl`** by itself.

### Printed Parts Checklist
| File | Qty | Notes |
| :--- | :---: | :--- |
| `01_clamp_right.stl` | 1 | Right half of handle clamp |
| `02_clamp_left.stl` | 1 | Left half of handle clamp |
| `03_chassis_plate_multicolor.3mf` *(or `03_chassis_plate.stl`)* | 1 | Front chassis with flush `OFF` / `MAX` legends |
| `04_spiral_cam_hub.stl` | 1 | Rotary cam & drive hub |
| `05_guided_plunger.stl` | 1 | Captive trigger plunger (prints flat on its side for strength) |
| `06_locking_bezel.stl` | 1 | Push-to-Turn locking ring |
| `07_wing_knob.stl` | 1 | Main control knob (print in high-vis red; Orca overhangs or tree supports) |
| `08_clamp_thumbknob.stl` | 1 | Quick-detach clamp knob (print in high-vis red) |
| `09a_friction_washer_back.stl` & `09b_friction_washer_front.stl` | 1 ea | Clutch friction washers (TPU or PETG) |

---

## Assembly Instructions

> **Safety First:** Keep the battery **out** of your band saw for the entire assembly and trigger calibration.

### Step 1 — Load the Back Hardware into `02 Left Clamp`

Build the entire left-side mechanism first — you'll attach `01 Right Clamp` at the end so it stays out of your way while assembling.

![Step 1: Load Back Hardware into 02 Left Clamp](docs/images/03_step1_left_clamp.png)

1. Drop the **M4 × 45 mm hex bolt** into the center hex pocket on the back of **`02 Left Clamp`** so the threads point straight out the front.
2. Press **4× M4 hex nuts** into the 4 corner hex pockets around the back of the circular pad.
3. Drop **2× M4 × 16 mm cap screws** into the two deep round pockets inside the curved handle grip so their threads poke out the front. *(A small strip of painter's tape over the bolt heads keeps everything from falling out while you flip it over.)*

---

### Step 2 — Install the Cam, Plunger & Chassis Plate

![Step 2: Cam, Plunger & Chassis Plate](docs/images/04_step2_cam_plunger.png)

1. **Back friction washer:** Slide **`09a Back Washer`** onto the center M4 × 45 mm bolt.
2. **Spiral cam (in the `OFF` position):** Slide **`04 Spiral Cam`** onto the center bolt so that:
   * The **fattest part of the spiral** points **left** (away from the handle), and
   * The **two flat sides** on the protruding hub sit **vertical** (facing left and right).
3. **Prep & drop in the plunger:**
   * Slide **1× M4 Nyloc nut** into the side slot on **`05 Plunger`**.
   * Thread the **M4 × 10 mm button-head cap screw** in from the **trigger side** so the smooth rounded head sticks out toward the trigger. Leave it screwed roughly halfway in for now.
   * Set the plunger into the guide channel of `02 Left Clamp` with its rounded nose resting against the thin side of the cam.
4. **Install `03 Chassis Plate`:**
   * Press **2× M4 hex nuts** into the two hex traps on the **front face** of the chassis tail.
   * Slide the chassis plate over the cam hub and plunger so the two M4 × 16 mm screws line up with those nuts, and tighten both screws from inside `02 Left Clamp`'s curved grip.

---

### Step 3 — Set the Clutch Drag, Bolt the Bezel & Add the Knob

![Step 3: Clutch, Bezel, Spring & Knob](docs/images/05_step3_clutch_bezel_knob.png)

1. **Build & tune the friction clutch** *(inside the hollow blue cam hub)*:
   * Slide **`09b Front Washer`**, then the **M4 Belleville (or wave) washer**, then **1× M4 Nyloc nut** onto the center bolt.
   * Tighten the Nyloc nut a little at a time with a **7 mm deep socket** until turning the cam hub feels smooth and firm — stiff enough that pushing on the plunger nose can't spin the cam backward on its own.
2. **Bolt on `06 Locking Bezel`:**
   * Place the bezel over the front of the chassis with its **big notch at 12 o'clock** (pointing straight up toward `OFF`).
   * Fasten it with **4× M4 × 20 mm cap screws** into the 4 corner nuts you loaded in Step 1. The screw heads sit flush inside the bezel counterbores.
3. **Add the spring & `07 Wing Knob`:**
   * Stack onto the center bolt: **M4 flat washer → `0.7 × 7 × 20 mm` compression spring → M4 flat washer**.
   * Slide **`07 Wing Knob`** onto the flat-sided cam hub with the red wing pointing straight **UP (`OFF`)**.
   * Drop the last **M4 flat washer** and **M4 Nyloc nut** into the recessed pocket on the front of the knob. Tighten just until the knob sits cleanly popped out in the `OFF` notch and still pushes in smoothly to clear the lock and turn clockwise.
4. **Bench test before attaching the right clamp:** Push the red knob in, turn clockwise toward `MAX` (watch the plunger extend smoothly and stay put when you let go), then twist counterclockwise back to `OFF` — the knob should snap cleanly back out into the locked position.

---

### Step 4 — Attach `01 Right Clamp`, Mount on Your Saw & Dial In Full Speed

![Step 4: Attach Right Clamp & Mount on DEWALT DCS374B](docs/images/06_step4_clamshell_mount.png)

1. **Hinge the two clamp halves together:**
   * Line up the rear hinge knuckles of **`01 Right Clamp`** with your completed left assembly, slide an **M4 × 60 mm hex bolt** through, and thread on an **M4 Nyloc nut** so the hinge swings freely without slop.
2. **Prep the quick-detach clamp (with superglue):**
   * Add a small dab of **superglue** and press **1× M4 hex nut** into the lower hex pocket of **`01 Right Clamp`**.
   * Add a small dab of **superglue** and press the second **M4 × 60 mm hex bolt** into the hex pocket of **`08 Clamp Knob`**.
   * *(Gluing both keeps them from pulling loose when you unscrew the clamp knob to remove the actuator.)*
3. **Clamp it onto your saw** *(battery still removed)*:
   * Open the clamshell around your DCS374B handle with the knob on the **left side**, swing it closed, and snug the red **`08 Clamp Knob`** into the right-side nut.
   * Check that DeWalt's cross-bolt lock-off button above the trigger slides freely to both left and right sides.
4. **Dial in the trigger screw:**
   * At **`OFF` (12 o'clock)**, make sure there is a small air gap between the plunger's **M4 × 10 mm** screw head and the trigger face (zero trigger contact).
   * Push the knob in and turn clockwise to **`MAX` (6 o'clock)**. Turn the M4 × 10 mm cap screw in or out (unclamp briefly if needed) until the trigger reaches full pull right at `MAX` without bottoming out hard against the saw housing.
5. **Final check:** Return the knob to **`OFF`**, confirm it locks out cleanly, install your battery, and test the variable speed and instant counterclockwise shutoff before making your first cut.

---

## Quick Troubleshooting

* **Speed creeps down while cutting:** Pop off the outer knob nut/knob and tighten the inner clutch Nyloc nut 1/8–1/4 turn with a 7 mm deep socket.
* **Knob is hard to turn:** Back off the inner clutch Nyloc nut 1/8 turn.
* **Knob won't push in far enough to unlock:** Make sure the outer knob Nyloc nut isn't bottomed out against the spring coils.

---

## Optional CNC Upgrades & Parametric Source

* **2.5D CNC Mill Upgrades:** The four core mechanism plates (`03_chassis_plate`, `04_spiral_cam_hub`, `05_guided_plunger`, and `06_locking_bezel`) are pure 2.5D profiles ready to mill from **6061-T6 aluminum** or **Delrin (Acetal)**. Ready-to-use `.step` and 2D `.dxf` files are included in [`output/step/`](output/step/) and [`output/dxf/`](output/dxf/). Keep the two handle clamps 3D-printed so they grip the rubber handle cleanly without scratching it.
* **Customizing the CAD:** All dimensions and clearances live in [`params.py`](params.py), and the smoothed handle scan profiles live in [`scan_profiles.json`](scan_profiles.json). After editing parameters, regenerate all STLs, STEPs, DXFs, and automated interference checks with:
  ```bash
  .venv/bin/python build_cad.py
  .venv/bin/python verify_and_render.py
  ```
