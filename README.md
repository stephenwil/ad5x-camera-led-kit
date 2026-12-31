# FlashForge AD5X — 24V LED Wiring Guide & 3D-Printable USB Camera Mount Kit

Reference guide and hardware files for adding:

1. **24V chamber lighting** wired directly to the FlashForge AD5X mainboard `LED` header (including the JST-XH reversed-polarity guide, cable length/gauge specs, routing, and Z-Mod PWM control).
2. **Support-free, screwless 3D-printable case, ball-joint mount, and cable management kit** for a compact Mini USB-C 720p UVC camera module (`ESP32-USB-720`).

---

## 1. 24V LED Strip Wiring & Polarity Guide

![FlashForge AD5X 24V LED JST-XH Polarity Guide](wiring/ad5x-led-polarity-guide.svg)

> Interactive/standalone HTML version: [`wiring/ad5x-led-polarity-guide.html`](wiring/ad5x-led-polarity-guide.html)

### Mainboard Port & Electrical Specs

| Spec | Value |
| --- | --- |
| **Port location** | Mainboard behind the rear cover — **yellow 2-pin socket labeled `LED`**, directly above the white 4-pin `PLA FAN` (`J16`) socket |
| **Connector type** | **2-pin JST-XH (2.54 mm pitch)** female plug housing with male crimp pins |
| **Voltage** | **24V DC** (use 24V LED strips/bars only — do **not** connect 5V or 12V strips without a buck converter) |
| **Cable length** | **80 cm – 1 m** recommended (the OEM FlashForge AD5M/AD5X LED bar uses a ~72 cm lead; 1 m gives slack to open the rear cover cleanly) |
| **Wire gauge** | **22 AWG** (or **24 AWG**) 2-core wire (typical 24V COB strip draws < 0.5 A) |

### Polarity Warning (Pre-Wired JST-XH Pigtails)

A **2-pin JST-XH (2.54 mm) pigtail** is a short pre-wired white plastic 2-pin plug with bare red/black leads on the other end.

- **Common trap:** Off-the-shelf pre-wired red/black JST-XH pigtails are frequently **reversed** relative to the AD5X/AD5M mainboard — plugging straight in often puts **black on `+24V`** and **red on `GND (-)`**.
- **Seen in practice:** on a ready-made 1 m XH2.54 fan extension lead, the **black** wire measured `+24V` and the **red** wire was `-`.
- **Source of truth: a multimeter reading at the free end of the lead** (steps below), not the wire colours. The `LED` socket's own `+`/`-` marks can be partly hidden under the black foam on the board. The `- +` printed just to the left belongs to the empty `Filter-FAN-OUT` position, not to `LED`.
- The diagram above is schematic: on the board the two pins sit side by side, not one above the other.
- **How to swap the pins (no crimper needed):**
  1. Flip the white JST-XH housing to the side with the **two small square windows** showing the metal crimp terminals.
  2. Use a needle, pin, or craft-knife tip to gently lift one small plastic retaining tab slightly upward.
  3. Pull the wire gently backward to slide the metal pin out, then repeat for the second pin.
  4. Swap their positions and push both pins back in until they click into place; tug lightly to confirm they are locked.
- **No-depinning shortcut:** Alternatively, leave the plug pinned as-is and wire whichever lead measures as `+` to the LED strip's `+24V` solder pad and the other lead to `GND (-)`.
- **Check the voltage and polarity before joining the strip:**
  1. Switch off and **unplug the printer from the mains**. There are mains parts behind the rear cover. Unplug the IFS cable, take out the cover's six cross-head screws and plug the lead into the yellow `LED` socket.
  2. Route the lead to the front, tape its two bare ends apart, then refit the cover and the IFS cable.
  3. Power on, let the printer finish starting up, then send `LED_ON`. Z-Mod sets the light to 50% at startup, and at 50% a meter can read about 12 V.
  4. Measure DC volts across the two ends. **About `+24 V`** means the wire on the red probe is `+`. **About `-24 V`** means the wire on the black probe is `+`. Anything else: stop and find out why.
  5. Label the `+` wire, then switch off and unplug again before soldering. Insulate each joint separately.
- **If the strip stays dark:**
  - Plain 24V COB/SMD LED strips behave like diodes: reversed polarity simply leaves the strip dark. Power off the printer and flip the two leads.

### Cable Ordering & Routing Tips

- Most generic 2-pin JST-XH pigtails are only **15–30 cm** long. Look for a **1 m pre-wired 2-pin JST-XH (2.54 mm)** cable, extend a short pigtail with ~80 cm of 22 AWG 2-core wire, or use a direct-fit **FlashForge AD5M/AD5X 24V LED bar** (ships with a ~72 cm lead and matched polarity).
- **Where the strip goes:** on the flat **inside face of the top front beam**, near its lower edge, with the LEDs facing the bed. Keep it off the flat ribbon cable at the right-hand end, and check that the print head clears it in both front corners before sticking it down. FlashForge's own light bar uses a printed holder on top of the beam instead.
- **Frame routing path:** strip → down inside the **right front column** → along the **right metal beam** → through the **rear pass-through** into the mainboard bay behind the back cover. FlashForge's [LED guide](https://wiki.flashforge.com/en/ad5x/Add-an-LED-Light-to-Your-AD5X) has photos of each step.
- **Cutting a COB strip:** cut only on a marked line, across the middle of the copper pads, at the end without wires. Cover the cut end so the pads can't touch the metal beam.

### Firmware Control

- **Z-Mod / Mainsail (PWM dimming supported):**
  - `LED_ON` — turn light on
  - `LED_OFF` — turn light off
  - `LED S=50` — set brightness from `0` to `100`%
  - The light comes on at 50% when the printer starts.
- **On while printing, off when finished (Z-Mod):** add this to `mod_data/user.cfg` and restart Klipper. `START_PRINT` and `END_PRINT` call these two hooks. A cancelled print leaves the light on.
  ```ini
  [gcode_macro _USER_PREPARE_PRINT]
  gcode:
      LED_ON

  [gcode_macro _USER_END_PRINT]
  gcode:
      LED_OFF
  ```
- **Stock firmware:** Turns on automatically at boot; toggleable over the network via Orca-Flashforge or Flash Maker.

---

## 2. 3D-Printable Mini USB-C Camera Case & Mount Kit

![AD5X Camera Mount Kit Preview](camera-mount/preview.png)

A **100% hardware-free, support-free** camera enclosure, adjustable 12 mm ball-joint double-sided-tape mount, cable winder, and cable clips designed for the FlashForge AD5X (open-frame or enclosed).

### Target Camera Dimensions (`ESP32-USB-720` Mini USB-C 720p UVC Module)

- **PCB width:** `10.1 mm` (shell cavity `10.6 mm`)
- **Total length (incl. USB-C):** `28.6 mm` (cavity `28.2 mm`, leaving the USB-C shell slightly proud so an `11.8 mm` cable boot clears cleanly)
- **Thickness (back of PCB to lens tip):** `6.6 mm` (cavity depth `6.8 mm`)
- **Thickness (back of PCB to USB-C top):** `4.2 mm` (the cavity floor is left clear under the USB-C; the sliding lid holds the PCB flat)
- **Lens aperture:** `7.8 mm` inner stop with a 45° front chamfer widening to `10.0 mm` (no vignetting)

### STL Files (`camera-mount/stl/`)

All meshes are verified **100% watertight / manifold** with zero overhangs steeper than 45°.

| File | Part | Size (X × Y × Z) | Notes |
| --- | --- | --- | --- |
| [`01_camera_shell.stl`](camera-mount/stl/01_camera_shell.stl) | Camera Shell | `15.2 × 30.0 × 10.4 mm` | Prints face-down (lens hole on bed); 45° V-groove lid tracks |
| [`02_lid_ball.stl`](camera-mount/stl/02_lid_ball.stl) | Sliding Lid + 12 mm Ball + Strain-Relief Tail | `12.0 × 40.0 × 25.6 mm` | Prints inner-face down; snug 0.12 mm lid fit; ball on a 7.4 mm stalk; zip-tie waist |
| [`03_lock_nut.stl`](camera-mount/stl/03_lock_nut.stl) | Threaded Lock Nut | `25.0 × 25.0 × 14.0 mm` | Knurled; internal 2.5 mm-pitch thread + cone that squeezes the petals. Prints cone-end down |
| [`04_tape_base_socket.stl`](camera-mount/stl/04_tape_base_socket.stl) | Tape Base + Threaded 4-Petal Socket | `34.0 × 26.0 × 17.3 mm` | Flat pad for VHB / double-sided tape; threaded boss under the socket |
| [`05_cable_winder.stl`](camera-mount/stl/05_cable_winder.stl) | Stick-On Cable Winder | `62.0 × 22.0 × 18.0 mm` | Dual-bollard spool to tidy excess USB cable on the frame |
| [`06_cable_clip.stl`](camera-mount/stl/06_cable_clip.stl) | Stick-On Cable Clip | `16.0 × 9.0 × 10.0 mm` | Prints on its side for strong C-clip spring arms (fits ~3.5–4.5 mm cable) |
| [`ad5x_camera_kit_full_plate.stl`](camera-mount/stl/ad5x_camera_kit_full_plate.stl) | Complete Single Build Plate | `102.0 × 87.0 × 25.6 mm` | All parts above + 4× cable clips arranged with ≥ 6 mm spacing |

### Printing & Assembly

- **Material:** PETG or ASA recommended (especially if enclosed); PLA works for open-frame use.
- **Settings:** `0.2 mm` layer height, `3–4` perimeters/walls, `20%` infill, **no supports**, **no brim needed** (optional small brim on `04_tape_base_socket.stl` if bed adhesion is marginal).
- **Assembly:**
  1. Drop the camera module lens-first into `01_camera_shell.stl` and slide `02_lid_ball.stl` in from the USB-C end until it seats.
  2. Drop `03_lock_nut.stl` over the ball onto the stalk, **narrow (cone) end towards the lid**, then push the ball into the 4-petal socket on `04_tape_base_socket.stl`.
  3. Aim the camera, then lift the nut over the petals and screw it onto the base's thread (clockwise). About a turn after it touches the petals the ball locks; back it off a little to re-aim.
  4. Strap the USB cable to the lid's notched strain-relief tail with a small zip-tie or velcro strip, and route slack using the stick-on cable clips and winder.

### Corner Housing (stock camera position)

A one-piece alternative to the ball mount, for a printer without the stock camera. It holds the same camera module inside the front-right post, where the FlashForge camera goes, aimed 48° round towards the bed and 15° down. It needs one screw and no tape. Test-fitted on an AD5X.

| File | Part | Size (X × Y × Z) | Notes |
| --- | --- | --- | --- |
| [`08_corner_housing.stl`](camera-mount/stl/08_corner_housing.stl) | Camera shell with fused bracket | `23.3 × 30.0 × 24.3 mm` | Prints as supplied, lens hole on the bed, no supports or brim. PETG: about 20 minutes and 4 g |
| [`09_corner_cover.stl`](camera-mount/stl/09_corner_cover.stl) | Sliding cover + cable tail | `12.4 × 40.0 × 2.0 mm` | `02_lid_ball` without the ball, with small detents that hold it closed |

- **Screw:** `3.5 mm` across the threads, with about `6 mm` of thread under the head. It cuts its own thread in the `3.1 mm` hole, which is only `5.25 mm` deep, so put a washer under the head of a longer screw or it will push through into the camera.
- **Which hole:** the plain hole in the post, directly **above** the threaded one. The small angled slot is `20 mm` above it.
- **Fitting:**
  1. Drop the camera in lens-first and slide the cover on from the USB-C end. Strap the cable to the tail with a small zip-tie.
  2. Hold the housing inside the post with the USB-C plug pointing down, and put the peg in the angled slot.
  3. Drive the screw from the front of the post, through the plain hole into the housing.
- The aim is fixed. To change it, edit `YAW`, `PITCH` and `LENS` at the top of the generator.

### Regenerating the STLs

[`camera-mount/generate_mount.py`](camera-mount/generate_mount.py) is a pure-Python parametric generator with zero third-party dependencies:

```bash
python3 camera-mount/generate_mount.py
```

It rebuilds all 7 STL files in `camera-mount/stl/` and automatically verifies manifold watertightness and positive volume for every mesh.

The corner housing has its own generator, which needs two packages:

```bash
pip install numpy manifold3d
python3 camera-mount/generate_corner_housing.py
```
