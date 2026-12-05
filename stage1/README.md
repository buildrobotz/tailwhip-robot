# Stage 1: the bare-minimum balancer

Build this before the full Tailwhip. One TT motor, a wheel on each end of its shaft, two 18650s on top, an ESP32,
an IMU and a motor driver; then one wheel sensor. One question: **is a TT motor fast enough to keep a body upright with a PID loop?**

**Status:** designed and simulated. Two earlier bodies were printed and set aside (see the build log in
`docs/snap.md`); the current snap-together body is not printed yet. Not built. The firmware compiles for the ESP32 but has not run
on hardware. Every motor and mass figure is an estimate carried over from the published Tailwhip.

![stage 1](out/render_hero.png)

## The three stages

| Stage | Robot | Proves | Adds |
|---|---|---|---|
| **1 (this)** | One TT motor, two wheels on one shaft, PID | A TT motor can balance a body at all | Milestone A: nothing, the minimum. Milestone B: one wheel sensor |
| 2 | Two TT motors, body held at a lean, a fixed weight on a bar or tail | The body can stand at an angle if a weight balances it; steering | Second motor, a second wheel sensor, the bar |
| 3 | The full Tailwhip | A moving tail as the counterweight; creature behaviours | Four servos, shells, learned control |

Each stage reuses the one before: stage 1's core, electronics and firmware carry into stage 2.

**Stage 1 passes when** the real robot stands for 60 s on a flat floor, recovers when released from 8 degrees,
and survives light pokes; and its measured wobble, motor speed and dead zone have been fed back into `sim.py`.
That is milestone A, on the IMU alone.

**Milestone B passes when**, with the wheel sensor plugged in, the robot still does all of the above and stays
within about 30 cm of where it started over 60 s.

## What the simulation says

Full results: `out/sim.md`. Clip: `python sim.py video out.mp4` (add `--sensor` for milestone B).
Numbers are for milestone A (IMU only) unless they say otherwise.

- **It balances.** The nominal robot stands, recovers from a release at 14 degrees either way, and takes a
  50 mN s shove at battery height (a 50 g ball arriving at 1 m/s).
- **Left alone, 60 of 60 randomised robots stand for 20 s.** With a random start lean and two shoves of
  20-50 mN s, 258 of 300 (86 %) stay up; with the wheel sensor, 277 (92 %). Nine in ten recover from a 9 degree
  release and a 30 mN s shove (10 degrees and 40 mN s with the sensor).
- **The TT's speed is enough, with a little to spare.** A shove uses up to 0.65 of the 0.68 m/s available.
  A 30 rpm gearmotor recovers from nothing in the same model and a 60 rpm one from 2 degrees; the TT's 200 rpm
  gets 14.
- **Torque, not speed, is the tighter limit.** Doubling the stall torque takes the recoverable lean from 14 to
  20 degrees. That is the case for stage 2's second motor.
- **A lower battery helps.** This was the surprise: with the centre of mass 65 mm above the axle instead of
  85 mm it recovers 16 degrees, not 14, because the motor has less to hold. The mast could be 20 mm shorter.
- **It will wobble.** About +-1 degree at 4 Hz, from the 5 degrees of slop in the gearbox. That is normal for a
  TT balancer, and it is the first thing to compare against the real robot.
- **It will wander.** On the IMU alone it drifts about 50 cm in 20 s and about 1 m in 60 s (medians, left alone).
- **The wheel sensor cuts the drift about four times, and no further.** With it the median is 15 cm in 20 s and
  26 cm in 60 s. One sensor cannot tell which way the wheel turns, and at a standstill most edges come from the
  body rocking over a still wheel; that, not the ring's resolution, is the limit. A second sensor a quarter of a
  window away would fix it and is not part of stage 1.
- **The sensor does not help it balance.** Its speed reading is too coarse and too late, so the balance loop still
  runs on the motor model; the sensor only counts position. With it the robot sways slowly, about 7 cm either way.
- **If the sensor fails it carries on.** The firmware notices within about a second and falls back to the IMU.
- **Getting up by itself is a coin toss.** A fixed kick off the crash bar works for the nominal robot and 57 %
  of the randomised ones (62 % with the sensor). Stand it up by hand.

![nominal run](out/plot_nominal.png)
![limits](out/plot_limits.png)
![wheel sensor](out/plot_sensor.png)
![what limits it](out/plot_sweeps.png)

Not covered: the model is left-right symmetric, so nothing tests the narrow track. See risks.

## Snap-together body (current print, not yet built)

`snap.py` builds the body as five flat pieces in three prints that push together by hand: no screws, nuts or
bolts. Files: `out/snap/print/`. Design check (27 checks, all pass): `out/snap/design.md`. Assembly, the motor numbers, the
one-page wiring sheet (`docs/wiring_page.pdf`) and the build log: `docs/snap.md`.

![snap-together body](out/snap/render_snap.png)

| Print | Copies | What it is | Bambu P1S, 0.2 mm |
|---|---|---|---|
| `cheek` | 1 | Small plate on the left face of the gearbox, with two pegs that go into the motor's mounting holes. Print it first: it is the fit test | 9 min |
| `spine` | 1 | One flat plate: its foot lies on the right face of the gearbox, the battery case is strapped to one side above the motor, the ESP32 and IMU sit on the other | 25 min |
| `rungs_shelf` | 1 | Two rungs, in front of and behind the motor can: each end goes through a slot and latches with a spring arm. And the shelf across the top of the motor, which stops the spine sliding fore-aft and carries the battery case | 8 min |

- **Motor numbers** are now from the Adafruit 3777 drawing: holes 17.6 mm apart and 19.85 mm from the shaft (the
  other two bodies assumed 16 and 18), gearbox 18.6 mm thick, and a 4 mm pin on one face 11.25 mm from the shaft,
  which both plates clear with a hole. They sit in one MEASURE block at the top of `snap.py`.
- **No hardware** apart from two straps for the battery case and three 2.5 mm zip ties (ESP32 x 2, IMU x 1).
  The small boards (BMS, driver, buck, switch) go on the front of the battery case with foam tape or ties.
- 253 g, 24 g of it printed (flat-plate: 76 g, clamshell: 98 g). Centre of mass 81.0 mm above the axle, 170 mm tall.
- **Left out of this version:** crash arms (a fall goes all the way to the floor), the battery tray, the encoder
  ring and wheel sensor.
- **Firmware:** the IMU faces the robot's right, so build with `SNAP_BODY` set to 1 in `stage1_balance.ino`.
- **Not done for this body:** nothing is printed, `sim.py` has not been rerun on `out/snap/model.json`, the wiring
  drawing and the build guide still show the clamshell.

## Flat-plate body (superseded by the snap-together body)

Printed once (2026-11): the motor dimensions were off by a bit, the pin on the gearbox face was not allowed for,
and long M3 bolts with nuts were hard to find. Kept for reference.

The clamshell core below proved hard to print. `flat.py` builds the same robot on two flat plates instead: each
printed part is an outline with holes, printed flat, with nothing facing down and no bridges. Files: `out/flat/print/`.
Design check (33 checks, all pass): `out/flat/design.md`.

![flat-plate body](out/flat/render_flat.png)

| Print | Copies | What it is | Bambu P1S, 0.2 mm |
|---|---|---|---|
| `fit_coupon` | 1 | The bottom of the left plate. Print it first and try it on the motor: shaft hole, two pin holes, sensor window | 7 min |
| `plate_left` | 1 | ESP32 pads, IMU posts, sensor window, ring recess | 38 min |
| `plate_right` | 1 | Rails and tie slots for the BMS, driver, buck, switch and junction board | 36 min |
| `spacers_x6` | 1 | Six 18.6 mm tubes, one on each clamp bolt | 12 min |
| `saddle` | 1 | The battery tray, with slots that drop over the plates' tenons | 21 min |

Hardware that changes: 6 x M3 x 30 bolts and nuts (was 4 x M3 x 20 and 4 x M3 x 12 self-tappers), 2 x M2.5 x 6
self-tappers for the IMU (was M2.5 x 8). The two 3 x 22 mm pins, the strap and the zip ties stay.

- The motor sits between the plates on its two pins. The clamp bolts are all outside the wheel circle, because the
  wheel is 1.2 mm from the plate.
- 326 g (clamshell 352 g), 76 g of it printed. Centre of mass 83.8 mm above the axle (85.4), 170 mm tall (189).
- **Firmware:** the IMU lies on the left plate, so build with `FLAT_PLATE_BODY` set to 1 in `stage1_balance.ino`.
- **Not done for this body:** `sim.py` has not been rerun on `out/flat/model.json`, the wiring drawing and the
  build guide still show the clamshell, and a fall sideways onto the battery is not modelled.

## Mechanical

Full write-up: `docs/mechanical.md`. Design check (38 checks, all pass): `out/design.md`. Geometry: `stage1.py`.
Print files: `out/print/`.

| Quantity | Value |
|---|---|
| Mass | 352 g with the wheel sensor, about 346 g without (98 g printed) |
| Size | 170 mm front to back, 86 mm wide, 189 mm tall |
| Centre of mass | 85 mm above the axle, on the axle fore-aft |
| Track | 52 mm between wheel centres |
| Fall time constant | 116 ms (a lean doubles about every 80 ms) |
| Steady lean one motor can hold | about 18 degrees |
| Rest angle when it falls | 24.7 degrees, on a crash bar |

![views](out/render_views.png)
![printed parts](out/render_print.png)
![board mounts](out/render_mounts.png)

**Four printed parts, PLA, no supports** (plus a thin ring for milestone B):

| Part | Size in print pose (mm) | Mass (g) | Print |
|---|---|---|---|
| `core_left` | 170 x 100 x 30 | about 35 | Flat on the cut face |
| `core_right` | 170 x 87 x 30 | about 35 | Flat on the cut face |
| `mast` | 46 x 62 x 60 | 16.9 | Upright on its foot |
| `tray` | 46 x 82 x 14 | 10.9 | Floor down |
| `encoder_ring` (milestone B) | 50 x 50 x 0.6 | 0.5 | Flat, matte black PLA |

- **Core:** a clamshell round the gearbox, split down the middle. Two 3 x 22 mm steel pins go through the
  gearbox's two M3 holes into both halves, so no screw head sits in the gap beside a wheel. Four M3 x 20 button-head bolts
  with recessed heads and nuts pull the halves together. The crash bars front and back are part of the print.
- **Mast:** a 4 mm plate with edge flanges and a gusset, held to the core by four M3 x 12 self-tapping screws.
  ESP32, motor driver and buck on the back; BMS, switch and junction board on the front. Boards without holes
  sit on printed rails and are held by one zip tie each.
- **Tray:** carries the battery holder; two M3 x 16 self-tapping screws and a strap hold it and the cells.
- **IMU:** on the front face of the core, close to the axle, chip facing forward, on two M2.5 screws.
- **Wheel sensor (milestone B):** the bare TCRT5000 sits in a clip under the left core half, 2.5 mm from a
  printed 16-window ring glued inside the left wheel; its module board sits on the back of the core. The left
  wheel comes off to fit it; the core stays closed.
- **Motor:** it must be the **dual-shaft** TT gearmotor (1:48), with a wheel pushed onto each end.

## Parts

Prices are the published Tailwhip BOM's pack unit prices, mostly unconfirmed.

| Part | Qty | About |
|---|---|---|
| Dual-shaft TT gearmotor 1:48 | 1 | $3.00 |
| 65 mm TT wheel | 2 | $4.00 |
| ESP32 DevKit (classic WROOM-32) | 1 | $7.00 |
| GY-521 MPU-6050 | 1 | $2.60 |
| MX1508 motor driver | 1 | $1.60 |
| Mini360 buck (set to 5.0 V) | 1 | $0.90 |
| 2S BMS with balancing | 1 | $1.60 |
| 2 x 18650 holder, series | 1 | $1.75 |
| 18650 cells | 2 | on hand |
| PTC fuse 3 A, power switch | 1 each | $1.30 |
| 470 uF 16 V, 100 nF (2), 100k (3), 33k | | $0.95 |
| JST-XH 2-pin pair | 2 | $1.60 |
| DC 5.5 x 2.1 mm jack on a pigtail | 1 | $0.70 |
| Perfboard scrap, header pins, four 20 cm jumpers | | $1.35 |
| M3 x 20 button head + nuts (4), M3 x 12 self-tap (4), M3 x 16 self-tap (2), M2.5 x 8 self-tap (2), 3 x 22 mm pins (2) | | $2.00 |
| Zip ties (12), 10 mm strap, wire | | $2.00 |
| PLA | 98 g | $1.60 |
| **Total** | | **about $34** |
| Milestone B: TCRT5000 module, JST-XH 3-pin pair, 100k, 10 nF (2), four-core wire, three 20 cm jumpers | | about $2.70 |

An 8.4 V 1 A Li-ion charger is about $10 more if you do not have one.

## Electronics

Full design: `docs/electronics.md` (power budget, protection, pin map, wire list, power-up checklist, and a
separate milestone B section for the wheel sensor).
Regenerate the diagrams with `python docs/tools/gen_electronics.py`.

![schematic](docs/schematic.svg)
![wiring](docs/wiring.svg)

The IMU takes four wires:

| GY-521 pin | ESP32 pin |
|---|---|
| VCC | 3V3 |
| GND | GND |
| SCL | GPIO 22 |
| SDA | GPIO 21 |

XDA, XCL, AD0 and INT stay unconnected.

Milestone B adds the wheel sensor: its D0 output goes to GPIO 34 and it shares the ESP32's 3V3 pin with the IMU
through a Y-lead. A 3-pin plug lets it go on and come off with no soldering on the robot.

## Firmware

`firmware/stage1_balance/stage1_balance.ino`, board "ESP32 Dev Module". No radio, no laptop in the loop.
It reads the wheel sensor on GPIO 34 if one is plugged in and working, and runs on the IMU alone if not.

- 400 Hz loop: read the IMU, complementary filter for pitch, PID, one PWM pair to the MX1508.
- Arms itself when held within 5 degrees of upright for half a second; lets go past 22 degrees.
- Serial at 115200: gains, trim, direction flip, save to flash, a 50 Hz CSV stream, an open-loop motor test,
  `edit imu|ir` to pick which gain set to change, `wnl` for the motor's no-load speed, `wheel auto|off`, and
  `ir` / `irw 1` to watch the sensor.
- Default gains come from `sim.py tune` (per rad, rad/s, m/s, m). IMU only: kp 1.62, kd 0.37, kv 2.42, kx 0.137.
  With the sensor: kp 1.79, kd 0.30, kv 2.09, kx 0.54. Both assume a no-load wheel speed of 21 rad/s (200 rpm).
- The filter, the PID and the wheel-sensor code are the same code path `sim.py` simulates. Change one, change the other.

### Two more sketches for bring-up

- `firmware/stage1_motor_test/`: the motor and nothing else. Wheels off the ground, flash, and it runs forward
  5 s, stops, runs back 5 s, stops. No IMU and no saved settings, so a wheel that does not turn is a motor, driver
  or power fault. Flash this first.
- `firmware/stage1_web/`: the balance sketch with a tuning page. Copy `wifi_secrets.h.example` to
  `wifi_secrets.h` (ignored by git) with your network's name and password and the robot joins it: open
  `http://tailwhip.local` or the address it prints on serial. Without that file it is its own WiFi network
  (`tailwhip-stage1`, password in `web_ui.ino`) at `http://192.168.4.1`. Sliders for every gain,
  trim and dead zone, a live plot of pitch and motor command, a STOP button (space bar), the motor test, save to
  flash, and a CSV of the last 20 s. The motor stays off until you press Enable. The filter and PID are the same
  lines as `stage1_balance.ino`; the page only sends the serial commands. The IMU mounting is learned on the page
  in two poses (held upright, then tilted forward), so the GY-521 can sit any square way round, and the low-battery cut-off can be switched off if the
  divider on GPIO 36 is not fitted. `python3 firmware/stage1_web/mock_server.py` serves the page with a fake
  robot, for working on the page without the hardware.

- `rl/`: a learned policy in place of the PID (training environment, trainer, evaluation, export to
  `firmware/stage1_web/policy.h`). The web sketch runs it in shadow beside the PID and can hand over to it.
  Trained and tested in simulation only: see `rl/README.md`.

All compile for "ESP32 Dev Module" (esp32 core 3.3). On the snap-body robot so far (2026-12-04): `stage1_web`
balances on the PID, hand-tuned through the page (kp 1.6, kd 0.19, ki 0.21, kv 2.01, kx 0.137, dz 0.005), and
drives forward and back. Not yet run on the robot: the policy in `stage1_web` (shadow or driving), and
`stage1_balance` itself.

## Bring-up

1. Set the Mini360 to 5.0 V on the bench before it touches the ESP32.
2. Flash, open the serial monitor, type `show`. Tilt it forward: pitch must go positive.
3. Wheels off the ground, `motor 0.3 1000`. The wheels must turn the way that would drive it forward; if not,
   `dir -1`. Count turns in a `motor 1 3000` run to get the no-load speed (with the sensor fitted the sketch prints
   it), then `wnl <rad/s>` and `save`.
4. Hold it upright and still through power-on (gyro calibration), then let it arm in your hands.
5. Tune: creeps one way, change `trim`; falls over slowly, raise `kp`; shakes hard, lower `kd`; runs away,
   raise `kv`. `save` when it stands. Gains apply to the set picked with `edit imu|ir`; `wheel off` tunes milestone A
   with the sensor still plugged in.
6. `stream 1`, log 20 s, and compare the wobble with `out/plot_nominal.png`.

## Risks

1. **Narrow track.** 52 mm between wheel centres; it tips sideways past about 20 degrees of roll. Flat floor only.
2. **Estimates.** Stall torque (0.08 N m), no-load speed (200 rpm), slop (5 degrees) and dead zone are guesses
   until bench step 3. The torque sweep shows the result is sensitive to the first.
3. **Cheek plates.** The core is 2.3 mm thick where it passes between the gearbox and each wheel, and 1.7 mm
   under the ring on the left.
4. **Position hold is loose.** One wheel sensor has no direction, so expect about 25 cm of wander a minute.
   The sensor also comes off its module onto a pigtail, which is fiddly soldering, and the black ring needs
   enough infrared contrast against the wheel.
5. **No steering.** Both wheels are on one shaft. It goes where it is pointed.
6. **Wheel fit.** Each wheel sits on 5.5 mm of a 9.1 mm stub; check for wobble.
7. **Motor driver margin.** The MX1508's weaker channel is rated below the simulated current peaks; see
   `docs/electronics.md` for the stronger channel and fallback boards.

## Files

| File | What |
|---|---|
| `stage1.py` | Geometry, mass table, design check, renders, print STLs |
| `sim.py` | MuJoCo model, the firmware's controller, gain search, all experiments, the clip |
| `firmware/stage1_balance/` | The ESP32 sketch |
| `docs/electronics.md`, `docs/schematic.svg`, `docs/wiring.svg` | Electronics design and diagrams |
| `docs/mechanical.md` | Printed parts, print settings, fasteners, assembly order |
| `out/design.md`, `out/sim.md` | Generated numbers |
| `out/gains.json`, `out/results.json`, `out/model.json` | Gains, raw results, the numbers the sim is built from |
