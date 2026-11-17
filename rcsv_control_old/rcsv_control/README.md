# RCSV 6-DOF Thruster Control + Arm-Aware Auto-Balance

Raspberry Pi 4B + Blue Robotics Navigator + ArduSub, 8 × ApisQueen U01 thrusters,
built directly from the DJH *8-Propeller Dynamics* report and hand calculation.

This README records every step, in the order it was done, so the team can follow the
reasoning, check it, and repeat it. Page/equation references point to the DJH report
("report") and the 31-page hand calc ("HC").

---

## ★ Current plan (simplified): 6-DOF movement + ArduSub stabilisation

Decisions so far: **no arm control yet**, **no depth sensor**, **battery inside the hull**,
and a **tether that carries Ethernet only**. For this plan you only need:

| File | Use |
|---|---|
| `fly.py --sim` | practise flying on the desk |
| `fly.py` | fly the real sub |
| `tools/bringup.py` | first power-on checks |
| `vehicle_config.py` | your numbers |

Everything about the arm model and Mode B is kept further down for later.

### Which face is the front (`front` in vehicle_config.py)

The thrusters keep the report's positions, angles, numbers, and PWM channels. Only the
face called "front" changes (Chasing-M2 style). Set `front` once, and the ArduSub frame,
stabilisation, simulator, 3-D view, and bring-up tests all follow it:

| `front` | Front thrusters | "Forward" uses report Table 2-1 row | Roll authority | Pitch authority |
|---|---|---|---|---|
| `"+x"` (report) | 1, 2, 3, 4 | +x | 14.1 N·m (weak) | 38.1 N·m |
| `"-x"` | 5, 6, 7, 8 | −x | 14.1 N·m (weak) | 38.1 N·m |
| `"+y"` | 1, 4, 5, 8 | +y | 38.1 N·m | 14.1 N·m (weak) |
| `"-y"` | 2, 3, 6, 7 | −y | 38.1 N·m | 14.1 N·m (weak) |

With a side front (`±y`), **pitch becomes the weak axis**. A load hung forward of
centre (like the arm, or an object in the gripper) is then the most demanding case.
After changing `front`, re-run `tools/generate_ardusub_frame.py` and rebuild/flash the
firmware: the factor table changes. The frame name ends in FX / BX / FY / BY, so
BlueOS shows which one is loaded. The report checks in `verify_report_math.py` always
run in the report's own frame, so they stay valid. Positions in the rest of
`vehicle_config.py` (CG, CB, arm mount, tether) are measured from the **actual** front.

### The 3-D simulator view (`fly.py --sim`)

![fly.py simulator](docs/fly_visual_preview.png)

- **Left:** the frame with thrusters 1-8 numbered. Arrows show the thrust on the vehicle:
  green forward, red reverse, with length proportional to the command (same convention as
  report Table 2-1). The **front face is yellow**, and the grey line is the stowed arm.
  The floor grid and the shadow show movement and depth; the pool is 6 m deep.
- **Right:** an attitude indicator (horizon drops = nose up, tilts = roll), a depth gauge,
  the 8 thruster bars, and status. "THRUSTERS AT LIMIT" turns red if stabilisation runs out
  of thrust.
- **Camera:** arrows orbit, and **V** toggles a chase camera that turns with the sub.
- **Disturbances:** **X** hangs a surprise 1 kg load off the front-starboard corner,
  **C** kicks the sub, and **Z** resets the sim.
- **With the real sub** (`fly.py`), the same window shows the *live* attitude from the
  Navigator IMU and the real thruster outputs. Position stays centred, because nothing
  measures it.

### How the stabilisation works (and why it handles "unforeseen" loads)

ArduSub's **STABILIZE** mode runs a cascaded PID on the Navigator's IMU at 400 Hz:
angle error → desired rotation rate → thrust moment. It doesn't need to know *what*
is pushing the sub:

- **Sudden disturbances** (a bump, a tether tug, a swirl of current) are handled by the
  **P and D terms**, which react within a fraction of a second.
- **Steady loads** (the arm hanging off-centre, a grabbed object, a CG/CB error, a slightly
  heavy corner) are slowly absorbed by the **I term (integrator)**. Within a few seconds,
  it finds the constant extra thrust needed to stay level.
- **`ATC_RAT_RLL_IMAX` / `ATC_RAT_PIT_IMAX`** cap how much steady load the integrator may
  hold. If a load needs more than that, or more than the thrusters have, the sub *will*
  tilt. `fly.py` shows "busiest thruster %" and warns when thrusters sit at their limit.

In the simulator, a 1 kg load the controller knows nothing about tips the sub about 3.6°,
and it is back to level within ~5 s. A random kick is recovered within ~2 s. Both are
covered by the tests.

### Modes (keys 1/2/3 in fly.py)

| Mode | Roll/pitch keys | When released | Self-levels? |
|---|---|---|---|
| **1 STABILIZE** (default) | ramp a held tilt, up to ±30° (`ANGLE_MAX`) | holds that tilt; **0** = level | yes |
| **2 ACRO** | rotate at a rate, no angle limit | holds the current attitude | no |
| **3 MANUAL** | raw thrust | nothing holds it | no (testing only) |

All six DOF are available in every mode. Yaw always has heading hold, except in MANUAL.

### No depth sensor → heave trim

Nothing holds depth automatically, and the Navigator's built-in barometer measures the air
in the hull, so **don't use ALT_HOLD**. Trim the sub as close to neutral as you can. Then
use **`-` / `=`** in `fly.py` to add a steady up/down thrust (2% per press) that cancels any
leftover buoyancy error, or the weight of something you're carrying. In the sim, a 1 kg
load needs about 5-6 presses of `=`. If you ever add a Bar30/Bar02, ALT_HOLD becomes
available with no code changes.

### Battery in the hull: checklist

- **Monitoring:** connect the Power Sense Module to the Navigator POWER port. With
  `BATT_MONITOR,4` set, enter the module's calibration values and a low-voltage failsafe in
  QGC/BlueOS power setup. The battery voltage then shows in the GCS, since you can no longer
  see the supply.
- **Runtime vs S2-P (12 h):** electronics alone draw ~5-7 W, and thrusters draw tens to
  hundreds of W while moving. 12 h on a battery is likely a very large pack. Log current in
  the pool to estimate it properly.
- **Temperature vs S5-P (140 °F):** LiPo packs are typically limited to about 60 °C
  (140 °F) while discharging, and a sealed hull in 140 °F water will sit at or above that.
  Check the pack datasheet. This may need a different chemistry or thermal design.
- **External switch and charging:** add a waterproof external power switch (it also gives
  the "boot the Pi first, then the thruster bus" power-up order), plus a charge plug or easy
  hull access.
- **Mount the battery low and on the centreline.** That puts CG further below CB, which
  helps roll, the weakest axis.
- **Fail-safe buoyancy:** many ROV teams trim *very slightly* positive, so a dead battery
  means the sub floats up. Heave trim cancels the small upward force in normal flying.
- **Tether:** plain Ethernet (Cat5e/6) is fine to 100 m. You still need a waterproof
  Ethernet penetrator.

### "No heartbeat" checklist

`vehicle_config.py` → `link.connection` defaults to **`tcp:blueos.local:5777`**, BlueOS's
MAVLink TCP port. This is what worked on our BlueOS 1.4.7 setup. Alternatives:
`udpout:blueos.local:14550` or `udpin:0.0.0.0:14550`. The program contacts
BlueOS's built-in "GCS Server Link" directly, so no extra endpoint and no Pirate Mode are
needed, and your Mac's IP address doesn't matter.

1. **Does BlueOS open in your browser at that address?** If you reach it at
   `192.168.2.2` or `blueos-wifi.local` instead, put that address in `link.connection`.
2. **Is the autopilot running?** BlueOS › Autopilot Firmware should show the board info,
   and the heart icon in the top bar should be active.
3. **Is QGroundControl closed?** It can compete for the same connection.
4. **Run `HW 0: diagnose connection`** (tools/diagnose_link.py). It checks each link in the chain and prints the setting that works.
5. **Still nothing?** Try `udpin:0.0.0.0:14550`. That only works if your Mac's Ethernet is
   set to 192.168.2.1 and the macOS firewall allows Python.

### Cameras: front + down live video in the operator display

`fly.py` shows both cameras in one window: the **front camera large**, with a pilot HUD
(heading tape, horizon line, pitch ladder, reticle, warnings), and the **down camera** in
the side column (crosshair and FWD arrow). The 3-D sub view, thruster bars, and status sit
below. **Space** swaps which camera is big, and **Tab** toggles full screen. The window is
resizable.

![operator display](docs/operator_display_preview.png)

**1. Plug both USB cameras into the Pi.** In BlueOS open **Video Streams**. Each camera
appears, sometimes listed twice (a UVC camera creates two /dev/video entries); use the one
that offers formats and resolutions. If both cameras show the same name, plug in one at
a time to tell them apart.

**2. Create one stream per camera:**

| Setting | Front camera | Down camera |
|---|---|---|
| Encoding | **MJPG** (or H264 if offered) | **MJPG** (or H264) |
| Size / rate | **1280 x 720 @ 30** | **640 x 480 @ 30** |
| Endpoint | `rtsp://blueos.local:8554/front` | `rtsp://blueos.local:8554/down` |

MJPG is heavy: 1080p60 MJPG needs about 100 Mbps, so 720p plus a smaller down feed keeps
both well inside the tether's bandwidth. If BlueOS already created a UDP H264 stream for a
camera, delete it, because each camera can only feed one stream.

**3. Check the feeds:** run **HW 5: camera check** in VS Code
(`python tools/camera_check.py`). It prints resolution, frame rate and frame age for both,
and saves `docs/front_snapshot.jpg` and `docs/down_snapshot.jpg`.

**4. Orient the down camera:** in its snapshot, the sub's **forward** direction must be at
the **top**. If it isn't, set `cameras.down_rotate` (90 / 180 / 270) in `vehicle_config.py`.
Use `*_mirror` if an image is flipped.

**5. Fly:** `fly.py` uses the cameras automatically. In `--sim` the camera views are
simulated from the sim's position. `python fly.py --sim --front 0` uses your Mac's
webcam as the front camera instead. macOS asks for camera permission for VS Code/Terminal
the first time.

**Troubleshooting:**

- **"no signal – retrying":** the stream name or URL doesn't match. Compare the endpoint in
  BlueOS with `vehicle_config.py`.
- **Laggy picture:** lower the resolution or frame rate in BlueOS, or try
  `rtsp_transport="udp"`.
- **"VIDEO FROZEN":** the stream stopped delivering. The program reconnects by itself, but
  check the tether and the camera's USB cable.
- **HUD horizon doesn't match the real horizon:** adjust `front_vfov_deg` until a level
  pool edge sits on the line.

### Tuning the stabilisation in the pool

Fly in STABILIZE, push the sub by hand (or tilt it with I/K and release), and adjust in
BlueOS › Parameters:

1. **`ATC_RAT_RLL_P` / `ATC_RAT_PIT_P`**: raise until it starts to oscillate, then back off ~30%.
2. **`ATC_RAT_*_D`**: small amounts damp overshoot.
3. **`ATC_ANG_RLL_P` / `ATC_ANG_PIT_P`**: how quickly it returns to level.
4. **`ATC_RAT_*_I`** and **`IMAX`**: hang a known weight off one corner. It should return
   to level in a few seconds without overshooting.
5. Repeat for yaw (`ATC_RAT_YAW_*`).

The BlueOS dataflash logs (.BIN) record every PID term and motor output, which is good
evidence for the report.

---

## 0. What's in the package

```
vehicle_config.py              <- THE ONLY FILE YOU EDIT (geometry, masses, arm, gains)
run_pilot.py                   <- fly the sub (real or --sim)
rcsv/
  config.py                    data structures + hand-calc default values
  allocation.py                report eqs 2-1/2-2 -> matrix B, pseudo-inverse, ArduSub factors
  statics.py                   HC p.10-17, 24-25: CG/CB, buoyancy, arm, payload, tether
  arm_model.py                 arm kinematics -> arm CG/CB/gripper point (HC p.14-16)
  stabilizer.py                arm-aware auto-balance (cascaded PID + feedforward)
  ardusub_link.py              MAVLink to ArduSub (modes, arming, RC override, servos)
  pilot_input.py               gamepad / keyboard (pygame)
  sim.py                       desk simulator of the vehicle + ArduSub mixer
tools/
  verify_report_math.py        reproduces every report table from code -> docs/verification_report.txt
  generate_ardusub_frame.py    writes the ArduSub C++ frame + params file
  simulate_balance.py          arm pick-up simulation -> docs/sim_arm_pickup.png
  bringup.py                   first power-on: params, motor directions, axis test
firmware/rcsv_custom_frame.cpp.txt   paste into ArduSub (Step 5)
params/rcsv_ardusub.params           load into ArduSub (Step 5)
tests/test_core.py                   13 automated checks
```

Install on the topside laptop: `pip install -r requirements.txt` (uses pygame-ce, a drop-in pygame that supports newer Python versions)

Quick start, no hardware: `python run_pilot.py --sim --balance companion --depth`

---

## 1. Step 1: Read the documents and decide the architecture

**What the documents give us**

| Source | Content | Where it went in code |
|---|---|---|
| Report §2.1, HC p.3 | Frame: x fwd, y lateral, z up; thruster numbering 1-8 | `allocation.CORNER_SIGNS` |
| Report eq 2-1, HC p.4 | Thrust vector sign rows | `allocation.REPORT_SIGNS[0:3]` |
| Report eq 2-2, HC p.5-6 | Thrust-moment sign rows + arm formulas | `REPORT_SIGNS[3:6]`; arms recomputed |
| Report Tables 2-1/2-2, HC p.7-8, 17-21 | F/R patterns, 8- and 4-thruster | reproduced in `verify_report_math.py` |
| HC p.9 | Prop handedness / reaction torque | checked in Step J of verification |
| HC p.10 | CT offset from CG, M_OT | handled by taking moments about CT |
| HC p.10-12 | Buoyancy & weight vs roll/pitch | `statics.gravity_dir_body` |
| HC p.14-15 | CG and CB shift with arm | `statics.combined_centres` |
| HC p.16 | Arm/object load F_R at point P | `statics.external_wrench` (payload) |
| HC p.17 | Tether load | `config.TetherLoad` |
| HC p.24-25 | T = T_Bal + T_dyn, M_T = M_TBal + M_Tdyn | **feedforward = T_Bal; PID = T_dyn** |
| HC p.27 | Assumed dimensions, angles, masses | defaults in `config.py` |

**Architecture decision.** ArduSub already does the hard, safety-critical parts well:
IMU fusion (EKF), the attitude controller, the motor mixer, failsafes, logging and
depth hold. So the plan was to:

1. Turn your force equations into an ArduSub **custom frame** (the mixer).
2. Use ArduSub's own IMU stabilisation as the baseline auto-balance (**Mode A**).
3. Add an **arm-aware layer** (**Mode B**) that uses your HC p.10-25 statics to predict
   the moment the arm and object create, and cancels it *before* the sub tips.

```
 topside laptop                                    Raspberry Pi 4 + Navigator (BlueOS)
┌──────────────────────────────┐   tether/MAVLink  ┌────────────────────────────────────┐
│ gamepad/keyboard (pygame)    │                   │ ArduSub                            │
│ run_pilot.py                 │  RC override ───▶ │  MANUAL / STABILIZE / ALT_HOLD     │
│  ├ arm model (HC p.14-16)    │  (6 axes, 50 Hz)  │  custom-frame mixer (eqs 2-1/2-2)  │
│  ├ statics (HC p.10-17,24-25)│                   │  PWM 1-8 ──▶ 8 × U01 ESCs           │
│  └ stabilizer (Mode B)       │ ◀── ATTITUDE ──── │  IMU/EKF, depth (Bar30), failsafes │
│ DO_SET_SERVO arm ──────────▶ │                   │  PWM 9-11 ──▶ arm servos            │
└──────────────────────────────┘                   └────────────────────────────────────┘
```

---

## 2. Step 2: Frames (the source of most ROV sign bugs)

The report uses **x forward, y port (left), z up** with origin CO = CT. This is the only
right-handed choice given x forward and z up (see question Q3). ArduSub uses
**x forward, y starboard, z down**. Everything in this code is computed in the report
frame, and converted to ArduSub's frame in exactly one place
(`allocation.T_FLU_TO_ARDUSUB`):

| ArduSub axis | = report quantity | ArduSub "+" means |
|---|---|---|
| roll | +MTx | starboard side down |
| pitch | −MTy | nose up |
| yaw | −MTz | nose right |
| throttle | +Tz | up |
| forward | +Tx | forward |
| lateral | −Ty | starboard |

---

## 3. Step 3: Build the allocation matrix from first principles

Rather than typing the eq 2-2 closed forms into code, each column of the 6×8 matrix
B (wrench = B · thrusts) was built from thruster i's position rᵢ and thrust direction uᵢ:
B[:, i] = [uᵢ ; rᵢ × uᵢ]. The position signs come from the HC p.3 sketch, and the force
component signs come from your eq 2-1 rows. Then every report claim was checked
(`python tools/verify_report_math.py`; full output in `docs/verification_report.txt`).

**Result: your sign tables are correct.** All six rows of B have exactly the report's
sign pattern, and Table 2-1 is reproduced exactly by the pseudo-inverse.

### Finding 1: two moment-arm formulas in eq 2-2 have a sign error

| Arm per thruster (m), HC p.27 dims | Roll | Pitch | Yaw |
|---|---|---|---|
| Exact (r × u) | 0.111 | **0.302** | **0.292** |
| Report eq 2-2 closed form | 0.111 | −0.111 | **0.000** |

Cause: eq 2-2 crossed **d** with the generic force vector [+cosγcosθ, +cosγsinθ, +sinγ]
and then applied one overall sign per thruster. But at each corner the force components
flip *independently*: thruster 1 pushes forward, *inward* in y and *down*. So one term in
each of the pitch and yaw arms should add rather than subtract:

- M_Ty arm should be **d_z cosγ cosθ + d_x sinγ**
- M_Tz arm should be **d_x cosγ sinθ + d_y cosγ cosθ**
- (roll is correct: d_y sinγ − d_z cosγ sinθ)

A zero yaw arm would mean the vehicle cannot yaw, which is physically false.

The sign patterns (and therefore all the F/R tables and the independence proof) are
unaffected. The magnitudes matter for HC p.30-31, where the corrected worst case is
**F_req ≈ 331 N** rather than 573 N.

### Finding 2: why the decoupling works, and what it buys you

B·Bᵀ is diagonal: the six rows are mutually orthogonal. Three useful consequences:

- The minimum-norm pseudo-inverse B⁺ = Bᵀ(BBᵀ)⁻¹ has columns proportional to the
  sign rows. **So ArduSub's ±1 factor table *is* the optimal solution of your
  equations**, not an approximation; the per-axis gain differences go into tuning.
- The 2-D **null space** is spanned by *all ones* and by the *parity pattern*
  s_x·s_y·s_z = [+,−,+,−,−,+,−,+]. The report's 4-thruster configurations (Table 2-2)
  are exactly "8-thruster solution + a null-space vector." The code found extra valid
  4-thruster combinations as well (Step F of the verification).
- **Forward/reverse thrust asymmetry causes no cross-coupling.** The U01 pushes harder
  forward than in reverse. In every pure-axis command, four thrusters run forward and four
  run reverse, so the asymmetry adds a constant to all eight, which lies in the null space.
  This is verified by the test `test_asymmetric_thrust_no_cross_coupling`.

### Finding 3: thruster-loss rule (extends report §2.2.2.4)

Any single thruster can fail and full 6-DOF control remains (confirmed). For **two**
failures, 6-DOF is kept *unless both are in the same parity group*:
**{1, 3, 6, 8}** or **{2, 4, 5, 7}**. If you route power to the thrusters in two
banks, split each bank across the two groups.

### Finding 4: propeller handedness (report Table 2-3 vs HC p.9)

HC p.9 makes props 2, 4, 5, 7 counter-rotating; report Table 2-3 lists CW = 2, 4, 6, 8.
They disagree, and the HC is the correct one. With HC p.9 handedness (which is the parity
group again), prop reaction torque is zero for *all translations* and only appears on the
axis you are rotating, as the report text says. Table 2-3's assignment would make sway
induce yaw and heave induce pitch. **Install props by parity group:
{1, 3, 6, 8} one hand, {2, 4, 5, 7} the other.**

### Finding 5: the 4-thruster efficiency claim (report §2.2.2.2.1 #1)

Ideal propeller (actuator-disk) power scales as T^1.5, which favours spreading thrust over
8 thrusters. The code finds P₈/P₄ ≈ 0.71, or 0.94 if reverse efficiency is only 60%. The
sediment (R8-P) and redundancy arguments for 4-thruster mode still stand. Measure current
draw on your thruster test rig to settle the efficiency question.

---

## 4. Step 4: Thrust authority with the U01 (sanity check before coding gains)

With 19.6 N forward and 12 N reverse per thruster (reverse is a placeholder; see Q5),
full-stick authority is:

| roll | pitch | yaw | heave | surge | sway |
|---|---|---|---|---|---|
| 14.1 N·m | 38.1 N·m | 36.9 N·m | 89.4 N | 63.2 N | 63.2 N |

**Roll is by far the weakest axis.** Its arm (d_y sinγ − d_z cosγ sinθ) is a
*difference*, because the inward-pointing y component partly cancels the vertical
component. Any sideways CG shift (an off-centre object, or an arm that swings sideways)
is the most dangerous load. A wider frame or a steeper γ would increase roll authority.

---

## 5. Step 5: Put the frame into ArduSub firmware

ArduSub cannot load a motor layout at runtime yet, so it has to be compiled in.

1. **Generate the frame**: `python tools/generate_ardusub_frame.py`
   This writes `firmware/rcsv_custom_frame.cpp.txt` (every factor is ±1, matching
   Table 2-1 converted to ArduSub's frame) and `params/rcsv_ardusub.params`.
2. **Get the source** for the same ArduSub version BlueOS is running (check BlueOS ›
   Autopilot Firmware), for example `git clone --recurse-submodules --branch Sub-4.5 https://github.com/ArduPilot/ardupilot.git`.
3. **Edit** `libraries/AP_Motors/AP_Motors6DOF.cpp`. Find `case SUB_FRAME_CUSTOM:`
   (by default it only has a comment and falls through to SIMPLEROV_3) and replace it
   with the generated block, including its `break;`.
4. **Build**, using one of these two routes:
   - *Easiest:* build on the Pi itself with the BlueOS VS Code extension:
     `./waf configure --board navigator && ./waf sub`
   - *On a PC:* you **must** pass the ARM cross toolchain that Blue Robotics specifies,
     e.g. `./waf configure --board navigator --toolchain <path>/arm-none-linux-gnueabihf`.
     Builds made without it upload "successfully" but never send a heartbeat. Older
     Sub branches may also need Python ≤ 3.11.
   - The output is `build/navigator/bin/ardusub`.
5. **Flash**: BlueOS › Autopilot Firmware › *Upload firmware file* › Install.
6. **Load params**: `params/rcsv_ardusub.params`, via BlueOS parameters page or
   `python tools/bringup.py params`. Then **reboot** the autopilot. Check that the
   frame string reads `RCSV_8OCT`.

**Limp-home frame.** If a thruster dies, `python tools/generate_ardusub_frame.py --failed 7`
builds a 7-thruster frame from the pseudo-inverse with T7 removed. The tool refuses
same-parity double failures, since those can't be controlled in all 6 DOF.

---

## 6. Step 6: First power-on and direction check

**Safety:** props clear, vehicle on a stand or in water, someone on the power kill.
For the first wet test, consider narrowing `MOT_PWM_MIN/MAX` to 1300/1700 to limit current.

6.1 **Wiring:** Navigator PWM outputs 1-8 → ESCs for T1-T8 in the numbering of HC p.3
(1 fwd-port-top, 2 fwd-stbd-top, 3 fwd-stbd-bot, 4 fwd-port-bot, 5-8 the same aft).
Arm servos go on outputs 9-11.

6.2 **MAVLink connection:** nothing to set up. The code contacts BlueOS directly with
`udpout:blueos.local:14550` (see the "No heartbeat" checklist at the top).
QGroundControl/Cockpit can stay open for video, but **disable their joystick**, because
only one program can be sending pilot input at a time.

6.3 `python tools/bringup.py motors` spins T1-T8 one at a time and prints which way
each one should push the vehicle. If one is wrong, set `MOT_n_DIRECTION = -1`.

6.4 `python tools/bringup.py axes` commands each axis at 15% in MANUAL and prints the
Table 2-1 pattern you should see alongside the PWM ArduSub actually outputs.

---

## 7. Step 7: Auto-balance Mode A (ArduSub's own IMU stabilisation)

`python run_pilot.py --balance ardusub [--depth]`

ArduSub's **STABILIZE** mode holds roll/pitch level (and heading) using the Navigator's
IMU. **ALT_HOLD** adds depth hold, but needs a Bar30/Bar02 depth sensor (see Q2).
A steady arm/object moment is eventually absorbed by the PID's integral (I) term,
so the params file sets `ATC_RAT_PIT_IMAX`/`ATC_RAT_RLL_IMAX` to 0.8. Compare against the
values BlueOS shows and tune, because the integrator limit caps how much arm moment it can hold.

In this mode the script also *predicts* the balance moment from the arm model and shows
"% of thrust needed just to stay level." That gives the pilot a warning before an
object is too heavy to hold level.

Limitation: the I-term only reacts **after** the sub has already tipped, so every arm
movement or grab produces a transient tilt (red dashed lines in the plot below).

## 8. Step 8: Auto-balance Mode B (arm-aware, from HC p.10-25)

`python run_pilot.py --balance companion --depth`

ArduSub runs in **MANUAL** (mixer, IMU/EKF, failsafes only). The script closes the
loops itself at 50 Hz using ArduSub's ATTITUDE data:

```
for each of roll, pitch, yaw:
   rate_sp = angle_P·(angle_sp − angle) + pilot_rate            (outer angle loop)
   M_pid   = rate_P·e + rate_I·∫e + rate_D·ė                   (inner rate loop) = M_Tdyn
M_ff = M_TBal(arm angles, payload, CG/CB, tether) at the SETPOINT attitude   (HC p.25)
F_ff = T_Bal (net weight incl. payload) projected into body axes            (HC p.24)
command = (M_pid + M_ff) / axis_authority  → RC override → ArduSub mixer
```

Design choices worth knowing:

- **Feedforward evaluated at the setpoint attitude.** If it were evaluated at the
  measured attitude, it would also cancel the natural "CB above CG" restoring moment
  and throw away passive stability.
- **Pilot rotation is preserved (R4-P).** Roll/pitch sticks move the attitude setpoint
  (up to ±60°), and "0" / gamepad A returns to level. The test `test_pilot_can_command_tilt`
  confirms a commanded tilt is held, not fought.
- **The arm model uses where the arm *is*, not where it was commanded**, via a servo
  slew-rate model or measured angles. The feedforward therefore ramps in as the arm swings.
- **Learning** handles the numbers you won't know exactly:
  - **T: learn trim.** With the arm stowed and nothing gripped, the I-term holds the
    error in your CAD CG/CB. One keypress moves it into the model.
  - **P: learn payload.** After grabbing an unknown object, the object's in-water weight
    is estimated from what the integrators are holding, using HC p.16 (M = r_P × F_R),
    or directly from the depth-hold integrator. Only the payload-explained part is
    removed from the integrators.
  - **[ / ]**: or simply type the expected in-water weight before you grab.

## 9. Step 9: Simulation results

`python tools/simulate_balance.py` runs one scenario three ways. The arm swings forward,
grabs a 1 kg object (6.87 N in-water), retracts and releases. The simulated "true"
vehicle is deliberately different from the model: CG 8 mm off, arm mount 2 cm
off-centre, payload unknown.

![sim](docs/sim_arm_pickup.png)

| Peak pitch error | arm out | grab | retract | release |
|---|---|---|---|---|
| A: ArduSub-style PID only | 2.1° | 8.3° (sinks 10 cm) | 6.1° | 1.9° (rises 10 cm) |
| B: feedforward + learn payload | 0.1° | 8.3° until learned | 0.3° | 0.3° |
| C: feedforward + weight entered | 0.1° | **1.4°** (1 cm) | 0.3° | 0.3° |

The payload estimate was 6.80 N against 6.87 N true. **Caveat:** the sim's damping and
added mass are rough guesses. Treat it as a check of logic and signs, not as final gains.

## 10. Step 10: Pool test plan

1. Trim for neutral buoyancy with the arm stowed (R6-P), keeping CB above CG.
2. Mode A, STABILIZE: fly all 6 axes. Check each against Table 2-1 in the BlueOS logs.
3. Measure the vehicle's natural roll/pitch period (tip it and let go); this calibrates
   `sim.PlantParams`.
4. Mode B with feedforward OFF (key M): tune rate_P, then angle_P, then rate_I. Then
   turn feedforward ON and press T (learn trim).
5. Arm tests: swing the arm empty in Mode A vs Mode B, then grab known weights
   (0.25 / 0.5 / 1 kg). Compare logged tilt against the sim table above, which makes a
   nice figure for the report.

---

## 11. Other ArduSub features worth using

- **ALT_HOLD / depth hold**: needs a Bar30 (or Bar02) on the Navigator I²C port.
  Mode B uses the same sensor.
- **SURFTRAK**: holds height above the bottom using a Ping sonar. This fits R8-P
  (don't disturb settled sediment) well.
- **Failsafes** (set in the params file): pilot-input loss → disarm in 1 s (this covers
  `run_pilot.py` crashing), GCS heartbeat loss, and a leak probe on the Navigator.
- **Dataflash logs (.BIN)**: every motor output, attitude and PID term, needed for
  tuning and for test evidence in the report.
- **Lights / camera tilt / gripper** on spare Navigator outputs. Here the arm servos are
  driven with `DO_SET_SERVO` so the arm model always knows the commanded angles.

---

## 12. Design-review flags for the propulsion report

1. **Thrust budget.** Even corrected, HC p.31 worst case needs ≈331 N per thruster, and
   the HC's "reasonable" case needs ≈100 N. The U01 makes about 20 N. Realistic arm
   loads are fine (the 1 kg sim uses ~29% of thrust), but S7-P (1 m/s) is unlikely.
   A rough surge estimate with Cd 1.2 and the 23 × 15 in face gives ≈0.7 m/s.
2. **Power (S8-P).** 8 × 17 A max ≈ 136 A at 16 V (≈2.2 kW). Size the tether/supply,
   or cap `MOT_PWM_MIN/MAX`.
3. **Environment.** The U01 is rated for fresh water only. Also check the ESCs at
   140 °F (S5-P).
4. **Table 2-3** should read {1, 3, 6, 8} / {2, 4, 5, 7} (Finding 4).

## 13. Questions for the team (assumptions to replace)

- **Q1 Arm.** How many joints, and how is it driven? (I assumed shoulder + wrist + gripper
  on Navigator outputs 9-11, all in the x-z plane.) If it has a separate controller, feed
  its joint angles into `ArmStateTracker.set_measured()`.
- **Q2 Depth sensor.** ANSWERED: none. Fly STABILIZE/ACRO with heave trim (see top section).
- **Q3 y-axis direction.** HC p.3 labels the +y view "Right," which suggests y =
  starboard. But a right-handed frame with x forward and z up has y = port. I assumed
  port. If the real thruster numbering is mirrored, the motor test will show it; fix it
  by renumbering or with `positions_override`.
- **Q4 Mass properties.** CAD CG/CB for the vehicle and each arm link (all placeholders now).
- **Q5 Thrust curve.** Forward *and reverse* thrust vs PWM for the U01, measured on the
  ApisQueen/Arduino test rig. Replace `thrust_from_command` with the lookup table.
- **Q6 BlueOS/ArduSub version and 32- vs 64-bit OS** (decides the firmware branch/board).
