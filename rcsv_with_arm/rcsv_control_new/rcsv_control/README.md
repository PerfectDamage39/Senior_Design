# RCSV operator program

Raspberry Pi 4B + Blue Robotics Navigator + ArduSub, 8 × ApisQueen U01 thrusters, built from
the DJH *8-Propeller Dynamics* report and hand calculation ("HC").

**Plan:** 6-DOF movement with **ArduSub doing all the stabilisation** (STABILIZE mode),
**no depth sensor** (heave trim instead), battery inside the hull, Ethernet-only tether,
two cameras, and the two-servo + gripper arm from `Modeling/Robot_Arm`, with a live CG / CB display.

---

## What's in the folder

| File | What it does |
|---|---|
| `fly.py` | **The program you run to drive the ROV** |
| `vehicle_config.py` | **Your sub's real numbers.** The only file you should need to edit |
| `rcsv/display.py` | The operator display layout |
| `rcsv/viz.py` | The 3-D model of the sub |
| `rcsv/allocation.py` | Where each thruster is and which way it pushes |
| `rcsv/arm_model.py` | The `Modeling/Robot_Arm` math: gripper point → servo angles, joint positions, arm CG |
| `rcsv/mass_props.py` | Live CG and CB of the whole sub with the arm where it is now |
| `rcsv/arm_view.py` | The arm panel: side view of the sub + arm with CG/CB, and the numbers |
| `rcsv/ardusub_link.py` | Talks to ArduSub over the tether (MAVLink) |
| `rcsv/camera.py` | Reads the camera video in the background |
| `rcsv/config.py` | The types of settings that `vehicle_config.py` fills in |
| `rcsv/frame_math.py` | ArduSub mixing-table math (used only by the tools) |
| `tools/generate_ardusub_frame.py` | Makes the firmware frame and params file from `vehicle_config.py` |
| `tools/bringup.py` | First power-on: load params, spin each thruster, test each axis |
| `tools/diagnose_link.py` | Finds why the laptop can't hear ArduSub |
| `tools/camera_check.py` | Checks both camera streams and saves snapshots |
| `firmware/rcsv_custom_frame.cpp.txt` | Not included: the mixing table to compile into ArduSub. Created by `tools/generate_ardusub_frame.py` when you need it |
| `params/rcsv_ardusub.params` | ArduSub's settings to load |
| `tests/test_core.py` | Checks everything works together (no hardware needed) |
| `.vscode/` | VS Code settings and the Run buttons (see below) |

### VS Code buttons

Open this folder in VS Code (with the recommended Python extension), go to **Run and Debug**,
and pick a button:

| Button | Runs |
|---|---|
| 1. Run tests | `tests/test_core.py` |
| 2. Generate ArduSub frame + params | `tools/generate_ardusub_frame.py` |
| HW 0: diagnose connection | `tools/diagnose_link.py` |
| HW 1: push params to ArduSub | `tools/bringup.py params` |
| HW 2: motor direction test (PROPS CLEAR) | `tools/bringup.py motors` |
| HW 3: axis test vs Table 2-1 (PROPS CLEAR) | `tools/bringup.py axes` |
| HW 4: FLY THE REAL SUB | `fly.py` |
| HW 4b: fly with the Mac webcam as front camera | `fly.py --front 0` |
| HW 5: camera check | `tools/camera_check.py` |

---

## 1. Install (once, on the topside laptop)

1. Install Python 3.10 or newer.
2. Open a terminal and install the libraries:

       pip install numpy pygame-ce pymavlink opencv-python pytest

   (numpy = math, pygame-ce = the window and keyboard/gamepad, pymavlink = talking to ArduSub,
   opencv-python = the camera video, pytest = optional, for running the tests in VS Code)
3. Put your real numbers in `vehicle_config.py`.
4. Check it all works: `python tests/test_core.py` (nothing moves; it uses a pretend ArduSub).

---

## 2. Set up ArduSub (once, and again if you change the layout or `front`)

ArduSub can't load a motor layout at runtime, so the mixing table has to be compiled in.

1. **Generate:** `python tools/generate_ardusub_frame.py`. This writes
   `firmware/rcsv_custom_frame.cpp.txt` (every factor is ±1, matching report Table 2-1 in
   ArduSub's axes) and `params/rcsv_ardusub.params`.
2. **Get the source** for the same ArduSub version BlueOS runs (BlueOS › Autopilot Firmware),
   for example `git clone --recurse-submodules --branch Sub-4.5 https://github.com/ArduPilot/ardupilot.git`.
3. **Edit** `libraries/AP_Motors/AP_Motors6DOF.cpp`. Find `case SUB_FRAME_CUSTOM:` and replace
   it with the generated block, including its `break;`.
4. **Build**, using one of these two routes:
   - *Easiest:* on the Pi, with the BlueOS VS Code extension:
     `./waf configure --board navigator && ./waf sub`
   - *On a PC:* you **must** pass Blue Robotics' ARM cross toolchain, e.g.
     `./waf configure --board navigator --toolchain <path>/arm-none-linux-gnueabihf`. Builds
     made without it upload fine but never send a heartbeat. Older Sub branches may need
     Python ≤ 3.11.
   - The output is `build/navigator/bin/ardusub`.
5. **Flash:** BlueOS › Autopilot Firmware › Upload firmware file › Install.
6. **Load params:** `python tools/bringup.py params` (or BlueOS › Autopilot Parameters › Load
   from file), then **restart the autopilot**. The frame name should read `RCSV_8OCT_FY`
   (FY = the `+y` front).

Important settings in the params file:

| Setting | Why |
|---|---|
| `SYSID_MYGCS = 255` | ArduSub only accepts fly.py's commands from ID 255 |
| `ANGLE_MAX = 3000` | Must match `ANGLE_MAX_DEG = 30` in fly.py |
| `FS_GCS_ENABLE = 2` | Disarms if the laptop's heartbeat stops (program crashed / tether lost) |
| `RC_OVERRIDE_TIME = 1.0` | Old stick commands expire after 1 s, so a frozen program stops pushing |
| `SERVO9/10/11_FUNCTION = 0` | Frees outputs 9-11 for the arm (servo 1, servo 2, gripper) |
| `MOT_PWM_MIN/MAX` | 1100/1900. For the first wet test, consider 1300/1700 (set at the top of the generator) |

**Before loading, check outputs 9-11 aren't already used** for lights or a camera tilt. If
they are, wire the arm elsewhere and change the servo channels in `vehicle_config.py`.

**Limp-home frame:** if a thruster dies, `python tools/generate_ardusub_frame.py --failed 7`
builds a 7-thruster frame. Any single failure keeps full 6-DOF control. Two failures are
only OK if they're in **different** parity groups, {1, 3, 6, 8} and {2, 4, 5, 7}; the tool
refuses the rest.

---

## 3. First power-on

**Safety:** props clear of hands and cables, vehicle on a stand or in water, tether
strain-relieved, someone on the power kill switch.

1. **Wiring:** Navigator outputs 1-8 → ESCs for T1-T8 (HC p.3 numbering). Arm servos on outputs
   9 (servo 1, base), 10 (servo 2, elbow), 11 (gripper). With `arm.output = "serial"` servos 1 and 2
   are on the Arduino instead (see section 4b) and only the gripper is on the Navigator.
2. **Connection:** `python tools/diagnose_link.py` checks each link in the chain and prints the
   setting that works.
3. **Motors:** `python tools/bringup.py motors` spins T1-T8 one at a time and says which way each
   should push. If one is backwards, set `MOT_n_DIRECTION = -1`.
4. **Axes:** `python tools/bringup.py axes` pushes each axis at 15% in MANUAL and prints the
   Table 2-1 pattern you should see next to what ArduSub actually output.
5. **Cameras:** `python tools/camera_check.py` (see section 6).

Keep QGroundControl/Cockpit's joystick **off**: only one program may send pilot input.

---

## 4. Drive

With the tether connected and BlueOS running: `python fly.py`

Click inside the window, then press **Enter** to enable the thrusters. **Backspace** disables
them. **Esc** quits and always stops and disables the thrusters.

| Key | Action |
|---|---|
| W / S | forward / back |
| A / D | left / right |
| R / F | up / down |
| Q / E | turn left / right |
| I / K | tilt nose up / down |
| J / L | roll left / right |
| 0 | back to level |
| - / = | heave trim down / up |
| Shift | precision (30% power) |
| 1 / 2 / 3 | STABILIZE / ACRO / MANUAL |
| Enter / Backspace | enable / disable thrusters |
| Up / Down | swing the gripper point (theta), like Robot_Arm |
| Left / Right | shorten / extend the reach (r), like Robot_Arm |
| Space | payload held / released (adds its weight at the gripper) |
| G | gripper open / close |
| Z | arm back to its home position |
| C | show / hide the arm + CG/CB panel |
| Ctrl + Arrows | turn the 3-D view |
| V | 3-D view follows the sub's heading |
| Esc | quit |

Gamepad: sticks move the sub, d-pad up/down = theta, d-pad left/right = reach, X opens/closes
the gripper, Y = payload, START / BACK enable / disable the thrusters, A levels.

Desk test with your laptop's webcam as the front camera (still needs ArduSub connected):
`python fly.py --front 0`

**Safety built in:** if ArduSub stops sending data for 0.3 s, fly.py sends neutral and shows
`NO DATA FROM ARDUSUB - thrusters neutral` in the status panel.

### 4b. The robot arm and the CG / CB panel

The arm is the one in `Modeling/Robot_Arm`, with the same math, now inside fly.py. You steer the
**gripper point** (reach `r` and angle `theta`); the program works out servo 1 and servo 2.
Moves the arm can't make are refused, as in Robot_Arm (bracket must stay below the mount), and so
are moves that need a servo outside `servo_min_deg`-`servo_max_deg` (0-180 by default). The
panel says `arm at its limit` when that happens.

**Arm panel** (under the front camera, **C** hides it):

- **Side view** of the sub (frame, thrusters, centre), seen from the starboard side, forward to the
  right, sub drawn level. The arm is drawn from where the servos actually are (they move at
  `joint_speed_dps`), with Robot_Arm's two markers: black **x** = arm CG, blue **+** = moving-parts CG.
- **Vehicle CG** (black/white circle) and **CB** (blue circle) of the whole sub *with* the arm and
  payload, each with a vertical dashed line. If the lines don't line up, the sub wants to tilt.
- **Numbers:** the arm block prints the same values as Robot_Arm (inches, from servo 1) so you can
  check them against it. The vehicle block gives CG and CB (cm from the centre), net buoyancy
  (what heave trim has to cancel), the moment ArduSub has to hold to stay level, and how far it
  would tilt with the thrusters off.

The 3-D view also shows the live arm and CG / CB markers, with short true-vertical lines.

**Numbers to put in `vehicle_config.py`:**

| Setting | What |
|---|---|
| `arm.r_R` | Where servo 1 is on the sub (PLACEHOLDER) |
| `arm.x_sign` | `+1` if Robot_Arm's +x is the sub's forward, `-1` if it reaches aft |
| `WT` | Robot_Arm's weights are assumed to be **lb**. Set `WT = 1.0` if they're kg |
| `arm.displaced_kg` | Volume of each arm piece in litres, if you want its buoyancy counted |
| `arm.pwm_at_0deg / pwm_at_180deg` | 544 / 2400 µs = the Arduino Servo library's range. Check your servos |
| `arm.output` | `"navigator"` (outputs 9 / 10), `"serial"` (Robot_Arm's Arduino), or `"none"` |
| `mass.mass_kg, mass.cg, mass.cb` | The sub **without** the arm, from CAD (PLACEHOLDERS) |
| `mass.displaced_kg` | `None` = trimmed neutral with the arm at home and no payload |

**Arduino instead of the Navigator:** set `arm.output = "serial"` and `pip install pyserial`.
fly.py sends Robot_Arm's `"s1,s2\n"` line. For an Arduino plugged into the Pi, make a BlueOS
serial bridge and set `serial_port = "socket://blueos.local:<port>"`. If the port won't open,
fly.py keeps flying and the arm is display only.

### Modes

| Mode | Roll/pitch keys | When released | Self-levels? |
|---|---|---|---|
| **1 STABILIZE** (default) | ramp a held tilt, up to ±30° | holds that tilt; **0** = level | yes |
| **2 ACRO** | rotate at a rate | holds the current attitude | no |
| **3 MANUAL** | raw thrust | nothing holds it | no (testing only) |

### How the stabilisation works

ArduSub's STABILIZE mode runs a PID on the Navigator's IMU at 400 Hz. It doesn't need to
know *what* is pushing the sub:

- **Sudden disturbances** (a bump, a tether tug, current) are handled by the **P and D** terms.
- **Steady loads** (the arm off-centre, a grabbed object, a CG/CB error) are slowly absorbed
  by the **I** term, within a few seconds.
- **`ATC_RAT_RLL_IMAX` / `ATC_RAT_PIT_IMAX`** cap how much steady load it may hold. Beyond that,
  or beyond the thrusters' limits, the sub will tilt. Watch "busiest thruster %".

### No depth sensor → heave trim

Nothing holds depth automatically. The Navigator's barometer measures the air in the hull, so
**don't use ALT_HOLD**. Trim the sub close to neutral buoyancy, then use **`-` / `=`** to add a
steady up/down thrust (2% per press) that cancels leftover buoyancy error or a carried object.
If you ever add a Bar30/Bar02, ALT_HOLD becomes available.

---

## 5. Which face is the front (`front` in vehicle_config.py)

The thrusters keep their numbers and PWM channels; only the face called "front" changes.

| `front` | Front thrusters | Roll authority | Pitch authority |
|---|---|---|---|
| `"+x"` | 1, 2, 3, 4 | 14.1 N·m (weak) | 38.1 N·m |
| `"-x"` | 5, 6, 7, 8 | 14.1 N·m (weak) | 38.1 N·m |
| `"+y"` (current) | 1, 4, 5, 8 | 38.1 N·m | 14.1 N·m (weak) |
| `"-y"` | 2, 3, 6, 7 | 38.1 N·m | 14.1 N·m (weak) |

With a side front, **pitch is the weak axis**, so a load hung forward of centre (the arm, or
an object in the gripper) is the most demanding case. **After changing `front`, re-run
`tools/generate_ardusub_frame.py` and rebuild/flash the firmware.**

---

## 6. Cameras

1. **Plug both USB cameras into the Pi.** In BlueOS open **Video Streams**. A camera may appear
   twice; use the entry that offers formats and resolutions.
2. **Create one stream per camera:**

   | Setting | Front camera | Down camera |
   |---|---|---|
   | Encoding | MJPG (or H264) | MJPG (or H264) |
   | Size / rate | 1280 × 720 @ 30 | 640 × 480 @ 30 |
   | Endpoint | `rtsp://blueos.local:8554/front` | `rtsp://blueos.local:8554/down` |

   If BlueOS already made a UDP H264 stream for a camera, delete it: each camera feeds one stream.
3. **Check:** `python tools/camera_check.py` prints resolution, frame rate and delay, and saves
   `snapshots/front_snapshot.jpg` and `snapshots/down_snapshot.jpg` (the folder is made the first time you run it).
4. **Orient the down camera:** forward must be at the **top** of its snapshot. If not, set
   `cameras.down_rotate` (90 / 180 / 270) in `vehicle_config.py`. Use `*_mirror` if flipped.

Troubleshooting: "no signal - retrying" means the stream name or URL doesn't match. For a
laggy picture, lower the resolution or frame rate, or try `rtsp_transport="udp"`.

---

## 7. "No heartbeat" checklist

`link.connection` is `tcp:blueos.local:5777` (BlueOS's MAVLink TCP port). Alternatives:
`udpout:blueos.local:14550` or `udpin:0.0.0.0:14550`.

1. Does BlueOS open in your browser at that address? If you use `192.168.2.2` instead, put
   that in `link.connection`.
2. Is the autopilot running (BlueOS › Autopilot Firmware, heart icon active)?
3. Is QGroundControl closed?
4. Run `python tools/diagnose_link.py`.

---

## 8. Tuning the stabilisation in the pool

Fly in STABILIZE, push the sub by hand (or tilt it with I/K and release), and adjust in
BlueOS › Parameters:

1. `ATC_RAT_RLL_P` / `ATC_RAT_PIT_P`: raise until it oscillates, then back off ~30%.
2. `ATC_RAT_*_D`: small amounts damp overshoot.
3. `ATC_ANG_RLL_P` / `ATC_ANG_PIT_P`: how quickly it returns to level.
4. `ATC_RAT_*_I` and `IMAX`: hang a known weight off one corner; it should level in a few
   seconds without overshoot.
5. Repeat for yaw (`ATC_RAT_YAW_*`).

The BlueOS dataflash logs (.BIN) record every PID term and motor output.

---

## 9. Battery in the hull

- **Monitoring:** Power Sense Module → Navigator POWER port. With `BATT_MONITOR = 4`, enter the
  module's calibration and a low-voltage failsafe in BlueOS power setup.
- **Temperature:** LiPo packs are typically limited to about 60 °C (140 °F) while discharging.
  Check the pack datasheet against the 140 °F water requirement.
- **Mount it low and on the centreline**, so CG sits further below CB.
- **Fail-safe buoyancy:** trim very slightly positive, so a dead battery means the sub floats up.
- Add a waterproof external power switch and a charge plug or easy hull access.

---

## 10. Design notes for the report

- **Eq. 2-2 moment arms:** two closed-form arms have a sign error. Correct pitch arm:
  d_z cosγ cosθ + d_x sinγ; correct yaw arm: d_x cosγ sinθ + d_y cosγ cosθ. Sign tables are fine.
- **Propeller handedness:** install by parity group, {1, 3, 6, 8} one hand and {2, 4, 5, 7} the
  other (HC p.9 is right; report Table 2-3 is not).
- **Thrust budget:** the U01 makes about 20 N; realistic arm loads are fine, but 1 m/s is unlikely.
- **Power:** 8 × 17 A ≈ 136 A at 16 V. Size the supply, or cap `MOT_PWM_MIN/MAX`.

---

## 11. Pool test plan

1. Trim for neutral buoyancy with the arm stowed, CB above CG.
2. `tools/bringup.py motors` and `axes` with props on, in the water.
3. STABILIZE: fly all 6 axes; check each against Table 2-1 in the logs.
4. Arm: move it empty, then grab known weights (0.25 / 0.5 / 1 kg). Use heave trim to cancel the
   weight and watch how far it tilts and how quickly ArduSub levels it. Compare with the arm
   panel's net buoyancy and "thrusters off" tilt to check the CG / CB numbers in `vehicle_config.py`.
5. Tune (section 8).
