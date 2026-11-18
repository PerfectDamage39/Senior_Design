#!/usr/bin/env python3
"""
RCSV flight program: 6-DOF movement, ArduSub does all the stabilisation.

KEYS
  W / S   forward / back
  I / K   tilt nose up / down     (STABILIZE: held angle)
  A / D   left / right
  J / L   roll left / right
  R / F   up / down
  0       back to level
  Q / E   turn left / right
  - / =   heave trim down / up    (no depth sensor)
  Shift   precision (30% power)
  1 / 2 / 3  STABILIZE / ACRO / MANUAL
  Enter   Enable Thrusters
  Backspace  Disable Thrusters
  Esc  quit (disables thrusters)
ROBOT ARM (Modeling/Robot_Arm: you steer the gripper point, the servos follow)
  Up / Down      swing the gripper point (theta)    Left / Right   shorten / extend the reach (r)
  Space   payload held / released (for the CG)      G       gripper open / close
  Z       arm back to its home position             C       show / hide the arm + CG/CB panel
  Ctrl + Arrows  orbit the 3-D view    V       3-D view follows the sub's heading
GAMEPAD: sticks move the sub, d-pad up/down = theta, d-pad left/right = reach, X = gripper,
  Y = payload, START/BACK enable/disable.

CAMERAS: front + down video from BlueOS Video Streams (vehicle_config.py -> cameras).
  python fly.py --front 0          test with the Mac's own webcam as the front camera
"""
# The text above describes the program; Python ignores it when running.

# ======================================================================== libraries
import argparse     # Reads options typed after "python fly.py", like --front 0
import copy         # Makes a private copy of the settings
import time         # Clock and pausing
import numpy as np  # Math on lists of numbers

from vehicle_config import VEHICLE  # All of the sub's settings (vehicle_config.py)
from rcsv.arm_model import ArmController, SerialArmLink  # The Robot_Arm math: gripper point -> servo angles, and the arm's CG
from rcsv import mass_props  # The whole sub's CG and CB with the arm where it is now

# ======================================================================== settings
MODES = {"1": "STABILIZE", "2": "ACRO", "3": "MANUAL"}  # Which number key picks which ArduSub flight mode
ANGLE_MAX_DEG = 30.0     # must match ANGLE_MAX (centidegrees) in params/rcsv_ardusub.params: most the sub may tilt
TILT_RATE_DPS = 20.0     # how fast I/K/J/L change the held tilt in STABILIZE (degrees per second)
TRIM_STEP = 0.02         # heave trim step (2 % of full vertical thrust)
STALE_S = 0.3            # If ArduSub sends no attitude for this long (seconds), stop pushing
SERVO_EVERY_S = 0.1      # Send arm/gripper servo signals at most 10 times a second (only when they change)
CG_COLOR, CB_COLOR, PAYLOAD_COLOR = (255, 255, 255), (80, 200, 255), (255, 170, 40)  # CG / CB / payload in the 3-D view
STALE_MSG = "NO DATA FROM ARDUSUB - thrusters neutral"  # Status-panel message while the data is stale


# ======================================================================== keyboard and gamepad
class Keys:  # Opens the window and reads the keyboard (and a gamepad, if plugged in)
    """Keyboard (+ optional gamepad sticks) -> stick values in [-1, 1]."""

    def __init__(self, title):  # Runs once, when the program starts
        import pygame                     # Load the pygame graphics library
        self.pg = pygame                  # Keep it so the other functions can use it
        pygame.init()                     # Start up pygame
        self.screen = pygame.display.set_mode((1400, 820), pygame.RESIZABLE)  # Open a 1400 x 820 window; RESIZABLE lets you drag its edges
        pygame.display.set_caption(title)  # Text in the window's title bar
        pygame.joystick.init()            # Start up gamepad support
        self.js = pygame.joystick.Joystick(0) if pygame.joystick.get_count() else None  # Use the first gamepad, or None if there isn't one
        if self.js:                       # If a gamepad was found...
            self.js.init()                # ...start it up
        self.held = ""          # keys currently held (shown in the status panel to help find problems)
        self.last = "none yet"  # last key pressed (also shown in the status panel)
        self.orbit = (0.0, 0.0)  # How the arrow keys turn the 3-D view (set by read)
        self.joint_rate = [0.0, 0.0]  # How the arrow keys move the arm: [theta (Up/Down), reach (Right/Left)] (set by read)

    def _axis(self, i):  # Reads one gamepad stick direction, from -1 to +1
        if not self.js or i >= self.js.get_numaxes():  # If there's no gamepad, or it doesn't have this stick...
            return 0.0                    # ...count it as centred
        v = self.js.get_axis(i)           # Read how far the stick is pushed
        return 0.0 if abs(v) < 0.08 else v  # Ignore tiny movements (sticks rarely rest exactly at zero)

    def read(self):  # Called every frame: returns the stick values, key events, and whether Shift is held
        pg = self.pg                      # Shorter name for pygame
        ev = []                           # List of one-time events this frame (like "arm" or "quit")
        for e in pg.event.get():          # Go through everything that happened since last frame
            if e.type == pg.QUIT:         # The window's close button was clicked...
                ev.append("quit")         # ...so ask to quit
            elif e.type == pg.KEYDOWN:    # A key was pressed down
                self.last = pg.key.name(e.key)  # Remember its name for the status panel
                if e.key == pg.K_KP_ENTER:  # The Enter key on the number pad...
                    ev.append("arm")      # ...also enables the thrusters
                names = {pg.K_ESCAPE: "quit", pg.K_RETURN: "arm", pg.K_BACKSPACE: "disarm",  # Esc quit, Enter enable, Backspace disable
                         pg.K_MINUS: "trim-", pg.K_EQUALS: "trim+", pg.K_0: "level",      # - and = trim, 0 level
                         pg.K_1: "1", pg.K_2: "2", pg.K_3: "3",                           # 1/2/3 modes
                         pg.K_v: "chase", pg.K_g: "grip", pg.K_z: "stow",                 # V 3-D view follows the sub, G gripper, Z arm home
                         pg.K_SPACE: "payload", pg.K_c: "armpanel"}                       # Space payload held/released, C arm panel
                if e.key in names:        # If the pressed key is one of those...
                    ev.append(names[e.key])  # ...add its event to this frame's list
            elif e.type == pg.JOYBUTTONDOWN:  # A gamepad button was pressed
                ev += {7: ["arm"], 6: ["disarm"], 0: ["level"], 2: ["grip"], 3: ["payload"]}.get(e.button, [])  # START enable, BACK disable, A level, X gripper, Y payload
        k = pg.key.get_pressed()          # Which keys are being held down right now
        key = lambda pos, neg: float(k[pos]) - float(k[neg])  # Tiny helper: +1 if the first key is held, -1 if the second, 0 if neither or both
        sticks = dict(                    # How hard to move in each direction, from -1 to +1:
            surge=key(pg.K_w, pg.K_s) - self._axis(1),   # Forward / back: W / S or the left stick up / down
            sway=key(pg.K_d, pg.K_a) + self._axis(0),    # Right / left: D / A or the left stick sideways
            heave=key(pg.K_r, pg.K_f) - self._axis(4),   # Up / down: R / F or the right stick up / down
            yaw=key(pg.K_e, pg.K_q) + self._axis(3),     # Turn right / left: E / Q or the right stick sideways
            pitch=key(pg.K_i, pg.K_k),                   # Nose up / down: I / K
            roll=key(pg.K_l, pg.K_j),                    # Roll right / left: L / J
        )                                 # (end of the list of directions)
        sticks = {n: max(-1.0, min(1.0, v)) for n, v in sticks.items()}  # Keep every value between -1 and +1 (keys plus stick could add up to more)
        precise = bool(k[pg.K_LSHIFT] or k[pg.K_RSHIFT])  # True while either Shift key is held (30% power)
        watch = "wasdrfqeijkl"            # The movement keys to show in the status panel
        self.held = " ".join(c.upper() for c in watch if k[getattr(pg, f"K_{c}")])  # e.g. "W D" if W and D are held
        arrows = (key(pg.K_RIGHT, pg.K_LEFT), key(pg.K_UP, pg.K_DOWN))  # Arrow keys: (right minus left, up minus down)
        if pg.key.get_mods() & pg.KMOD_CTRL:  # With Ctrl held, the arrows turn the 3-D view...
            self.orbit, self.joint_rate = arrows, [0.0, 0.0]  # ...and the arm stays still
        else:                             # Without Ctrl, the arrows move the arm:
            self.orbit = (0.0, 0.0)       # The 3-D view stays still
            self.joint_rate = [arrows[1], arrows[0]]  # Up/Down = theta, Right/Left = extend/shorten reach (from -1 to +1)
        if self.js and self.js.get_numhats():  # If the gamepad has a d-pad...
            hx, hy = self.js.get_hat(0)       # ...read it:
            self.joint_rate[0] += hy          # up/down swings the gripper point
            self.joint_rate[1] += hx          # left/right shortens/extends the reach
        return sticks, ev, precise        # Hand back the directions, the events, and the precision setting

    def close(self):  # Called when the program ends
        self.pg.quit()                    # Shut down pygame and close the window


# ======================================================================== main program
def main():  # Everything the program does, start to finish
    # ---- read the options typed after "python fly.py"
    ap = argparse.ArgumentParser()        # Set up the option reader
    ap.add_argument("--connect", default=VEHICLE.link.connection)  # Where to reach ArduSub (normally from vehicle_config.py)
    ap.add_argument("--front", default=None, help="front camera source (overrides config)")  # Optional: a different front camera
    ap.add_argument("--down", default=None, help="down camera source (overrides config)")    # Optional: a different down camera
    args = ap.parse_args()                # Read what was actually typed

    # ---- starting values
    cfg = copy.deepcopy(VEHICLE)          # A private copy of the sub's settings that this program can change
    gain = cfg.control.translation_gain   # How strongly the movement keys push (a multiplier, from the settings)
    dt = 1.0 / cfg.control.loop_hz        # Time per loop in seconds (50 loops a second -> 0.02 s)
    keys = Keys("RCSV fly")               # Open the window
    from rcsv.viz import Viz              # Load the 3-D view code
    viz = Viz(keys.pg, keys.screen, cfg)  # Make the 3-D view
    mode, armed = "STABILIZE", False      # Start in STABILIZE with the thrusters disabled
    tilt = np.zeros(2)            # Held roll and pitch for STABILIZE (start level)
    trim = 0.0                    # Heave trim: a small constant up/down push to balance the sub (starts at 0)
    msg = ""                      # Short message shown in the status panel (like "mode -> ACRO")
    arm = ArmController(cfg.arm)          # The arm and gripper (start at Robot_Arm's home position, gripper open)
    viz.arm_pts = arm.joints()            # Show the arm in the 3-D view
    home_parts = arm.home_parts_body()    # The arm at home with no payload (the sub is trimmed neutral like this)
    serial_arm = None                     # Robot_Arm's Arduino link (only if the arm output is "serial")
    if cfg.arm.output == "serial":        # If the arm servos are on an Arduino...
        try:                              # ...try to open its serial port
            serial_arm = SerialArmLink(cfg.arm.serial_port, cfg.arm.serial_baud)
        except Exception as exc:          # No Arduino / no pyserial: keep flying, the arm just isn't driven
            print(f"!! arm serial port {cfg.arm.serial_port} did not open ({exc}) - arm is display only")
            msg = "ARM SERIAL PORT NOT OPEN - display only"
    last_servo = {}                       # The last signal sent to each servo channel
    last_servo_t = 0.0                    # When servo signals were last sent

    # ---- cameras: real feeds (BlueOS RTSP / webcam / file)
    from rcsv.display import OperatorDisplay  # Load your display code
    from rcsv.camera import CameraFeed    # Load the code that reads camera video
    cams = cfg.cameras                    # The camera settings
    if args.front is not None:            # If a different front camera was typed...
        cams.front = args.front           # ...use it instead of the one in the settings
    if args.down is not None:             # If a different down camera was typed...
        cams.down = args.down             # ...use it instead
    front_cam = CameraFeed(cams.front, "front", cams.front_rotate, cams.front_mirror,  # Front camera, with its rotate/mirror settings...
                           cams.max_width, cams.rtsp_transport).start()                # ...max size and network type, then start it
    down_cam = CameraFeed(cams.down, "down", cams.down_rotate, cams.down_mirror,       # Down camera, the same way...
                          cams.max_width, cams.rtsp_transport).start()                 # ...then start it
    feeds = [front_cam, down_cam]         # Remember both so they can be stopped at the end
    display = OperatorDisplay(keys.pg, cfg, viz, front_cam, down_cam)  # Create your display

    # ---- connect to ArduSub over the tether
    from rcsv.ardusub_link import ArduSubLink  # Load the code that talks to ArduSub
    link = ArduSubLink(args.connect, cfg.link.source_system).connect()  # Connect (waits up to 20 s for ArduSub to answer)
    link.set_mode(mode)                   # Put ArduSub in the starting mode (STABILIZE)

    print("\n>>> Click inside the pygame window, then press Enter (Return) to enable the thrusters. <<<\n")  # Instructions in the terminal
    try:                                  # Run the loop; "finally" below always runs afterwards, even after an error
        while True:                       # Repeat forever, once per frame, until quit
            t0 = time.time()              # Time at the start of this frame
            st, ev, precise = keys.read()  # Read the keys: directions (st), events (ev), Shift (precise)
            scale = 0.3 if precise else 1.0  # Shift held = 30% power, otherwise full power

            # ---- handle this frame's key events
            if "quit" in ev:              # Esc or the window's close button...
                break                     # ...leave the loop (the "finally" part then shuts down safely)
            if "arm" in ev:               # Enter: enable the thrusters
                armed = True              # Remember they're enabled
                link.arm()                # Tell ArduSub to arm
            if "disarm" in ev:            # Backspace: disable the thrusters
                armed = False             # Remember they're disabled
                link.disarm()             # Tell ArduSub to disarm
            for k in ("1", "2", "3"):     # Check each mode key...
                if k in ev:               # ...if it was pressed:
                    mode = MODES[k]       # Switch to that mode
                    tilt[:] = 0           # Reset the held tilt to level
                    link.set_mode(mode)   # Tell ArduSub the new mode
                    msg = f"mode -> {mode}"  # Show it in the status panel
            if "level" in ev:             # 0 key: back to level
                tilt[:] = 0               # Reset the held tilt
            if "trim+" in ev:             # = key: a bit more upward trim
                trim = min(0.5, trim + TRIM_STEP)  # Add one step, but never above +50%
            if "trim-" in ev:             # - key: a bit more downward trim
                trim = max(-0.5, trim - TRIM_STEP)  # Take away one step, but never below -50%
            if "grip" in ev:              # G key (or gamepad X):
                arm.gripper_closed = not arm.gripper_closed  # Open the gripper if closed, close it if open
                msg = f"gripper {'CLOSED' if arm.gripper_closed else 'open'}"  # Show it in the status panel
            if "stow" in ev:              # Z key:
                arm.stow()                # Send the arm back to its home position
                msg = "arm -> home"       # Show it in the status panel
            if "payload" in ev:           # Space (or gamepad Y): something is now in / out of the gripper
                arm.holding = not arm.holding  # Adds / removes the payload weight at the gripper (Robot_Arm Space)
                msg = "payload picked up" if arm.holding else "payload released"  # Show it in the status panel
            if "armpanel" in ev:          # C key:
                display.show_arm = not display.show_arm  # Show / hide the arm + CG/CB panel
            if "chase" in ev:             # V key:
                viz.chase = not viz.chase  # Make the 3-D view follow the sub's heading, or stop following
                msg = f"chase camera {'ON' if viz.chase else 'off'}"  # Show it in the status panel
            viz.orbit(*keys.orbit, dt)    # Turn the 3-D view if Ctrl + arrow keys are held

            # ---- the arm and gripper
            rate = [max(-1.0, min(1.0, float(v))) for v in keys.joint_rate[:2]]  # [theta, reach], each -1 to +1
            arm.move(rate[0], rate[1], dt)  # Move the gripper point (refused if the arm can't get there, like Robot_Arm)
            arm.update(dt)                # Move the tracked servos toward their command at the real servo speed
            viz.arm_pts = arm.joints()    # Show where the arm is now in the 3-D view
            if time.time() - last_servo_t > SERVO_EVERY_S:  # At most 10 times a second:
                for ch, pwm in arm.servo_pwms():  # For each Navigator servo and its signal...
                    if last_servo.get(ch) != pwm:  # ...if it changed since last time...
                        link.set_servo(ch, pwm)  # ...send it to the Navigator
                        last_servo[ch] = pwm  # ...and remember it
                if serial_arm is not None:  # Arduino arm: Robot_Arm's "s1,s2" line (only sent when it changes)
                    try:
                        serial_arm.send(arm.serial_line())
                    except Exception as exc:  # Cable pulled etc.: stop trying, keep flying
                        print(f"!! arm serial write failed ({exc}) - arm is display only")
                        serial_arm, msg = None, "ARM SERIAL LOST - display only"
                last_servo_t = time.time()  # Remember when

            # ---- the whole sub's CG and CB with the arm where it is now
            mp = mass_props.compute(cfg.mass, arm.parts_body(), home_parts)  # CG, CB, moments, net buoyancy
            viz.markers = [(mp.cg, CG_COLOR, "CG", -1), (mp.cb, CB_COLOR, "CB", +1)]  # Mark them in the 3-D view
            if arm.holding:               # And the payload at the gripper
                viz.markers.append((viz.arm_pts[-1], PAYLOAD_COLOR, "", 0))

            # ---- turn the keys into commands for ArduSub
            # roll/pitch: STABILIZE sends a HELD tilt that I/K/J/L ramp; others pass through
            rp = np.array([st["roll"], st["pitch"]]) * scale  # Roll and pitch keys, scaled for Shift
            if mode == "STABILIZE":       # In STABILIZE, I/K/J/L slowly change an angle that's then held...
                tilt = np.clip(tilt + rp * (TILT_RATE_DPS / ANGLE_MAX_DEG) * dt, -1, 1)  # ...nudge the held angle, kept between -1 and +1
                rp_out = tilt             # Send the held angle
            else:                         # In ACRO and MANUAL...
                rp_out = rp               # ...send the keys directly
            u = np.array([rp_out[0], rp_out[1], st["yaw"] * scale,  # The six commands: roll, pitch, turn...
                          st["heave"] * gain * scale + trim,        # ...up/down (plus trim)...
                          st["surge"] * gain * scale, st["sway"] * gain * scale])  # ...forward/back and left/right
            u = np.clip(u, -1, 1)         # Keep every command between -1 and +1

            # ---- read attitude + motor outputs, then send commands
            link.heartbeat()              # Tell ArduSub "I'm still here" (it stops the sub if these stop arriving)
            link.wait_attitude(timeout=dt)  # Wait briefly for ArduSub's newest angles
            a = link.att                  # The newest angles received (None if nothing yet)
            stale = a is None or time.time() - link.att_time > STALE_S  # True if nothing has come in, or it's too old
            if stale:                     # If ArduSub has gone quiet (e.g. a tether problem)...
                msg = STALE_MSG           # ...say so in the status panel
            elif msg == STALE_MSG:        # Once data is back...
                msg = ""                  # ...clear that message
            link.send_axes(u if armed and not stale else np.zeros(6))  # Send the six commands (all zero if disabled or no data)
            eul = np.zeros(3) if a is None else np.array([a.roll, a.pitch, a.yaw])  # Roll, pitch, yaw (all zero until ArduSub sends some)
            armed = link.armed            # Use ArduSub's own report of whether it's armed
            so = link.servo_out           # ArduSub's thruster outputs (None if not received yet)
            motors = (np.zeros(8) if so is None else  # If none yet, all zero; otherwise...
                      (np.array([getattr(so, f"servo{i}_raw") for i in range(1, 9)]) - 1500) / 400.0)  # ...turn each thruster's signal (1100-1900) into -1 to +1
            busiest = float(np.max(np.abs(motors)))  # The hardest-working thruster's power, ignoring direction (0 to 1)

            # ---- text for the status panel: each line is (text, warning flag)
            lines = [                     # The list of status lines:
                (f"held tilt   roll {tilt[0]*ANGLE_MAX_DEG:+5.1f}  pitch {tilt[1]*ANGLE_MAX_DEG:+5.1f}", False),  # Held tilt in degrees
                (f"heave trim  {100*trim:+4.0f} %", False),  # Heave trim as a percentage
                (f"busiest thruster {100*busiest:4.0f} %", False),  # Hardest-working thruster
                (f"arm S1 {arm.s[0]:.0f}  S2 {arm.s[1]:.0f} deg  grip {'CLOSED' if arm.gripper_closed else 'open'}"
                 f"{'  +load' if arm.holding else ''}", False),  # Arm servo angles, gripper, payload
                (msg[:46], False),        # The latest message (cut to 46 characters so it fits)
                (f"keys: {keys.held or '-'}   last: {keys.last}"[:46], False),  # Keys held and last key pressed
            ]                             # (end of the status lines)
            help_lines = [                # The key-help lines for the bottom bar:
                "WASD move   R/F up/down   Q/E turn   I/K/J/L tilt   0 level   -/= heave trim   "  # First line (continues below)...
                "Shift fine   1/2/3 STABILIZE/ACRO/MANUAL",  # ...joined with this part into one line
                "Enter Thrusters Enable   Backspace Thrusters Disabled   Up/Down arm angle   Left/Right arm reach   "  # Second line (continues below)...
                "Space payload   G grip   Z arm home   C CG panel   Ctrl+arrows/V 3-D view   Esc quit",  # ...joined with this part
            ]                             # (end of the help lines)

            # ---- hand everything to your display, which draws one frame
            display.draw(dict(            # Bundle what the display uses into one dictionary (st in your display):
                eul=eul, pos=np.zeros(3), motors=motors,  # Angles, position (no position sensor: always 0), thruster powers
                armed=armed, mode=mode, lines=lines, help=help_lines,  # Enabled or not, mode, status lines, help lines
                arm=arm, mass=mp))                # The arm and the whole sub's CG / CB (for the arm panel)
            time.sleep(max(0.0, dt - (time.time() - t0)))  # Wait out the rest of this frame so the loop runs at a steady speed
    finally:                              # Always runs when the loop ends, even after an error: shut down safely
        for _ in range(5):                # Five times...
            link.neutral()                # ...send "all thrusters stop"
            time.sleep(0.02)              # ...with a short pause between
        link.disarm()                     # Disable the thrusters
        link.release_overrides()          # Give control back to ArduSub's normal inputs
        if serial_arm is not None:        # Arduino arm port...
            serial_arm.close()            # ...closed
        for f in feeds:                   # Each camera...
            f.stop()                      # ...stop reading video
        keys.close()                      # Close the window
        print("stopped - thrusters neutral, thrusters disabled")  # Confirm in the terminal


if __name__ == "__main__":  # Only true when this file is run directly ("python fly.py"), not when imported
    main()                  # Run the program
