"""
Run:  python -m pytest tests      (or:  python tests/test_core.py)

Tests for the real-ROV setup: thruster geometry (allocation.py), the 3-D view (viz.py),
fly.py + the display running end to end against a pretend ArduSub link, and the cameras.
No hardware is needed: ArduSub, the keyboard and the window are all replaced by fakes.
"""
# The text above describes the file; Python ignores it when running.

# ======================================================================== libraries
import os           # File paths
import sys          # Lets us add the project folder to Python's search path
import types        # SimpleNamespace: a quick "bundle of named values"
import numpy as np  # Math

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))  # Look for modules in the project folder (one level up)
from vehicle_config import VEHICLE  # The sub's real settings
from rcsv.config import ThrusterLayout  # Frame/thruster measurements (to try different "front" choices)
from rcsv.allocation import thruster_geometry, box_corners, CORNER_SIGNS, FRONT_ROT  # What viz.py uses


# ======================================================================== thruster geometry
def test_each_thruster_sits_in_its_corner():  # Thruster 1 front-left-top, 2 front-right-top, ... (hand calc p.3)
    r, _ = thruster_geometry(ThrusterLayout(front="+x"))  # Positions with the report's front as the front
    assert np.array_equal(np.sign(r), CORNER_SIGNS)  # The +/- sign of every position must match its corner


def test_push_directions_are_one_unit_long():  # Directions should only say "which way", not "how much"
    _, u = thruster_geometry(VEHICLE.layout)  # Directions for your real layout
    assert np.allclose(np.linalg.norm(u, axis=1), 1.0)  # Every direction is exactly 1 long


def test_frame_box_has_8_corners_and_12_edges():  # What viz.py needs to draw the frame
    c = box_corners(VEHICLE.layout)  # The 8 corners
    edges = [(i, j) for i in range(8) for j in range(i + 1, 8)  # Same edge rule as viz.py: pairs of corners...
             if np.sum(~np.isclose(c[i], c[j])) == 1]            # ...that differ in exactly one direction
    assert c.shape == (8, 3) and len(edges) == 12  # A box has 8 corners and 12 edges


def test_every_front_choice_just_turns_the_layout():  # Choosing a different front must turn the sub, not change its shape
    base_r, base_u = thruster_geometry(ThrusterLayout(front="+x"))  # The unturned layout
    for front, Rf in FRONT_ROT.items():  # For each of the 4 front choices:
        r, u = thruster_geometry(ThrusterLayout(front=front))  # The layout with that front
        assert np.allclose(r, base_r @ Rf.T) and np.allclose(u, base_u @ Rf.T)  # Same as turning the unturned layout


# ======================================================================== pretend pygame, keyboard and ArduSub
def _fake_pygame(rec):  # A stand-in for the parts of pygame the display and 3-D view use; it counts drawing calls
    class Surf:  # A pretend picture/window
        def __init__(self, size=(1400, 820), *a):  # Default size = fly.py's window
            self.size = tuple(int(v) for v in size)  # Remember its size
        def get_size(self): return self.size        # Width and height
        def get_width(self): return self.size[0]    # Width
        def get_height(self): return self.size[1]   # Height
        def fill(self, *a): pass                    # Filling does nothing here
        def blit(self, *a): rec["ops"] += 1         # Count every paste (text, video)
        def set_clip(self, *a): pass                # Clipping does nothing here

    class Font:  # A pretend font
        def __init__(self, size): self.size = size  # Remember its size
        def render(self, t, *a): return Surf((len(t) * self.size * 0.6, self.size * 1.2))  # A text picture of roughly the right size

    screen = Surf()  # The pretend window
    count = lambda *a, **k: rec.__setitem__("ops", rec["ops"] + 1)  # Count every line, circle, polygon and rectangle
    return types.SimpleNamespace(  # The pretend pygame:
        font=types.SimpleNamespace(SysFont=lambda name, size, *a, **k: Font(size)),  # Fonts
        draw=types.SimpleNamespace(line=count, circle=count, polygon=count, rect=count),  # Drawing tools
        image=types.SimpleNamespace(frombuffer=lambda b, size, fmt: Surf(size)),  # Video frame -> picture
        transform=types.SimpleNamespace(smoothscale=lambda s, size: Surf(size)),  # Resizing
        display=types.SimpleNamespace(get_surface=lambda: screen,  # The window...
                                      flip=lambda: rec.__setitem__("frames", rec["frames"] + 1))), screen  # ...and count finished frames


class FakeLink:  # A pretend ArduSub connection that records what fly.py asks it to do
    def __init__(self, *a, **k):  # Created by fly.py in place of the real ArduSubLink
        self.calls = []           # Every command received, in order
        self.armed = False        # Whether the thrusters are enabled
        self.att = types.SimpleNamespace(roll=0.1, pitch=-0.05, yaw=0.8,          # Pretend angles from ArduSub...
                                         rollspeed=0.0, pitchspeed=0.0, yawspeed=0.0)  # ...and how fast they're changing
        self.att_time = 0.0       # When the angles last arrived
        self.servo_out = types.SimpleNamespace(**{f"servo{i}_raw": 1500 + 50 * (i % 3) for i in range(1, 9)})  # Pretend thruster signals
        FakeLink.last = self      # Remember this link so the test can check it afterwards
    def connect(self): return self                      # "Connecting" just hands back itself
    def set_mode(self, m): self.calls.append(("mode", m))  # Record mode changes
    def arm(self): self.armed = True; self.calls.append(("arm",))       # Record enabling the thrusters
    def disarm(self): self.armed = False; self.calls.append(("disarm",))  # Record disabling them
    def heartbeat(self): pass                           # Heartbeats aren't recorded
    def send_axes(self, u): self.calls.append(("axes", np.array(u)))    # Record the six commands
    def wait_attitude(self, timeout): import time; self.att_time = time.time()  # Pretend fresh angles just arrived
    def neutral(self): self.calls.append(("neutral",))  # Record "all thrusters stop"
    def set_servo(self, ch, pwm): self.calls.append(("servo", ch, pwm))  # Record arm/gripper servo signals
    def release_overrides(self): self.calls.append(("release",))  # Record giving control back


def _run_fly(argv, n_frames, events, rec, arm_keys=None, link_cls=None):  # Runs fly.py's main loop for n_frames, with pretend keys, window and ArduSub
    import fly                          # Your fly.py
    import rcsv.ardusub_link as al      # Where fly.py gets ArduSubLink from
    pg, screen = _fake_pygame(rec)      # Pretend pygame and window

    class FakeKeys:  # Pretend keyboard: presses keys on a script
        def __init__(s, *a):  # Created by fly.py in place of Keys
            s.n, s.pg, s.screen, s.orbit, s.joint_rate = 0, pg, screen, (0, 0), [0.0, 0.0]  # Frame counter, pygame, window, 3-D view keys, arm keys
            s.held, s.last = "", ""     # Shown in the status panel
        def read(s):  # Called by fly.py every frame
            s.n += 1                    # Next frame
            ev = list(events.get(s.n, []))  # Any key events scripted for this frame
            st = dict(surge=1.0 if s.n < 150 else 0, sway=0, heave=0,       # Hold W for the first 150 frames...
                      yaw=0.5 if 100 < s.n < 150 else 0, pitch=0, roll=0)   # ...and half-turn for 50 of them
            s.orbit = (1, 0) if 250 < s.n < 260 else (0, 0)  # Briefly hold Ctrl + an arrow key to turn the 3-D view
            s.joint_rate = list(arm_keys(s.n)) if arm_keys else [0.0, 0.0]  # Arm keys held this frame (scripted by the test)
            if s.n >= n_frames:         # On the last frame...
                ev.append("quit")       # ...press Esc
            return st, ev, False        # Directions, events, Shift not held
        def toggle_fullscreen(s): pass  # Not used
        def close(s): pass              # Nothing to close

    saved = fly.Keys, fly.time.sleep, sys.argv, al.ArduSubLink, fly.SERVO_EVERY_S  # Remember the real ones...
    try:  # Try running fly.py with the fakes...
        fly.Keys, fly.time.sleep, sys.argv, al.ArduSubLink = FakeKeys, (lambda x: None), argv, (link_cls or FakeLink)  # ...swap in the fakes (no waiting)
        fly.SERVO_EVERY_S = 0.0         # The test runs much faster than real time, so let servo signals go out every frame
        fly.main()                      # Run fly.py
    finally:  # ...and afterwards, whatever happened:
        fly.Keys, fly.time.sleep, sys.argv, al.ArduSubLink, fly.SERVO_EVERY_S = saved  # Put the real ones back, even if the test failed
    return FakeLink.last                # Hand back the pretend link so the test can check what happened


# ======================================================================== 3-D view and fly.py end to end
def test_3d_view_draws_the_model():  # viz.py draws the frame, arm, CG/CB markers and numbered thrusters without errors
    from rcsv.viz import Viz            # Your 3-D view
    rec = {"frames": 0, "ops": 0}       # Drawing-call counters
    pg, screen = _fake_pygame(rec)      # Pretend pygame and window
    v = Viz(pg, screen, VEHICLE, floor_depth=None)  # Create it the way fly.py does
    v.arm_pts = np.array([[0.2, 0, -0.15], [0.3, 0, -0.25]])  # A short pretend arm
    v.markers = [(np.zeros(3), (255, 255, 255), "CG", -1), (np.array([0, 0, 0.03]), (80, 200, 255), "CB", 1)]  # CG and CB
    v.draw_scene(screen, (0, 0, 400, 240), np.radians([8, -5, 47]), np.zeros(3), np.zeros(8))  # Draw one frame
    assert rec["ops"] >= 12 + 8 * 2 + 1  # At least the 12 frame edges, 8 circles + outlines, and the background


def test_fly_runs_on_the_rov_and_shuts_down_safely():  # fly.py + display + 3-D view for 500 frames (10 s) against a pretend ROV
    rec = {"frames": 0, "ops": 0}       # Frame and drawing-call counters
    link = _run_fly(["fly.py"], 500, {3: ["arm"], 300: ["chase"], 400: ["2"], 450: ["disarm"]}, rec)  # Enable, chase view, ACRO, disable
    assert rec["frames"] >= 495         # The display drew (almost) every frame
    assert ("mode", "STABILIZE") in link.calls and ("mode", "ACRO") in link.calls  # Starts in STABILIZE, 2 switches to ACRO
    assert ("arm",) in link.calls       # Enter enabled the thrusters
    moving = [c[1] for c in link.calls if c[0] == "axes" and np.any(c[1] != 0)]  # Every non-zero command sent
    assert len(moving) > 100            # W and the turn reached ArduSub while enabled
    last = link.calls[-7:]              # The last 7 things fly.py did:
    assert last[:5] == [("neutral",)] * 5 and last[5:] == [("disarm",), ("release",)]  # stop x5, disable, release: the safe shutdown


def test_fly_sends_nothing_while_disabled():  # With the thrusters never enabled, every command must be zero
    rec = {"frames": 0, "ops": 0}       # Counters
    link = _run_fly(["fly.py"], 120, {}, rec)  # Hold W the whole time, but never press Enter
    sent = [c[1] for c in link.calls if c[0] == "axes"]  # Every command sent
    assert sent and all(np.all(s == 0) for s in sent)  # All zeros



def test_arm_keys_move_the_arm_servos_and_gripper():  # Arrows steer the gripper point; servos follow; G, Space and Z work
    rec = {"frames": 0, "ops": 0}       # Counters
    keys = lambda n: (1.0, 0.0) if n < 150 else (0.0, 1.0) if n < 230 else (0.0, 0.0)  # Hold Up (theta), then Right (reach)
    link = _run_fly(["fly.py"], 450, {100: ["grip"], 120: ["payload"], 300: ["stow"]}, rec, arm_keys=keys)  # G, Space, Z
    servo = [(c[1], c[2]) for c in link.calls if c[0] == "servo"]  # Every servo signal sent
    s1 = [pwm for ch, pwm in servo if ch == 9]   # Servo 1 signals (Navigator output 9)
    s2 = [pwm for ch, pwm in servo if ch == 10]  # Servo 2 signals (output 10)
    gripper = [pwm for ch, pwm in servo if ch == 11]  # Gripper signals (output 11)
    assert len(s1) > 10 and len(s2) > 10   # Up swings the whole arm (servo 1); Right opens the elbow (servo 2 too)
    from rcsv.arm_model import ArmController  # Where home is...
    home = dict(ArmController(VEHICLE.arm).servo_pwms())  # ...as servo signals
    assert s1[-1] == home[9] and s2[-1] == home[10]  # Z sent the arm back home
    assert gripper == [1300, 1700]        # Gripper started open (1300), then G closed it (1700), sent once each
    assert all(a != b for a, b in zip(s1, s1[1:]))  # No repeats in a row: only changes are sent
    assert rec["frames"] >= 445           # The display (with the arm panel) kept drawing


def test_arm_math_matches_robot_arm_script():  # rcsv/arm_model.py gives the same answers as Modeling/Robot_Arm
    import math, importlib.util, importlib.machinery  # Loading Robot_Arm (it has no .py ending)
    path = os.path.join(os.path.dirname(__file__), "..", "..", "..", "Modeling", "Robot_Arm")  # Next to rcsv_control_new
    if not os.path.exists(path):        # Not there (folder moved): skip
        return
    mpl, plt = types.ModuleType("matplotlib"), types.ModuleType("matplotlib.pyplot")  # Robot_Arm imports matplotlib...
    mpl.pyplot = plt                    # ...but only needs it for its window, so a stand-in is enough
    saved = {k: sys.modules.get(k) for k in ("matplotlib", "matplotlib.pyplot")}
    sys.modules.update({"matplotlib": mpl, "matplotlib.pyplot": plt})
    try:
        loader = importlib.machinery.SourceFileLoader("robot_arm_original", path)
        spec = importlib.util.spec_from_loader("robot_arm_original", loader)
        ra = importlib.util.module_from_spec(spec)
        loader.exec_module(ra)          # The team's original script
    finally:
        for k, v in saved.items():
            if v is None: sys.modules.pop(k, None)
            else: sys.modules[k] = v
    from rcsv.arm_model import ArmGeometry
    geo = ArmGeometry(VEHICLE.arm)      # Same arm, but in metres / kg from vehicle_config.py
    IN, WT = 0.0254, VEHICLE.arm.display_wt_kg
    assert math.isclose(geo.R_MAX / IN, ra.R_MAX) and math.isclose(geo.R_MIN / IN, ra.R_MIN)
    for theta_deg in (10, 45, 90, 135, 170):        # A spread of gripper points...
        for f in (0.1, 0.5, 0.9):
            r_in = ra.R_MIN + f * (ra.R_MAX - ra.R_MIN)
            want = ra.solve_arm(r_in, math.radians(theta_deg))
            got = geo.solve_arm(r_in * IN, math.radians(theta_deg))
            assert np.allclose(got[:2], want[:2])   # Same joint angles
            assert np.allclose(np.array(got[2:]) / IN, np.array(want[2:]))  # Same points
            assert np.allclose(geo.servo_angles(*got[:2]), np.degrees(ra.servo_angles(*want[:2])))  # Same servo angles
            for holding in (False, True):
                cw = ra.center_of_gravity(*want[2:], holding)
                cg = geo.center_of_gravity(*got[2:], holding)
                assert np.allclose(np.array(cg[0]) / IN, cw[0]) and np.isclose(cg[1] / WT, cw[1])  # Same CG and weight
                assert np.allclose(np.array(cg[2]) / IN, cw[2]) and np.isclose(cg[3] / WT, cw[3])
            t1, t2 = got[:2]                         # Forward kinematics from the joint angles lands on the same gripper point
            assert np.allclose(geo.points(t1, t2)[2], got[4])


def test_arm_refuses_moves_it_cannot_make():  # Like Robot_Arm: the bracket must stay below the mount; servos stay in range
    from rcsv.arm_model import ArmController
    arm = ArmController(VEHICLE.arm)    # Starts at home
    for _ in range(5000):               # Hold Right (extend) far longer than needed...
        arm.move(0.0, 1.0, 0.02)
    assert arm.r <= arm.geo.R_MAX + 1e-12  # ...never past full reach
    for _ in range(5000):               # Hold Up (theta) far longer than needed...
        arm.move(1.0, 0.0, 0.02)
        lo, hi = VEHICLE.arm.servo_min_deg, VEHICLE.arm.servo_max_deg
        assert all(lo - 1e-6 <= s <= hi + 1e-6 for s in arm.s_cmd)  # ...servo commands stay in range
    assert arm.blocked                  # ...and it reports that it hit a limit


def test_cg_and_cb_follow_the_arm():  # Reaching forward / picking up a payload moves the vehicle CG forward
    from rcsv.arm_model import ArmController
    from rcsv import mass_props
    arm = ArmController(VEHICLE.arm)
    home = arm.home_parts_body()
    mp0 = mass_props.compute(VEHICLE.mass, arm.parts_body(), home)  # At home, no payload
    assert abs(mp0.net_buoyancy_kgf) < 1e-9  # Auto-trim: neutral at home (displaced_kg=None)
    assert mp0.stable                   # Placeholder hull has CB above CG
    arm.holding = True                  # Pick something up...
    mp1 = mass_props.compute(VEHICLE.mass, arm.parts_body(), home)
    assert mp1.net_buoyancy_kgf < 0 and mp1.cg[0] > mp0.cg[0]  # ...heavier, and the CG moves toward the gripper (forward)
    assert mp1.pitch_moment_nm > mp0.pitch_moment_nm   # More nose-down moment for ArduSub to hold
    total = VEHICLE.mass.mass_kg + sum(VEHICLE.arm.mass_kg.values())  # Hull + every arm piece + payload
    assert np.isclose(mp1.mass, total)


def test_arm_panel_draws():  # rcsv/arm_view.py draws the side view and numbers without errors
    from rcsv.arm_view import ArmPanel
    from rcsv.arm_model import ArmController
    from rcsv import mass_props
    rec = {"frames": 0, "ops": 0}
    pg, screen = _fake_pygame(rec)
    panel = ArmPanel(pg, VEHICLE)
    arm = ArmController(VEHICLE.arm)
    arm.holding = True
    mp = mass_props.compute(VEHICLE.mass, arm.parts_body(), arm.home_parts_body())
    panel.draw_side(screen, (0, 0, 560, 260), arm, mp)
    panel.draw_info(screen, (570, 0, 380, 260), arm, mp)
    assert rec["ops"] > 40
    text = "\n".join(t for t, _, _ in panel.info_lines(arm, mp))
    assert "Servo 1" in text and "CB" in text and "HELD" in text


def test_no_attitude_data_means_neutral():  # If ArduSub stops sending angles, fly.py stops pushing even with the thrusters enabled
    class SilentLink(FakeLink):         # A pretend ArduSub that never sends its angles
        def __init__(self, *a, **k):    # Same as FakeLink...
            super().__init__(*a, **k)   # ...set up the same way...
            self.att = None             # ...but no angles
        def wait_attitude(self, timeout): pass  # ...and none ever arrive
    rec = {"frames": 0, "ops": 0}       # Counters
    link = _run_fly(["fly.py"], 150, {3: ["arm"]}, rec, link_cls=SilentLink)  # Enable the thrusters and hold W
    sent = [c[1] for c in link.calls if c[0] == "axes"]  # Every command sent
    assert ("arm",) in link.calls and sent and all(np.all(x == 0) for x in sent)  # Enabled, but every command was zero
    assert rec["frames"] >= 145         # The display kept running


# ======================================================================== arm and ArduSub link
def test_arm_home_hangs_below_the_mount():  # At home every part of the arm is at or below servo 1 (Robot_Arm draws it hanging down)
    from rcsv.arm_model import ArmController
    j = ArmController(VEHICLE.arm).joints()  # Servo 1, bend, servo 2, gripper (body frame)
    assert np.allclose(j[0], VEHICLE.arm.r_R)  # Starts at the mount
    assert np.all(j[:, 2] <= VEHICLE.arm.r_R[2] + 1e-9)  # Nothing above the mount
    assert np.allclose(j[:, 1], VEHICLE.arm.r_R[1])  # The arm swings in one fore-aft plane


def test_ardusub_link_sends_sticks_on_the_right_channels():  # ardusub_link.py puts each command on ArduSub's channel for it
    import importlib                    # Lets us reload the real ardusub_link (other tests swap it out)
    sent = {}                           # What the pretend connection received
    mav = types.SimpleNamespace(        # A pretend MAVLink sender:
        send=lambda *a, **k: None,      # Raw sends do nothing
        rc_channels_override_send=lambda sys_id, comp, *ch: sent.__setitem__("ch", ch))  # Record the 18 stick channels
    conn = types.SimpleNamespace(mav=mav, target_system=1, target_component=1)  # A pretend connection
    fake_mavutil = types.SimpleNamespace(  # A pretend pymavlink.mavutil:
        mavlink_connection=lambda *a, **k: conn,  # "Connecting" returns the pretend connection
        mavlink=types.SimpleNamespace(MAV_COMP_ID_MISSIONPLANNER=190))  # The one name __init__ needs
    sys.modules["pymavlink"] = types.SimpleNamespace(mavutil=fake_mavutil)  # Make "from pymavlink import mavutil" find the fake
    try:  # Try the checks...
        import rcsv.ardusub_link as al  # The real ardusub_link.py...
        al = importlib.reload(al)       # ...freshly loaded
        link = al.ArduSubLink("tcp:test:5777")  # Create a link (using the fake pymavlink)
        link.send_axes([0.5, -0.5, 0.25, 1.0, -1.0, 0.0])  # roll, pitch, yaw, throttle, forward, lateral
        assert sent["ch"][:6] == (1300, 1700, 1500 + 400, 1600, 1100, 1500)  # ch1 pitch, ch2 roll, ch3 throttle, ch4 yaw, ch5 forward, ch6 lateral
        assert sent["ch"][6:] == (65535,) * 12  # Every other channel: "leave alone"
        link.neutral()                  # All sticks centred...
        assert sent["ch"][:6] == (1500,) * 6  # ...is 1500 on all six
        link.release_overrides()        # Give control back...
        assert sent["ch"][:8] == (0,) * 8  # ...is 0 on channels 1-8
    finally:  # ...and afterwards, whatever happened:
        del sys.modules["pymavlink"]    # Remove the fake again



# ======================================================================== ArduSub setup tools
def test_ardusub_frame_is_all_plus_minus_one_and_matches_the_report():  # The mixing table for your layout (report Table 2-1)
    from rcsv.frame_math import build_B, ardusub_factor_table, report_row_label  # The frame math
    F = ardusub_factor_table(build_B(VEHICLE.layout))  # The table compiled into ArduSub
    assert np.allclose(np.abs(F), 1.0)  # Every factor is exactly +1 or -1 (healthy symmetric frame)
    assert all(report_row_label(F[:, j]) != "?" for j in range(6))  # Every column is a row of report Table 2-1


def test_unsafe_double_failure_is_refused():  # Losing two thrusters of the same parity group loses a direction of control
    from rcsv.frame_math import build_B, ardusub_factor_table  # The frame math
    B = build_B(VEHICLE.layout)  # What each thruster does
    ardusub_factor_table(B, failed=[7])  # One failure is fine (no error)
    try:  # Two from the same group {1, 3, 6, 8} must be refused:
        ardusub_factor_table(B, failed=[1, 3])  # T1 and T3 are both in that group
        assert False, "should have refused"  # (reaching here means it wasn't)
    except ValueError:  # Refused, as it should be
        pass  # Refused, as it should be


def test_bringup_params_and_axes_talk_to_ardusub():  # tools/bringup.py: "params" sends every setting; "axes" pushes each axis then disarms
    import builtins, importlib.util, time  # Tools for loading bringup.py and faking keyboard input
    spec = importlib.util.spec_from_file_location("bringup", os.path.join(os.path.dirname(__file__), "..", "tools", "bringup.py"))  # Where bringup.py is
    bringup = importlib.util.module_from_spec(spec)  # Load it...
    spec.loader.exec_module(bringup)  # ...without running its main part

    class ToolLink(FakeLink):  # The pretend ArduSub, plus what bringup.py uses
        def set_param(self, name, value): self.calls.append(("param", name, value))  # Record settings
        def arm_and_wait(self, timeout=5.0): self.arm(); return True  # Arming always works
        def poll(self): pass  # No messages to read
    link = ToolLink()  # Create it
    bringup.push_params(link)  # "python tools/bringup.py params"
    sent = [c[1] for c in link.calls if c[0] == "param"]  # Every setting sent
    in_file = [l.split(",")[0] for l in open(os.path.join(os.path.dirname(__file__), "..", "params", "rcsv_ardusub.params"))  # Every setting in the file...
               if l.strip() and not l.startswith("#")]  # Every setting in the file
    assert sent == in_file and "SYSID_MYGCS" in sent and "SERVO9_FUNCTION" in sent  # All sent, in order

    link = ToolLink()  # A fresh pretend ArduSub
    saved_input, saved_sleep = builtins.input, bringup.time.sleep  # Remember the real ones...
    builtins.input, bringup.time.sleep = (lambda *a: ""), (lambda x: None)  # ...press Enter automatically, no waiting
    try:  # Try "python tools/bringup.py axes" (very short pushes)...
        bringup.axes_test(link, 0.15, 0.01)  # Run the axis test
    finally:  # ...and afterwards, whatever happened:
        builtins.input, bringup.time.sleep = saved_input, saved_sleep  # Put the real ones back
    pushes = {tuple(np.nonzero(c[1])[0]) for c in link.calls if c[0] == "axes" and np.any(c[1])}  # Which axis each push used
    assert pushes == {(j,) for j in range(6)}  # Each of the 6 axes was pushed on its own
    assert ("mode", "MANUAL") in link.calls and link.calls[-2:] == [("release",), ("disarm",)]  # MANUAL during the test; ends safely


# ======================================================================== cameras (need OpenCV; skipped if it isn't installed)
def test_camera_feed_reads_video_and_stops_cleanly():  # rcsv/camera.py reads frames, resizes and stops its thread
    try:  # Try to load OpenCV
        import cv2                      # OpenCV, used by camera.py
    except ImportError:  # If it isn't installed...
        return                          # OpenCV not installed: skip
    import tempfile, time               # Temporary folder; clock
    from rcsv.camera import CameraFeed  # The real camera reader
    path = os.path.join(tempfile.mkdtemp(), "t.avi")  # A test video file...
    vw = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*"MJPG"), 30, (1920, 1080))  # ...1920 x 1080...
    for i in range(30):                 # ...30 frames...
        vw.write(np.full((1080, 1920, 3), i * 8, np.uint8))  # ...getting brighter
    vw.release()                        # Finish the file
    f = CameraFeed(path, "front", rotate=180, max_width=1280).start()  # Read it, rotated and shrunk to 1280 wide
    t0 = time.time()                    # Start a timer
    while f.latest()[0] is None and time.time() - t0 < 5:  # Wait up to 5 s for the first frame
        time.sleep(0.05)  # Wait a moment and check again
    frame, age, n = f.latest()          # The newest frame
    assert frame is not None and frame.shape == (720, 1280, 3) and f.status == "live"  # Arrived, shrunk to 1280 x 720
    f.stop()                            # Stop reading
    assert f._thread is None            # The background reader has stopped
    assert CameraFeed("", "down").start().status == "disabled"  # No source = camera off


def test_fly_display_with_real_video_sources():  # fly.py + display fed by real CameraFeeds (video files standing in for BlueOS)
    try:  # Try to load OpenCV
        import cv2                      # OpenCV
    except ImportError:  # If it isn't installed...
        return                          # Not installed: skip
    import tempfile                     # Temporary folder
    d = tempfile.mkdtemp()              # Make one
    for name, size in (("f.avi", (1280, 720)), ("d.avi", (640, 480))):  # A front and a down test video
        vw = cv2.VideoWriter(os.path.join(d, name), cv2.VideoWriter_fourcc(*"MJPG"), 30, size)  # Start writing this test video
        for i in range(30):  # 30 frames...
            vw.write(np.full((size[1], size[0], 3), 100, np.uint8))  # Plain grey frames
        vw.release()  # Finish the file
    rec = {"frames": 0, "ops": 0}       # Counters
    _run_fly(["fly.py", "--front", os.path.join(d, "f.avi"),  # Use the videos as the cameras
              "--down", os.path.join(d, "d.avi")], 120, {3: ["arm"]}, rec)  # The down camera video, 120 frames, Enter on frame 3
    assert rec["frames"] >= 115         # The display kept drawing with real video


if __name__ == "__main__":  # Run directly with "python tests/test_core.py" (no pytest needed)
    fns = [v for k, v in dict(globals()).items() if k.startswith("test_")]  # Every function whose name starts with test_
    for f in fns:                       # Run each one...
        f()  # Run this test
        print(f"PASS {f.__name__}")     # ...and report it
    print(f"\nall {len(fns)} tests passed")  # All done
