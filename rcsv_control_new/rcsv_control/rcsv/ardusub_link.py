"""
Thin pymavlink wrapper around the ArduSub autopilot running on the Navigator / BlueOS.

ArduSub RC-input mapping (fixed, ArduSub docs):
    ch1 pitch  ch2 roll  ch3 throttle  ch4 yaw  ch5 forward  ch6 lateral
1500 us = neutral, 1100..1900 = full range.  Overrides are only accepted from the
system id in SYSID_MYGCS (default 255), so this script presents itself as sysid 255.
Do NOT run a joystick in QGroundControl / Cockpit at the same time.
"""
# The text above describes the file; Python ignores it when running.
# MAVLink is the "language" ArduSub speaks over the tether; pymavlink is the Python library for it.

# ======================================================================== libraries
import threading    # Lets the keep-alive heartbeat run in the background
import time         # Clock and pausing
import numpy as np  # Math on the six commands


class ArduSubLink:  # Everything fly.py needs to talk to ArduSub
    RC_NEUTRAL, RC_SPAN = 1500, 400  # Stick signals: 1500 = centred, +/-400 = full (so 1100 to 1900)

    def __init__(self, connection: str, source_system: int = 255):  # Runs once, when fly.py creates the link
        from pymavlink import mavutil          # Load pymavlink only here, so other files can be used without it installed
        self.mavutil = mavutil                 # Keep it for the other functions
        self.connection = connection           # Where ArduSub is (e.g. "tcp:blueos.local:5777")
        self.m = mavutil.mavlink_connection(   # Open the connection...
            connection, source_system=source_system,                        # ...presenting ourselves as ID 255...
            source_component=mavutil.mavlink.MAV_COMP_ID_MISSIONPLANNER)    # ...a ground control station
        # all sends go through one lock so the keep-alive thread can't collide with them
        self._lock = threading.Lock()          # Only one message may be sent at a time
        _orig_send = self.m.mav.send           # pymavlink's normal "send" function

        def _locked_send(mavmsg, force_mavlink1=False):  # A replacement "send" that waits its turn...
            with self._lock:                   # ...by holding the lock...
                return _orig_send(mavmsg, force_mavlink1=force_mavlink1)  # ...while it sends
        self.m.mav.send = _locked_send         # Use the replacement for every send
        self._keepalive = None                 # The background heartbeat (started by connect)
        self.att = None                        # Newest attitude (roll, pitch, yaw and rates) from ArduSub, or None
        self.att_time = 0.0                    # When that attitude arrived
        self.armed = False                     # Whether ArduSub reports the thrusters as enabled
        self.servo_out = None                  # Newest thruster output signals from ArduSub, or None
        self._last_hb = 0.0                    # When we last sent our own heartbeat
        self.status_log = []                   # Recent text messages from ArduSub
        self._last_print = 0.0                 # When we last printed one

    # ------------------------------------------------------------------ setup
    def connect(self, timeout=20):  # Waits until ArduSub answers, then asks it to send the data fly.py needs
        """
        Wait for ArduSub's heartbeat. We send our own GCS heartbeat every second while
        waiting: with a "udpout:" connection BlueOS only starts talking to us after it
        has heard from us. Only heartbeats from the AUTOPILOT are accepted (BlueOS's
        other services send heartbeats too).
        """
        mm = self.mavutil.mavlink              # Shorter name for MAVLink's list of message and command names
        print(f"connecting to ArduSub via {self.connection} (up to {timeout} s) ...")  # Tell the user what's happening
        t0 = time.time()                       # Start the timer
        hb = None                              # ArduSub's heartbeat, once we get one
        while time.time() - t0 < timeout:      # Keep trying until the time runs out:
            self.heartbeat(force=True)         # Say hello
            msg = self.m.recv_match(type="HEARTBEAT", blocking=True, timeout=1.0)  # Wait up to 1 s for a heartbeat
            if msg is not None and msg.autopilot == mm.MAV_AUTOPILOT_ARDUPILOTMEGA:  # If it's from the autopilot...
                hb = msg                       # ...we're connected
                break                          # Stop waiting
        if hb is None:                         # If nothing answered in time...
            raise TimeoutError(                # ...stop with a helpful error message
                f"no ArduSub heartbeat on {self.connection}. Check: (1) BlueOS opens in your "  # The message: which address was tried...
                "browser at the address used here, (2) the autopilot is running (BlueOS > "  # ...two things to check...
                "Autopilot Firmware), (3) see README 'No heartbeat' checklist.")  # ...and where to find more help
        self.m.target_system = hb.get_srcSystem()        # Remember ArduSub's ID...
        self.m.target_component = hb.get_srcComponent()  # ...and its component ID, so messages go to it
        self.m.mav_type = hb.type                        # What kind of vehicle it says it is
        print(f"connected: ArduSub system {self.m.target_system} component {self.m.target_component}")  # Report success
        self.set_message_rate(mm.MAVLINK_MSG_ID_ATTITUDE, 50)          # Ask for the sub's angles 50 times a second
        self.set_message_rate(mm.MAVLINK_MSG_ID_SERVO_OUTPUT_RAW, 10)  # Ask for the thruster outputs 10 times a second
        self.start_keepalive()                 # Start the background heartbeat
        return self                            # Hand back the link (so fly.py can write ArduSubLink(...).connect())

    def start_keepalive(self):  # Starts sending our heartbeat every second in the background
        """
        Send our GCS heartbeat every second from a background thread, so ArduSub's
        "GCS heartbeat lost" failsafe never fires just because the program is waiting
        for the operator (input prompts, etc.). If the whole program dies, the
        heartbeat stops and ArduSub disarms - that safety is kept.
        """
        if self._keepalive is not None:        # If it's already running...
            return                             # ...don't start a second one

        def run():  # What the background thread does, forever:
            while True:                        # Repeat:
                try:  # Try to send (an error here must not stop the background thread)
                    self.heartbeat(force=True)  # Send a heartbeat
                except Exception:                      # noqa: BLE001 - never kill the thread
                    pass                       # If sending fails, just try again next second
                time.sleep(1.0)                # Wait a second
        self._keepalive = threading.Thread(target=run, daemon=True)  # Make the thread (daemon = it ends when the program ends)
        self._keepalive.start()                # Start it

    def arm_and_wait(self, timeout=5.0):  # Arms, then waits until ArduSub confirms it (used by tools/bringup.py)
        """Arm and wait until ArduSub's heartbeat confirms it. Returns True if armed."""
        self.arm()                             # Ask ArduSub to arm
        t0 = time.time()                       # Start the timer
        while time.time() - t0 < timeout:      # For up to 5 seconds:
            self.poll()                        # Read any new messages
            if self.armed:                     # If ArduSub now says it's armed...
                return True                    # ...done
            time.sleep(0.05)                   # Otherwise wait a moment and check again
        return False                           # It never armed (its reason is printed as an [ArduSub] message)

    def _cmd(self, command, *params):  # Sends one MAVLink command to ArduSub, with up to 7 numbers
        p = list(params) + [0] * (7 - len(params))  # Pad the numbers out to exactly 7 with zeros
        self.m.mav.command_long_send(self.m.target_system, self.m.target_component,  # Send it to ArduSub...
                                     command, 0, *p)  # ...the command, "first try" (0), then the 7 numbers

    def set_message_rate(self, msg_id, hz):  # Asks ArduSub to send a message a certain number of times per second
        self._cmd(self.mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, msg_id, 1e6 / hz)  # The interval is given in microseconds

    def set_mode(self, name: str):  # Switches ArduSub's flight mode, e.g. "STABILIZE"
        sub_modes = getattr(self.mavutil, "mode_mapping_sub", None)   # pymavlink's list of ArduSub modes {number: name}, if it has one
        mapping = ({v: k for k, v in sub_modes.items()} if sub_modes   # Flip it to {name: number}...
                   else (self.m.mode_mapping() or {}))                  # ...or ask the connection for its list instead
        if name not in mapping:                # If the mode name isn't known...
            raise ValueError(f"unknown mode {name}; available {list(mapping)}")  # ...stop with an error listing the real ones
        self._cmd(self.mavutil.mavlink.MAV_CMD_DO_SET_MODE,               # Send "set mode"...
                  self.mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mapping[name])  # ...with that mode's number

    def arm(self):  # Enables the thrusters
        self._cmd(self.mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1)  # 1 = arm

    def disarm(self):  # Disables the thrusters
        self._cmd(self.mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0)  # 0 = disarm

    def set_param(self, name: str, value: float):  # Changes one of ArduSub's settings (used by tools/bringup.py params)
        self.m.mav.param_set_send(self.m.target_system, self.m.target_component,  # Send "set parameter" to ArduSub...
                                  name.encode(), float(value),                    # ...the setting's name and its new value...
                                  self.mavutil.mavlink.MAV_PARAM_TYPE_REAL32)     # ...as a decimal number

    # ------------------------------------------------------------------ I/O loop
    def heartbeat(self, force=False):  # Tells ArduSub "I'm still here" (at most once a second unless forced)
        now = time.time()                      # The time now
        if force or now - self._last_hb > 1.0:  # If forced, or it's been over a second...
            mm = self.mavutil.mavlink          # Shorter name
            self.m.mav.heartbeat_send(mm.MAV_TYPE_GCS, mm.MAV_AUTOPILOT_INVALID, 0, 0, 0)  # ...send "I'm a ground station, still here"
            self._last_hb = now                # Remember when

    def poll(self):  # Reads every message that has arrived and keeps the newest of each kind
        """Drain incoming messages (non-blocking) and cache the latest ones."""
        while True:                            # Keep going until there are no more messages:
            msg = self.m.recv_match(blocking=False)  # Take the next message, without waiting
            if msg is None:                    # If there isn't one...
                return                         # ...stop
            t = msg.get_type()                 # What kind of message it is
            if t == "ATTITUDE":                # The sub's angles:
                self.att = msg                 # Keep them
                self.att_time = time.time()    # And remember when they arrived
            elif (t == "HEARTBEAT" and msg.get_srcSystem() == self.m.target_system      # ArduSub's own heartbeat...
                  and msg.get_srcComponent() == self.m.target_component):  # (both checks: same system AND same component as ArduSub)
                self.armed = bool(msg.base_mode & self.mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)  # ...says whether it's armed
            elif t == "SERVO_OUTPUT_RAW":      # The thruster output signals:
                self.servo_out = msg           # Keep them (fly.py turns them into the thruster bars)
            elif t == "STATUSTEXT":            # A text message from ArduSub (e.g. why it refused to arm):
                now = time.time()              # The time now
                last = self.status_log[-1] if self.status_log else (0, None)  # The previous message, if any
                if not (msg.text == last[1] and now - self._last_print < 3.0):  # Unless it's the same text within 3 s...
                    print(f"[ArduSub] {msg.text}")      # don't repeat identical lines: ...print it in the terminal
                    self._last_print = now     # Remember when
                self.status_log.append((now, msg.text))  # Add it to the log
                del self.status_log[:-200]     # Keep only the last 200

    def wait_attitude(self, timeout=0.1):  # Waits briefly for a new attitude message (fly.py calls this every frame)
        t0 = time.time()                       # Start the timer
        last = self.att_time                   # When the previous attitude arrived
        while time.time() - t0 < timeout:      # Until the time runs out:
            self.poll()                        # Read any new messages
            if self.att_time != last:          # If a new attitude arrived...
                return True                    # ...done
            time.sleep(0.001)                  # Otherwise wait a millisecond and check again
        return False                           # No new attitude in time

    # ------------------------------------------------------------------ control
    def send_axes(self, u):  # Sends the six movement commands to ArduSub as pretend joystick sticks
        """u = [roll, pitch, yaw, throttle, forward, lateral] normalised -1..1."""
        roll, pitch, yaw, thr, fwd, lat = np.clip(np.asarray(u, float), -1, 1)  # Unpack the six, each kept between -1 and +1
        pwm = lambda x: int(round(self.RC_NEUTRAL + self.RC_SPAN * x))  # Tiny helper: -1..+1 -> 1100..1900
        ch = [65535] * 18                          # 65535 = "leave this channel alone"
        ch[0:6] = [pwm(pitch), pwm(roll), pwm(thr), pwm(yaw), pwm(fwd), pwm(lat)]  # Channels 1-6 in ArduSub's order (pitch comes first)
        self.m.mav.rc_channels_override_send(self.m.target_system,  # Send them to ArduSub...
                                             self.m.target_component, *ch)  # ...all 18 channels

    def neutral(self):  # "All sticks centred": the sub stops pushing
        self.send_axes(np.zeros(6))            # Six zeros

    def set_servo(self, channel: int, pwm: int):  # Sets one Navigator output to a servo signal (moves an arm joint or the gripper)
        """Navigator output `channel` must have SERVOn_FUNCTION = 0 (disabled) for this."""
        self._cmd(self.mavutil.mavlink.MAV_CMD_DO_SET_SERVO, channel, pwm)  # Send "set servo": which output, and the signal

    def release_overrides(self):  # Gives control of the sticks back to ArduSub
        ch = [0] * 8 + [65535] * 10               # 0 on ch1-8 = release back to ArduSub
        self.m.mav.rc_channels_override_send(self.m.target_system,  # Send it...
                                             self.m.target_component, *ch)  # ...to ArduSub

    def motor_test(self, motor: int, pwm: int, seconds: float = 1.0, order=None):  # Spins one thruster directly (used by tools/bringup.py motors)
        """
        One MAV_CMD_DO_MOTOR_TEST command (vehicle must be armed). ArduSub ends the test
        if these stop arriving, so callers must REPEAT it (see tools/bringup.py streamer).
        order = MOTOR_TEST_ORDER value sent in param6 (ArduSub rejects some values).
        """
        mm = self.mavutil.mavlink              # Shorter name
        if order is None:                      # If no test order was given...
            order = getattr(mm, "MOTOR_TEST_ORDER_BOARD", 2)  # ...number motors by Navigator output ("board" order)
        self._cmd(mm.MAV_CMD_DO_MOTOR_TEST, motor, mm.MOTOR_TEST_THROTTLE_PWM, pwm,  # Send "motor test": which motor, a raw PWM signal...
                  seconds, 0, order)           # ...for how long, and the numbering order

    def servo_pwms(self):  # The newest output signals 1-8 as a list (used by tools/bringup.py)
        """Latest SERVO_OUTPUT_RAW outputs 1-8 (or None)."""
        so = self.servo_out                    # The newest output message
        if so is None:                         # If none has arrived yet...
            return None                        # ...nothing to report
        return [getattr(so, f"servo{i}_raw") for i in range(1, 9)]  # The signal on each of outputs 1-8
