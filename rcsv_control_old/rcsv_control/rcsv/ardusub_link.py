"""
Thin pymavlink wrapper around the ArduSub autopilot running on the Navigator / BlueOS.

ArduSub RC-input mapping (fixed, ArduSub docs):
    ch1 pitch  ch2 roll  ch3 throttle  ch4 yaw  ch5 forward  ch6 lateral
1500 us = neutral, 1100..1900 = full range.  Overrides are only accepted from the
system id in SYSID_MYGCS (default 255), so this script presents itself as sysid 255.
Do NOT run a joystick in QGroundControl / Cockpit at the same time.
"""
from __future__ import annotations
import threading
import time
import numpy as np


class ArduSubLink:
    RC_NEUTRAL, RC_SPAN = 1500, 400

    def __init__(self, connection: str, source_system: int = 255):
        from pymavlink import mavutil          # lazy import so offline tools need no deps
        self.mavutil = mavutil
        self.connection = connection
        self.m = mavutil.mavlink_connection(
            connection, source_system=source_system,
            source_component=mavutil.mavlink.MAV_COMP_ID_MISSIONPLANNER)
        # all sends go through one lock so the keep-alive thread can't collide with them
        self._lock = threading.Lock()
        _orig_send = self.m.mav.send

        def _locked_send(mavmsg, force_mavlink1=False):
            with self._lock:
                return _orig_send(mavmsg, force_mavlink1=force_mavlink1)
        self.m.mav.send = _locked_send
        self._keepalive = None
        self.att = None
        self.att_time = 0.0
        self.depth = None
        self.armed = False
        self.mode = None
        self.servo_out = None
        self._last_hb = 0.0
        self.status_log = []
        self._last_print = 0.0

    # ------------------------------------------------------------------ setup
    def connect(self, timeout=20):
        """
        Wait for ArduSub's heartbeat. We send our own GCS heartbeat every second while
        waiting: with a "udpout:" connection BlueOS only starts talking to us after it
        has heard from us. Only heartbeats from the AUTOPILOT are accepted (BlueOS's
        other services send heartbeats too).
        """
        mm = self.mavutil.mavlink
        print(f"connecting to ArduSub via {self.connection} (up to {timeout} s) ...")
        t0 = time.time()
        hb = None
        while time.time() - t0 < timeout:
            self.heartbeat(force=True)
            msg = self.m.recv_match(type="HEARTBEAT", blocking=True, timeout=1.0)
            if msg is not None and msg.autopilot == mm.MAV_AUTOPILOT_ARDUPILOTMEGA:
                hb = msg
                break
        if hb is None:
            raise TimeoutError(
                f"no ArduSub heartbeat on {self.connection}. Check: (1) BlueOS opens in your "
                "browser at the address used here, (2) the autopilot is running (BlueOS > "
                "Autopilot Firmware), (3) see README 'No heartbeat' checklist.")
        self.m.target_system = hb.get_srcSystem()
        self.m.target_component = hb.get_srcComponent()
        self.m.mav_type = hb.type
        print(f"connected: ArduSub system {self.m.target_system} component {self.m.target_component}")
        self.set_message_rate(mm.MAVLINK_MSG_ID_ATTITUDE, 50)
        self.set_message_rate(mm.MAVLINK_MSG_ID_VFR_HUD, 10)
        self.set_message_rate(mm.MAVLINK_MSG_ID_SERVO_OUTPUT_RAW, 10)
        self.start_keepalive()
        return self

    def start_keepalive(self):
        """
        Send our GCS heartbeat every second from a background thread, so ArduSub's
        "GCS heartbeat lost" failsafe never fires just because the program is waiting
        for the operator (input prompts, etc.). If the whole program dies, the
        heartbeat stops and ArduSub disarms - that safety is kept.
        """
        if self._keepalive is not None:
            return

        def run():
            while True:
                try:
                    self.heartbeat(force=True)
                except Exception:                      # noqa: BLE001 - never kill the thread
                    pass
                time.sleep(1.0)
        self._keepalive = threading.Thread(target=run, daemon=True)
        self._keepalive.start()

    def arm_and_wait(self, timeout=5.0):
        """Arm and wait until ArduSub's heartbeat confirms it. Returns True if armed."""
        self.arm()
        t0 = time.time()
        while time.time() - t0 < timeout:
            self.poll()
            if self.armed:
                return True
            time.sleep(0.05)
        return False

    def _cmd(self, command, *params):
        p = list(params) + [0] * (7 - len(params))
        self.m.mav.command_long_send(self.m.target_system, self.m.target_component,
                                     command, 0, *p)

    def set_message_rate(self, msg_id, hz):
        self._cmd(self.mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, msg_id, 1e6 / hz)

    def set_mode(self, name: str):
        sub_modes = getattr(self.mavutil, "mode_mapping_sub", None)   # {number: name}
        mapping = ({v: k for k, v in sub_modes.items()} if sub_modes
                   else (self.m.mode_mapping() or {}))
        if name not in mapping:
            raise ValueError(f"unknown mode {name}; available {list(mapping)}")
        self._cmd(self.mavutil.mavlink.MAV_CMD_DO_SET_MODE,
                  self.mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mapping[name])

    def arm(self):
        self._cmd(self.mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1)

    def disarm(self):
        self._cmd(self.mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0)

    def set_param(self, name: str, value: float):
        self.m.mav.param_set_send(self.m.target_system, self.m.target_component,
                                  name.encode(), float(value),
                                  self.mavutil.mavlink.MAV_PARAM_TYPE_REAL32)

    # ------------------------------------------------------------------ I/O loop
    def heartbeat(self, force=False):
        now = time.time()
        if force or now - self._last_hb > 1.0:
            mm = self.mavutil.mavlink
            self.m.mav.heartbeat_send(mm.MAV_TYPE_GCS, mm.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            self._last_hb = now

    def poll(self):
        """Drain incoming messages (non-blocking) and cache the latest ones."""
        while True:
            msg = self.m.recv_match(blocking=False)
            if msg is None:
                return
            t = msg.get_type()
            if t == "ATTITUDE":
                self.att = msg
                self.att_time = time.time()
            elif t == "VFR_HUD":
                self.depth = -msg.alt              # ArduSub reports depth as negative alt
            elif (t == "HEARTBEAT" and msg.get_srcSystem() == self.m.target_system
                  and msg.get_srcComponent() == self.m.target_component):
                self.armed = bool(msg.base_mode & self.mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                self.mode = self.m.flightmode
            elif t == "SERVO_OUTPUT_RAW":
                self.servo_out = msg
            elif t == "STATUSTEXT":
                now = time.time()
                last = self.status_log[-1] if self.status_log else (0, None)
                if not (msg.text == last[1] and now - self._last_print < 3.0):
                    print(f"[ArduSub] {msg.text}")      # don't repeat identical lines
                    self._last_print = now
                self.status_log.append((now, msg.text))
                del self.status_log[:-200]

    def wait_attitude(self, timeout=0.1):
        t0 = time.time()
        last = self.att_time
        while time.time() - t0 < timeout:
            self.poll()
            if self.att_time != last:
                return True
            time.sleep(0.001)
        return False

    # ------------------------------------------------------------------ control
    def send_axes(self, u):
        """u = [roll, pitch, yaw, throttle, forward, lateral] normalised -1..1."""
        roll, pitch, yaw, thr, fwd, lat = np.clip(np.asarray(u, float), -1, 1)
        pwm = lambda x: int(round(self.RC_NEUTRAL + self.RC_SPAN * x))
        ch = [65535] * 18                          # 65535 = "leave this channel alone"
        ch[0:6] = [pwm(pitch), pwm(roll), pwm(thr), pwm(yaw), pwm(fwd), pwm(lat)]
        self.m.mav.rc_channels_override_send(self.m.target_system,
                                             self.m.target_component, *ch)

    def neutral(self):
        self.send_axes(np.zeros(6))

    def release_overrides(self):
        ch = [0] * 8 + [65535] * 10               # 0 on ch1-8 = release back to ArduSub
        self.m.mav.rc_channels_override_send(self.m.target_system,
                                             self.m.target_component, *ch)

    def set_servo(self, channel: int, pwm: int):
        """Navigator output `channel` must have SERVOn_FUNCTION = 0 (disabled) for this."""
        self._cmd(self.mavutil.mavlink.MAV_CMD_DO_SET_SERVO, channel, pwm)

    def motor_test(self, motor: int, pwm: int, seconds: float = 1.0, order=None):
        """
        One MAV_CMD_DO_MOTOR_TEST command (vehicle must be armed). ArduSub ends the test
        if these stop arriving, so callers must REPEAT it (see tools/bringup.py streamer).
        order = MOTOR_TEST_ORDER value sent in param6 (ArduSub rejects some values).
        """
        mm = self.mavutil.mavlink
        if order is None:
            order = getattr(mm, "MOTOR_TEST_ORDER_BOARD", 2)
        self._cmd(mm.MAV_CMD_DO_MOTOR_TEST, motor, mm.MOTOR_TEST_THROTTLE_PWM, pwm,
                  seconds, 0, order)

    def servo_pwms(self):
        """Latest SERVO_OUTPUT_RAW outputs 1-8 (or None)."""
        so = self.servo_out
        if so is None:
            return None
        return [getattr(so, f"servo{i}_raw") for i in range(1, 9)]
