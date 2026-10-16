#!/usr/bin/env python3
"""
topside.py - runs on the surface computer.

  * Reads a gamepad (pygame) and sends MAVLink MANUAL_CONTROL to ArduSub
  * Controls 3 arm servos + 2 lights via MAV_CMD_DO_SET_SERVO
  * Receives H.264 video straight from standalone IP cameras (RTSP) and draws a HUD over it
  * Receives MAVLink telemetry + onboard sensor JSON (UDP 9000)

pip install pymavlink pygame numpy opencv-python
(RTSP is read through OpenCV's built-in FFmpeg backend - no GStreamer needed.)
"""
import collections
import json
import os
import socket
import threading
import time

# Low-latency RTSP via OpenCV's FFmpeg backend. Must be set BEFORE importing cv2.
# Use "udp" for lowest latency; switch to "tcp" if the picture smears or tears.
os.environ.setdefault(
    "OPENCV_FFMPEG_CAPTURE_OPTIONS",
    "rtsp_transport;udp|fflags;nobuffer|flags;low_delay|max_delay;500000",
)

import cv2
import numpy as np
import pygame
from pymavlink import mavutil

import hud

# ---------------- CONFIG ----------------
MAVLINK_URL = "udpin:0.0.0.0:14550"
SENSOR_UDP_PORT = 9000
# Cameras connect straight to the tether (NOT through the Pi). Put your own stream
# addresses here. Find them in the camera's manual / web page, or with ONVIF Device
# Manager, or by trying the URL in VLC. Examples of the general shape:
#   "rtsp://192.168.2.64:554/stream1"
#   "rtsp://admin:password@192.168.2.65:554/Streaming/Channels/101"
CAMERAS = [
    {"name": "FRONT", "url": "rtsp://192.168.2.64:554/stream1"},
    {"name": "ARM",   "url": "rtsp://192.168.2.65:554/stream1"},
]

# Gamepad mapping (SDL/Xbox-style on Linux; CHECK YOUR OWN with a test script)
AX_LAT, AX_FWD, AX_YAW, AX_VERT = 0, 1, 3, 4
BTN_ARM, BTN_DISARM = 7, 6            # Start / Back
BTN_MODE_MANUAL, BTN_MODE_STAB, BTN_MODE_DEPTH = 2, 3, 1   # X, Y, B
BTN_J1_UP, BTN_J1_DN = 5, 4           # RB / LB -> arm joint 1
BTN_J2_UP, BTN_J2_DN = 0, 1           # (A / B) -> joint 2   (change to taste)
BTN_J3_UP, BTN_J3_DN = 9, 8           # R3 / L3 -> joint 3
DEADZONE = 0.08
GAIN = 0.6                            # global thrust scale (0..1) for safety

# Servo outputs on the Navigator (AUX channels; SERVOn_FUNCTION must be 0)
ARM_SERVOS = [9, 10, 11]
LIGHT_SERVOS = [12, 13]
PWM_MIN, PWM_MAX, PWM_MID = 1100, 1900, 1500
ARM_STEP = 400                        # us per second while button held
LIGHT_STEP = 100                      # us per hat press
# ----------------------------------------

lock = threading.Lock()
tel = {                      # latest telemetry
    "armed": False, "mode": "?", "depth": None, "heading": None,
    "roll": None, "pitch": None, "volts": None, "amps": None,
    "enc_baro_temp": None, "water_temp": None,
    "sonar_fwd": None, "sonar_down": None, "enc_temps": [None, None],
    "overtemp": False, "last_hb": 0.0, "last_sensor": 0.0,
    "log": [],
}
frame_holder = {"frame": None}


# ------------ MAVLink ------------
master = mavutil.mavlink_connection(MAVLINK_URL)
print("Waiting for heartbeat...")
master.wait_heartbeat()
print("Connected to system", master.target_system)


def mavlink_thread():
    while True:
        m = master.recv_match(blocking=True, timeout=1)
        if m is None:
            continue
        t = m.get_type()
        with lock:
            if t == "HEARTBEAT" and m.get_srcComponent() == 1:
                tel["armed"] = bool(m.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                tel["mode"] = mavutil.mode_string_v10(m)
                tel["last_hb"] = time.time()
            elif t == "VFR_HUD":
                tel["depth"] = -m.alt            # ArduSub reports depth as negative alt
                tel["heading"] = m.heading
            elif t == "ATTITUDE":
                tel["roll"] = np.degrees(m.roll)
                tel["pitch"] = np.degrees(m.pitch)
            elif t == "SYS_STATUS":
                tel["volts"] = m.voltage_battery / 1000.0
                tel["amps"] = m.current_battery / 100.0
            elif t == "SCALED_PRESSURE":         # Navigator on-board baro (inside enclosure)
                tel["enc_baro_temp"] = m.temperature / 100.0
            elif t == "SCALED_PRESSURE2":        # external Bar30 (water)
                tel["water_temp"] = m.temperature / 100.0
            elif t == "STATUSTEXT":
                tel["log"].append(m.text)
                tel["log"] = tel["log"][-5:]


def sensor_thread():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("0.0.0.0", SENSOR_UDP_PORT))
    while True:
        data, _ = s.recvfrom(4096)
        try:
            d = json.loads(data)
        except ValueError:
            continue
        with lock:
            for k in ("sonar_fwd", "sonar_down", "enc_temps", "overtemp"):
                tel[k] = d.get(k)
            tel["last_sensor"] = time.time()


cam_state = {"index": 0, "connected": False}


def video_thread():
    """Reads the selected camera. Reconnects automatically if the stream drops or
    you switch cameras (keys 1-9)."""
    while True:
        idx = cam_state["index"]
        url = CAMERAS[idx]["url"]
        cam_state["connected"] = False
        frame_holder["frame"] = None
        cap = cv2.VideoCapture(url, cv2.CAP_FFMPEG)
        if not cap.isOpened():
            print(f"[video] could not open {CAMERAS[idx]['name']} ({url}); retrying...")
            time.sleep(2)
            continue
        print(f"[video] connected to {CAMERAS[idx]['name']}")
        fails = 0
        while cam_state["index"] == idx:
            ok, f = cap.read()
            if ok:
                fails = 0
                cam_state["connected"] = True
                frame_holder["frame"] = f
            else:
                fails += 1
                cam_state["connected"] = False
                if fails > 30:          # stream died -> reopen
                    break
                time.sleep(0.02)
        cap.release()


# ------------ Commands ------------
def arm(state: bool):
    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1 if state else 0, 0, 0, 0, 0, 0, 0)


def set_mode(name):
    mapping = master.mode_mapping()
    if name in mapping:
        master.set_mode(mapping[name])


def set_servo(n, pwm):
    pwm = int(max(PWM_MIN, min(PWM_MAX, pwm)))
    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_DO_SET_SERVO, 0, n, pwm, 0, 0, 0, 0, 0)


def send_manual(fwd, lat, vert, yaw, roll=0.0, pitch=0.0):
    """x/y/r/s/t: -1000..1000 ; z: 0..1000 (500 = neutral)."""
    def sc(v): return int(max(-1.0, min(1.0, v)) * 1000 * GAIN)
    try:
        master.mav.manual_control_send(
            master.target_system, sc(fwd), sc(lat), int(500 + 500 * GAIN * max(-1, min(1, vert))),
            sc(yaw), 0, 0, 0b11, sc(pitch), sc(roll))     # s=pitch, t=roll (ArduSub >= 4.1)
    except TypeError:                                     # older pymavlink signature
        master.mav.manual_control_send(
            master.target_system, sc(fwd), sc(lat), int(500 + 500 * GAIN * max(-1, min(1, vert))),
            sc(yaw), 0)


def dz(v):
    return 0.0 if abs(v) < DEADZONE else v


# ------------ Main ------------
def main():
    for fn in (mavlink_thread, sensor_thread, video_thread):
        threading.Thread(target=fn, daemon=True).start()

    pygame.init()
    pygame.joystick.init()
    if pygame.joystick.get_count() == 0:
        raise SystemExit("No controller found")
    js = pygame.joystick.Joystick(0)
    js.init()
    print("Controller:", js.get_name())

    arm_pwm = [PWM_MID] * len(ARM_SERVOS)
    light_pwm = [PWM_MIN] * len(LIGHT_SERVOS)
    for n, p in zip(ARM_SERVOS + LIGHT_SERVOS, arm_pwm + light_pwm):
        set_servo(n, p)

    last_send = last_servo = last_t = time.time()
    black = np.zeros((480, 854, 3), np.uint8)
    prev_hat = (0, 0)
    depth_hist = collections.deque(maxlen=120)   # ~60 s at 2 Hz
    last_hist = 0.0
    writer = None
    writer_size = (854, 480)
    os.makedirs('captures', exist_ok=True)

    while True:
        pygame.event.pump()
        now = time.time()
        dt, last_t = now - last_t, now

        # buttons (edge-triggered)
        for e in pygame.event.get(pygame.JOYBUTTONDOWN):
            if e.button == BTN_ARM: arm(True)
            elif e.button == BTN_DISARM: arm(False)
            elif e.button == BTN_MODE_MANUAL: set_mode("MANUAL")
            elif e.button == BTN_MODE_STAB: set_mode("STABILIZE")
            elif e.button == BTN_MODE_DEPTH: set_mode("ALT_HOLD")

        # thrust @ 20 Hz
        if now - last_send >= 0.05:
            send_manual(-dz(js.get_axis(AX_FWD)), dz(js.get_axis(AX_LAT)),
                        -dz(js.get_axis(AX_VERT)), dz(js.get_axis(AX_YAW)))
            last_send = now

        # arm joints (hold buttons)
        for i, (up, dn) in enumerate([(BTN_J1_UP, BTN_J1_DN), (BTN_J2_UP, BTN_J2_DN), (BTN_J3_UP, BTN_J3_DN)]):
            d = js.get_button(up) - js.get_button(dn)
            if d:
                arm_pwm[i] = max(PWM_MIN, min(PWM_MAX, arm_pwm[i] + d * ARM_STEP * dt))

        # lights on D-pad up/down (both lights together)
        hat = js.get_hat(0) if js.get_numhats() else (0, 0)
        if hat != prev_hat and hat[1] != 0:
            light_pwm = [max(PWM_MIN, min(PWM_MAX, p + hat[1] * LIGHT_STEP)) for p in light_pwm]
        prev_hat = hat

        # servo update @ 10 Hz
        if now - last_servo >= 0.1:
            for n, p in zip(ARM_SERVOS + LIGHT_SERVOS, arm_pwm + light_pwm):
                set_servo(n, p)
            last_servo = now

        if now - last_hist >= 0.5:
            with lock:
                depth_hist.append(tel["depth"])
            last_hist = now

        frame = frame_holder["frame"]
        img = frame.copy() if frame is not None else black.copy()
        raw = img.copy()                                  # clean copy for snapshots/recording
        with lock:
            snap = dict(tel)
        hud.draw_hud(img, snap, arm_pwm, light_pwm, list(depth_hist), writer is not None)
        cam = CAMERAS[cam_state["index"]]["name"]
        ih, iw = img.shape[:2]
        if frame is None:
            cv2.putText(img, f"NO VIDEO - {cam}", (iw // 2 - 130, ih // 2 + 190),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (60, 60, 255), 2, cv2.LINE_AA)
        cv2.putText(img, f"CAM {cam_state['index'] + 1}: {cam}", (14, 62),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2, cv2.LINE_AA)
        if writer is not None:
            if (raw.shape[1], raw.shape[0]) != writer_size:
                raw = cv2.resize(raw, writer_size)        # cameras can differ in resolution
            writer.write(raw)                             # records video WITHOUT the HUD
        cv2.imshow("ROV", img)

        key = cv2.waitKey(1) & 0xFF
        if key == 27:                                     # ESC quits (disarms first)
            break
        elif key == ord("s"):                             # snapshot
            cv2.imwrite(time.strftime("captures/snap_%Y%m%d_%H%M%S.png"), raw)
        elif key == ord("h"):                             # also save HUD version
            cv2.imwrite(time.strftime("captures/hud_%Y%m%d_%H%M%S.png"), img)
        elif ord("1") <= key <= ord("9") and key - ord("1") < len(CAMERAS):
            cam_state["index"] = key - ord("1")           # switch camera
        elif key == ord("r"):                             # toggle recording
            if writer is None:
                fh, fw = raw.shape[:2]
                writer_size = (fw, fh)
                writer = cv2.VideoWriter(time.strftime("captures/rov_%Y%m%d_%H%M%S.mp4"),
                                         cv2.VideoWriter_fourcc(*"mp4v"), 30, writer_size)
            else:
                writer.release()
                writer = None

    if writer is not None:
        writer.release()
    send_manual(0, 0, 0, 0)
    arm(False)


if __name__ == "__main__":
    main()
