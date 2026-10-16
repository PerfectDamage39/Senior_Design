#!/usr/bin/env python3
"""
rov_onboard.py - runs on the Raspberry Pi 4 (inside BlueOS container or on the host).

Reads sensors that ArduSub does NOT handle and streams them to the topside
computer as JSON over UDP:
  - 2x Ping sonar (distance)         via brping   (pip install bluerobotics-ping)
  - 2x DS18B20 enclosure temperature via Linux 1-wire (dtoverlay=w1-gpio)

Everything else (IMU, depth/barometer, leak, battery, thrusters) is handled by
ArduSub and reaches the topside computer over MAVLink.
"""
import glob
import json
import socket
import time

from brping import Ping1D

# ---------------- CONFIG ----------------
TOPSIDE_ADDR = ("192.168.2.1", 9000)     # topside computer (BlueOS default subnet)
RATE_HZ = 5
OVERTEMP_C = 50.0                        # warn if enclosure gets hotter than this

# Use stable names (udev rules or /dev/serial/by-id/...) so ports never swap.
SONAR_PORTS = {
    "sonar_fwd":  "/dev/ttyUSB0",
    "sonar_down": "/dev/ttyUSB1",
}
SONAR_BAUD = 115200
# ----------------------------------------


def open_sonars():
    sonars = {}
    for name, port in SONAR_PORTS.items():
        try:
            p = Ping1D()
            p.connect_serial(port, SONAR_BAUD)
            if p.initialize() is False:
                raise RuntimeError("no response")
            sonars[name] = p
            print(f"[sonar] {name} OK on {port}")
        except Exception as e:
            print(f"[sonar] {name} FAILED on {port}: {e}")
    return sonars


def read_sonar(p):
    try:
        d = p.get_distance()               # dict or None on timeout
        if d:
            return {"mm": d["distance"], "conf": d["confidence"]}
    except Exception:
        pass
    return None


def ds18b20_paths():
    return sorted(glob.glob("/sys/bus/w1/devices/28-*"))


def read_ds18b20(path):
    try:
        with open(path + "/w1_slave") as f:
            l1, l2 = f.read().splitlines()[:2]
        if l1.strip().endswith("YES"):
            return int(l2.split("t=")[1]) / 1000.0
    except Exception:
        pass
    return None


def main():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sonars = open_sonars()
    temp_paths = ds18b20_paths()
    print(f"[temp] found {len(temp_paths)} DS18B20 sensor(s)")

    period = 1.0 / RATE_HZ
    while True:
        t0 = time.time()
        msg = {"t": t0}

        for name, p in sonars.items():
            msg[name] = read_sonar(p)

        temps = [read_ds18b20(p) for p in temp_paths[:2]]
        msg["enc_temps"] = temps
        valid = [t for t in temps if t is not None]
        msg["overtemp"] = bool(valid) and max(valid) > OVERTEMP_C

        try:
            sock.sendto(json.dumps(msg).encode(), TOPSIDE_ADDR)
        except OSError:
            pass  # tether down; keep trying

        time.sleep(max(0, period - (time.time() - t0)))


if __name__ == "__main__":
    main()
