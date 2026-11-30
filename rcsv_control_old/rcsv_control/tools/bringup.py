#!/usr/bin/env python3
"""
First-power-on helper.  ALWAYS: props clear of hands/cables, vehicle on a stand or in water,
tether strain-relieved, someone on the power kill switch.

  python tools/bringup.py params          # push params/rcsv_ardusub.params via MAVLink
  python tools/bringup.py motors          # spin T1..T8 one at a time, low PWM
  python tools/bringup.py axes            # command each DOF; compare with report Table 2-1
"""
import argparse
import os
import sys
import time
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from vehicle_config import VEHICLE                                           # noqa: E402
from rcsv.allocation import (build_B, thruster_geometry, corner_names, report_row_label,  # noqa
                             ARDUSUB_AXES, ardusub_factor_table)
from rcsv.ardusub_link import ArduSubLink                                    # noqa: E402

ROOT = os.path.join(os.path.dirname(__file__), "..")


def describe(vec):
    names = [("forward", "aft"), ("port", "starboard"), ("up", "down")]
    return ", ".join(f"{(p if v > 0 else n)}" for v, (p, n) in zip(vec, names) if abs(v) > 0.2)


def push_params(link):
    path = os.path.join(ROOT, "params", "rcsv_ardusub.params")
    for line in open(path):
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        name, val = line.split(",")[:2]
        link.set_param(name.strip(), float(val))
        print(f"  set {name} = {val}")
        time.sleep(0.05)
    print("done - REBOOT the autopilot (BlueOS > Autopilot Firmware > Restart) for FRAME_CONFIG")


class MotorStreamer:
    """
    ArduSub's motor test only stays active while DO_MOTOR_TEST keeps arriving, so a
    background thread repeats the current (motor, pwm) 10x per second - including
    while the operator is answering questions (then at 1500 us = stopped).
    """

    def __init__(self, link):
        import threading
        self.link = link
        self.motor, self.pwm, self.order = 1, 1500, None
        self.run = True
        self.t = threading.Thread(target=self._loop, daemon=True)
        self.t.start()

    def _loop(self):
        while self.run:
            try:
                self.link.motor_test(self.motor, self.pwm, 1.0, self.order)
            except Exception:                                   # noqa: BLE001
                pass
            time.sleep(0.1)

    def set(self, motor, pwm):
        self.motor, self.pwm = motor, pwm

    def stop(self):
        self.pwm = 1500
        time.sleep(0.3)
        self.run = False


def _recent(link, text, since):
    return any(text in m and t >= since for t, m in link.status_log)


def _driven_output(link, secs):
    """Spin for `secs`, return the Navigator output (1-8) that moved furthest from 1500."""
    best, t0 = (0, None), time.time()
    while time.time() - t0 < secs:
        link.poll()
        pw = link.servo_pwms()
        if pw:
            dev = [abs(p - 1500) for p in pw]
            k = max(range(8), key=lambda j: dev[j])
            if dev[k] > 25 and dev[k] > best[0]:
                best = (dev[k], k + 1)
        time.sleep(0.05)
    return best[1]


def _wait(link, secs, why):
    if secs >= 2:
        print(f"   waiting {secs:.0f} s ({why}) ...")
    t0 = time.time()
    while time.time() - t0 < secs:
        link.poll()
        time.sleep(0.1)


def motor_test(link, pwm, secs):
    _, u = thruster_geometry(VEHICLE.layout)
    names = corner_names(VEHICLE.layout)
    print(f"vehicle front = report '{VEHICLE.layout.front}' direction")
    link.set_mode("MANUAL")
    props = input("Are the PROPS ON? [y/n] ").strip().lower() == "y"
    input("Vehicle will ARM. Clear the props/motors, then press Enter ...")
    _wait(link, 11, "ArduSub needs 10 s between motor-test sessions")
    if not link.arm_and_wait():
        print("\n!! ArduSub would not arm. Look at the [ArduSub] messages above (PreArm: ...)")
        print("   and send them to Claude. Nothing was tested.")
        return
    print("armed.")
    mm = link.mavutil.mavlink
    orders = [getattr(mm, "MOTOR_TEST_ORDER_BOARD", 2), getattr(mm, "MOTOR_TEST_ORDER_SEQUENCE", 1),
              getattr(mm, "MOTOR_TEST_ORDER_DEFAULT", 0)]
    st = MotorStreamer(link)
    st.order = orders[0]
    offset = 0          # corrects for ArduSub numbering motors differently than we assume
    problems = []
    i = 0
    tries = 0
    try:
        while i < 8:
            k = i + 1
            if not link.armed:
                print("   (sub disarmed itself - waiting out the cooldown and re-arming)")
                _wait(link, 11, "motor-test cooldown")
                if not link.arm_and_wait():
                    print("!! could not re-arm - stopping. See [ArduSub] messages above.")
                    return
            print(f"\nT{k} ({names[i]}) at {pwm} us for {secs}s")
            if props:
                print(f"   expected: prop pushes VEHICLE toward {describe(u[i])}")
                print(f"             (water jet leaves toward {describe(-u[i])})")
            t_start = time.time()
            st.set(k + offset, pwm)
            out = _driven_output(link, secs)
            st.set(k + offset, 1500)
            _wait(link, 0.5, "motor stopping")
            if _recent(link, f"bad test type {st.order:.2f}", t_start):
                nxt = orders.index(st.order) + 1
                if nxt >= len(orders):
                    print("\n!! ArduSub rejected every motor-test type this tool knows. Use BlueOS")
                    print("   Vehicle Setup > PWM OUTPUTS to test motors, and send Claude this output.")
                    return
                st.order = orders[nxt]
                print(f"   ArduSub rejected that test type - retrying with test order {st.order}")
                _wait(link, 0.5, "letting old commands clear")
                continue
            if out is not None and out != k and tries < 2:
                offset += k - out
                tries += 1
                print(f"   ArduSub drove output {out}, not {k} - correcting numbering and retrying")
                print("   (if a different thruster just twitched, that was this check - it's fine)")
                continue
            tries = 0
            if out is None:
                print("   (no output change seen in telemetry)")
            else:
                print(f"   ArduSub drove Navigator output {out}")
            spun = input(f"   did THRUSTER T{k} (and only it) spin? [y/n] ").strip().lower()
            if spun != "y":
                problems.append(f"T{k}: wrong thruster or none spun on output {out or k} - check "
                                f"T{k}'s ESC signal plug is on Navigator output {k} and its ESC is powered")
            elif props:
                ok = input("   did it push the expected way? [y/n] ").strip().lower()
                if ok != "y":
                    problems.append(f"T{k}: backwards - set MOT_{k}_DIRECTION = -1")
            i += 1
    finally:
        st.stop()
        link.disarm()
    print("\n=== summary ===")
    print("\n".join(problems) if problems else
          ("all 8 thrusters spin and push correctly" if props else
           "all 8 thrusters spin on the right output - now repeat with props ON"))


def axes_test(link, level, secs):
    B = build_B(VEHICLE.layout)
    F = ardusub_factor_table(B)
    labels = ["+roll (stbd side down)", "+pitch (nose up)", "+yaw (nose right)",
              "+heave (up)", "+surge (forward)", "+sway (starboard)"]
    link.set_mode("MANUAL")
    input("Vehicle will ARM in MANUAL and run each axis. Press Enter ...")
    if not link.arm_and_wait():
        print("!! ArduSub would not arm - see the [ArduSub] messages above.")
        return
    for j in range(6):
        u = np.zeros(6); u[j] = level
        pat = " ".join("F" if x > 0 else "R" for x in F[:, j])
        row = report_row_label(F[:, j])
        print(f"\n{labels[j]}: expected thrusters 1-8 = {pat}  (report Table 2-1 row {row})")
        t0 = time.time()
        while time.time() - t0 < secs:
            link.heartbeat(); link.send_axes(u); link.poll(); time.sleep(0.02)
        link.neutral()
        if link.servo_out is not None:
            pw = [getattr(link.servo_out, f"servo{k}_raw") for k in range(1, 9)]
            seen = " ".join("F" if p > 1500 else ("R" if p < 1500 else "0") for p in pw)
            print(f"   autopilot outputs:          {seen}   {pw}")
        time.sleep(1.0)
    link.release_overrides()
    link.disarm()


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("what", choices=["params", "motors", "axes"])
    ap.add_argument("--connect", default=VEHICLE.link.connection)
    ap.add_argument("--pwm", type=int, default=1600)
    ap.add_argument("--level", type=float, default=0.15)
    ap.add_argument("--secs", type=float, default=1.5)
    a = ap.parse_args()
    link = ArduSubLink(a.connect, VEHICLE.link.source_system).connect()
    try:
        {"params": lambda: push_params(link),
         "motors": lambda: motor_test(link, a.pwm, a.secs),
         "axes": lambda: axes_test(link, a.level, a.secs)}[a.what]()
    finally:
        try:
            link.neutral(); link.disarm(); link.release_overrides()
        except Exception:
            pass
