#!/usr/bin/env python3
"""
First-power-on helper.  ALWAYS: props clear of hands/cables, vehicle on a stand or in water,
tether strain-relieved, someone on the power kill switch.

  python tools/bringup.py params          # push params/rcsv_ardusub.params via MAVLink
  python tools/bringup.py motors          # spin T1..T8 one at a time, low PWM
  python tools/bringup.py axes            # command each DOF; compare with report Table 2-1
"""
# The text above describes the tool; Python ignores it when running.

# ======================================================================== libraries
import argparse     # Reads which test to run (params / motors / axes) and options like --pwm
import os           # File paths
import sys          # Lets us add the project folder to Python's search path
import time         # Clock and pausing
import numpy as np  # Math

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))  # Look for modules in the project folder (one level up)
from vehicle_config import VEHICLE                                           # noqa: E402  (the sub's settings)
from rcsv.allocation import thruster_geometry                                # noqa: E402  (thruster positions and directions)
from rcsv.frame_math import (build_B, corner_names, report_row_label,        # noqa: E402  (the frame math...
                             ARDUSUB_AXES, ardusub_factor_table)             #              ...used by the axis test)
from rcsv.ardusub_link import ArduSubLink                                    # noqa: E402  (talks to ArduSub)

ROOT = os.path.join(os.path.dirname(__file__), "..")  # The project folder


def describe(vec):  # Turns a direction into words, like "forward, down"
    names = [("forward", "aft"), ("port", "starboard"), ("up", "down")]  # Words for + and - in x, y and z
    return ", ".join(f"{(p if v > 0 else n)}" for v, (p, n) in zip(vec, names) if abs(v) > 0.2)  # The word for each clear part of the direction


def push_params(link):  # Sends every setting in params/rcsv_ardusub.params to ArduSub
    path = os.path.join(ROOT, "params", "rcsv_ardusub.params")  # Where the settings file is
    for line in open(path):  # For each line of the file:
        line = line.strip()  # Remove spaces and the line break
        if not line or line.startswith("#"):  # Skip blank lines and comments
            continue  # Skip it
        name, val = line.split(",")[:2]  # Split "NAME,VALUE" into its two parts
        link.set_param(name.strip(), float(val))  # Send that setting to ArduSub
        print(f"  set {name} = {val}")  # Report it
        time.sleep(0.05)  # A short pause so ArduSub keeps up
    print("done - REBOOT the autopilot (BlueOS > Autopilot Firmware > Restart) for FRAME_CONFIG")  # Some settings need a restart


class MotorStreamer:  # Keeps repeating the motor-test command in the background
    """
    ArduSub's motor test only stays active while DO_MOTOR_TEST keeps arriving, so a
    background thread repeats the current (motor, pwm) 10x per second - including
    while the operator is answering questions (then at 1500 us = stopped).
    """

    def __init__(self, link):  # Runs once: starts the background repeater
        import threading  # Lets it run in the background
        self.link = link  # The ArduSub connection
        self.motor, self.pwm, self.order = 1, 1500, None  # Which motor, what signal (1500 = stopped), and the numbering order
        self.run = True  # Keep going until stop()
        self.t = threading.Thread(target=self._loop, daemon=True)  # Make the background thread
        self.t.start()  # Start it

    def _loop(self):  # The background thread: sends the current motor test 10 times a second
        while self.run:  # Until stop() is called:
            try:  # Try sending...
                self.link.motor_test(self.motor, self.pwm, 1.0, self.order)  # ...the motor test command
            except Exception:                                   # noqa: BLE001  (if sending fails...)
                pass  # ...try again next time
            time.sleep(0.1)  # Wait a tenth of a second

    def set(self, motor, pwm):  # Changes which motor is spinning and how fast
        self.motor, self.pwm = motor, pwm  # The repeater picks this up on its next send

    def stop(self):  # Stops the motor, then the repeater
        self.pwm = 1500  # Stop the motor first
        time.sleep(0.3)  # Give that time to be sent
        self.run = False  # Then stop repeating


def _recent(link, text, since):  # True if ArduSub has printed a message containing text since a given time
    return any(text in m and t >= since for t, m in link.status_log)  # Check its recent messages


def _driven_output(link, secs):  # Watches the outputs for secs; gives back the Navigator output (1-8) that moved most
    """Spin for `secs`, return the Navigator output (1-8) that moved furthest from 1500."""
    best, t0 = (0, None), time.time()  # The biggest movement seen so far (and which output), and the timer
    while time.time() - t0 < secs:  # For secs seconds:
        link.poll()  # Read new messages
        pw = link.servo_pwms()  # The current signal on outputs 1-8
        if pw:  # If there are any:
            dev = [abs(p - 1500) for p in pw]  # How far each is from "stopped"
            k = max(range(8), key=lambda j: dev[j])  # The output furthest from stopped
            if dev[k] > 25 and dev[k] > best[0]:  # If it moved clearly, and more than anything before...
                best = (dev[k], k + 1)  # ...remember it
        time.sleep(0.05)  # Wait a moment
    return best[1]  # The output that moved most (None if nothing moved)


def _wait(link, secs, why):  # Waits secs seconds while still reading ArduSub's messages
    if secs >= 2:  # For longer waits...
        print(f"   waiting {secs:.0f} s ({why}) ...")  # ...say why
    t0 = time.time()  # Start the timer
    while time.time() - t0 < secs:  # Until the time is up:
        link.poll()  # Read new messages
        time.sleep(0.1)  # Wait a moment


def motor_test(link, pwm, secs):  # Spins T1-T8 one at a time and asks you what happened
    _, u = thruster_geometry(VEHICLE.layout)  # Which way each thruster should push
    names = corner_names(VEHICLE.layout)  # Each thruster's corner name
    print(f"vehicle front = report '{VEHICLE.layout.front}' direction")  # Which side is the front
    link.set_mode("MANUAL")  # MANUAL: no stabilising during the test
    props = input("Are the PROPS ON? [y/n] ").strip().lower() == "y"  # Ask whether the propellers are fitted
    input("Vehicle will ARM. Clear the props/motors, then press Enter ...")  # Safety check before arming
    _wait(link, 11, "ArduSub needs 10 s between motor-test sessions")  # ArduSub needs a pause between tests
    if not link.arm_and_wait():  # If ArduSub won't arm...
        print("\n!! ArduSub would not arm. Look at the [ArduSub] messages above (PreArm: ...)")  # ...say where to look
        print("   and send them to Claude. Nothing was tested.")  # (next line of the message)
        return  # ...and stop
    print("armed.")  # Armed
    mm = link.mavutil.mavlink  # Shorter name
    orders = [getattr(mm, "MOTOR_TEST_ORDER_BOARD", 2), getattr(mm, "MOTOR_TEST_ORDER_SEQUENCE", 1),  # Motor numbering orders to try,
              getattr(mm, "MOTOR_TEST_ORDER_DEFAULT", 0)]                                           # in case ArduSub rejects one
    st = MotorStreamer(link)  # Start the background repeater
    st.order = orders[0]  # Start with "board" order
    offset = 0          # corrects for ArduSub numbering motors differently than we assume
    problems = []  # Anything that went wrong, for the summary
    i = 0  # Which thruster we're on (0 = T1)
    tries = 0  # Numbering corrections tried for this thruster
    try:  # Try the test...
        while i < 8:  # For each of the 8 thrusters:
            k = i + 1  # Its number (1-8)
            if not link.armed:  # If ArduSub disarmed itself...
                print("   (sub disarmed itself - waiting out the cooldown and re-arming)")  # ...say so
                _wait(link, 11, "motor-test cooldown")  # ...wait out the pause
                if not link.arm_and_wait():  # ...and re-arm; if that fails...
                    print("!! could not re-arm - stopping. See [ArduSub] messages above.")  # ...say so
                    return  # ...and stop
            print(f"\nT{k} ({names[i]}) at {pwm} us for {secs}s")  # Which thruster is about to spin
            if props:  # With propellers on, say what to expect:
                print(f"   expected: prop pushes VEHICLE toward {describe(u[i])}")  # Which way it should push the sub
                print(f"             (water jet leaves toward {describe(-u[i])})")  # Which way the water should go
            t_start = time.time()  # When this thruster's test started
            st.set(k + offset, pwm)  # Spin it
            out = _driven_output(link, secs)  # Watch which output actually moved
            st.set(k + offset, 1500)  # Stop it
            _wait(link, 0.5, "motor stopping")  # Give it time to stop
            if _recent(link, f"bad test type {st.order:.2f}", t_start):  # If ArduSub rejected this numbering order...
                nxt = orders.index(st.order) + 1  # ...try the next one
                if nxt >= len(orders):  # If none are left...
                    print("\n!! ArduSub rejected every motor-test type this tool knows. Use BlueOS")  # ...say what to do instead
                    print("   Vehicle Setup > PWM OUTPUTS to test motors, and send Claude this output.")  # (next line of the message)
                    return  # ...and stop
                st.order = orders[nxt]  # Switch to the next order
                print(f"   ArduSub rejected that test type - retrying with test order {st.order}")  # Report it
                _wait(link, 0.5, "letting old commands clear")  # Let old commands clear
                continue  # Try this thruster again
            if out is not None and out != k and tries < 2:  # If a different output moved than expected...
                offset += k - out  # ...correct the numbering
                tries += 1  # ...count the attempt
                print(f"   ArduSub drove output {out}, not {k} - correcting numbering and retrying")  # ...explain
                print("   (if a different thruster just twitched, that was this check - it's fine)")  # (next line of the message)
                continue  # ...and try again
            tries = 0  # Reset for the next thruster
            if out is None:  # If nothing moved in the data...
                print("   (no output change seen in telemetry)")  # ...say so
            else:  # Otherwise...
                print(f"   ArduSub drove Navigator output {out}")  # ...say which output moved
            spun = input(f"   did THRUSTER T{k} (and only it) spin? [y/n] ").strip().lower()  # Ask what you saw
            if spun != "y":  # If the wrong thruster (or none) spun...
                problems.append(f"T{k}: wrong thruster or none spun on output {out or k} - check "  # ...note what to check
                                f"T{k}'s ESC signal plug is on Navigator output {k} and its ESC is powered")  # (message continues)
            elif props:  # If it spun with propellers on...
                ok = input("   did it push the expected way? [y/n] ").strip().lower()  # ...ask about the direction
                if ok != "y":  # If it pushed backwards...
                    problems.append(f"T{k}: backwards - set MOT_{k}_DIRECTION = -1")  # ...note the fix
            i += 1  # Next thruster
    finally:  # Whatever happened...
        st.stop()  # ...stop the motor and the repeater
        link.disarm()  # ...and disarm
    print("\n=== summary ===")  # Heading
    print("\n".join(problems) if problems else  # List the problems, or...
          ("all 8 thrusters spin and push correctly" if props else  # ...all good with propellers, or...
           "all 8 thrusters spin on the right output - now repeat with props ON"))  # ...all good, now try with propellers


def axes_test(link, level, secs):  # Pushes each of the 6 axes in turn and shows which thrusters ArduSub used
    B = build_B(VEHICLE.layout)  # What each thruster does to the sub
    F = ardusub_factor_table(B)  # The mixing table (what to expect)
    labels = ["+roll (stbd side down)", "+pitch (nose up)", "+yaw (nose right)",  # Names of the 6 axes...
              "+heave (up)", "+surge (forward)", "+sway (starboard)"]            # ...in ArduSub's order
    link.set_mode("MANUAL")  # MANUAL: no stabilising during the test
    input("Vehicle will ARM in MANUAL and run each axis. Press Enter ...")  # Safety check before arming
    if not link.arm_and_wait():  # If ArduSub won't arm...
        print("!! ArduSub would not arm - see the [ArduSub] messages above.")  # ...say where to look
        return  # ...and stop
    for j in range(6):  # For each axis:
        u = np.zeros(6); u[j] = level  # A small push on just this axis (15% by default)
        pat = " ".join("F" if x > 0 else "R" for x in F[:, j])  # Which thrusters should run forward (F) or reverse (R)
        row = report_row_label(F[:, j])  # Which row of report Table 2-1 that is
        print(f"\n{labels[j]}: expected thrusters 1-8 = {pat}  (report Table 2-1 row {row})")  # What to expect
        t0 = time.time()  # Start the timer
        while time.time() - t0 < secs:  # For secs seconds:
            link.heartbeat(); link.send_axes(u); link.poll(); time.sleep(0.02)  # Keep sending the push, 50 times a second
        link.neutral()  # Stop pushing
        if link.servo_out is not None:  # If ArduSub reported its outputs:
            pw = [getattr(link.servo_out, f"servo{k}_raw") for k in range(1, 9)]  # The signal on each thruster
            seen = " ".join("F" if p > 1500 else ("R" if p < 1500 else "0") for p in pw)  # As F / R / 0
            print(f"   autopilot outputs:          {seen}   {pw}")  # Show what ArduSub actually did
        time.sleep(1.0)  # A pause before the next axis
    link.release_overrides()  # Give the sticks back to ArduSub
    link.disarm()  # Disarm


if __name__ == "__main__":  # Only when run directly ("python tools/bringup.py ...")
    ap = argparse.ArgumentParser()  # Set up the option reader
    ap.add_argument("what", choices=["params", "motors", "axes"])  # Which test to run
    ap.add_argument("--connect", default=VEHICLE.link.connection)  # Where ArduSub is
    ap.add_argument("--pwm", type=int, default=1600)  # Motor-test signal (1600 = gentle forward)
    ap.add_argument("--level", type=float, default=0.15)  # Axis-test push (15%)
    ap.add_argument("--secs", type=float, default=1.5)  # How long each spin/push lasts
    a = ap.parse_args()  # Read what was typed
    link = ArduSubLink(a.connect, VEHICLE.link.source_system).connect()  # Connect to ArduSub
    try:  # Try running the chosen test...
        {"params": lambda: push_params(link),  # params -> send the settings file
         "motors": lambda: motor_test(link, a.pwm, a.secs),  # motors -> spin T1-T8 one at a time
         "axes": lambda: axes_test(link, a.level, a.secs)}[a.what]()  # axes -> push each axis in turn
    finally:  # Whatever happened...
        try:  # ...try to leave the sub safe:
            link.neutral(); link.disarm(); link.release_overrides()  # stop, disarm, give the sticks back
        except Exception:  # If even that fails (e.g. no connection)...
            pass  # ...there's nothing more to do
