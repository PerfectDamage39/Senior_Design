#!/usr/bin/env python3
"""
RCSV pilot program.

  python run_pilot.py --sim                          # fly the simulator, no hardware
  python run_pilot.py --balance ardusub              # Mode A: ArduSub STABILIZE / ALT_HOLD
  python run_pilot.py --balance companion --depth    # Mode B: arm-aware auto-balance

Mode A  ArduSub does the auto-balance itself (IMU + attitude PID). This script sends
        pilot commands, drives the arm, and MONITORS the predicted arm/payload moment
        against thruster authority (warns before you tip over).
Mode B  ArduSub in MANUAL (mixer + IMU/EKF + failsafes only). This script closes the
        attitude/depth loops with the hand-calc statics feedforward (rcsv/stabilizer.py).
"""
import argparse
import copy
import time
import numpy as np

from vehicle_config import VEHICLE
from rcsv.arm_model import ArmStateTracker
from rcsv.stabilizer import ArmAwareStabilizer, Attitude
from rcsv.allocation import Allocator, ardusub_axes_to_flu_wrench

STALE_S = 0.3


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--balance", choices=["ardusub", "companion"], default="ardusub")
    ap.add_argument("--depth", action="store_true", help="enable depth hold (needs Bar30)")
    ap.add_argument("--sim", action="store_true", help="use the built-in simulator")
    ap.add_argument("--sim-payload-kg", type=float, default=0.7,
                    help="in-water weight of the object the sim gripper picks up")
    ap.add_argument("--connect", default=VEHICLE.link.connection)
    args = ap.parse_args()

    cfg = copy.deepcopy(VEHICLE)
    g = cfg.env.g
    from rcsv.pilot_input import PilotInput
    pilot = PilotInput(f"RCSV pilot - {'SIM ' if args.sim else ''}{args.balance}")
    arm = ArmStateTracker(cfg.arm)
    stab = ArmAwareStabilizer(cfg)
    alloc = Allocator(stab.B, cfg.thruster)
    if args.balance == "ardusub":
        stab.ff_enabled = stab.ff_force_enabled = False   # (only used for sim emulation)
    expected_payload_kg = 0.0
    dt = 1.0 / cfg.control.loop_hz
    link = plant = None
    armed = False
    msg = ""

    if args.sim:
        from rcsv.sim import SimVehicle
        plant = SimVehicle(copy.deepcopy(VEHICLE))
        print("SIMULATOR - Enter to arm, H depth hold, arrows move arm, G grip")
    else:
        from rcsv.ardusub_link import ArduSubLink
        link = ArduSubLink(args.connect, cfg.link.source_system).connect()
        mode = "MANUAL" if args.balance == "companion" else ("ALT_HOLD" if args.depth else "STABILIZE")
        link.set_mode(mode)
        print(f"ArduSub mode -> {mode}")
    if args.depth:
        stab.set_depth_hold(True, None)

    last_servo = {}
    last_servo_t = 0.0
    try:
        while True:
            t_loop = time.time()
            cmd, ev = pilot.read()
            if ev.quit:
                break
            # ---------------------------------------------------------- operator events
            if ev.arm:
                armed = True
                link and link.arm()
                stab.sp = None
            if ev.disarm:
                armed = False
                link and link.disarm()
            if ev.toggle_depth:
                stab.set_depth_hold(not stab.depth_hold, None)
                if link and args.balance == "ardusub":
                    link.set_mode("ALT_HOLD" if stab.depth_hold else "STABILIZE")
            if ev.toggle_ff and args.balance == "companion":
                stab.ff_enabled = not stab.ff_enabled
                msg = f"feedforward {'ON' if stab.ff_enabled else 'OFF'}"
            if ev.toggle_grip:
                arm.gripper_closed = not arm.gripper_closed
            if ev.stow:
                arm.stow()
            expected_payload_kg = max(0.0, expected_payload_kg + ev.payload_delta_kg)
            # payload model: what the operator says is in the gripper (in-water weight)
            if not arm.gripper_closed:
                stab.payload_net_N = 0.0
            elif ev.payload_delta_kg:
                stab.payload_net_N = expected_payload_kg * g
            if ev.toggle_grip and arm.gripper_closed:
                stab.payload_net_N = expected_payload_kg * g

            # ---------------------------------------------------------- arm
            for i, r in enumerate(ev.joint_rate[:len(arm.q_cmd)]):
                if r:
                    arm.nudge(i, r * cfg.arm.joint_speed_dps * dt)
            arm.update(dt)
            geom = arm.geometry()
            if link and time.time() - last_servo_t > 0.1:
                for ch, pwm in arm.servo_pwms():
                    if last_servo.get(ch) != pwm:
                        link.set_servo(ch, pwm)
                        last_servo[ch] = pwm
                last_servo_t = time.time()

            # ---------------------------------------------------------- sensing
            if plant:
                att, depth, stale = plant.attitude(), plant.depth, False
            else:
                link.heartbeat()
                link.wait_attitude(timeout=dt)
                a = link.att
                stale = a is None or time.time() - link.att_time > STALE_S
                att = Attitude() if a is None else Attitude(a.roll, a.pitch, a.yaw,
                                                            a.rollspeed, a.pitchspeed, a.yawspeed)
                depth = link.depth
                armed = link.armed

            if ev.learn_trim and args.balance == "companion":
                bm, bu = stab.learn_trim()
                msg = f"trim learned: M={np.round(bm, 2)} N*m, heave {bu:.1f} N"
            if ev.learn_payload and args.balance == "companion":
                w, em, eh = stab.learn_payload(geom, att.roll, att.pitch)
                msg = ("payload: not observable here" if w is None else
                       f"payload learned {w / g:.2f} kg in water "
                       f"(moment {em if em is None else round(em / g, 2)}, "
                       f"heave {eh if eh is None else round(eh / g, 2)})")

            # ---------------------------------------------------------- control
            c = cfg.control
            if stale:
                u = np.zeros(6)
                msg = "NO ATTITUDE DATA - neutral"
            elif args.balance == "companion" or plant:
                if armed:
                    u = stab.update(dt, att, cmd, geom, depth)
                else:
                    u = np.zeros(6)
                    stab.reset(att, depth)
            else:    # Mode A: ArduSub stabilises; pass pilot sticks straight through
                u = np.array([cmd.roll, cmd.pitch, cmd.yaw, cmd.heave * c.translation_gain,
                              cmd.surge * c.translation_gain, cmd.sway * c.translation_gain])

            # predicted balance load vs authority (useful in BOTH modes)
            bal = stab.balance_axes(geom, att.roll, att.pitch)
            f_bal, _, _ = alloc.allocate(np.zeros(6), ardusub_axes_to_flu_wrench(bal))
            util = alloc.utilisation(f_bal)

            if plant:
                truth_payload = args.sim_payload_kg * g if arm.gripper_closed else 0.0
                plant.step(dt, u if armed else np.zeros(6), geom, truth_payload)
            else:
                link.send_axes(u)

            # ---------------------------------------------------------- HUD
            warn = "  !! >70% of thrust needed just to stay level" if util > 0.7 else ""
            pilot.hud([
                f"mode {args.balance:9s} {'SIM' if plant else (link.mode or '?')}   "
                f"{'ARMED' if armed else 'disarmed'}   depth hold {'ON' if stab.depth_hold else 'off'}",
                f"roll {np.degrees(att.roll):6.1f}  pitch {np.degrees(att.pitch):6.1f}  "
                f"yaw {np.degrees(att.yaw):6.1f} deg   depth {depth if depth is None else round(depth, 2)} m",
                f"arm q = {np.round(arm.q, 0)} deg   gripper {'CLOSED' if arm.gripper_closed else 'open'}",
                f"expected payload {expected_payload_kg:.1f} kg (in water)   "
                f"model {stab.payload_net_N / g:.2f} kg",
                f"balance moment needed: roll {bal[0]:5.2f}  pitch {bal[1]:5.2f} N*m",
                f"thrust used just to balance: {100 * util:4.0f}%{warn}",
                f"FF {'ON' if stab.ff_enabled else 'off'}   cmd u = {np.round(u, 2)}",
                "", msg[:78],
                "", "Enter arm | Bksp disarm | WASD RF QE IJKL move | arrows arm | G grip",
                "H depth | T learn trim | P learn payload | [ ] payload kg | M FF | Esc quit",
            ])
            time.sleep(max(0.0, dt - (time.time() - t_loop)))
    finally:
        if link:
            for _ in range(5):
                link.neutral()
                time.sleep(0.02)
            link.disarm()
            link.release_overrides()
        pilot.close()
        print("stopped - thrusters neutral, disarmed")


if __name__ == "__main__":
    main()
