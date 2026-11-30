#!/usr/bin/env python3
"""
RCSV flight program: 6-DOF movement, ArduSub does all the stabilisation.

  python fly.py --sim        practise on the simulator (no hardware)
  python fly.py              fly the real sub (ArduSub/BlueOS over the Ethernet tether)

ArduSub's STABILIZE mode reads the Navigator IMU and holds the commanded attitude
against ANY disturbance - arm moving, object grabbed, CG/CB error, tether tug, bump,
current. It needs no model of the cause. This script only sends the pilot's commands.

KEYS (click the pygame window first)
  W / S   forward / back          I / K   tilt nose up / down     (STABILIZE: held angle)
  A / D   left / right            J / L   roll left / right
  R / F   up / down               0       back to level
  Q / E   turn left / right       - / =   heave trim down / up    (no depth sensor)
  Shift   precision (30% power)   1 / 2 / 3  STABILIZE / ACRO / MANUAL
  Enter   ARM     Backspace  DISARM     Esc  quit (disarms)
  Space   swap big/small camera   Tab  full screen   Arrows  orbit the 3-D view
  V       3-D view follows the sub's heading
  Sim only:  X  toggle off-centre 1 kg load   C  random kick (bump / tether tug)   Z  reset

CAMERAS: front + down video from BlueOS Video Streams (vehicle_config.py -> cameras).
  python fly.py --front 0          test with the Mac's own webcam as the front camera
  In --sim the camera views are simulated from the sim's position and attitude.
"""
import argparse
import copy
import dataclasses
import time
import numpy as np

from vehicle_config import VEHICLE
from rcsv.arm_model import forward_kinematics
from rcsv.stabilizer import Attitude

MODES = {"1": "STABILIZE", "2": "ACRO", "3": "MANUAL"}
ANGLE_MAX_DEG = 30.0     # must match ANGLE_MAX (centidegrees) in params/rcsv_ardusub.params
TILT_RATE_DPS = 20.0     # how fast I/K/J/L change the held tilt in STABILIZE
TRIM_STEP = 0.02         # heave trim step (2 % of full vertical thrust)
SAT_WARN_S = 1.5         # seconds at the thrust limit before warning
STALE_S = 0.3
FLOOR_DEPTH = 6.0        # sim pool depth (m)
LOAD_KG = 1.0            # sim disturbance: in-water weight of the off-centre load


class Keys:
    """Keyboard (+ optional gamepad sticks) -> stick values in [-1, 1]."""

    def __init__(self, title):
        import pygame
        self.pg = pygame
        pygame.init()
        self.size = (1400, 820)
        self.fullscreen = False
        self.screen = pygame.display.set_mode(self.size, pygame.RESIZABLE)
        pygame.display.set_caption(title)
        self.font = pygame.font.SysFont("monospace", 15)
        pygame.joystick.init()
        self.js = pygame.joystick.Joystick(0) if pygame.joystick.get_count() else None
        if self.js:
            self.js.init()
        self.held = ""          # keys currently held (shown in the window for diagnosis)
        self.last = "none yet"  # last key pressed

    def _axis(self, i):
        if not self.js or i >= self.js.get_numaxes():
            return 0.0
        v = self.js.get_axis(i)
        return 0.0 if abs(v) < 0.08 else v

    def read(self):
        pg = self.pg
        ev = []
        for e in pg.event.get():
            if e.type == pg.QUIT:
                ev.append("quit")
            elif e.type == getattr(pg, "VIDEORESIZE", -1) and not self.fullscreen:
                self.size = (max(900, e.w), max(560, e.h))
            elif e.type == pg.KEYDOWN:
                self.last = pg.key.name(e.key)
                if e.key == pg.K_KP_ENTER:
                    ev.append("arm")
                names = {pg.K_ESCAPE: "quit", pg.K_RETURN: "arm", pg.K_BACKSPACE: "disarm",
                         pg.K_MINUS: "trim-", pg.K_EQUALS: "trim+", pg.K_0: "level",
                         pg.K_1: "1", pg.K_2: "2", pg.K_3: "3", pg.K_x: "load", pg.K_c: "kick",
                         pg.K_v: "chase", pg.K_z: "reset", pg.K_SPACE: "swap",
                         pg.K_TAB: "fullscreen"}
                if e.key in names:
                    ev.append(names[e.key])
            elif e.type == pg.JOYBUTTONDOWN:
                ev += {7: ["arm"], 6: ["disarm"], 0: ["level"]}.get(e.button, [])
        k = pg.key.get_pressed()
        key = lambda pos, neg: float(k[pos]) - float(k[neg])
        sticks = dict(
            surge=key(pg.K_w, pg.K_s) - self._axis(1),
            sway=key(pg.K_d, pg.K_a) + self._axis(0),
            heave=key(pg.K_r, pg.K_f) - self._axis(4),
            yaw=key(pg.K_e, pg.K_q) + self._axis(3),
            pitch=key(pg.K_i, pg.K_k),
            roll=key(pg.K_l, pg.K_j),
        )
        sticks = {n: max(-1.0, min(1.0, v)) for n, v in sticks.items()}
        precise = bool(k[pg.K_LSHIFT] or k[pg.K_RSHIFT])
        watch = "wasdrfqeijkl"
        self.held = " ".join(c.upper() for c in watch if k[getattr(pg, f"K_{c}")])
        self.orbit = (key(pg.K_RIGHT, pg.K_LEFT), key(pg.K_UP, pg.K_DOWN))
        return sticks, ev, precise

    def toggle_fullscreen(self):
        pg = self.pg
        self.fullscreen = not self.fullscreen
        if self.fullscreen:
            self.screen = pg.display.set_mode((0, 0), pg.FULLSCREEN)
        else:
            self.screen = pg.display.set_mode(self.size, pg.RESIZABLE)

    def close(self):
        self.pg.quit()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--sim", action="store_true")
    ap.add_argument("--connect", default=VEHICLE.link.connection)
    ap.add_argument("--front", default=None, help="front camera source (overrides config)")
    ap.add_argument("--down", default=None, help="down camera source (overrides config)")
    args = ap.parse_args()

    cfg = copy.deepcopy(VEHICLE)
    gain = cfg.control.translation_gain
    dt = 1.0 / cfg.control.loop_hz
    keys = Keys(f"RCSV fly{' - SIMULATOR' if args.sim else ''}")
    from rcsv.viz import Viz
    viz = Viz(keys.pg, keys.screen, cfg, floor_depth=FLOOR_DEPTH if args.sim else None)
    mode, armed = "STABILIZE", False
    tilt = np.zeros(2)            # held roll/pitch stick for STABILIZE
    trim = 0.0                    # heave trim (normalised throttle offset)
    sat_since = None
    msg = ""
    link = plant = emu = None
    load_on = False
    stowed = forward_kinematics(cfg.arm, [l.stowed_deg for l in cfg.arm.links])
    # sim disturbance: load hanging forward and to starboard of centre
    load_geom = dataclasses.replace(stowed, r_P=np.array([0.30, -0.08, -0.25]))
    viz.arm_pts = stowed.joints

    # ---- cameras: real feeds (BlueOS RTSP / webcam / file) or simulated views
    from rcsv.display import OperatorDisplay
    from rcsv.camera import CameraFeed
    cams = cfg.cameras
    if args.front is not None:
        cams.front = args.front
    if args.down is not None:
        cams.down = args.down
    feeds = []
    if args.sim and args.front is None and args.down is None:
        from rcsv.sim_camera import SimCamera
        front_cam = SimCamera(keys.pg, "front", cams.front_vfov_deg, FLOOR_DEPTH)
        down_cam = SimCamera(keys.pg, "down", cams.front_vfov_deg, FLOOR_DEPTH)
    else:
        front_cam = CameraFeed(cams.front, "front", cams.front_rotate, cams.front_mirror,
                               cams.max_width, cams.rtsp_transport).start()
        down_cam = CameraFeed(cams.down, "down", cams.down_rotate, cams.down_mirror,
                              cams.max_width, cams.rtsp_transport).start()
        feeds = [front_cam, down_cam]
    display = OperatorDisplay(keys.pg, cfg, viz, front_cam, down_cam)

    if args.sim:
        from rcsv.sim import SimVehicle, ArduSubEmulator
        plant = SimVehicle(copy.deepcopy(VEHICLE))
        plant.floor_depth = FLOOR_DEPTH
        emu = ArduSubEmulator(cfg, ANGLE_MAX_DEG)
    else:
        from rcsv.ardusub_link import ArduSubLink
        link = ArduSubLink(args.connect, cfg.link.source_system).connect()
        link.set_mode(mode)

    print("\n>>> Click inside the pygame window, then press Enter (Return) to arm. <<<\n")
    try:
        while True:
            t0 = time.time()
            st, ev, precise = keys.read()
            scale = 0.3 if precise else 1.0
            if "quit" in ev:
                break
            if "arm" in ev:
                armed = True
                link and link.arm()
                emu and emu.reset()
            if "disarm" in ev:
                armed = False
                link and link.disarm()
            for k in ("1", "2", "3"):
                if k in ev:
                    mode = MODES[k]
                    tilt[:] = 0
                    link and link.set_mode(mode)
                    emu and emu.set_mode(mode)
                    msg = f"mode -> {mode}"
            if "level" in ev:
                tilt[:] = 0
            if "trim+" in ev:
                trim = min(0.5, trim + TRIM_STEP)
            if "trim-" in ev:
                trim = max(-0.5, trim - TRIM_STEP)
            if "load" in ev and plant:
                load_on = not load_on
                msg = f"sim load {'ATTACHED' if load_on else 'removed'}"
            if "swap" in ev:
                display.swap = not display.swap
                msg = f"big camera: {'DOWN' if display.swap else 'FRONT'}"
            if "fullscreen" in ev:
                keys.toggle_fullscreen()
            if "chase" in ev:
                viz.chase = not viz.chase
                msg = f"chase camera {'ON' if viz.chase else 'off'}"
            if "reset" in ev and plant:
                plant = SimVehicle(copy.deepcopy(VEHICLE))
                plant.floor_depth = FLOOR_DEPTH
                emu.reset()
                tilt[:] = 0
                trim = 0.0
                msg = "sim reset"
            viz.orbit(*keys.orbit, dt)
            if "kick" in ev and plant:
                plant.w += np.random.default_rng().normal(0, 0.8, 3)
                msg = "sim: kicked!"

            # roll/pitch: STABILIZE sends a HELD tilt that I/K/J/L ramp; others pass through
            rp = np.array([st["roll"], st["pitch"]]) * scale
            if mode == "STABILIZE":
                tilt = np.clip(tilt + rp * (TILT_RATE_DPS / ANGLE_MAX_DEG) * dt, -1, 1)
                rp_out = tilt
            else:
                rp_out = rp
            u = np.array([rp_out[0], rp_out[1], st["yaw"] * scale,
                          st["heave"] * gain * scale + trim,
                          st["surge"] * gain * scale, st["sway"] * gain * scale])
            u = np.clip(u, -1, 1)

            # ---- send / simulate, and read back attitude + motor outputs
            if plant:
                att = plant.attitude()
                out = emu.update(dt, att, u) if armed else np.zeros(6)
                info = plant.step(dt, out, load_geom if load_on else stowed,
                                  LOAD_KG * cfg.env.g if load_on else 0.0)
                motors = info["o"] if armed else np.zeros(8)
                depth_txt = f"depth {plant.depth:5.2f} m (sim only)"
                stale = False
            else:
                link.heartbeat()
                link.send_axes(u if armed else np.zeros(6))
                link.wait_attitude(timeout=dt)
                a = link.att
                stale = a is None or time.time() - link.att_time > STALE_S
                att = Attitude() if a is None else Attitude(a.roll, a.pitch, a.yaw,
                                                            a.rollspeed, a.pitchspeed, a.yawspeed)
                armed = link.armed
                so = link.servo_out
                motors = (np.zeros(8) if so is None else
                          (np.array([getattr(so, f"servo{i}_raw") for i in range(1, 9)]) - 1500) / 400.0)
                depth_txt = "no depth sensor"

            # ---- stabilisation health: is any thruster pinned at its limit?
            busiest = float(np.max(np.abs(motors)))
            if armed and busiest > 0.95:
                sat_since = sat_since or time.time()
            else:
                sat_since = None
            saturated = sat_since is not None and time.time() - sat_since > SAT_WARN_S

            if plant:
                pos, depth = plant.pos_ned, plant.depth
                speed = float(np.linalg.norm(plant.v_ned))
                eul = plant.eul
            else:
                pos, depth, speed = np.zeros(3), None, None
                eul = np.array([att.roll, att.pitch, att.yaw])
            warn = ("THRUSTERS AT LIMIT - can't stabilise this load" if saturated else
                    ("NO DATA FROM ARDUSUB - check tether" if stale else ""))
            lines = [
                (f"held tilt   roll {tilt[0]*ANGLE_MAX_DEG:+5.1f}  pitch {tilt[1]*ANGLE_MAX_DEG:+5.1f}", False),
                (f"heave trim  {100*trim:+4.0f} %", False),
                (f"speed {speed:4.2f} m/s   depth {depth:4.2f} m (sim)" if speed is not None
                 else "depth: no sensor", False),
                (f"busiest thruster {100*busiest:4.0f} %", busiest > 0.8),
                (f"load: {'1 kg ATTACHED' if load_on else 'none'}" if plant else "", False),
                (msg[:46], False),
                (f"keys: {getattr(keys, 'held', '') or '-'}   last: {getattr(keys, 'last', '')}"[:46], False),
            ]
            help_lines = [
                "WASD move   R/F up/down   Q/E turn   I/K/J/L tilt   0 level   -/= heave trim   "
                "Shift fine   1/2/3 STABILIZE/ACRO/MANUAL",
                "Enter ARM   Backspace DISARM   Space swap cameras   Tab full screen   "
                "arrows/V 3-D view   Esc quit" + ("   |  sim: X load  C kick  Z reset" if plant else ""),
            ]
            banner = None if armed else "DISARMED - click here, then press Enter (Return) to arm"
            display.draw(dict(
                eul=eul, pos=pos, motors=motors, armed=armed, mode=mode, sim=bool(plant),
                precise=precise, link_ok=not stale, lines=lines, help=help_lines,
                banner=banner, warn=warn,
                load_body=load_geom.r_P if load_on else None,
                hud_right=f"TRIM {100*trim:+.0f}%   THRUST {100*busiest:.0f}%"))
            time.sleep(max(0.0, dt - (time.time() - t0)))
    finally:
        if link:
            for _ in range(5):
                link.neutral()
                time.sleep(0.02)
            link.disarm()
            link.release_overrides()
        for f in feeds:
            f.stop()
        keys.close()
        print("stopped - thrusters neutral, disarmed")


if __name__ == "__main__":
    main()
