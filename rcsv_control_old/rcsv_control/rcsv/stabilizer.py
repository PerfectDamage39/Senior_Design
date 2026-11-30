"""
Arm-aware auto-balance ("Mode B", runs with ArduSub in MANUAL).

    ArduSub IMU/EKF --ATTITUDE 50 Hz--> [this controller] --RC override--> ArduSub mixer
                                              ^
              arm joint angles + payload ----/   (statics.balance_wrench = hand calc p.24-25)

Per axis (roll, pitch, yaw - FRD, matching ArduSub telemetry):
    rate_sp  = angle_P * (angle_sp - angle) + pilot_rate
    M_pid    = rate_P*e + rate_I*∫e + rate_D*de/dt            (e = rate_sp - rate)
    M_ff     = M_TBal evaluated at the SETPOINT attitude      (arm/payload/CG/CB/tether)
    u_axis   = (M_pid + M_ff) / axis_scale                    (normalised RC command)

Why the setpoint attitude for the feedforward: evaluating it at the measured attitude
would cancel the natural CB-above-CG restoring stiffness too, throwing away passive
stability. At the setpoint it supplies exactly the moment needed to HOLD that attitude.
"""
from __future__ import annotations
from dataclasses import dataclass, field
import numpy as np
from .config import VehicleConfig, AxisGains
from .allocation import (build_B, ardusub_axis_scale, flu_wrench_to_ardusub_axes,
                         ardusub_axes_to_flu_wrench)
from .statics import balance_wrench, gravity_dir_body
from .arm_model import ArmGeometry


def wrap_pi(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


@dataclass
class Attitude:          # straight from MAVLink ATTITUDE (FRD, rad, rad/s)
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0
    p: float = 0.0
    q: float = 0.0
    r: float = 0.0


@dataclass
class PilotCmd:          # all in [-1, 1]; ArduSub sign conventions
    surge: float = 0.0   # + forward
    sway: float = 0.0    # + starboard
    heave: float = 0.0   # + up
    roll: float = 0.0    # + right side down (rate command)
    pitch: float = 0.0   # + nose up        (rate command)
    yaw: float = 0.0     # + nose right     (rate command)
    level: bool = False  # request return to level


class AxisController:
    def __init__(self, g: AxisGains):
        self.g = g
        self.i = 0.0
        self.prev_e = None

    def reset(self):
        self.i = 0.0
        self.prev_e = None

    def update(self, angle_err, rate, rate_ff, dt, freeze_i=False):
        g = self.g
        mr = np.radians(g.max_rate_dps)
        rate_sp = float(np.clip(g.angle_P * angle_err + rate_ff, -mr, mr))
        e = rate_sp - rate
        if not freeze_i:
            self.i = float(np.clip(self.i + g.rate_I * e * dt, -g.i_max_Nm, g.i_max_Nm))
        de = 0.0 if self.prev_e is None or dt <= 0 else (e - self.prev_e) / dt
        self.prev_e = e
        return g.rate_P * e + self.i + g.rate_D * de


class ArmAwareStabilizer:
    DB = 0.05   # stick deadband

    def __init__(self, cfg: VehicleConfig):
        self.cfg = cfg
        c = cfg.control
        self.B = build_B(cfg.layout)
        self.scale = ardusub_axis_scale(self.B, cfg.thruster)   # [roll,pitch,yaw,thr,fwd,lat]
        self.ax = {"roll": AxisController(c.roll), "pitch": AxisController(c.pitch),
                   "yaw": AxisController(c.yaw)}
        self.sp = None                     # [roll, pitch, yaw] setpoints (rad)
        self.depth_hold = False
        self.depth_sp = None
        self.depth_i = 0.0
        self.prev_depth = None
        # learned corrections (FLU) - see learn_trim / learn_payload
        self.bias_moment_flu = np.zeros(3)
        self.bias_up_N = 0.0
        self.payload_net_N = 0.0           # modelled payload (weight - buoyancy)
        self.ff_enabled = c.feedforward_moment
        self.ff_force_enabled = c.feedforward_force
        self.last = {}

    # ------------------------------------------------------------------ helpers
    def reset(self, att: Attitude, depth=None):
        self.sp = np.array([att.roll, att.pitch, att.yaw])
        for a in self.ax.values():
            a.reset()
        self.depth_sp = depth
        self.depth_i = 0.0

    def set_depth_hold(self, on: bool, depth=None):
        self.depth_hold = on
        self.depth_sp = depth
        self.depth_i = 0.0

    def balance_axes(self, arm: ArmGeometry, roll, pitch):
        """M_TBal / T_Bal (hand calc p.24-25) in ArduSub axes."""
        w = balance_wrench(self.cfg, arm, self.payload_net_N, roll, pitch,
                           extra_moment_flu=-self.bias_moment_flu)
        return flu_wrench_to_ardusub_axes(w)

    # ------------------------------------------------------------------ main step
    def update(self, dt, att: Attitude, pilot: PilotCmd, arm: ArmGeometry, depth=None):
        c = self.cfg.control
        if self.sp is None:
            self.reset(att, depth)
        meas = np.array([att.roll, att.pitch, att.yaw])
        rates = np.array([att.p, att.q, att.r])
        stick = np.array([pilot.roll, pilot.pitch, pilot.yaw])
        gains = [c.roll, c.pitch, c.yaw]
        maxtilt = np.radians(c.max_tilt_deg)
        leash = np.radians(c.leash_deg)

        rate_ff = np.zeros(3)
        for k in range(3):
            mr = np.radians(gains[k].max_rate_dps)
            if abs(stick[k]) > self.DB:
                rate_ff[k] = stick[k] * mr
                self.sp[k] += rate_ff[k] * dt
            elif pilot.level and k < 2:
                self.sp[k] -= float(np.clip(self.sp[k], -mr * dt, mr * dt))
        # limits: tilt envelope + leash (prevents setpoint wind-up if vehicle can't follow)
        for k in range(2):
            self.sp[k] = float(np.clip(self.sp[k], -maxtilt, maxtilt))
            self.sp[k] = float(np.clip(self.sp[k], meas[k] - leash, meas[k] + leash))
        if abs(stick[2]) > self.DB or not c.heading_hold:
            self.sp[2] = meas[2]
        err = np.array([self.sp[0] - meas[0], self.sp[1] - meas[1], wrap_pi(self.sp[2] - meas[2])])

        m_pid = np.array([self.ax[n].update(err[k], rates[k], rate_ff[k], dt)
                          for k, n in enumerate(("roll", "pitch", "yaw"))])

        # ---- feedforward: moments at SETPOINT attitude, forces at MEASURED attitude
        bal_sp = self.balance_axes(arm, self.sp[0], self.sp[1])
        bal_now = self.balance_axes(arm, att.roll, att.pitch)
        m_ff = bal_sp[0:3] if self.ff_enabled else np.zeros(3)
        f_ff = bal_now[3:6] if self.ff_force_enabled else np.zeros(3)

        # ---- depth hold (world vertical), projected into body axes
        up_body = -gravity_dir_body(att.roll, att.pitch)      # FLU
        f_depth = np.zeros(3)
        if self.depth_hold and depth is not None:
            if abs(pilot.heave) > self.DB or self.depth_sp is None:
                self.depth_sp = depth
                dd = 0.0
            else:
                e = self.depth_sp - depth                       # + => too shallow
                self.depth_i = float(np.clip(self.depth_i + c.depth_I * e * dt,
                                             -c.depth_i_max_N, c.depth_i_max_N))
                ddepth = 0.0 if self.prev_depth is None else (depth - self.prev_depth) / dt
                F_up = -c.depth_P * e - self.depth_i + c.depth_D * ddepth
                w = np.concatenate([F_up * up_body, np.zeros(3)])
                f_depth = flu_wrench_to_ardusub_axes(w)[3:6]
        self.prev_depth = depth
        f_bias = flu_wrench_to_ardusub_axes(
            np.concatenate([self.bias_up_N * up_body, np.zeros(3)]))[3:6]

        # ---- assemble normalised ArduSub axis commands
        u = np.zeros(6)
        u[0:3] = (m_pid + m_ff) / self.scale[0:3]
        pil = np.array([pilot.heave, pilot.surge, pilot.sway]) * c.translation_gain
        u[3:6] = pil + (f_ff + f_depth + f_bias) / self.scale[3:6]
        u = np.clip(u, -1, 1)

        self.last = dict(sp_deg=np.degrees(self.sp), err_deg=np.degrees(err),
                         m_pid=m_pid, m_ff=m_ff, f_ff=f_ff, f_depth=f_depth,
                         integrators=np.array([a.i for a in self.ax.values()]),
                         depth_i=self.depth_i, u=u,
                         saturated=bool(np.any(np.abs(u) >= 0.999)))
        return u      # order: roll, pitch, yaw, throttle, forward, lateral

    # ------------------------------------------------------------------ learning
    def _integrator_moment_flu(self):
        i_frd = np.array([self.ax["roll"].i, self.ax["pitch"].i, self.ax["yaw"].i])
        return ardusub_axes_to_flu_wrench(np.concatenate([i_frd, np.zeros(3)]))[3:6]

    def learn_trim(self):
        """
        Arm stowed, nothing in the gripper, vehicle hovering level: whatever the I-term is
        holding is model error in the vehicle CG/CB. Move it into the feedforward.
        """
        m = self._integrator_moment_flu()
        m[2] = 0.0                                     # yaw has no hydrostatic part
        # m = moment the integrators are supplying. bias is ADDED to the supplied moment.
        self.bias_moment_flu += m
        self.ax["roll"].reset(); self.ax["pitch"].reset()
        if self.depth_hold:
            self.bias_up_N += -self.depth_i
            self.depth_i = 0.0
        return self.bias_moment_flu.copy(), self.bias_up_N

    def learn_payload(self, arm: ArmGeometry, roll=0.0, pitch=0.0):
        """
        After grabbing an unknown object: estimate its net weight w from what the
        integrators are holding, using the hand calc p.16 lever  M = r_P x (w * g_hat).
        Heave integrator (if depth hold is on) gives a direct estimate; otherwise use
        the roll/pitch moment. Then move it into the model and clear the integrators.
        """
        # Equilibrium: thrusters supply m_res = -(unmodelled moment) = -(w * a)
        #   with a = r_P x g_hat   ->   w = -(m_res . a)/(a . a)   (roll/pitch only)
        m_res = self._integrator_moment_flu()
        a = np.cross(arm.r_P, gravity_dir_body(roll, pitch))
        est_moment = None
        if np.dot(a[:2], a[:2]) > 1e-4:
            est_moment = float(-np.dot(m_res[:2], a[:2]) / np.dot(a[:2], a[:2]))
        # Heave: integrator supplies (-depth_i) N upward = payload net weight w
        est_heave = float(-self.depth_i) if self.depth_hold else None
        w = est_heave if est_heave is not None and abs(est_heave) > 0.2 else est_moment
        if w is None:
            return None, est_moment, est_heave
        self.payload_net_N += w
        # Remove ONLY the part of each integrator that the payload explains; anything
        # left (e.g. an off-centre arm mount) stays in the integrator where it belongs.
        self._set_integrators_from_flu(m_res + w * a)
        if self.depth_hold:
            self.depth_i += w
        return w, est_moment, est_heave

    def _set_integrators_from_flu(self, m_flu):
        frd = flu_wrench_to_ardusub_axes(np.concatenate([np.zeros(3), m_flu]))[0:3]
        for k, n in enumerate(("roll", "pitch")):
            g = self.ax[n].g
            self.ax[n].i = float(np.clip(frd[k], -g.i_max_Nm, g.i_max_Nm))
