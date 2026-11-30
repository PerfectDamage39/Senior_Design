"""
Desk-top plant model for testing the controllers without hardware.

  normalised axis cmds -> ArduSub-style mixer (custom frame factors) -> U01 thrust curve
  -> first-order thruster lag -> wrench (B f) + hydrostatics/arm/payload (statics.py)
  -> rotational dynamics (roll, pitch, yaw) + world-vertical heave.

Hydrodynamic damping and added inertia are ROUGH GUESSES - the sim is for checking logic,
signs and relative performance, not for final gain values.
"""
from __future__ import annotations
from dataclasses import dataclass
import numpy as np
from .config import VehicleConfig
from .allocation import (build_B, ardusub_factor_table, ardusub_mix, thrust_from_command, ardusub_axis_scale,
                         flu_wrench_to_ardusub_axes)
from .statics import external_wrench, gravity_dir_body, combined_centres
from .stabilizer import Attitude


@dataclass
class PlantParams:
    I_eff: tuple = (0.8, 0.9, 0.9)          # kg m^2 incl. added inertia (guess ~2x dry)
    D_lin: tuple = (1.0, 1.0, 1.0)          # N m s
    D_quad: tuple = (2.0, 2.0, 2.0)         # N m s^2
    m_eff_heave: float = 20.0               # kg incl. added mass
    D_heave_lin: float = 10.0
    D_heave_quad: float = 60.0
    m_eff_horiz: float = 20.0               # kg incl. added mass, surge/sway
    D_horiz_lin: float = 10.0               # N s/m
    D_horiz_quad: float = 130.0             # N s^2/m^2  (~0.5*rho*Cd*A, Cd 1.2, 23x15 in face)
    thruster_tau: float = 0.08              # s
    sensor_noise_deg: float = 0.05


class SimVehicle:
    def __init__(self, truth: VehicleConfig, pp: PlantParams = PlantParams(), seed=0):
        self.cfg = truth
        self.pp = pp
        self.B = build_B(truth.layout)
        self.factors = ardusub_factor_table(self.B)
        self.f = np.zeros(8)
        self.eul = np.zeros(3)     # roll pitch yaw (FRD)
        self.w = np.zeros(3)       # p q r
        self.pos_ned = np.array([0.0, 0.0, 2.0])   # north, east, down (m); start 2 m deep
        self.v_ned = np.zeros(3)
        self.floor_depth = None    # set e.g. 6.0 to give the pool a bottom
        self.rng = np.random.default_rng(seed)

    # depth / vz kept as properties for older code and tests
    @property
    def depth(self):
        return float(self.pos_ned[2])

    @property
    def vz(self):
        return float(self.v_ned[2])

    def R_ned(self):
        """Body FRD -> world NED rotation (ZYX Euler)."""
        r, p, y = self.eul
        cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
        return np.array([[cp * cy, sr * sp * cy - cr * sy, cr * sp * cy + sr * sy],
                         [cp * sy, sr * sp * sy + cr * cy, cr * sp * sy - sr * cy],
                         [-sp, sr * cp, cr * cp]])

    def attitude(self):
        n = np.radians(self.pp.sensor_noise_deg)
        e = self.eul + self.rng.normal(0, n, 3)
        return Attitude(e[0], e[1], e[2], *self.w)

    def step(self, dt, u_axes, arm_geom, payload_net_N):
        o = ardusub_mix(self.factors, u_axes)
        f_cmd = thrust_from_command(o, self.cfg.thruster)
        self.f += (f_cmd - self.f) * min(1.0, dt / self.pp.thruster_tau)
        w_thr = self.B @ self.f
        w_ext = external_wrench(self.cfg, arm_geom, payload_net_N, self.eul[0], self.eul[1])
        w = w_thr + w_ext
        a = flu_wrench_to_ardusub_axes(w)                     # roll,pitch,yaw moments FRD
        M = a[0:3]
        I = np.array(self.pp.I_eff)
        wd = (M - np.array(self.pp.D_lin) * self.w
              - np.array(self.pp.D_quad) * self.w * np.abs(self.w)) / I
        self.w += wd * dt
        r, p, _ = self.eul
        pq, qq, rq = self.w
        cp = np.cos(p) if abs(np.cos(p)) > 1e-3 else 1e-3
        eul_dot = np.array([
            pq + (qq * np.sin(r) + rq * np.cos(r)) * np.tan(p),
            qq * np.cos(r) - rq * np.sin(r),
            (qq * np.sin(r) + rq * np.cos(r)) / cp])
        self.eul += eul_dot * dt
        # ---- translation: forces in body FRD, drag per body axis, integrate in NED
        pp = self.pp
        R = self.R_ned()
        F_b = w[0:3] * np.array([1.0, -1.0, -1.0])           # FLU -> FRD
        v_b = R.T @ self.v_ned
        Dl = np.array([pp.D_horiz_lin, pp.D_horiz_lin, pp.D_heave_lin])
        Dq = np.array([pp.D_horiz_quad, pp.D_horiz_quad, pp.D_heave_quad])
        m = np.array([pp.m_eff_horiz, pp.m_eff_horiz, pp.m_eff_heave])
        a_b = (F_b - Dl * v_b - Dq * v_b * np.abs(v_b)) / m
        self.v_ned += (R @ a_b) * dt
        self.pos_ned += self.v_ned * dt
        # pool surface and floor
        if self.pos_ned[2] < 0.0:
            self.pos_ned[2] = 0.0
            self.v_ned[2] = max(0.0, self.v_ned[2])
        if self.floor_depth is not None and self.pos_ned[2] > self.floor_depth:
            self.pos_ned[2] = self.floor_depth
            self.v_ned[2] = min(0.0, self.v_ned[2])
            self.v_ned[0:2] *= 0.9                          # bottom friction
        return dict(f=self.f.copy(), o=o)


class ArduSubEmulator:
    """
    Approximates what ArduSub does with our six RC inputs, so fly.py can be practised
    on the desk. Behaviour (not ArduSub's exact code):
      STABILIZE  roll/pitch stick = target lean angle (0 stick -> level), yaw stick =
                 turn rate with heading hold. The attitude PID's integrator slowly
                 absorbs steady offsets (arm, object, CG error) - no model needed.
      ACRO       roll/pitch/yaw sticks = rotation rates; when released it HOLDS the
                 current attitude (still fights disturbances) but does not self-level.
      MANUAL     sticks go straight to the mixer, no stabilisation at all.
    Throttle / forward / lateral are passed straight through in every mode.
    """

    def __init__(self, cfg: VehicleConfig, angle_max_deg: float):
        from .stabilizer import AxisController
        c = cfg.control
        self.gains = [c.roll, c.pitch, c.yaw]
        self.ax = [AxisController(g) for g in self.gains]
        self.scale = ardusub_axis_scale(build_B(cfg.layout), cfg.thruster)
        self.angle_max = np.radians(angle_max_deg)
        self.mode = "STABILIZE"
        self.target = None

    def reset(self):
        """On arming: forget attitude target AND integrators."""
        self.target = None
        for a in self.ax:
            a.reset()

    def set_mode(self, mode):
        """Mode change: new target, but keep the integrators (they hold the load)."""
        self.mode = mode
        self.target = None

    def update(self, dt, att, rc):
        rc = np.clip(np.asarray(rc, float), -1, 1)
        if self.mode == "MANUAL":
            return rc
        meas = np.array([att.roll, att.pitch, att.yaw])
        rates = np.array([att.p, att.q, att.r])
        if self.target is None:
            self.target = meas.copy()
        maxr = np.radians([g.max_rate_dps for g in self.gains])
        rate_ff = np.zeros(3)
        if self.mode == "STABILIZE":
            self.target[0:2] = rc[0:2] * self.angle_max
        else:                                   # ACRO
            rate_ff[0:2] = rc[0:2] * maxr[0:2]
            self.target[0:2] += rate_ff[0:2] * dt
        if abs(rc[2]) > 0.02:                   # yaw: rate while stick moved, else hold
            rate_ff[2] = rc[2] * maxr[2]
            self.target[2] = meas[2]
        err = self.target - meas
        err[2] = (err[2] + np.pi) % (2 * np.pi) - np.pi
        m = np.array([a.update(err[k], rates[k], rate_ff[k], dt) for k, a in enumerate(self.ax)])
        out = rc.copy()
        out[0:3] = m / self.scale[0:3]
        return np.clip(out, -1, 1)
