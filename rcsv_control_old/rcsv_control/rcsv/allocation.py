"""
Thrust allocation for the RCSV 8-thruster octant layout.

Implements the DJH report sec. 2.2.1-2.2.2.4 (eqs. 2-1, 2-2) and hand calc pp. 3-8, 17-21.

    wrench  w = [Tx, Ty, Tz, MTx, MTy, MTz]^T  (report frame FLU, about CO = CT)
    thrusts f = [F1 ... F8]^T                  (N, + = the report's positive direction)
    w = B f                                     (B is 6 x 8)

Instead of hard-coding the report's closed-form moment expressions, each column of B is
built from first principles: B[:,i] = [u_i ; r_i x u_i], where r_i is thruster i's position
and u_i its positive-thrust unit vector.  The report's sign rows are then CHECKED against
this (see verify_against_report).  See README "Finding 1" for why this matters.
"""
from __future__ import annotations
import itertools
import numpy as np
from .config import ThrusterLayout, ThrusterSpec

DOF_NAMES = ["Tx", "Ty", "Tz", "MTx", "MTy", "MTz"]
DOF_PRETTY = ["+x surge", "+y sway(port)", "+z heave(up)",
              "+θx roll", "+θy pitch", "+θz yaw"]

# Sign rows exactly as printed in report eqs. 2-1 / 2-2 (thrusters 1..8)
REPORT_SIGNS = np.array([
    [+1, +1, +1, +1, -1, -1, -1, -1],   # Tx
    [-1, +1, +1, -1, -1, +1, +1, -1],   # Ty
    [-1, -1, +1, +1, -1, -1, +1, +1],   # Tz
    [-1, +1, -1, +1, -1, +1, -1, +1],   # MTx
    [+1, +1, -1, -1, -1, -1, +1, +1],   # MTy
    [-1, +1, +1, -1, +1, -1, -1, +1],   # MTz
], dtype=float)

# Corner (octant) of each thruster, from the hand calc p.3 sketch:
# 1 fwd-port-top, 2 fwd-stbd-top, 3 fwd-stbd-bot, 4 fwd-port-bot,
# 5 aft-port-top, 6 aft-stbd-top, 7 aft-stbd-bot, 8 aft-port-bot
CORNER_SIGNS = np.array([
    [+1, +1, +1], [+1, -1, +1], [+1, -1, -1], [+1, +1, -1],
    [-1, +1, +1], [-1, -1, +1], [-1, -1, -1], [-1, +1, -1],
], dtype=float)

CORNER_NAMES = ["fwd-port-top", "fwd-stbd-top", "fwd-stbd-bot", "fwd-port-bot",
                "aft-port-top", "aft-stbd-top", "aft-stbd-bot", "aft-port-bot"]


# --------------------------------------------------------------------------- geometry
# Rotation (about vertical z) taking a REPORT-frame vector into the VEHICLE frame, where
# vehicle x = the face that is now the front, vehicle y = its left, z = up.
FRONT_ROT = {
    "+x": np.eye(3),
    "-x": np.array([[-1, 0, 0], [0, -1, 0], [0, 0, 1]], float),
    "+y": np.array([[0, 1, 0], [-1, 0, 0], [0, 0, 1]], float),
    "-y": np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]], float),
}


def front_rotation(layout: ThrusterLayout):
    if layout.front not in FRONT_ROT:
        raise ValueError(f"layout.front must be one of {list(FRONT_ROT)}, got {layout.front!r}")
    return FRONT_ROT[layout.front]


def thruster_geometry(layout: ThrusterLayout, frame: str = "vehicle"):
    """
    r (8x3) positions and u (8x3) unit thrust directions about CO.
    frame="report"  : the DJH report frame (x = report front)  - used to check the report
    frame="vehicle" : x = the vehicle's ACTUAL front (layout.front) - used for control
    positions/directions_override are taken as already being in the vehicle frame.
    """
    if layout.positions_override is not None and layout.directions_override is not None:
        r = np.asarray(layout.positions_override, float)
        u = np.asarray(layout.directions_override, float)
        u = u / np.linalg.norm(u, axis=1, keepdims=True)
        return r, u
    g, th, ph = np.radians([layout.gamma_deg, layout.theta_deg, layout.phi_deg])
    d1 = np.array([layout.l / 2, layout.w / 2, layout.h / 2])                 # report d1
    d2 = layout.d_p * np.array([np.cos(ph) * np.sin(th),                        # report d2
                                np.cos(ph) * np.cos(th), np.sin(ph)])
    d = d1 + d2
    u_generic = np.array([np.cos(g) * np.cos(th), np.cos(g) * np.sin(th), np.sin(g)])
    # Component signs of each thruster's force come straight from report eq. 2-1 rows
    force_signs = REPORT_SIGNS[0:3].T                                           # 8 x 3
    r = CORNER_SIGNS * d
    u = force_signs * u_generic
    if frame == "vehicle":
        Rf = front_rotation(layout)
        r, u = r @ Rf.T, u @ Rf.T
    elif frame != "report":
        raise ValueError(frame)
    return r, u


def box_corners(layout: ThrusterLayout, frame: str = "vehicle"):
    """8 corners of the l x w x h thruster box (for drawing)."""
    half = np.array([layout.l / 2, layout.w / 2, layout.h / 2])
    c = np.array(list(itertools.product((1, -1), repeat=3))) * half
    return c @ front_rotation(layout).T if frame == "vehicle" else c


def corner_names(layout: ThrusterLayout, frame: str = "vehicle"):
    """'fwd-port-top' style names of each thruster's corner in the chosen frame."""
    r, _ = thruster_geometry(layout, frame)
    return [f"{'fwd' if x > 0 else 'aft'}-{'port' if y > 0 else 'stbd'}-{'top' if z > 0 else 'bot'}"
            for x, y, z in r]


REPORT_ROW_NAMES = ["x", "y", "z", "θx", "θy", "θz"]


def report_row_label(pattern):
    """Which report Table 2-1 row (with sign) a +/-1 thruster pattern matches."""
    p = np.sign(np.asarray(pattern, float))
    for k, name in enumerate(REPORT_ROW_NAMES):
        if np.array_equal(p, REPORT_SIGNS[k]):
            return "+" + name
        if np.array_equal(p, -REPORT_SIGNS[k]):
            return "-" + name
    return "?"


def build_B(layout: ThrusterLayout, frame: str = "vehicle") -> np.ndarray:
    r, u = thruster_geometry(layout, frame)
    B = np.zeros((6, 8))
    for i in range(8):
        B[0:3, i] = u[i]
        B[3:6, i] = np.cross(r[i], u[i])
    return B


def report_closed_form_arms(layout: ThrusterLayout) -> np.ndarray:
    """Moment-arm magnitudes exactly as written in report eq. 2-2 (for comparison)."""
    g, th = np.radians([layout.gamma_deg, layout.theta_deg])
    r, _ = thruster_geometry(layout, "report")
    dx, dy, dz = np.abs(r[0])
    return np.array([
        dy * np.sin(g) - dz * np.cos(g) * np.sin(th),
        dz * np.cos(g) * np.cos(th) - dx * np.sin(g),
        dx * np.cos(g) * np.sin(th) - dy * np.cos(g) * np.cos(th),
    ])


def verify_against_report(B: np.ndarray, tol=1e-9):
    """True per DOF row if sign(B row) equals the report's sign row."""
    out = {}
    for k, name in enumerate(DOF_NAMES):
        s = np.sign(np.where(np.abs(B[k]) < tol, 0, B[k]))
        out[name] = bool(np.all(s == REPORT_SIGNS[k]))
    return out


# --------------------------------------------------------------------------- thrust curve
def thrust_from_command(o: np.ndarray, spec: ThrusterSpec) -> np.ndarray:
    """Normalised motor command o in [-1,1] -> thrust (N). Linear model; replace with
    a measured lookup table from the test stand when you have it."""
    o = np.clip(o, -1, 1)
    return np.where(o >= 0, o * spec.max_fwd_N, o * spec.max_rev_N)


def command_from_thrust(f: np.ndarray, spec: ThrusterSpec) -> np.ndarray:
    return np.clip(np.where(f >= 0, f / spec.max_fwd_N, f / spec.max_rev_N), -1, 1)


def command_to_pwm(o, spec: ThrusterSpec):
    o = np.clip(o, -1, 1)
    span = np.where(o >= 0, spec.pwm_max - spec.pwm_neutral, spec.pwm_neutral - spec.pwm_min)
    return np.round(spec.pwm_neutral + o * span).astype(int)


# --------------------------------------------------------------------------- allocator
class Allocator:
    """
    Minimum-norm allocation f = B+ w with thruster limits and priority handling.
    `failed` = 1-based thruster numbers to exclude (report sec. 2.2.2.4).
    """

    def __init__(self, B: np.ndarray, spec: ThrusterSpec, failed=()):
        self.B = B
        self.spec = spec
        self.failed = set(failed)
        self.active = np.array([(i + 1) not in self.failed for i in range(8)])
        Ba = B[:, self.active]
        if np.linalg.matrix_rank(Ba) < 6:
            raise ValueError(f"Losing thrusters {sorted(self.failed)} leaves < 6 DOF "
                             "(see null-space parity rule in README)")
        self.pinv_active = np.linalg.pinv(Ba)
        self.lo = -spec.max_rev_N
        self.hi = spec.max_fwd_N

    def _expand(self, fa):
        f = np.zeros(8)
        f[self.active] = fa
        return f

    def raw(self, w):
        return self._expand(self.pinv_active @ np.asarray(w, float))

    def _max_scale(self, base, delta):
        """Largest s in [0,1] with lo <= base + s*delta <= hi."""
        s = 1.0
        for b, d in zip(base, delta):
            if d > 1e-12:
                s = min(s, (self.hi - b) / d)
            elif d < -1e-12:
                s = min(s, (self.lo - b) / d)
        return max(0.0, s)

    def allocate(self, w_secondary, w_priority=None):
        """
        Priority wrench (balance moments) is allocated first; the secondary wrench
        (pilot translation) is scaled down if needed so the vehicle stays level when
        thrusters saturate. Returns (f, achieved_wrench, scales).
        """
        w_priority = np.zeros(6) if w_priority is None else np.asarray(w_priority, float)
        f_p = self.raw(w_priority)
        s_p = self._max_scale(np.zeros(8), f_p)
        f_p *= s_p
        f_s = self.raw(w_secondary)
        s_s = self._max_scale(f_p, f_s)
        f = f_p + s_s * f_s
        return f, self.B @ f, (s_p, s_s)

    def utilisation(self, f):
        """Fraction of available thrust used by the busiest thruster (0..1+)."""
        return float(np.max(np.where(f >= 0, f / self.hi, f / self.lo)))


# --------------------------------------------------------------------------- null space
def null_space(B, tol=1e-9):
    _, s, vt = np.linalg.svd(B)
    rank = int(np.sum(s > tol))
    return vt[rank:].T          # 8 x (8-rank)


def null_space_options(B, w, spec: ThrusterSpec, cost="power"):
    """
    Every exact solution is f = B+ w + N c (N = null-space basis, 2 columns here).
    The report's 4-thruster configurations (Table 2-2) are exactly the choices of c that
    zero out 4 thrusters.  We enumerate c that zero any pair of thrusters (which, for a
    pure DOF command, automatically zeros 4) plus the c = 0 min-norm case, and rank them.

    cost: "power"        -> ideal momentum-theory power  sum |f|^1.5 (reverse penalised)
          "forward"      -> prefer forward thrust (reverse is weaker on the U01)
          "avoid_bottom" -> minimise thrust on bottom thrusters 3,4,7,8 (R8-P sediment)
    Returns list of (cost, f) sorted best first.
    """
    f0 = np.linalg.pinv(B) @ w
    N = null_space(B)
    cands = [f0]
    for i, j in itertools.combinations(range(8), 2):
        A = N[[i, j], :]
        if abs(np.linalg.det(A)) > 1e-9:
            c = np.linalg.solve(A, -f0[[i, j]])
            cands.append(f0 + N @ c)
    rev_penalty = spec.max_fwd_N / spec.max_rev_N
    bottom = np.array([0, 0, 1, 1, 0, 0, 1, 1], bool)
    out = []
    for f in cands:
        f = np.where(np.abs(f) < 1e-9, 0.0, f)
        if np.any(f > spec.max_fwd_N + 1e-9) or np.any(f < -spec.max_rev_N - 1e-9):
            continue
        mag = np.abs(f) * np.where(f < 0, rev_penalty, 1.0)
        if cost == "power":
            J = float(np.sum(mag ** 1.5))
        elif cost == "forward":
            J = float(np.sum(np.abs(f[f < 0])) * 10 + np.sum(mag ** 1.5) * 1e-3)
        elif cost == "avoid_bottom":
            J = float(np.sum(np.abs(f[bottom])) * 10 + np.sum(mag ** 1.5) * 1e-3)
        else:
            raise ValueError(cost)
        out.append((J, f))
    out.sort(key=lambda t: t[0])
    # de-duplicate
    uniq = []
    for J, f in out:
        if not any(np.allclose(f, g) for _, g in uniq):
            uniq.append((J, f))
    return uniq


# --------------------------------------------------------------------------- ArduSub
ARDUSUB_AXES = ["roll", "pitch", "yaw", "throttle", "forward", "lateral"]

# a_ardusub = T @ w_flu   (signed permutation; ArduSub is FRD: +pitch nose-up,
# +yaw nose-right, +lateral starboard; throttle is +up)
T_FLU_TO_ARDUSUB = np.array([
    # Fx  Fy  Fz  Mx  My  Mz
    [0,  0,  0,  1,  0,  0],    # roll     = Mx
    [0,  0,  0,  0, -1,  0],    # pitch    = -My
    [0,  0,  0,  0,  0, -1],    # yaw      = -Mz
    [0,  0,  1,  0,  0,  0],    # throttle = Fz (up)
    [1,  0,  0,  0,  0,  0],    # forward  = Fx
    [0, -1,  0,  0,  0,  0],    # lateral  = -Fy (starboard)
], dtype=float)


def flu_wrench_to_ardusub_axes(w_flu):
    return T_FLU_TO_ARDUSUB @ np.asarray(w_flu, float)


def ardusub_axes_to_flu_wrench(a):
    return T_FLU_TO_ARDUSUB.T @ np.asarray(a, float)


def ardusub_factor_table(B, failed=()):
    """
    8 x 6 factor table [roll, pitch, yaw, throttle, forward, lateral] for
    add_motor_raw_6dof().  Factors = columns of the pseudo-inverse, expressed in
    ArduSub axes and normalised so the largest |factor| per axis is 1.
    For the healthy symmetric vehicle every entry is exactly +/-1 (= report Table 2-1).
    """
    alloc = Allocator(B, ThrusterSpec(), failed=failed)
    P = np.zeros((8, 6))
    P[alloc.active, :] = alloc.pinv_active
    F = P @ T_FLU_TO_ARDUSUB.T
    F = F / np.max(np.abs(F), axis=0, keepdims=True)
    F[np.abs(F) < 1e-9] = 0.0
    return F


def ardusub_axis_scale(B, spec: ThrusterSpec, factors=None):
    """
    Physical effect of a FULL (+1.0) normalised ArduSub command on each axis, in that
    axis' own units (N*m for roll/pitch/yaw, N for throttle/forward/lateral).
    Used to convert feedforward N*m into the normalised RC command.
    """
    factors = ardusub_factor_table(B) if factors is None else factors
    scale = np.zeros(6)
    for j in range(6):
        o = factors[:, j].copy()
        o /= max(1.0, np.max(np.abs(o)))          # ArduSub-style output normalisation
        f = thrust_from_command(o, spec)
        scale[j] = flu_wrench_to_ardusub_axes(B @ f)[j]
    return scale


def ardusub_mix(factors, u_axes):
    """Emulates AP_Motors6DOF: motor_out = sum(factor*input), scaled to stay in [-1,1]."""
    o = factors @ np.asarray(u_axes, float)
    m = np.max(np.abs(o))
    return o / m if m > 1 else o
