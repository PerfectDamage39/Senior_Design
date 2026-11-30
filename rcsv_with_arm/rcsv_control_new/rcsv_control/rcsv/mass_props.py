"""
Live centre of gravity (CG) and centre of buoyancy (CB) of the whole sub, arm included.

Body frame (same as the rest of the program): x forward, y port, z up, origin = CO, metres.
Weights in kg, buoyancy in kg of water pushed aside ("displaced_kg").
"""
# The text above describes the file; Python ignores it when running.

import math                         # atan2
from dataclasses import dataclass   # A bundle of named results
import numpy as np                  # Vector math

G = 9.80665  # m/s^2


@dataclass
class MassProps:  # Everything the arm panel shows about balance
    mass: float                # kg  everything (hull + arm + payload)
    displaced: float           # kg  of water pushed aside (total buoyancy)
    cg: np.ndarray             # m   centre of gravity
    cb: np.ndarray             # m   centre of buoyancy
    arm_cg: np.ndarray         # m   CG of the arm alone (incl. payload)
    net_buoyancy_kgf: float    # +   floats up, - sinks (what heave trim has to cancel)
    pitch_moment_nm: float     # +   nose-down moment ArduSub has to hold to stay level
    roll_moment_nm: float      # +   port-side-up moment ArduSub has to hold to stay level
    passive_pitch_deg: float   # +   nose down: how far it would tilt with the thrusters off (neutral buoyancy)
    passive_roll_deg: float    # +   port side up
    stable: bool               # CB far enough above CG that it rights itself


def compute(hull, arm_parts, auto_neutral_parts=None):  # hull = HullMassConfig; arm_parts = ArmController.parts_body()
    """auto_neutral_parts: the arm parts at home with no payload, used when hull.displaced_kg is None."""
    m_arm = sum(m for _, m, _, _ in arm_parts)
    arm_cg = (sum(m * p for _, m, _, p in arm_parts) / m_arm) if m_arm else np.zeros(3)
    hull_cg, hull_cb = np.asarray(hull.cg, float), np.asarray(hull.cb, float)

    b_hull = hull.displaced_kg  # Buoyancy of the sub without the arm
    if b_hull is None:          # Auto: neutral with the arm at home and no payload
        ref = auto_neutral_parts if auto_neutral_parts is not None else arm_parts
        b_hull = hull.mass_kg + sum(m - d for _, m, d, _ in ref)

    mass = hull.mass_kg + m_arm
    cg = (hull.mass_kg * hull_cg + m_arm * arm_cg) / mass
    disp = b_hull + sum(d for _, _, d, _ in arm_parts)
    cb = (b_hull * hull_cb + sum(d * p for _, _, d, p in arm_parts)) / disp if disp > 0 else hull_cb.copy()

    # Moments about CO with the sub level (gravity straight down in the body frame):
    # weight m g down at CG, buoyancy b g up at CB.  +pitch about +y = nose down; +roll about +x = port up.
    pitch = G * (mass * cg[0] - disp * cb[0])
    roll = G * (disp * cb[1] - mass * cg[1])
    # Thrusters off, it settles where weight and buoyancy line up: tan(angle) = moment / righting lever
    lever = disp * cb[2] - mass * cg[2]
    ppitch = math.degrees(math.atan2(mass * cg[0] - disp * cb[0], lever))
    proll = math.degrees(math.atan2(disp * cb[1] - mass * cg[1], lever))
    return MassProps(mass, disp, cg, cb, arm_cg, disp - mass, pitch, roll, ppitch, proll, lever > 0)
