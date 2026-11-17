"""
Robotic-arm kinematics -> arm CG, CB and payload point (hand calc pp. 14-16).

Planar serial chain in the vehicle x-z plane, mounted at R (d_OR).
Joint angle 0 deg = hanging straight down, +90 deg = pointing forward; angles accumulate.
If your arm has a base yaw / roll joint, extend `forward_kinematics` - everything
downstream only needs the four outputs (m_arm, V_arm, r_GA, r_BA, r_P).
"""
from __future__ import annotations
from dataclasses import dataclass, field
from typing import List
import numpy as np
from .config import ArmConfig


@dataclass
class ArmGeometry:
    m_arm: float
    V_arm: float
    r_GA: np.ndarray        # arm CG wrt CO  (hand calc d_OGA = d_OR + d_RGA)
    r_BA: np.ndarray        # arm CB wrt CO  (hand calc d_OBA = d_OR + d_RBA)
    r_P: np.ndarray         # gripper / payload point wrt CO (hand calc point P)
    joints: np.ndarray      # (n+1) x 3 joint & tip positions (for plotting)


def forward_kinematics(arm: ArmConfig, q_deg: List[float]) -> ArmGeometry:
    p = np.asarray(arm.r_R, float)
    joints = [p.copy()]
    alpha = 0.0
    m_sum = V_sum = 0.0
    mg = np.zeros(3)
    vb = np.zeros(3)
    for link, q in zip(arm.links, q_deg):
        alpha += np.radians(q)
        d = np.array([np.sin(alpha), 0.0, -np.cos(alpha)])
        cg = p + link.cg_frac * link.length * d
        cb = p + link.cb_frac * link.length * d
        m_sum += link.mass
        V_sum += link.volume
        mg += link.mass * cg
        vb += link.volume * cb
        p = p + link.length * d
        joints.append(p.copy())
    # gripper lumped at the tip P
    m_sum += arm.gripper_mass
    V_sum += arm.gripper_volume
    mg += arm.gripper_mass * p
    vb += arm.gripper_volume * p
    return ArmGeometry(m_sum, V_sum, mg / m_sum, vb / V_sum, p.copy(), np.array(joints))


class ArmStateTracker:
    """
    Tracks where the arm actually IS (servos move at a finite speed), given where it
    was COMMANDED. The balance model uses the tracked angle, so the feedforward ramps
    in at the same rate the arm swings instead of jumping ahead of it.
    """

    def __init__(self, arm: ArmConfig):
        self.arm = arm
        self.q_cmd = [l.stowed_deg for l in arm.links]
        self.q = list(self.q_cmd)
        self.gripper_closed = False

    def command(self, i, deg):
        l = self.arm.links[i]
        self.q_cmd[i] = float(np.clip(deg, l.min_deg, l.max_deg))

    def nudge(self, i, ddeg):
        self.command(i, self.q_cmd[i] + ddeg)

    def stow(self):
        for i, l in enumerate(self.arm.links):
            self.command(i, l.stowed_deg)

    def update(self, dt):
        step = self.arm.joint_speed_dps * dt
        for i in range(len(self.q)):
            e = self.q_cmd[i] - self.q[i]
            self.q[i] += float(np.clip(e, -step, step))

    def set_measured(self, q_deg):
        """Use this instead of update() if the arm reports real joint angles."""
        self.q = list(q_deg)

    def geometry(self) -> ArmGeometry:
        return forward_kinematics(self.arm, self.q)

    def servo_pwms(self):
        """(channel, pwm) list for joints/gripper driven from Navigator outputs."""
        out = []
        for l, q in zip(self.arm.links, self.q_cmd):
            if l.servo_channel is not None:
                out.append((l.servo_channel, int(round(l.pwm_at_zero_deg + l.us_per_deg * q))))
        if self.arm.gripper_servo_channel is not None:
            out.append((self.arm.gripper_servo_channel,
                        self.arm.gripper_closed_pwm if self.gripper_closed
                        else self.arm.gripper_open_pwm))
        return out
