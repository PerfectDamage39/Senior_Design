"""
Robotic arm: joint positions for the 3-D view, and the arm/gripper commands (hand calc pp. 14-16).

Planar serial chain in the vehicle x-z plane, mounted at R (d_OR).
Joint angle 0 deg = hanging straight down, +90 deg = pointing forward; angles accumulate.
"""
# The text above describes the file; Python ignores it when running.

import numpy as np  # Vector math


def forward_kinematics(arm, q_deg):  # Works out where each joint of the arm is, from the joint angles
    """Returns an (n+1) x 3 array: the mount point, then the end of each piece (for drawing)."""
    p = np.asarray(arm.r_R, float)      # Start at the point where the arm attaches to the sub
    joints = [p.copy()]                 # The list of joint positions, starting with the mount
    alpha = 0.0                         # The total angle so far (each joint's angle adds to the ones before it)
    for link, q in zip(arm.links, q_deg):  # For each piece of the arm and its joint angle:
        alpha += np.radians(q)          # Add this joint's angle to the total (in radians)
        d = np.array([np.sin(alpha), 0.0, -np.cos(alpha)])  # The direction the piece points: 0 = straight down, 90 = straight forward
        p = p + link.length * d         # Move along the piece to its far end
        joints.append(p.copy())         # Remember that point
    return np.array(joints)             # Hand back all the points


class ArmStateTracker:  # Keeps track of where the arm was told to go, and where it actually is
    """
    Tracks where the arm actually IS (servos move at a finite speed), given where it
    was COMMANDED, so the 3-D view moves at the same speed as the real arm.
    """

    def __init__(self, arm):  # Runs once, when fly.py creates it
        self.arm = arm                  # The arm settings from vehicle_config.py
        self.q_cmd = [l.stowed_deg for l in arm.links]  # Where each joint has been told to go (starts folded)
        self.q = list(self.q_cmd)       # Where each joint is right now (starts folded too)
        self.gripper_closed = False     # The gripper starts open

    def command(self, i, deg):  # Tells joint i to go to an angle, kept inside its limits
        l = self.arm.links[i]           # That joint's settings
        self.q_cmd[i] = float(np.clip(deg, l.min_deg, l.max_deg))  # The target angle, never past min_deg or max_deg

    def nudge(self, i, ddeg):  # Moves joint i's target by a small amount (the arrow keys do this every frame)
        self.command(i, self.q_cmd[i] + ddeg)  # New target = old target + the nudge

    def stow(self):  # Folds the arm away (Z key)
        for i, l in enumerate(self.arm.links):  # For each joint...
            self.command(i, l.stowed_deg)       # ...target its folded angle

    def update(self, dt):  # Called every frame: moves each joint toward its target at the servos' real speed
        step = self.arm.joint_speed_dps * dt  # How far a servo can move in one frame
        for i in range(len(self.q)):    # For each joint:
            e = self.q_cmd[i] - self.q[i]  # How far it still has to go
            self.q[i] += float(np.clip(e, -step, step))  # Move toward the target, but no more than one frame's worth

    def joints(self):  # Where the arm's joints are right now (for the 3-D view)
        return forward_kinematics(self.arm, self.q)  # Using the tracked (real) angles

    def servo_pwms(self):  # The servo signal for every joint and the gripper, as (channel, signal) pairs
        """(channel, pwm) list for joints/gripper driven from Navigator outputs."""
        out = []                        # The list to fill in
        for l, q in zip(self.arm.links, self.q_cmd):  # For each joint and its target angle:
            if l.servo_channel is not None:  # If fly.py drives this joint's servo...
                out.append((l.servo_channel, int(round(l.pwm_at_zero_deg + l.us_per_deg * q))))  # ...its signal: the 0-degree signal plus the angle's share
        if self.arm.gripper_servo_channel is not None:  # If there's a gripper servo...
            out.append((self.arm.gripper_servo_channel,  # ...add its channel...
                        self.arm.gripper_closed_pwm if self.gripper_closed  # ...with the "closed" signal...
                        else self.arm.gripper_open_pwm))  # ...or the "open" signal
        return out                      # Hand back the list
