"""
Robotic arm: the Modeling/Robot_Arm kinematics and CG, running inside fly.py.

The math (solve_arm, servo_angles, center_of_gravity) is the same as Robot_Arm; it just
reads its lengths and weights from vehicle_config.py (in metres and kg) instead of globals.

Arm frame (Robot_Arm's 2-D frame): origin = servo 1, x along the arm's swing plane,
y measured DOWNWARD from the mount (Robot_Arm plots -y so the arm hangs down).
to_body() places an arm-frame point on the sub: x -> forward (x_sign), y -> down.
"""
# The text above describes the file; Python ignores it when running.

import math         # sin, cos, acos...
import numpy as np  # Vector math

from .config import ARM_PARTS  # The names of the pieces that have weight


# ======================================================================== Robot_Arm math (arm frame, metres)
class ArmGeometry:  # The fixed shape of the arm, worked out once from the settings
    def __init__(self, arm):  # arm = the ArmConfig from vehicle_config.py
        self.cfg = arm                                   # Keep the settings
        self.L1, self.L2, self.L3 = arm.L1, arm.L2, arm.L3  # Link lengths
        self.L12 = math.hypot(self.L1, self.L2)          # Straight line from servo 1 to servo 2 (Robot_Arm L12)
        self.PHI = math.atan(self.L2 / self.L1)          # Angle between L1 and that line (Robot_Arm PHI)
        self.R_MAX = self.L12 + self.L3                  # Furthest the gripper can be from servo 1
        self.R_MIN = math.sqrt((self.L3 - self.L1) ** 2 + self.L2 ** 2)  # Closest (Robot_Arm R_MIN)

    def solve_arm(self, r, theta):  # Robot_Arm solve_arm(): gripper point (r, theta) -> joint angles and points
        c = (r ** 2 + self.L12 ** 2 - self.L3 ** 2) / (2 * r * self.L12)  # Law of cosines
        theta1 = theta + self.PHI + math.acos(max(-1.0, min(1.0, c)))  # Angle of L1 (servo 1's link)
        corner, elbow, end = self.points(theta1, None, r=r, theta=theta)  # Where the bend, servo 2 and gripper are
        theta2 = math.atan2(end[1] - elbow[1], end[0] - elbow[0])  # Angle of L3 (servo 2's link)
        return theta1, theta2, corner, elbow, end        # Same order as Robot_Arm

    def points(self, theta1, theta2, r=None, theta=None):  # Forward kinematics: joint angles -> bend, servo 2, gripper
        corner = (self.L1 * math.cos(theta1), self.L1 * math.sin(theta1))  # End of L1 (bend in bracket)
        elbow = (self.L12 * math.cos(theta1 - self.PHI), self.L12 * math.sin(theta1 - self.PHI))  # End of L2 = servo 2
        if r is not None:                                # From solve_arm: the gripper is where it was asked to be
            end = (r * math.cos(theta), r * math.sin(theta))
        else:                                            # From the tracked servo angles: follow L3 out from servo 2
            end = (elbow[0] + self.L3 * math.cos(theta2), elbow[1] + self.L3 * math.sin(theta2))
        return corner, elbow, end

    def servo_angles(self, theta1, theta2):  # Robot_Arm servo_angles(), in degrees
        a = self.cfg                                     # Settings (the 45 / 225 offsets)
        return (math.degrees(theta1) + a.servo1_offset_deg,
                math.degrees(theta2) + a.servo2_offset_deg - math.degrees(theta1))

    def joint_angles(self, s1_deg, s2_deg):  # The reverse: servo angles -> theta1, theta2 (radians)
        a = self.cfg
        t1 = math.radians(s1_deg - a.servo1_offset_deg)
        return t1, math.radians(s2_deg - a.servo2_offset_deg) + t1

    def parts(self, corner, elbow, end, holding):  # Robot_Arm center_of_gravity()'s list: (name, mass, point)
        """The bracket's weight is split between its two legs in proportion to their lengths."""
        m = self.cfg.mass_kg                             # Weights from the settings
        w_leg1 = m["link1"] * self.L1 / (self.L1 + self.L2)  # Share of the bracket on the L1 leg
        w_leg2 = m["link1"] * self.L2 / (self.L1 + self.L2)  # ...and on the L2 leg
        f = self.cfg.link2_cg_frac                       # Where link 2's CG is along L3
        parts = [
            ("servo1", m["servo1"], (0.0, 0.0)),
            ("link1", w_leg1, (corner[0] / 2, corner[1] / 2)),
            ("link1", w_leg2, ((corner[0] + elbow[0]) / 2, (corner[1] + elbow[1]) / 2)),
            ("servo2", m["servo2"], elbow),
            ("link2", m["link2"], (elbow[0] + f * (end[0] - elbow[0]), elbow[1] + f * (end[1] - elbow[1]))),
            ("gripper", m["gripper"], end),
        ]
        if holding:                                      # Space: something is in the gripper
            parts.append(("payload", m["payload"], end))
        return parts

    def center_of_gravity(self, corner, elbow, end, holding):  # Robot_Arm center_of_gravity()
        """CG of the whole arm and of the moving parts only (everything except servo 1)."""
        parts = self.parts(corner, elbow, end, holding)
        cg_all, w_all = weighted_average([(w, p) for _, w, p in parts])
        cg_moving, w_moving = weighted_average([(w, p) for _, w, p in parts[1:]])
        return cg_all, w_all, cg_moving, w_moving

    def to_body(self, p):  # Arm-frame point -> sub (body) frame point, metres (x fwd, y port, z up)
        x0, y0, z0 = self.cfg.r_R                        # Servo 1's place on the sub
        return np.array([x0 + self.cfg.x_sign * p[0], y0, z0 - p[1]])  # Arm y is downward, sub z is up

    def home(self):  # Robot_Arm's start position (or the one set in vehicle_config.py)
        a = self.cfg
        r0 = a.home_r if a.home_r is not None else math.sqrt(self.L1 ** 2 + (self.L2 + self.L3) ** 2)
        if a.home_theta_deg is not None:
            th0 = math.radians(a.home_theta_deg)
        else:
            th0 = math.radians(math.ceil(math.degrees(math.asin(min(1.0, self.L1 / r0)))))
        return r0, th0


def weighted_average(parts):  # Robot_Arm weighted_average(): [(weight, (x, y)), ...] -> CG and total
    total = sum(w for w, _ in parts)
    cx = sum(w * p[0] for w, p in parts) / total
    cy = sum(w * p[1] for w, p in parts) / total
    return (cx, cy), total


# ======================================================================== live arm state (what fly.py uses)
class ArmController:  # Robot_Arm's Controller, without the matplotlib window
    """
    COMMANDED: the gripper point (r, theta) the operator is steering, and the servo
    angles it needs (sent to the servos). ACTUAL: where the servos really are, moving
    toward the command at joint_speed_dps, so the drawings and CG follow the real arm.
    """

    def __init__(self, arm):
        self.cfg = arm                                   # The arm settings
        self.geo = ArmGeometry(arm)                      # The shape and math
        self.r, self.theta = self.geo.home()             # Commanded gripper point (start = home)
        sol = self.geo.solve_arm(self.r, self.theta)     # Joint angles for it
        if not self._ok(sol):                            # Home must be a pose the arm can actually reach
            raise ValueError("arm home position is outside the reachable / servo range - check vehicle_config.py")
        self.s_cmd = list(self.geo.servo_angles(sol[0], sol[1]))  # Commanded servo angles (deg)
        self.s = list(self.s_cmd)                        # Actual servo angles (start already there)
        self.holding = False                             # Space: carrying a payload
        self.gripper_closed = False                      # G: gripper open / closed
        self.blocked = False                             # True if the last move was refused (shown in the panel)

    # ---- moving the gripper point (arrow keys)
    def _ok(self, sol):  # Same test as Robot_Arm step(), plus the servos' own range
        theta1, theta2, corner = sol[0], sol[1], sol[2]
        if corner[1] < 0:                                # Keep the first link below the mount (theta1 between 0 and 180)
            return False
        s1, s2 = self.geo.servo_angles(theta1, theta2)
        lo, hi = self.cfg.servo_min_deg, self.cfg.servo_max_deg
        return lo - 1e-9 <= s1 <= hi + 1e-9 and lo - 1e-9 <= s2 <= hi + 1e-9

    def _try(self, r, theta):  # Accept the new gripper point only if the arm can get there
        r = min(self.geo.R_MAX, max(self.geo.R_MIN, r))  # Clamp the reach (Robot_Arm: R_MIN to R_MAX)
        theta = min(math.radians(self.cfg.theta_max_deg), max(math.radians(self.cfg.theta_min_deg), theta))
        sol = self.geo.solve_arm(r, theta)
        if self._ok(sol):
            self.r, self.theta = r, theta
            self.s_cmd = list(self.geo.servo_angles(sol[0], sol[1]))
            return True
        self.blocked = True
        return False

    def move(self, theta_rate, reach_rate, dt):  # theta_rate / reach_rate from -1 to +1 (the arrow keys)
        self.blocked = False
        if theta_rate:                                   # Up / Down: swing the gripper point
            self._try(self.r, self.theta + theta_rate * math.radians(self.cfg.theta_rate_dps) * dt)
        if reach_rate:                                   # Right / Left: extend / shorten the reach
            self._try(self.r + reach_rate * self.cfg.reach_rate_mps * dt, self.theta)

    def stow(self):  # Z: back to the home position
        self._try(*self.geo.home())

    def update(self, dt):  # Every frame: move the actual servo angles toward the command at the servo speed
        step = self.cfg.joint_speed_dps * dt
        for i in range(2):
            self.s[i] += float(np.clip(self.s_cmd[i] - self.s[i], -step, step))

    # ---- where things are right now (from the ACTUAL servo angles)
    def pose(self):  # Arm-frame points: servo 1, bend, servo 2, gripper
        t1, t2 = self.geo.joint_angles(*self.s)
        corner, elbow, end = self.geo.points(t1, t2)
        return (0.0, 0.0), corner, elbow, end

    def joints(self):  # Same points on the sub (body frame), for the 3-D view: (4 x 3) array
        return np.array([self.geo.to_body(p) for p in self.pose()])

    def cg_arm_frame(self):  # Robot_Arm's numbers: CG whole, W whole, CG moving, W moving (arm frame, m / kg)
        _, corner, elbow, end = self.pose()
        return self.geo.center_of_gravity(corner, elbow, end, self.holding)

    def parts_body(self):  # Every piece as (name, mass kg, displaced kg, body-frame point) for mass_props.py
        _, corner, elbow, end = self.pose()
        disp = self.cfg.displaced_kg
        out = []
        for name, m, p in self.geo.parts(corner, elbow, end, self.holding):
            share = m / self.cfg.mass_kg[name] if self.cfg.mass_kg[name] else 1.0  # The bracket is split in two
            out.append((name, m, disp.get(name, 0.0) * share, self.geo.to_body(p)))
        return out

    def home_parts_body(self):  # The same list with the arm at home and no payload (for the auto-neutral trim)
        saved = (self.s, self.holding)
        r0, th0 = self.geo.home()
        sol = self.geo.solve_arm(r0, th0)
        self.s, self.holding = list(self.geo.servo_angles(sol[0], sol[1])), False
        try:
            return self.parts_body()
        finally:
            self.s, self.holding = saved

    # ---- servo signals
    def servo_pwms(self):  # (channel, pwm) list for the Navigator: the two arm servos and the gripper
        a = self.cfg
        out = []
        if a.output == "navigator":
            per_deg = (a.pwm_at_180deg - a.pwm_at_0deg) / 180.0
            for ch, s in ((a.servo1_channel, self.s_cmd[0]), (a.servo2_channel, self.s_cmd[1])):
                if ch is not None:
                    out.append((ch, int(round(a.pwm_at_0deg + per_deg * s))))
        if a.gripper_servo_channel is not None:          # The gripper is on the Navigator in every output mode
            out.append((a.gripper_servo_channel, a.gripper_closed_pwm if self.gripper_closed else a.gripper_open_pwm))
        return out

    def serial_line(self):  # Robot_Arm's Arduino message: "s1,s2\n" in degrees
        return f"{self.s_cmd[0]:.1f},{self.s_cmd[1]:.1f}\n"


class SerialArmLink:  # Robot_Arm's Arduino connection (only used when output = "serial")
    def __init__(self, port, baud):
        import serial                                    # pyserial
        self.sport = serial.serial_for_url(port, baudrate=baud, timeout=1)  # COMx, /dev/tty..., or socket://host:port
        self.last = None
        if not port.startswith(("socket://", "rfc2217://")):  # A USB Arduino resets when the port opens...
            import time
            time.sleep(2)                                # ...so wait for it, like Robot_Arm does

    def send(self, line):  # Only sends when the angles changed
        if line != self.last:
            self.sport.write(line.encode())
            self.last = line

    def close(self):
        self.sport.close()
