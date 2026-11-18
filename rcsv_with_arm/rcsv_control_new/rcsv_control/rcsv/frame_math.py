"""
ArduSub frame math for the setup tools (tools/generate_ardusub_frame.py, tools/bringup.py).

fly.py does NOT use this file: while driving, ArduSub does all the thruster mixing itself.
This file works out the mixing table ArduSub needs (the "custom frame"), from the thruster
positions and directions in allocation.py (DJH report eqs. 2-1, 2-2).

    wrench  w = [Tx, Ty, Tz, MTx, MTy, MTz]   (FLU: forward, left, up; about CO = CT)
    w = B f   where f = the 8 thruster forces and B is 6 x 8
"""
# The text above describes the file; Python ignores it when running.
# Key words:
#   wrench = the 6 things the thrusters can do to the sub: push x/y/z and twist about x/y/z
#   B      = a 6 x 8 table saying how much each of the 8 thrusters adds to each of those 6
#   FLU / FRD = axes pointing Forward-Left-Up (this project) / Forward-Right-Down (ArduSub)

# ======================================================================== libraries
import numpy as np                       # Vector and matrix math
from .allocation import thruster_geometry  # Where each thruster is and which way it pushes

# ======================================================================== the report's sign table (eqs. 2-1 / 2-2)
REPORT_SIGNS = np.array([                  # For each of the 6 motions, whether each thruster helps (+1) or works against it (-1)
    [+1, +1, +1, +1, -1, -1, -1, -1],   # Tx: forward push
    [-1, +1, +1, -1, -1, +1, +1, -1],   # Ty: sideways push
    [-1, -1, +1, +1, -1, -1, +1, +1],   # Tz: up/down push
    [-1, +1, -1, +1, -1, +1, -1, +1],   # MTx: roll twist
    [+1, +1, -1, -1, -1, -1, +1, +1],   # MTy: pitch twist
    [-1, +1, +1, -1, +1, -1, -1, +1],   # MTz: yaw twist
], dtype=float)                            # Stored as decimals
REPORT_ROW_NAMES = ["x", "y", "z", "θx", "θy", "θz"]  # Short names for those 6 rows (report Table 2-1)

# ======================================================================== ArduSub's axes
ARDUSUB_AXES = ["roll", "pitch", "yaw", "throttle", "forward", "lateral"]  # ArduSub's names and order for its 6 control inputs

# a_ardusub = T @ w_flu   (signed permutation; ArduSub is FRD: +pitch nose-up,
# +yaw nose-right, +lateral starboard; throttle is +up)
T_FLU_TO_ARDUSUB = np.array([              # Translates this project's 6 motions (FLU) into ArduSub's 6 inputs
    # Fx  Fy  Fz  Mx  My  Mz
    [0,  0,  0,  1,  0,  0],    # roll     = Mx: twist about x, same sign
    [0,  0,  0,  0, -1,  0],    # pitch    = -My: twist about y, opposite sign
    [0,  0,  0,  0,  0, -1],    # yaw      = -Mz: twist about z, opposite sign
    [0,  0,  1,  0,  0,  0],    # throttle = Fz (up): push up/down, same sign
    [1,  0,  0,  0,  0,  0],    # forward  = Fx: push forward, same sign
    [0, -1,  0,  0,  0,  0],    # lateral  = -Fy (starboard): push sideways, opposite sign
], dtype=float)                            # Stored as decimals


# ======================================================================== functions
def build_B(layout):  # Builds the 6 x 8 table B: what each thruster does to the sub
    r, u = thruster_geometry(layout)        # Each thruster's position and push direction (with the vehicle's real front)
    B = np.zeros((6, 8))                    # Start with an empty table: 6 rows (motions) by 8 columns (thrusters)
    for i in range(8):                      # For each thruster:
        B[0:3, i] = u[i]                    # Top 3 rows: how much it pushes in x, y, z (its direction)
        B[3:6, i] = np.cross(r[i], u[i])    # Bottom 3 rows: how much it twists the sub (position "cross" direction, like a wrench on a bolt)
    return B                                # Hand back the table


def ardusub_factor_table(B, failed=()):  # Builds the table that tells ArduSub how to mix its 6 inputs into the 8 thrusters
    """
    8 x 6 factor table [roll, pitch, yaw, throttle, forward, lateral] for
    add_motor_raw_6dof(). Factors = columns of the pseudo-inverse, expressed in
    ArduSub axes and normalised so the largest |factor| per axis is 1.
    For the healthy symmetric vehicle every entry is exactly +/-1 (= report Table 2-1).
    """
    failed = set(failed)                    # Numbers of any broken thrusters (e.g. {7})
    active = np.array([(i + 1) not in failed for i in range(8)])  # True for each working thruster
    Ba = B[:, active]                       # The B table without the broken thrusters
    if np.linalg.matrix_rank(Ba) < 6:       # If the working thrusters can no longer produce all 6 motions...
        raise ValueError(f"Losing thrusters {sorted(failed)} leaves < 6 DOF "  # ...stop with an error explaining why
                         "(see null-space parity rule in README)")  # (second half of the message)
    P = np.zeros((8, 6))                    # Empty table: 8 thrusters by 6 motions
    P[active, :] = np.linalg.pinv(Ba)       # The "pseudo-inverse": turns a wanted motion into thruster forces with the least total effort
    F = P @ T_FLU_TO_ARDUSUB.T              # Re-order and re-sign the columns into ArduSub's 6 inputs
    F = F / np.max(np.abs(F), axis=0, keepdims=True)  # Scale each column so its biggest value is exactly 1
    F[np.abs(F) < 1e-9] = 0.0               # Round tiny values to exactly 0
    return F                                # Hand back the 8 x 6 factor table


def corner_names(layout):  # Names each thruster's corner (like "fwd-port-top"), using the vehicle's real front
    """'fwd-port-top' style names of each thruster's corner."""
    r, _ = thruster_geometry(layout)        # Thruster positions (the directions aren't needed, so _)
    return [f"{'fwd' if x > 0 else 'aft'}-{'port' if y > 0 else 'stbd'}-{'top' if z > 0 else 'bot'}"  # A name from the sign of each position...
            for x, y, z in r]               # ...for each of the 8 thrusters


def report_row_label(pattern):  # Given a +/- pattern for the 8 thrusters, says which report Table 2-1 row it is (e.g. "+y")
    """Which report Table 2-1 row (with sign) a +/-1 thruster pattern matches."""
    p = np.sign(np.asarray(pattern, float))  # Reduce each value to just +1, -1 or 0
    for k, name in enumerate(REPORT_ROW_NAMES):  # Check each row of the report's table...
        if np.array_equal(p, REPORT_SIGNS[k]):   # ...if the pattern matches it exactly...
            return "+" + name               # ...it's that motion, positive
        if np.array_equal(p, -REPORT_SIGNS[k]):  # ...if it matches the opposite...
            return "-" + name               # ...it's that motion, negative
    return "?"                              # No match
