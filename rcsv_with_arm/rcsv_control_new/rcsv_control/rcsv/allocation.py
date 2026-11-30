"""
Thruster positions and frame shape for the RCSV 8-thruster octant layout.

Used by viz.py to draw the 3-D model: where each thruster sits (r), which way it
pushes (u), and the 8 corners of the frame box. Implements the geometry from the
DJH report sec. 2.2.1 (eq. 2-1) and hand calc p. 3.
"""
# The text above describes the file; Python ignores it when running.

# ======================================================================== libraries
import itertools                        # Used to list every corner of the box
import numpy as np                      # Vector and matrix math

# ======================================================================== sign tables
# Push signs from report eq. 2-1 (thrusters 1..8): whether each thruster pushes the + or - way
REPORT_SIGNS = np.array([                  # One row per push direction, one column per thruster
    [+1, +1, +1, +1, -1, -1, -1, -1],   # Tx: forward push. Thrusters 1-4 push forward, 5-8 push backward
    [-1, +1, +1, -1, -1, +1, +1, -1],   # Ty: sideways push
    [-1, -1, +1, +1, -1, -1, +1, +1],   # Tz: up/down push
], dtype=float)                            # Stored as decimals so it can be used in math

# Corner (octant) of each thruster, from the hand calc p.3 sketch:
# 1 fwd-port-top, 2 fwd-stbd-top, 3 fwd-stbd-bot, 4 fwd-port-bot,
# 5 aft-port-top, 6 aft-stbd-top, 7 aft-stbd-bot, 8 aft-port-bot
CORNER_SIGNS = np.array([                  # Which corner each thruster sits at: (+/- forward, +/- left, +/- up)
    [+1, +1, +1], [+1, -1, +1], [+1, -1, -1], [+1, +1, -1],  # Thrusters 1-4: the front corners
    [-1, +1, +1], [-1, -1, +1], [-1, -1, -1], [-1, +1, -1],  # Thrusters 5-8: the back corners
], dtype=float)                            # Stored as decimals

# ======================================================================== which side is the front
# Rotation (about vertical z) taking a REPORT-frame vector into the VEHICLE frame, where
# vehicle x = the face that is now the front, vehicle y = its left, z = up.
FRONT_ROT = {                              # Lets you choose which side of the frame is the "front" without re-measuring everything
    "+x": np.eye(3),                       # The report's front is the front: no turn
    "-x": np.array([[-1, 0, 0], [0, -1, 0], [0, 0, 1]], float),  # The back is the front: turn 180 degrees
    "+y": np.array([[0, 1, 0], [-1, 0, 0], [0, 0, 1]], float),   # The left side is the front: turn 90 degrees
    "-y": np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]], float),   # The right side is the front: turn 90 degrees the other way
}                                          # (end of the list of turns)


def front_rotation(layout):  # Looks up the turn for the front chosen in the vehicle settings
    if layout.front not in FRONT_ROT:       # If the setting isn't one of "+x", "-x", "+y" or "-y"...
        raise ValueError(f"layout.front must be one of {list(FRONT_ROT)}, got {layout.front!r}")  # ...stop with a clear error message
    return FRONT_ROT[layout.front]          # Hand back the matching turn


# ======================================================================== functions used by viz.py
def thruster_geometry(layout):  # Works out where each thruster is (r) and which way it pushes (u)
    """r (8x3) positions and u (8x3) unit thrust directions, with x = the vehicle's actual front."""
    if layout.positions_override is not None and layout.directions_override is not None:  # If exact positions and directions were typed into the settings...
        r = np.asarray(layout.positions_override, float)   # ...use those positions as they are
        u = np.asarray(layout.directions_override, float)  # ...and those directions
        u = u / np.linalg.norm(u, axis=1, keepdims=True)   # ...made exactly 1 unit long each (only the direction matters)
        return r, u                         # ...and skip the calculation below
    g, th, ph = np.radians([layout.gamma_deg, layout.theta_deg, layout.phi_deg])  # The thruster mounting angles from the settings, in radians
    d1 = np.array([layout.l / 2, layout.w / 2, layout.h / 2])                 # report d1: from the center to a corner of the thruster box (half the length, width, height)
    d2 = layout.d_p * np.array([np.cos(ph) * np.sin(th),                        # report d2: the extra offset from that corner to the thruster itself,
                                np.cos(ph) * np.cos(th), np.sin(ph)])           # d_p long, pointing in a direction set by two angles
    d = d1 + d2                             # Distance from the center to one thruster, in each direction
    u_generic = np.array([np.cos(g) * np.cos(th), np.cos(g) * np.sin(th), np.sin(g)])  # Which way one thruster pushes, from its mounting angles
    r = CORNER_SIGNS * d                    # Each thruster's position: the same distances, with signs for its corner
    u = REPORT_SIGNS.T * u_generic          # Each thruster's push direction: the same direction, with signs from the report (.T = one row per thruster)
    Rf = front_rotation(layout)             # The turn for the chosen front
    return r @ Rf.T, u @ Rf.T               # Turn every position and direction, and hand them back (@ = matrix multiply)


def box_corners(layout):  # Works out the 8 corners of the frame box (used by viz.py to draw it)
    """8 corners of the l x w x h thruster box (for drawing)."""
    half = np.array([layout.l / 2, layout.w / 2, layout.h / 2])  # Half the box's length, width and height
    c = np.array(list(itertools.product((1, -1), repeat=3))) * half  # Every mix of + and - in x, y, z (8 of them), times those halves
    return c @ front_rotation(layout).T     # Turned for the vehicle's real front
