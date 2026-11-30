"""
Live 3-D view of the sub for the operator

  Draws a 3-D wireframe of the frame with thrusters T1-T8 inside the display's 3-D panel,
with each thruster shown as a numbered circle (1-8), plus the live robot arm and the
whole vehicle's CG and CB (fly.py fills in arm_pts and markers every frame).
"""
# The text above describes the file; Python ignores it when running.

import itertools    # Tools for looping over combinations; used to find the box's edges
import numpy as np  # Math on vectors and matrices, used everywhere in 3-D drawing
from .allocation import thruster_geometry, box_corners  # From rcsv/allocation.py: thruster positions/directions and the frame's corners

# ======================================================================== colors (Red, Green, Blue)
BG = (8, 30, 52)            # Dark navy background of the 3-D view
FRAME = (170, 200, 220)     # Light blue-grey for the frame lines and thruster outlines
TEXT = (200, 230, 255)      # The thruster numbers
DIM = (110, 140, 165)       # Muted color (labels)
ARM = (235, 90, 80)         # The robot arm (red, like Robot_Arm's plot)


# ======================================================================== rotation math
def rot_world(roll, pitch, yaw):  # Builds a "rotation matrix": a 3x3 grid of numbers that turns the sub's points to match its roll, pitch and yaw
    """Body (report frame) -> render world, from ArduSub FRD Euler angles."""
    cr, sr, cp, sp, cy, sy = (np.cos(roll), np.sin(roll), np.cos(pitch),  # Cosine and sine of each angle, worked out once...
                              np.sin(pitch), np.cos(yaw), np.sin(yaw))    # ...because the matrix below uses them many times
    R = np.array([[cp * cy, sr * sp * cy - cr * sy, cr * sp * cy + sr * sy],  # The standard rotation for yaw, then pitch, then roll (row 1)
                  [cp * sy, sr * sp * sy + cr * cy, cr * sp * sy - sr * cy],  # (row 2)
                  [-sp, sr * cp, cr * cp]])                                    # (row 3)
    S = np.diag([1.0, -1.0, -1.0])  # A "flip" matrix: keeps x, flips y and z (ArduSub's down/right axes become up/left)
    return S @ R @ S                # Flip, rotate, flip back, so the rotation works in the drawing's up/left axes (@ means matrix multiply)


# ======================================================================== the 3-D view
class Viz:  # Everything needed to draw the 3-D model of the sub
    W, H = 1180, 680        # Reference window size: draw_scene scales the zoom from this, and _screen uses H
    VIEW_W = 780            # Reference width of the 3-D view, also used to scale the zoom
    NEAR = 0.05             # Anything closer than 5 cm in front of the 3-D camera isn't drawn (avoids dividing by ~0)

    def __init__(self, pg, screen, cfg, floor_depth= None):  # Runs once, when fly.py creates the 3-D view
        # floor_depth is still accepted (fly.py may pass it) but isn't used: there is no pool floor
        self.pg = pg                # Keep pygame for drawing
        self.screen = screen        # The surface to draw on (draw_scene replaces this with your display's window each frame)
        self.font = pg.font.SysFont("monospace", 14)    # Normal font (default for _text)
        self.small = pg.font.SysFont("monospace", 12)   # Small font (the thruster numbers)
        self.r, self.u = thruster_geometry(cfg.layout)  # r = where each of the 8 thrusters sits on the sub, u = which way each one pushes (u isn't drawn)
        self.corners = box_corners(cfg.layout)          # The 8 corners of the sub's box-shaped frame
        self.edges = [(i, j) for i, j in itertools.combinations(range(8), 2)        # Try every pair of corners, and keep the pair as an edge...
                      if np.sum(self.corners[i] != self.corners[j]) == 1]          # ...if the two corners differ in exactly one direction (x, y or z)
        self.arm_pts = None         # The robot arm's joint positions (fly.py fills these in)
        self.markers = []           # Points to mark, as (body point, color, label, vertical line) - CG, CB, payload
        self.az = np.radians(215.0)      # camera azimuth (behind, starboard side): the 3-D camera's angle around the sub
        self.el = np.radians(22.0)  # The 3-D camera's height angle: 22 degrees above the sub, looking down
        self.dist = 1.9             # How far the 3-D camera sits from the sub (metres); lower = bigger model
        self.chase = False          # False = camera stays put; True = camera turns with the sub's heading (V key)
        self.f = 650.0              # "Focal length": how zoomed-in the 3-D view is (draw_scene sets this each frame)
        self.view = (0, 0, self.VIEW_W, self.H)        # where the 3-D scene is drawn (draw_scene changes this to your 3-D panel)

    # ------------------------------------------------------------------ camera
    def orbit(self, d_az, d_el, dt):  # Called every frame by fly.py with the arrow keys: turns the 3-D camera around the sub
        self.az += d_az * np.radians(90) * dt  # Left/right arrows: swing around the sub at 90 degrees per second
        self.el = float(np.clip(self.el + d_el * np.radians(60) * dt,  # Up/down arrows: raise or lower the camera at 60 degrees per second...
                                np.radians(-60), np.radians(80)))       # ...but never below -60 or above 80 degrees

    def _camera(self, target, heading):  # Works out where the 3-D camera is and which way it faces
        az = self.az + (heading if self.chase else 0.0)  # In chase mode, add the sub's heading so the camera stays behind it
        off = self.dist * np.array([np.cos(self.el) * np.cos(az),   # Camera's offset from the sub: a point on a sphere around it,
                                    np.cos(self.el) * np.sin(az), np.sin(self.el)])  # set by the two angles (like longitude and latitude)
        cam = target + off          # The camera's position: the sub's position plus that offset
        fwd = (target - cam) / np.linalg.norm(target - cam)  # Direction the camera looks: straight at the sub (made 1 unit long)
        right = np.cross(fwd, [0, 0, 1.0])  # The camera's "right" direction: at right angles to both "forward" and straight up
        right /= np.linalg.norm(right)      # Make it 1 unit long
        up = np.cross(right, fwd)           # The camera's own "up": at right angles to both right and forward
        self._cam = (cam, fwd, right, up)   # Save the camera's position and its three directions for the drawing functions

    def _to_cam(self, P):  # Converts 3-D points from the world into the camera's point of view
        cam, fwd, right, up = self._cam     # The camera's position and directions
        d = np.atleast_2d(P) - cam          # Each point's offset from the camera (atleast_2d makes one point work like a list of one)
        return np.stack([d @ right, d @ up, d @ fwd], axis=1)  # How far each point is to the right, up, and in front of the camera

    def _screen(self, C):  # Turns camera-view points into pixel positions inside the 3-D panel (perspective)
        vx, vy, vw, vh = self.view          # The 3-D panel's position and size
        cx, cy = vx + vw / 2, vy + vh / 2 - 20 * vh / self.H  # The panel's center, nudged slightly upward
        return np.stack([cx + self.f * C[:, 0] / C[:, 2], cy - self.f * C[:, 1] / C[:, 2]], axis=1)  # Divide by distance: far things shrink toward the center (minus for y because screen y grows downward)

    def _seg(self, a, b, color, width=1):  # Draws one 3-D line from point a to point b
        """Draw a world-space segment, clipped at the near plane."""
        C = self._to_cam(np.array([a, b]))  # Both ends in the camera's point of view
        za, zb = C[0, 2], C[1, 2]           # How far in front of the camera each end is
        if za < self.NEAR and zb < self.NEAR:  # If both ends are behind the camera (or nearly)...
            return                          # ...the line can't be seen, so skip it
        if za < self.NEAR:                  # If only end a is behind the camera...
            C[0] = C[0] + (C[1] - C[0]) * (self.NEAR - za) / (zb - za)  # ...slide it along the line until it's just in front
        elif zb < self.NEAR:                # If only end b is behind the camera...
            C[1] = C[1] + (C[0] - C[1]) * (self.NEAR - zb) / (za - zb)  # ...slide it forward the same way
        S = self._screen(C)                 # Both ends as pixel positions
        if np.all(np.abs(S) < 1e5):         # If the pixel positions are sensible (not huge numbers)...
            self.pg.draw.line(self.screen, color, S[0], S[1], width)  # ...draw the line

    def _pt(self, p):  # Turns one 3-D point into a pixel position, or None if it's behind the camera
        C = self._to_cam(np.asarray(p))     # The point in the camera's point of view
        if C[0, 2] < self.NEAR:             # If it's behind (or too close to) the camera...
            return None                     # ...it can't be drawn
        return self._screen(C)[0]           # Otherwise hand back its pixel position

    def _text(self, s, pos, color=TEXT, font=None):  # Writes text at a pixel position
        self.screen.blit((font or self.font).render(s, True, color), pos)  # Make the text picture (normal font unless one is given) and paste it

    # ------------------------------------------------------------------ main draw
    def draw_scene(self, surface, rect, eul, pos_ned, motors, load_body=None):  # Called by your display every frame: draws the 3-D sub inside your 3-D panel
        # motors and load_body are still accepted because your display passes them, but they aren't drawn
        """Just the 3-D sub view, drawn inside `rect` (x, y, w, h) of `surface`."""
        x, y, w, h = rect                   # Your 3-D panel's position and size
        self.screen = surface               # Draw on the window your display is using
        self.view = (x, y, w, h)            # Center the 3-D view in your panel
        self.f = 650.0 * min(w / self.VIEW_W, h / self.H) * 1.25  # Zoom to fit: scale by how much smaller your panel is than the reference, then 25% bigger
        surface.set_clip(rect)              # Only allow drawing inside your panel (3-D lines can poke out past it)
        self.pg.draw.rect(surface, BG, rect)  # Fill the panel with the dark navy background
        self._scene(eul, pos_ned)           # Draw the 3-D sub
        surface.set_clip(None)              # Allow drawing anywhere again

    def _scene(self, eul, pos_ned):  # Draws the 3-D sub itself: arm, frame, numbered thrusters
        pg = self.pg                        # Shorter name for pygame
        R = rot_world(*eul)                 # Rotation matrix for the sub's current roll, pitch and yaw
        pos = np.array([pos_ned[0], -pos_ned[1], -pos_ned[2]])        # NED -> render world: flip east to west and down to up (always 0, 0, 0 on the real sub)
        heading = -eul[2]                   # Heading in the drawing's axes (flipped because y points west here)
        self._camera(pos, heading)          # Place the 3-D camera looking at the sub

        world = lambda pb: pos + R @ np.asarray(pb)  # Tiny helper: turns a point on the sub (pb) into a world point, by rotating it and adding the sub's position
        # arm (live, from the tracked servo angles)
        if self.arm_pts is not None:        # If fly.py gave the arm's joints...
            for a, b in zip(self.arm_pts[:-1], self.arm_pts[1:]):  # ...take each joint with the next one...
                self._seg(world(a), world(b), ARM, 3)  # ...and draw the arm piece between them, 3 pixels thick
            for j in self.arm_pts[:-1]:     # A dot on each joint (servo 1, the bend, servo 2)
                p = self._pt(world(j))
                if p is not None:
                    pg.draw.circle(self.screen, ARM, p, 3)

        # frame
        for i, j in self.edges:             # Each of the frame box's 12 edges...
            self._seg(world(self.corners[i]), world(self.corners[j]), FRAME, 2)  # ...drawn as a light grey line, 2 pixels thick

        # thrusters (number circles)
        for i in range(8):                  # For each of the 8 thrusters:
            c = world(self.r[i])            # Where it is in the world
            p = self._pt(c)                 # Where that is on screen
            if p is None:                   # If it's behind the camera...
                continue                    # ...skip to the next thruster
            pg.draw.circle(self.screen, (60, 90, 120), p, 9)  # Draw the thruster as a filled circle
            pg.draw.circle(self.screen, FRAME, p, 9, 1)       # With a thin outline
            self._text(str(i + 1), (p[0] - 4, p[1] - 8), TEXT, self.small)  # And its number (1 to 8) on top

        # CG / CB / payload markers, drawn last so they sit on top
        for pb, color, label, vline in self.markers:  # Each marker fly.py asked for...
            c = world(pb)                   # ...where it is in the world (the sub's tilt moves it)
            if vline:                       # A short TRUE-vertical line: if CG and CB lines aren't in line, the sub wants to tilt
                self._seg(c, c + np.array([0.0, 0.0, 0.18 * vline]), color, 1)
            p = self._pt(c)
            if p is None:
                continue
            pg.draw.circle(self.screen, color, p, 6, 2)
            pg.draw.circle(self.screen, color, p, 2)
            if label:                       # CB label above the marker, CG below, so they don't overlap
                self._text(label, (p[0] + 8, p[1] - (18 if vline > 0 else -2)), color, self.small)
