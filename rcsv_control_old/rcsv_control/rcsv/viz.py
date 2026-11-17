"""
Live 3-D view of the sub for fly.py (pygame, no extra libraries).

  left:  3-D wireframe of the frame with thrusters T1-T8. Arrows = thrust ON the vehicle
         (green forward, red reverse, length ~ command, same convention as report
         Table 2-1), front face in yellow, pool-floor grid and shadow for motion/depth.
  right: attitude indicator (artificial horizon), depth gauge, 8 thruster bars, status.

Render world frame: x = north, y = west, z = up (right-handed). Body points are in the
report frame (x fwd, y port, z up), so body->world is just S*R_ned*S with S = diag(1,-1,-1).
"""
from __future__ import annotations
import itertools
import numpy as np
from .allocation import thruster_geometry, box_corners

BG = (8, 30, 52)
GRID = (30, 70, 100)
SHADOW = (5, 18, 32)
FRAME = (170, 200, 220)
FRONT = (255, 210, 70)
GREEN = (70, 220, 120)
RED = (240, 90, 80)
TEXT = (200, 230, 255)
WARN = (255, 140, 120)
DIM = (110, 140, 165)
PANEL = (12, 38, 62)

def rot_world(roll, pitch, yaw):
    """Body (report frame) -> render world, from ArduSub FRD Euler angles."""
    cr, sr, cp, sp, cy, sy = (np.cos(roll), np.sin(roll), np.cos(pitch),
                              np.sin(pitch), np.cos(yaw), np.sin(yaw))
    R = np.array([[cp * cy, sr * sp * cy - cr * sy, cr * sp * cy + sr * sy],
                  [cp * sy, sr * sp * sy + cr * cy, cr * sp * sy - sr * cy],
                  [-sp, sr * cp, cr * cp]])
    S = np.diag([1.0, -1.0, -1.0])
    return S @ R @ S


def _hull(pts):
    """Convex hull (monotone chain) of 2-D points."""
    pts = sorted(map(tuple, pts))
    if len(pts) < 3:
        return pts
    cross = lambda o, a, b: (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lo, up = [], []
    for p in pts:
        while len(lo) >= 2 and cross(lo[-2], lo[-1], p) <= 0:
            lo.pop()
        lo.append(p)
    for p in reversed(pts):
        while len(up) >= 2 and cross(up[-2], up[-1], p) <= 0:
            up.pop()
        up.append(p)
    return lo[:-1] + up[:-1]


class Viz:
    W, H = 1180, 680
    VIEW_W = 780
    NEAR = 0.05

    def __init__(self, pg, screen, cfg, floor_depth=6.0):
        self.pg = pg
        self.screen = screen
        self.font = pg.font.SysFont("monospace", 14)
        self.small = pg.font.SysFont("monospace", 12)
        self.big = pg.font.SysFont("monospace", 16, bold=True)
        self.r, self.u = thruster_geometry(cfg.layout)
        self.corners = box_corners(cfg.layout)
        self.edges = [(i, j) for i, j in itertools.combinations(range(8), 2)
                      if np.sum(self.corners[i] != self.corners[j]) == 1]
        self.arm_pts = None
        self.floor = floor_depth
        self.az = np.radians(215.0)      # camera azimuth (behind, starboard side)
        self.el = np.radians(22.0)
        self.dist = 1.9
        self.chase = False
        self.f = 650.0
        self.view = (0, 0, self.VIEW_W, self.H)        # where the 3-D scene is drawn

    # ------------------------------------------------------------------ camera
    def orbit(self, d_az, d_el, dt):
        self.az += d_az * np.radians(90) * dt
        self.el = float(np.clip(self.el + d_el * np.radians(60) * dt,
                                np.radians(-60), np.radians(80)))

    def _camera(self, target, heading):
        az = self.az + (heading if self.chase else 0.0)
        off = self.dist * np.array([np.cos(self.el) * np.cos(az),
                                    np.cos(self.el) * np.sin(az), np.sin(self.el)])
        cam = target + off
        fwd = (target - cam) / np.linalg.norm(target - cam)
        right = np.cross(fwd, [0, 0, 1.0])
        right /= np.linalg.norm(right)
        up = np.cross(right, fwd)
        self._cam = (cam, fwd, right, up)

    def _to_cam(self, P):
        cam, fwd, right, up = self._cam
        d = np.atleast_2d(P) - cam
        return np.stack([d @ right, d @ up, d @ fwd], axis=1)

    def _screen(self, C):
        vx, vy, vw, vh = self.view
        cx, cy = vx + vw / 2, vy + vh / 2 - 20 * vh / self.H
        return np.stack([cx + self.f * C[:, 0] / C[:, 2], cy - self.f * C[:, 1] / C[:, 2]], axis=1)

    def _seg(self, a, b, color, width=1):
        """Draw a world-space segment, clipped at the near plane."""
        C = self._to_cam(np.array([a, b]))
        za, zb = C[0, 2], C[1, 2]
        if za < self.NEAR and zb < self.NEAR:
            return
        if za < self.NEAR:
            C[0] = C[0] + (C[1] - C[0]) * (self.NEAR - za) / (zb - za)
        elif zb < self.NEAR:
            C[1] = C[1] + (C[0] - C[1]) * (self.NEAR - zb) / (za - zb)
        S = self._screen(C)
        if np.all(np.abs(S) < 1e5):
            self.pg.draw.line(self.screen, color, S[0], S[1], width)

    def _pt(self, p):
        C = self._to_cam(np.asarray(p))
        if C[0, 2] < self.NEAR:
            return None
        return self._screen(C)[0]

    def _text(self, s, pos, color=TEXT, font=None):
        self.screen.blit((font or self.font).render(s, True, color), pos)

    # ------------------------------------------------------------------ main draw
    def draw(self, eul, pos_ned, motors, lines, help_lines, load_body=None, depth=None,
             banner=None):
        """Original full-window layout (3-D view left, panel right)."""
        pg = self.pg
        self.screen.fill(BG)
        self.view, self.f = (0, 0, self.VIEW_W, self.H), 650.0
        self._scene(eul, pos_ned, motors, load_body)
        if banner:
            pg.draw.rect(self.screen, (90, 40, 30), (10, 10, self.VIEW_W - 20, 34))
            self._text(banner, (22, 18), (255, 220, 120), self.big)
        for k, s in enumerate(help_lines):
            self._text(s, (10, self.H - 40 + 18 * k), DIM, self.small)
        self._panel(eul, depth, motors, lines)
        pg.display.flip()

    def draw_scene(self, surface, rect, eul, pos_ned, motors, load_body=None):
        """Just the 3-D sub view, drawn inside `rect` (x, y, w, h) of `surface`."""
        x, y, w, h = rect
        self.screen = surface
        self.view = (x, y, w, h)
        self.f = 650.0 * min(w / self.VIEW_W, h / self.H) * 1.25
        surface.set_clip(rect)
        self.pg.draw.rect(surface, BG, rect)
        self._scene(eul, pos_ned, motors, load_body)
        surface.set_clip(None)

    def _scene(self, eul, pos_ned, motors, load_body=None):
        pg = self.pg
        R = rot_world(*eul)
        pos = np.array([pos_ned[0], -pos_ned[1], -pos_ned[2]])        # NED -> render world
        heading = -eul[2]
        self._camera(pos, heading)

        # pool floor grid (follows the sub so it never runs out)
        if self.floor is not None:
            # floor sits under the LOWEST point of the vehicle (frame or hanging arm)
            low = -np.min(self.corners[:, 2])
            if self.arm_pts is not None:
                low = max(low, -np.min(self.arm_pts[:, 2]))
            zf = -self.floor - low
            gx, gy = np.round(pos[0]), np.round(pos[1])
            for k in range(-12, 13):
                self._seg((gx + k, gy - 12, zf), (gx + k, gy + 12, zf), GRID)
                self._seg((gx - 12, gy + k, zf), (gx + 12, gy + k, zf), GRID)
            sh = [self._pt((p[0], p[1], zf)) for p in (pos + self.corners @ R.T)]
            if all(s is not None for s in sh):
                pg.draw.polygon(self.screen, SHADOW, _hull(np.array(sh)))

        world = lambda pb: pos + R @ np.asarray(pb)
        # arm (stowed) and any load
        if self.arm_pts is not None:
            for a, b in zip(self.arm_pts[:-1], self.arm_pts[1:]):
                self._seg(world(a), world(b), DIM, 3)
        if load_body is not None:
            p = self._pt(world(load_body))
            if p is not None:
                pg.draw.circle(self.screen, (255, 160, 60), p, 9)
                self._text("1 kg", (p[0] + 12, p[1] - 8), (255, 190, 120), self.small)
        # frame
        for i, j in self.edges:
            front = self.corners[i][0] > 0 and self.corners[j][0] > 0
            self._seg(world(self.corners[i]), world(self.corners[j]),
                      FRONT if front else FRAME, 3 if front else 2)
        nose = world((self.corners[0][0] + 0.18, 0, 0))
        self._seg(world((self.corners[0][0], 0, 0)), nose, FRONT, 3)
        # thrusters + thrust arrows
        for i in range(8):
            c = world(self.r[i])
            p = self._pt(c)
            if p is None:
                continue
            m = float(np.clip(motors[i], -1, 1))
            if abs(m) > 0.02:
                tip = c + (R @ self.u[i]) * 0.35 * m          # force on the vehicle
                col = GREEN if m > 0 else RED
                self._seg(c, tip, col, 4)
                pt = self._pt(tip)
                if pt is not None:
                    pg.draw.circle(self.screen, col, pt, 4)
            pg.draw.circle(self.screen, (60, 90, 120), p, 9)
            pg.draw.circle(self.screen, FRAME, p, 9, 1)
            self._text(str(i + 1), (p[0] - 4, p[1] - 8), TEXT, self.small)

    # ------------------------------------------------------------------ right panel
    def _panel(self, eul, depth, motors, lines):
        pg = self.pg
        x0 = self.VIEW_W
        pg.draw.rect(self.screen, PANEL, (x0, 0, self.W - x0, self.H))
        # attitude indicator
        cx, cy, rad = x0 + 120, 120, 90
        roll, pitch = eul[0], eul[1]
        n = np.array([-np.sin(roll), -np.cos(roll)])                   # sky-side normal (screen)
        c0 = np.array([cx, cy]) - n * (np.degrees(pitch) * 2.0)        # 2 px per degree
        pg.draw.circle(self.screen, (60, 130, 200), (cx, cy), rad)
        poly = []
        ang = np.linspace(0, 2 * np.pi, 97)
        ring = np.stack([cx + rad * np.cos(ang), cy + rad * np.sin(ang)], 1)
        side = (ring - c0) @ n
        for k in range(len(ring) - 1):
            a, b, sa, sb = ring[k], ring[k + 1], side[k], side[k + 1]
            if sa < 0:
                poly.append(a)
            if (sa < 0) != (sb < 0):
                poly.append(a + (b - a) * sa / (sa - sb))
        if len(poly) >= 3:
            pg.draw.polygon(self.screen, (120, 85, 50), poly)
        d = np.array([n[1], -n[0]])
        for deg in (-20, -10, 10, 20):                                  # pitch ladder
            m = c0 + n * deg * 2.0
            if np.linalg.norm(m - [cx, cy]) < rad - 10:
                pg.draw.line(self.screen, (235, 235, 235), m - d * 18, m + d * 18, 1)
        if np.linalg.norm(c0 - [cx, cy]) < rad:
            pg.draw.line(self.screen, (240, 240, 240), c0 - d * rad, c0 + d * rad, 2)
        pg.draw.circle(self.screen, FRAME, (cx, cy), rad, 2)
        pg.draw.line(self.screen, FRONT, (cx - 45, cy), (cx - 12, cy), 4)  # vehicle symbol
        pg.draw.line(self.screen, FRONT, (cx + 12, cy), (cx + 45, cy), 4)
        pg.draw.circle(self.screen, FRONT, (cx, cy), 4)
        self._text(f"heading {np.degrees(eul[2]) % 360:5.1f}", (cx - 62, cy + rad + 8))

        # depth gauge
        gx, gy0, gy1 = x0 + 285, 30, 210
        pg.draw.rect(self.screen, (30, 60, 90), (gx, gy0, 22, gy1 - gy0))
        self._text("depth", (gx - 12, 10), DIM, self.small)
        if depth is not None and self.floor:
            frac = float(np.clip(depth / self.floor, 0, 1))
            y = gy0 + frac * (gy1 - gy0)
            pg.draw.rect(self.screen, (90, 170, 230), (gx, gy0, 22, y - gy0))
            pg.draw.line(self.screen, FRONT, (gx - 6, y), (gx + 28, y), 3)
            self._text(f"{depth:4.1f} m", (gx + 30, y - 8), TEXT, self.small)
            if frac < 0.88:
                self._text("floor", (gx + 30, gy1 - 8), DIM, self.small)
        else:
            self._text("no", (gx + 30, 100), DIM, self.small)
            self._text("sensor", (gx + 30, 116), DIM, self.small)

        # thruster bars
        by, bh = 312, 52
        self._text("thrusters (green fwd / red rev)", (x0 + 15, 240), DIM, self.small)
        pg.draw.line(self.screen, DIM, (x0 + 15, by), (self.W - 15, by), 1)
        for i in range(8):
            bx = x0 + 22 + i * 46
            m = float(np.clip(motors[i], -1, 1))
            h = abs(m) * bh
            col = GREEN if m >= 0 else RED
            pg.draw.rect(self.screen, (30, 60, 90), (bx, by - bh, 28, 2 * bh), 1)
            if h > 1:
                pg.draw.rect(self.screen, col, (bx, by - h if m > 0 else by, 28, h))
            self._text(f"T{i+1}", (bx + 3, by + bh + 4), TEXT, self.small)

        # status lines
        y = 395
        for s, warn in lines:
            if s:
                self._text(s, (x0 + 15, y), WARN if warn else TEXT,
                           self.big if y == 395 else self.font)
            y += 21
