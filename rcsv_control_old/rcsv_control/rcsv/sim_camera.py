"""
Synthetic camera views for the simulator: a pool (grid floor, walls, surface) seen through
the FRONT camera (looking forward) and the DOWN camera (looking straight down), from the
simulated vehicle's position and attitude. Lets the operator display be practised at a
desk with exactly the behaviour of the real cameras (tilt -> picture tilts, etc.).
"""
from __future__ import annotations
import numpy as np
from .viz import rot_world

POOL_HALF = 10.0            # m: pool is 20 x 20 m
WATER_TOP = (24, 86, 110)
WATER_BOT = (6, 34, 52)
FLOOR = (120, 150, 150)
WALL = (90, 135, 150)
SURFACE = (170, 215, 225)


def _segments(floor_depth):
    """World-frame (x north, y west, z up) line segments of the pool."""
    segs = []
    zf = -floor_depth
    h = POOL_HALF
    for k in np.arange(-h, h + 0.01, 1.0):                       # floor grid, 1 m
        segs.append(((k, -h, zf), (k, h, zf), FLOOR))
        segs.append(((-h, k, zf), (h, k, zf), FLOOR))
    for z in np.arange(zf, 0.01, 1.0):                            # wall rings, 1 m apart
        for (a, b) in (((h, -h), (h, h)), ((-h, -h), (-h, h)), ((-h, h), (h, h)), ((-h, -h), (h, -h))):
            segs.append(((a[0], a[1], z), (b[0], b[1], z), WALL))
    for k in np.arange(-h, h + 0.01, 2.0):                        # wall verticals, 2 m
        for p in ((h, k), (-h, k), (k, h), (k, -h)):
            segs.append(((p[0], p[1], zf), (p[0], p[1], 0.0), WALL))
    for k in np.arange(-h, h + 0.01, 2.0):                        # surface ripples
        segs.append(((k, -h, 0.0), (k, h, 0.0), SURFACE))
    return segs


class SimCamera:
    """kind = 'front' (looks along body +x) or 'down' (looks along body -z)."""

    def __init__(self, pg, kind, vfov_deg=75.0, floor_depth=6.0):
        self.pg = pg
        self.kind = kind
        self.vfov = np.radians(vfov_deg)
        self.segs = _segments(floor_depth)
        self.status = "simulated"
        self.fps = 50.0
        self.enabled = True

    def _axes(self, R):
        bx, by, bz = R[:, 0], R[:, 1], R[:, 2]                    # body axes in world
        if self.kind == "front":
            return bx, -by, bz                                    # view dir, image right, image up
        return -bz, -by, bx                                       # down: forward is image-up

    def draw(self, surface, rect, eul, pos_ned):
        pg = self.pg
        x, y, w, h = rect
        # water background: two bands (lighter toward the surface for the front camera)
        R = rot_world(*eul)
        cam = np.array([pos_ned[0], -pos_ned[1], -pos_ned[2]])
        d, r, u = self._axes(R)
        f = (h / 2) / np.tan(self.vfov / 2)
        cx, cy = x + w / 2, y + h / 2
        pg.draw.rect(surface, WATER_TOP if self.kind == "front" else WATER_BOT, (x, y, w, h))
        if self.kind == "front":
            # darker water below the true horizon: image points whose view ray has zero
            # world-vertical component satisfy  d_z + a*r_z + b*u_z = 0  (a, b normalised)
            if abs(u[2]) > 1e-6:
                big = 3.0 * max(w, h) / f
                pts = []
                for a in (-big, big):
                    b = -(d[2] + a * r[2]) / u[2]
                    pts.append((cx + f * a, cy - f * b))
                below = 1 if u[2] > 0 else -1          # which side of the line is "down"
                far = 4.0 * max(w, h) * below
                poly = [pts[0], pts[1], (pts[1][0], pts[1][1] + far), (pts[0][0], pts[0][1] + far)]
                pg.draw.polygon(surface, WATER_BOT, poly)
            elif d[2] < 0:
                pg.draw.rect(surface, WATER_BOT, (x, y, w, h))
        near = 0.05
        for a, b, col in self.segs:
            A = np.array(a) - cam
            Bv = np.array(b) - cam
            da, db = A @ d, Bv @ d
            if da < near and db < near:
                continue
            if da < near:
                A = A + (Bv - A) * (near - da) / (db - da)
                da = near
            elif db < near:
                Bv = Bv + (A - Bv) * (near - db) / (da - db)
                db = near
            pa = (cx + f * (A @ r) / da, cy - f * (A @ u) / da)
            pb = (cx + f * (Bv @ r) / db, cy - f * (Bv @ u) / db)
            if max(abs(pa[0]), abs(pa[1]), abs(pb[0]), abs(pb[1])) > 1e5:
                continue
            pg.draw.line(surface, col, pa, pb, 1)
