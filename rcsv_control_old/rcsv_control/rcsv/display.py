"""
One-window operator display for fly.py.

  +--------------------------------------------------------------------------------+
  | RCSV  [STABILIZE] [ARMED] [SIM]                     ArduSub OK  FRONT  DOWN     |  top bar
  +----------------------------------------------------+---------------------------+
  |                                                    |  DOWN camera (crosshair,  |
  |   FRONT camera (big)                               |  forward arrow)           |
  |   + HUD: heading tape, horizon & pitch ladder,     +---------------------------+
  |     reticle, warnings                              | attitude ball | 3-D sub   |
  |                                                    +---------------------------+
  |                                                    |  T1..T8 thruster bars     |
  |                                                    |  status lines             |
  +----------------------------------------------------+---------------------------+
  | key help                                                                        |
  +--------------------------------------------------------------------------------+
Space swaps which camera is big. The window is resizable; Tab toggles full screen.
"""
from __future__ import annotations
import numpy as np

BG = (8, 20, 34)
BAR = (12, 30, 50)
PANEL = (14, 34, 56)
EDGE = (40, 70, 100)
TEXT = (210, 230, 245)
DIM = (120, 150, 175)
HUD = (235, 245, 250)
HUD_SHADOW = (0, 0, 0)
YELLOW = (255, 210, 74)
GREEN = (70, 210, 120)
RED = (235, 80, 70)
MODE_COL = {"STABILIZE": (29, 158, 117), "ACRO": (83, 74, 183), "MANUAL": (216, 90, 48)}


class OperatorDisplay:
    TOP_H, HELP_H, GAP = 36, 44, 8

    def __init__(self, pg, cfg, viz, front=None, down=None):
        self.pg = pg
        self.viz = viz
        self.front = front
        self.down = down
        self.swap = False
        self.vfov = float(cfg.cameras.front_vfov_deg)
        sans = "helvetica,arial,dejavusans"
        mono = "menlo,monaco,dejavusansmono,monospace"
        self.f_title = pg.font.SysFont(sans, 18, bold=True)
        self.f_badge = pg.font.SysFont(sans, 14, bold=True)
        self.f_hud = pg.font.SysFont(sans, 16, bold=True)
        self.f_hud_s = pg.font.SysFont(sans, 13, bold=True)
        self.f = pg.font.SysFont(mono, 14)
        self.f_s = pg.font.SysFont(mono, 12)
        self._cache = {}

    # ------------------------------------------------------------------ layout
    def layout(self, W, H):
        g = self.GAP
        top = (0, 0, W, self.TOP_H)
        hlp = (0, H - self.HELP_H, W, self.HELP_H)
        body_y, body_h = self.TOP_H + g, H - self.TOP_H - self.HELP_H - 2 * g
        main_w = int(W * 0.68) - int(1.5 * g)
        main = (g, body_y, main_w, body_h)
        cx = g + main_w + g
        cw = W - cx - g
        side_h = min(int(cw * 9 / 16), int(body_h * 0.36))
        side = (cx, body_y, cw, side_h)
        rest = body_h - side_h - g
        scene_h = int(rest * 0.48)
        row_y = body_y + side_h + g
        att_w = min(scene_h, int(cw * 0.42))                       # attitude ball, left
        att = (cx, row_y, att_w, scene_h)
        scene = (cx + att_w + g, row_y, cw - att_w - g, scene_h)   # 3-D view, right
        bars_h = 92
        bars = (cx, row_y + scene_h + g, cw, bars_h)
        status = (cx, bars[1] + bars_h + g, cw, max(40, body_y + body_h - (bars[1] + bars_h + g)))
        return dict(top=top, help=hlp, main=main, side=side, att=att, scene=scene, bars=bars,
                    status=status)

    # ------------------------------------------------------------------ helpers
    def _txt(self, surf, s, pos, color=TEXT, font=None, anchor="tl", shadow=False):
        font = font or self.f
        img = font.render(s, True, color)
        w, h = img.get_width(), img.get_height()
        x, y = pos
        if anchor == "center":
            x, y = x - w / 2, y - h / 2
        elif anchor == "tr":
            x = x - w
        elif anchor == "midtop":
            x = x - w / 2
        elif anchor == "midleft":
            y = y - h / 2
        if shadow:
            surf.blit(font.render(s, True, HUD_SHADOW), (x + 1, y + 1))
        surf.blit(img, (x, y))
        return w

    def _badge(self, surf, x, y, s, col):
        img = self.f_badge.render(s, True, (255, 255, 255))
        w = img.get_width() + 16
        self.pg.draw.rect(surf, col, (x, y, w, 24), border_radius=6)
        surf.blit(img, (x + 8, y + 12 - img.get_height() / 2))
        return x + w + 8

    def _hud_line(self, surf, a, b, width=2, color=HUD):
        self.pg.draw.line(surf, HUD_SHADOW, a, b, width + 2)
        self.pg.draw.line(surf, color, a, b, width)

    def _banner(self, surf, rect, s, col, y_frac):
        x, y, w, h = rect
        img = self.f_hud.render(s, True, (255, 255, 255))
        bw, bh = img.get_width() + 28, img.get_height() + 14
        box = self.pg.Surface((bw, bh), self.pg.SRCALPHA)
        box.fill((col[0], col[1], col[2], 200))
        bx, by = x + (w - bw) / 2, y + h * y_frac
        surf.blit(box, (bx, by))
        surf.blit(img, (bx + 14, by + 7))

    # ------------------------------------------------------------------ main draw
    def draw(self, st):
        pg = self.pg
        screen = pg.display.get_surface()
        W, H = screen.get_size()
        L = self.layout(W, H)
        screen.fill(BG)
        self._top_bar(screen, L["top"], st)
        big, small = ("down", "front") if self.swap else ("front", "down")
        self._camera(screen, L["main"], big, st, large=True)
        self._camera(screen, L["side"], small, st, large=False)
        self._attitude(screen, L["att"], st["eul"])
        self.viz.draw_scene(screen, L["scene"], st["eul"], st["pos"], st["motors"],
                            st.get("load_body"))
        sx, sy, sw, sh = L["scene"]
        self._txt(screen, "3-D VIEW", (sx + 8, sy + 6), DIM, self.f_s)
        pg.draw.rect(screen, EDGE, L["scene"], 1)
        self._bars(screen, L["bars"], st["motors"])
        self._status(screen, L["status"], st.get("lines", []))
        self._help(screen, L["help"], st.get("help", []))
        pg.display.flip()

    # ------------------------------------------------------------------ top bar
    def _top_bar(self, surf, rect, st):
        pg = self.pg
        x, y, w, h = rect
        pg.draw.rect(surf, BAR, rect)
        cx = x + 12
        cx += self._txt(surf, "RCSV", (cx, y + h / 2), TEXT, self.f_title, "midleft") + 14
        cx = self._badge(surf, cx, y + 6, st.get("mode", "?"), MODE_COL.get(st.get("mode"), DIM))
        cx = self._badge(surf, cx, y + 6, "ARMED" if st.get("armed") else "DISARMED",
                         GREEN if st.get("armed") else RED)
        if st.get("sim"):
            cx = self._badge(surf, cx, y + 6, "SIM", (90, 110, 130))
        if st.get("precise"):
            cx = self._badge(surf, cx, y + 6, "PRECISION", (120, 100, 40))
        # right side: link + cameras
        rx = x + w - 12
        for name, src in (("DOWN", self.down), ("FRONT", self.front)):
            s, col = self._cam_status(src)
            label = f"{name} {s}"
            rx -= self.f_s.render(label, True, col).get_width()
            self._txt(surf, label, (rx, y + h / 2), col, self.f_s, "midleft")
            rx -= 18
        link = "ArduSub OK" if st.get("link_ok", True) else "NO ARDUSUB DATA"
        lw = self.f_s.render(link, True, TEXT).get_width()
        self._txt(surf, link, (rx - lw, y + h / 2), GREEN if st.get("link_ok", True) else RED,
                  self.f_s, "midleft")

    @staticmethod
    def _cam_status(src):
        if src is None or not getattr(src, "enabled", False):
            return "off", DIM
        st = getattr(src, "status", "?")
        if st == "simulated":
            return "sim", DIM
        if st == "live":
            return f"{src.fps:4.0f} fps", GREEN
        return st.split(" - ")[0], RED

    # ------------------------------------------------------------------ cameras
    def _frame_surface(self, key, frame, count, rect):
        pg = self.pg
        _, _, rw, rh = rect
        c = self._cache.get(key)
        if c and c[0] == count and c[1] == (rw, rh):
            return c[2]
        fh, fw = frame.shape[:2]
        img = pg.image.frombuffer(frame.tobytes(), (fw, fh), "RGB")
        k = min(rw / fw, rh / fh)
        surf = pg.transform.smoothscale(img, (max(1, int(fw * k)), max(1, int(fh * k))))
        self._cache[key] = (count, (rw, rh), surf)
        return surf

    def _camera(self, screen, rect, which, st, large):
        pg = self.pg
        x, y, w, h = rect
        src = self.front if which == "front" else self.down
        screen.set_clip(rect)
        pg.draw.rect(screen, (0, 0, 0), rect)
        frozen = None
        if src is None or not getattr(src, "enabled", False):
            self._txt(screen, f"{which.upper()} CAMERA OFF", (x + w / 2, y + h / 2), DIM,
                      self.f_hud, "center")
        elif hasattr(src, "draw"):                                   # simulated camera
            src.draw(screen, rect, st["eul"], st["pos"])
        else:
            frame, age, count = src.latest()
            if frame is None:
                self._txt(screen, f"{which.upper()} CAMERA: {src.status}", (x + w / 2, y + h / 2),
                          DIM, self.f_hud, "center")
                self._txt(screen, src.source, (x + w / 2, y + h / 2 + 24), DIM, self.f_s, "center")
            else:
                surf = self._frame_surface(which, frame, count, rect)
                screen.blit(surf, (x + (w - surf.get_width()) / 2, y + (h - surf.get_height()) / 2))
                if age is not None and age > 1.0:
                    frozen = age
        if which == "front":
            self._hud_front(screen, rect, st, large)
        else:
            self._hud_down(screen, rect, st, large)
        tag = "FRONT" if which == "front" else "DOWN"
        self._txt(screen, tag, (x + 10, y + 8), YELLOW, self.f_hud_s, shadow=True)
        if frozen:
            self._banner(screen, rect, f"{tag} VIDEO FROZEN {frozen:.0f} s", RED, 0.45)
        if large:
            if st.get("banner"):
                self._banner(screen, rect, st["banner"], (150, 60, 40), 0.16)
            if st.get("warn"):
                self._banner(screen, rect, st["warn"], RED, 0.72)
        screen.set_clip(None)
        pg.draw.rect(screen, EDGE, rect, 1)

    def _hud_front(self, s, rect, st, large):
        """Artificial horizon + pitch ladder drawn over the front video, heading tape on top."""
        x, y, w, h = rect
        cx, cy = x + w / 2, y + h / 2
        roll, pitch, yaw = st["eul"][0], st["eul"][1], st["eul"][2]
        f = (h / 2) / np.tan(np.radians(self.vfov) / 2)          # pinhole lens model
        n = np.array([-np.sin(roll), -np.cos(roll)])               # sky-side normal
        d = np.array([n[1], -n[0]])                                # along the horizon
        ctr = np.array([cx, cy])
        off = lambda ang: f * np.tan(np.clip(ang, -1.45, 1.45))    # screen offset of an angle
        c0 = ctr - n * off(pitch)
        L = w * 1.5
        self._hud_line(s, c0 - d * L, c0 + d * L, 2 if large else 1, (140, 220, 255))
        if large:
            for deg in (-30, -20, -10, 10, 20, 30):
                m = ctr - n * off(pitch - np.radians(deg))
                if m[1] < y + 80 or m[1] > y + h - 50:          # keep clear of tape / readouts
                    continue
                half = w * (0.05 if abs(deg) % 20 else 0.07)
                self._hud_line(s, m - d * half, m + d * half, 2)
                lp = m + d * (half + 18)
                self._txt(s, f"{deg:+d}", (lp[0], lp[1]), HUD, self.f_s, "center", shadow=True)
        # fixed reticle = where the camera points
        k = 60 if large else 26
        self._hud_line(s, (cx - k, cy), (cx - k / 3, cy), 3, YELLOW)
        self._hud_line(s, (cx + k / 3, cy), (cx + k, cy), 3, YELLOW)
        self._hud_line(s, (cx - k / 3, cy), (cx - k / 3, cy + k / 5), 3, YELLOW)
        self._hud_line(s, (cx + k / 3, cy), (cx + k / 3, cy + k / 5), 3, YELLOW)
        self.pg.draw.circle(s, YELLOW, (cx, cy), 3)
        if not large:
            return
        # heading tape
        hdg = np.degrees(yaw) % 360
        tape_w = min(w * 0.5, 520)
        ty = y + 34
        self._hud_line(s, (cx - tape_w / 2, ty), (cx + tape_w / 2, ty), 1)
        for dd in range(-35, 36):
            deg = int(np.floor(hdg)) + dd
            if deg % 5:
                continue
            px = cx + (deg - hdg) * tape_w / 70
            if abs(px - cx) > tape_w / 2:
                continue
            tall = 12 if deg % 10 == 0 else 6
            self._hud_line(s, (px, ty), (px, ty + tall), 1)
            if deg % 30 == 0:
                lab = {0: "N", 90: "E", 180: "S", 270: "W"}.get(deg % 360, str(deg % 360))
                self._txt(s, lab, (px, ty + 14), HUD, self.f_s, "midtop", shadow=True)
        self.pg.draw.polygon(s, YELLOW, [(cx, ty - 1), (cx - 7, ty - 11), (cx + 7, ty - 11)])
        self._txt(s, f"{hdg:03.0f}°", (cx, ty + 30), YELLOW, self.f_hud, "midtop", shadow=True)
        # numeric readouts, bottom corners
        self._txt(s, f"ROLL {np.degrees(roll):+5.1f}°   PITCH {np.degrees(pitch):+5.1f}°",
                  (x + 12, y + h - 30), HUD, self.f_hud, shadow=True)
        right = st.get("hud_right", "")
        if right:
            self._txt(s, right, (x + w - 12, y + h - 30), HUD, self.f_hud, "tr", shadow=True)

    def _hud_down(self, s, rect, st, large):
        """Crosshair + 'forward' arrow over the down-looking video."""
        x, y, w, h = rect
        cx, cy = x + w / 2, y + h / 2
        k = min(w, h) * 0.09
        self._hud_line(s, (cx - k, cy), (cx - k * 0.35, cy), 2, YELLOW)
        self._hud_line(s, (cx + k * 0.35, cy), (cx + k, cy), 2, YELLOW)
        self._hud_line(s, (cx, cy - k), (cx, cy - k * 0.35), 2, YELLOW)
        self._hud_line(s, (cx, cy + k * 0.35), (cx, cy + k), 2, YELLOW)
        ay = y + max(26, h * 0.12)
        self.pg.draw.polygon(s, YELLOW, [(cx, ay - 10), (cx - 8, ay + 4), (cx + 8, ay + 4)])
        self._txt(s, "FWD", (cx + 12, ay - 9), YELLOW, self.f_s, shadow=True)

    # ------------------------------------------------------------------ attitude ball
    def _attitude(self, surf, rect, eul):
        """Round attitude indicator: sky/ground ball, pitch ladder, roll scale + pointer."""
        pg = self.pg
        x, y, w, h = rect
        pg.draw.rect(surf, PANEL, rect, border_radius=6)
        rad = max(20, min(w, h - 50) / 2 - 12)
        cx, cy = x + w / 2, y + 22 + rad
        roll, pitch = float(eul[0]), float(eul[1])
        ppd = rad / 30.0                                           # +-30 deg fills the ball
        n = np.array([-np.sin(roll), -np.cos(roll)])               # sky-side normal
        d = np.array([n[1], -n[0]])                                # along the horizon
        c = np.array([cx, cy])
        c0 = c - n * np.degrees(pitch) * ppd
        pg.draw.circle(surf, (60, 130, 200), (cx, cy), rad)        # sky
        ring_a = np.linspace(0, 2 * np.pi, 97)
        ring = np.stack([cx + rad * np.cos(ring_a), cy + rad * np.sin(ring_a)], 1)
        side = (ring - c0) @ n
        poly = []
        for k in range(len(ring) - 1):                             # ground = circle below horizon
            a, b, sa, sb = ring[k], ring[k + 1], side[k], side[k + 1]
            if sa < 0:
                poly.append(a)
            if (sa < 0) != (sb < 0):
                poly.append(a + (b - a) * sa / (sa - sb))
        if len(poly) >= 3:
            pg.draw.polygon(surf, (125, 88, 52), poly)
        elif side[0] < 0:
            pg.draw.circle(surf, (125, 88, 52), (cx, cy), rad)
        for deg in (-20, -10, 10, 20):                             # pitch ladder
            m = c0 + n * deg * ppd
            half = rad * (0.32 if deg % 20 else 0.48)
            if np.linalg.norm(m - c) + half * 0.3 < rad - 6:
                pg.draw.line(surf, (240, 240, 240), m - d * half, m + d * half, 1)
        if np.linalg.norm(c0 - c) < rad:                           # horizon line
            hl = np.sqrt(max(rad ** 2 - np.dot(c0 - c, n) ** 2, 0))
            mid = c + n * np.dot(c0 - c, n)
            pg.draw.line(surf, (250, 250, 250), mid - d * hl, mid + d * hl, 2)
        pg.draw.circle(surf, EDGE, (cx, cy), rad, 2)
        for t in (-60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60):  # fixed roll scale
            a = np.radians(t)
            u = np.array([np.sin(a), -np.cos(a)])
            r1 = rad + 2
            r2 = rad + (9 if t % 30 == 0 else 5)
            pg.draw.line(surf, TEXT, c + u * r1, c + u * r2, 2 if t % 30 == 0 else 1)
        tip = c + n * (rad - 3)                                    # roll pointer (moves)
        base = c + n * (rad - 15)
        pg.draw.polygon(surf, YELLOW, [tip, base + d * 6, base - d * 6])
        k = rad * 0.55                                             # fixed vehicle symbol
        pg.draw.line(surf, YELLOW, (cx - k, cy), (cx - k * 0.3, cy), 4)
        pg.draw.line(surf, YELLOW, (cx + k * 0.3, cy), (cx + k, cy), 4)
        pg.draw.circle(surf, YELLOW, (cx, cy), 3)
        ty = cy + rad + 10
        self._txt(surf, f"ROLL {np.degrees(roll):+5.1f}°", (cx, ty), TEXT, self.f_s, "midtop")
        self._txt(surf, f"PITCH {np.degrees(pitch):+5.1f}°", (cx, ty + 15), TEXT, self.f_s, "midtop")

    # ------------------------------------------------------------------ side column
    def _bars(self, surf, rect, motors):
        pg = self.pg
        x, y, w, h = rect
        pg.draw.rect(surf, PANEL, rect, border_radius=6)
        self._txt(surf, "THRUSTERS  (green fwd / red rev)", (x + 8, y + 5), DIM, self.f_s)
        n = 8
        slot = (w - 16) / n
        bw = max(8, slot - 10)
        mid = y + 22 + (h - 40) / 2
        half = (h - 40) / 2
        pg.draw.line(surf, DIM, (x + 8, mid), (x + w - 8, mid), 1)
        for i in range(n):
            bx = x + 8 + i * slot + (slot - bw) / 2
            m = float(np.clip(motors[i], -1, 1))
            pg.draw.rect(surf, EDGE, (bx, mid - half, bw, 2 * half), 1)
            hh = abs(m) * half
            if hh > 1:
                pg.draw.rect(surf, GREEN if m > 0 else RED,
                             (bx, mid - hh if m > 0 else mid, bw, hh))
            self._txt(surf, f"T{i + 1}", (bx + bw / 2, y + h - 16), TEXT, self.f_s, "midtop")

    def _status(self, surf, rect, lines):
        pg = self.pg
        x, y, w, h = rect
        pg.draw.rect(surf, PANEL, rect, border_radius=6)
        surf.set_clip(rect)
        yy = y + 8
        for s, warn in lines:
            if s:
                self._txt(surf, s, (x + 10, yy), RED if warn else TEXT, self.f)
            yy += 19
        surf.set_clip(None)

    def _help(self, surf, rect, lines):
        x, y, w, h = rect
        self.pg.draw.rect(surf, BAR, rect)
        for k, s in enumerate(lines):
            self._txt(surf, s, (x + 12, y + 5 + 18 * k), DIM, self.f_s)
