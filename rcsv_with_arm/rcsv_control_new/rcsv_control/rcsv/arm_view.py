"""
Arm panel for the operator display: a live side view of the sub with the robot arm, the
arm's CG (like Modeling/Robot_Arm's plot), and the whole vehicle's CG and CB, plus the numbers.

Side view = looking at the sub's starboard side, in the body frame (sub drawn level):
forward to the RIGHT, up is UP. Only pygame line / circle / polygon / rect are used.
"""
# The text above describes the file; Python ignores it when running.

import math         # degrees, cos, sin
import numpy as np  # Vector math
from .allocation import thruster_geometry, box_corners  # The frame box and thruster positions

# ======================================================================== colors (Red, Green, Blue)
BG = (246, 247, 249)        # Panel background
GRID = (222, 226, 231)      # 10 cm grid
FRAME = (60, 80, 100)       # Sub frame outline
THR = (120, 140, 160)       # Thruster circles
TEXT = (25, 30, 38)         # Normal text
DIM = (95, 102, 112)        # Labels
ARM = (200, 40, 40)         # The arm (Robot_Arm draws it red: "-ro")
CG_ARM = (0, 0, 0)          # Arm CG, whole arm (Robot_Arm: black x)
CG_MOV = (0, 60, 220)       # Arm CG, moving parts (Robot_Arm: blue +)
CG_VEH = (20, 20, 20)       # Whole-vehicle CG (black/white circle)
CB_VEH = (0, 140, 200)      # Whole-vehicle CB (blue circle)
PAYLOAD = (230, 140, 0)     # Payload in the gripper
WARN = (200, 30, 30)        # Warning text


def side_xz(p):  # Body point -> the two numbers the side view uses: (forward, up)
    return float(p[0]), float(p[2])


class ArmPanel:  # Draws the side view and the numbers; display.py creates one
    def __init__(self, pg, cfg):
        self.pg = pg                                     # pygame
        self.cfg = cfg                                   # All settings
        self.font = pg.font.SysFont("helvetica,arial,dejavusans", 12)  # Panel text
        self.bold = pg.font.SysFont("helvetica,arial,dejavusans", 12, bold=True)  # Panel headings
        c = box_corners(cfg.layout)                      # The frame's 8 corners (body frame)
        self.box = (c[:, 0].min(), c[:, 0].max(), c[:, 2].min(), c[:, 2].max())  # Side outline: x from..to, z from..to
        r, _ = thruster_geometry(cfg.layout)             # Thruster positions
        groups = {}                                      # In a side view the port and starboard thrusters overlap...
        for i, p in enumerate(r):
            key = (round(p[0], 3), round(p[2], 3))
            groups.setdefault(key, []).append(str(i + 1))
        self.thrusters = [(k, "/".join(v)) for k, v in groups.items()]  # ...so each circle is labelled e.g. "1/2"
        from .arm_model import ArmGeometry               # The arm's reach sets how much space the view needs
        geo = ArmGeometry(cfg.arm)
        mx, _, mz = cfg.arm.r_R                          # Servo 1's place on the sub
        R = geo.R_MAX                                    # Longest reach
        self.bounds = (min(self.box[0], mx - R) - 0.04, max(self.box[1], mx + R) + 0.04,  # x from..to
                       min(self.box[2], mz - R) - 0.04, self.box[3] + 0.06)             # z from..to

    # ------------------------------------------------------------------ helpers
    def _map(self, rect):  # Works out the scale so the whole sub + full arm reach fits, same scale both ways
        x, y, w, h = rect
        x0, x1, z0, z1 = self.bounds
        s = min((w - 16) / (x1 - x0), (h - 30) / (z1 - z0))  # pixels per metre
        cx, cy = x + w / 2, y + 18 + (h - 30) / 2          # Panel centre (leave room for the title)
        xc, zc = (x0 + x1) / 2, (z0 + z1) / 2
        self._px = lambda p: (cx + s * (p[0] - xc), cy - s * (p[1] - zc))  # (forward, up) metres -> pixels
        self._s = s

    def _line(self, surf, a, b, color, width=1):
        self.pg.draw.line(surf, color, self._px(a), self._px(b), width)

    def _dashed(self, surf, a, b, color, dash=6):  # Dashed line between two pixel points
        (ax, ay), (bx, by) = a, b
        n = max(1, int(math.hypot(bx - ax, by - ay) / dash))
        for i in range(0, n, 2):
            t0, t1 = i / n, min(1.0, (i + 1) / n)
            self.pg.draw.line(surf, color, (ax + (bx - ax) * t0, ay + (by - ay) * t0),
                              (ax + (bx - ax) * t1, ay + (by - ay) * t1), 1)

    def _text(self, surf, s, pos, color=TEXT, font=None):
        surf.blit((font or self.font).render(s, True, color), pos)

    def _cross(self, surf, p, color, size=6, diag=True):  # "x" (diag) or "+" marker at pixel point p
        x, y = p
        if diag:
            self.pg.draw.line(surf, color, (x - size, y - size), (x + size, y + size), 2)
            self.pg.draw.line(surf, color, (x - size, y + size), (x + size, y - size), 2)
        else:
            self.pg.draw.line(surf, color, (x - size, y), (x + size, y), 2)
            self.pg.draw.line(surf, color, (x, y - size), (x, y + size), 2)

    def _cg_symbol(self, surf, p, r=8):  # The usual CG symbol: a circle with two opposite quarters filled
        x, y = p
        self.pg.draw.circle(surf, (255, 255, 255), (x, y), r)
        for a0 in (0, 180):                              # Top-right and bottom-left quarters
            pts = [(x, y)] + [(x + r * math.cos(math.radians(a)), y - r * math.sin(math.radians(a)))
                              for a in range(a0, a0 + 91, 15)]
            self.pg.draw.polygon(surf, CG_VEH, pts)
        self.pg.draw.circle(surf, CG_VEH, (x, y), r, 2)

    # ------------------------------------------------------------------ side view
    def draw_side(self, surf, rect, arm, mp):  # arm = ArmController, mp = mass_props.MassProps
        pg = self.pg
        self._map(rect)
        pg.draw.rect(surf, BG, rect)
        surf.set_clip(rect)
        x0, x1, z0, z1 = self.bounds

        # 10 cm grid
        for gx in np.arange(math.ceil(x0 * 10) / 10, x1, 0.1):
            self._line(surf, (gx, z0), (gx, z1), GRID)
        for gz in np.arange(math.ceil(z0 * 10) / 10, z1, 0.1):
            self._line(surf, (x0, gz), (x1, gz), GRID)

        # The sub: frame outline, centre CO, thrusters
        bx0, bx1, bz0, bz1 = self.box
        corners = [(bx0, bz0), (bx1, bz0), (bx1, bz1), (bx0, bz1)]
        for a, b in zip(corners, corners[1:] + corners[:1]):
            self._line(surf, a, b, FRAME, 2)
        co = self._px((0.0, 0.0))
        pg.draw.line(surf, DIM, (co[0] - 4, co[1]), (co[0] + 4, co[1]), 1)
        pg.draw.line(surf, DIM, (co[0], co[1] - 4), (co[0], co[1] + 4), 1)
        for (tx, tz), label in self.thrusters:
            p = self._px((tx, tz))
            pg.draw.circle(surf, (225, 232, 238), p, 9)
            pg.draw.circle(surf, THR, p, 9, 1)
            img = self.font.render(label, True, DIM)
            surf.blit(img, (p[0] - img.get_width() / 2, p[1] - img.get_height() / 2))

        # The arm: servo 1 -> bend -> servo 2 -> gripper (from the ACTUAL servo angles)
        pts = [side_xz(p) for p in arm.joints()]
        for a, b in zip(pts[:-1], pts[1:]):
            self._line(surf, a, b, ARM, 3)
        for p in pts[:-1]:
            pg.draw.circle(surf, ARM, self._px(p), 4)
        self._gripper(surf, pts[-2], pts[-1], arm.gripper_closed)
        if arm.holding:                                  # Payload: a filled square at the gripper
            px, py = self._px(pts[-1])
            pg.draw.rect(surf, PAYLOAD, (px - 6, py + 3, 12, 12))

        # Arm CG (Robot_Arm's two markers)
        cg_all, _, cg_mov, _ = arm.cg_arm_frame()
        self._cross(surf, self._px(side_xz(arm.geo.to_body(cg_all))), CG_ARM, 6, True)
        self._cross(surf, self._px(side_xz(arm.geo.to_body(cg_mov))), CG_MOV, 6, False)

        # Whole vehicle: CG and CB with vertical lines through them (level sub: they should line up)
        if mp is not None:
            pcg, pcb = self._px(side_xz(mp.cg)), self._px(side_xz(mp.cb))
            top, bot = rect[1] + 18, rect[1] + rect[3]
            self._dashed(surf, (pcb[0], top), (pcb[0], bot), CB_VEH)
            self._dashed(surf, (pcg[0], top), (pcg[0], bot), CG_VEH)
            pg.draw.circle(surf, CB_VEH, pcb, 8, 2)
            pg.draw.circle(surf, CB_VEH, pcb, 3)
            self._text(surf, "CB", (pcb[0] + 10, pcb[1] - 14), CB_VEH, self.bold)
            self._cg_symbol(surf, pcg)
            self._text(surf, "CG", (pcg[0] + 10, pcg[1] + 2), CG_VEH, self.bold)

        surf.set_clip(None)
        # Title and legend
        x, y, w, h = rect
        self._text(surf, "SIDE VIEW (starboard side, sub level)   FWD ->", (x + 8, y + 4), DIM, self.bold)
        lx, ly = x + 8, y + h - 18
        for label, color, kind in (("vehicle CG", CG_VEH, "cg"), ("vehicle CB", CB_VEH, "cb"),
                                   ("arm CG", CG_ARM, "x"), ("arm CG moving", CG_MOV, "+")):
            if kind == "cg":
                self._cg_symbol(surf, (lx + 6, ly + 7), 6)
            elif kind == "cb":
                pg.draw.circle(surf, color, (lx + 6, ly + 7), 6, 2)
            else:
                self._cross(surf, (lx + 6, ly + 7), color, 5, kind == "x")
            img = self.font.render(label, True, DIM)
            surf.blit(img, (lx + 16, ly))
            lx += 16 + img.get_width() + 14
        pg.draw.rect(surf, FRAME, rect, 1)

    def _gripper(self, surf, elbow, end, closed):  # Two jaws at the end of L3
        ex, ez = end
        ang = math.atan2(end[1] - elbow[1], end[0] - elbow[0])  # Direction of L3
        jaw, spread = 0.035, (0.08 if closed else 0.45)  # 3.5 cm jaws; open = wider
        for sgn in (+1, -1):
            a = ang + sgn * spread
            self._line(surf, (ex, ez), (ex + jaw * math.cos(a), ez + jaw * math.sin(a)), ARM, 3)

    # ------------------------------------------------------------------ numbers
    def info_lines(self, arm, mp):  # The text for the numbers panel: list of (text, is_heading, is_warning)
        a = self.cfg.arm
        L, Lu, W, Wu = a.display_len_m, a.display_len_unit, a.display_wt_kg, a.display_wt_unit
        cg_all, w_all, cg_mov, w_mov = arm.cg_arm_frame()
        s1, s2 = arm.s_cmd
        moving = any(abs(c - s) > 0.05 for c, s in zip(arm.s_cmd, arm.s))
        out = [("ARM  (Robot_Arm frame, from servo 1)", True, False),
               (f"Servo 1 = {s1:6.1f}   Servo 2 = {s2:6.1f}" + ("   moving" if moving else ""), False, False),
               (f"reach r = {arm.r / L:5.2f} {Lu}   theta = {math.degrees(arm.theta):5.1f} deg", False, False),
               (f"Payload: {'HELD' if arm.holding else 'none'}    Gripper: {'CLOSED' if arm.gripper_closed else 'open'}",
                False, False),
               (f"CG whole  = ({cg_all[0] / L:6.2f}, {-cg_all[1] / L:6.2f}) {Lu}, W = {w_all / W:.2f} {Wu}", False, False),
               (f"CG moving = ({cg_mov[0] / L:6.2f}, {-cg_mov[1] / L:6.2f}) {Lu}, W = {w_mov / W:.2f} {Wu}", False, False)]
        if arm.blocked:
            out.append(("arm at its limit (reach / bracket / servo range)", False, True))
        if mp is None:
            return out
        cg, cb = mp.cg * 100, mp.cb * 100
        dz, dx = cb[2] - cg[2], cg[0] - cb[0]
        sink = "floats" if mp.net_buoyancy_kgf > 0.005 else "sinks" if mp.net_buoyancy_kgf < -0.005 else "neutral"
        out += [("SUB + ARM  (cm from centre: x fwd, y port, z up)", True, False),
                (f"CG = ({cg[0]:+6.1f}, {cg[1]:+5.1f}, {cg[2]:+6.1f}) cm   mass {mp.mass:6.2f} kg", False, False),
                (f"CB = ({cb[0]:+6.1f}, {cb[1]:+5.1f}, {cb[2]:+6.1f}) cm   displ {mp.displaced:6.2f} kg", False, False),
                (f"CB above CG {dz:+5.1f} cm    CG ahead of CB {dx:+5.1f} cm", False, not mp.stable),
                (f"net buoyancy {mp.net_buoyancy_kgf:+.3f} kgf ({sink})", False, False),
                (f"moment to hold level: pitch {mp.pitch_moment_nm:+.2f} N m (nose dn +)", False, False),
                (f"                      roll  {mp.roll_moment_nm:+.2f} N m (port up +)", False, False)]
        if mp.stable:
            out.append((f"thrusters off: pitch {mp.passive_pitch_deg:+5.1f} deg  roll {mp.passive_roll_deg:+5.1f} deg",
                        False, False))
        else:
            out.append(("CG ABOVE CB - NOT SELF-RIGHTING", False, True))
        return out

    def draw_info(self, surf, rect, arm, mp):
        x, y, w, h = rect
        self.pg.draw.rect(surf, BG, rect)
        surf.set_clip(rect)
        yy = y + 6
        for text, head, warn in self.info_lines(arm, mp):
            if head and yy > y + 6:
                yy += 5                                   # A little space before each heading
            self._text(surf, text, (x + 8, yy), WARN if warn else (DIM if head else TEXT), self.bold if head else self.font)
            yy += 15
        surf.set_clip(None)
        self.pg.draw.rect(surf, FRAME, rect, 1)
