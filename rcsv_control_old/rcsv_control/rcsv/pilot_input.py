"""
Pilot input via pygame (Xbox-style gamepad if plugged in, keyboard always works).

KEYBOARD                         GAMEPAD (Xbox layout, axis numbers vary by OS -> AXES)
  W/S   surge fwd/back            left stick      surge / sway
  A/D   sway port/stbd            right stick     yaw / heave
  R/F   heave up/down             LB / RB         roll left / right
  Q/E   yaw left/right            d-pad up/down   pitch nose up / down
  I/K   pitch nose up/down        d-pad left/rt   shoulder joint -/+
  J/L   roll left/right           A  level        B  toggle depth hold
  0     return to level           X  gripper      Y  learn payload
  H     toggle depth hold         START arm       BACK disarm
  Enter ARM     Backspace DISARM
  Up/Down    shoulder joint       Left/Right  wrist joint     G  gripper open/close
  Z     stow arm                  [ / ]  expected payload -/+ 0.1 kg
  P     learn payload             T  learn trim (arm stowed, empty, hovering)
  M     toggle feedforward        Esc  quit (disarms)
"""
from __future__ import annotations
from dataclasses import dataclass, field
from .stabilizer import PilotCmd

AXES = dict(lx=0, ly=1, rx=3, ry=4)         # change if your controller maps differently
BTN = dict(a=0, b=1, x=2, y=3, lb=4, rb=5, back=6, start=7)


@dataclass
class Events:
    arm: bool = False
    disarm: bool = False
    quit: bool = False
    toggle_depth: bool = False
    toggle_grip: bool = False
    toggle_ff: bool = False
    learn_payload: bool = False
    learn_trim: bool = False
    stow: bool = False
    payload_delta_kg: float = 0.0
    joint_rate: list = field(default_factory=lambda: [0.0, 0.0])   # -1..1 per joint


class PilotInput:
    def __init__(self, title="RCSV pilot"):
        import pygame
        self.pg = pygame
        pygame.init()
        self.screen = pygame.display.set_mode((640, 360))
        pygame.display.set_caption(title)
        self.font = pygame.font.SysFont("monospace", 15)
        pygame.joystick.init()
        self.js = pygame.joystick.Joystick(0) if pygame.joystick.get_count() else None
        if self.js:
            self.js.init()
            print(f"gamepad: {self.js.get_name()}")

    def _axis(self, i):
        if not self.js or i >= self.js.get_numaxes():
            return 0.0
        v = self.js.get_axis(i)
        return 0.0 if abs(v) < 0.08 else v

    def read(self):
        pg = self.pg
        ev = Events()
        for e in pg.event.get():
            if e.type == pg.QUIT:
                ev.quit = True
            elif e.type == pg.KEYDOWN:
                k = e.key
                ev.quit |= k == pg.K_ESCAPE
                ev.arm |= k == pg.K_RETURN
                ev.disarm |= k == pg.K_BACKSPACE
                ev.toggle_depth |= k == pg.K_h
                ev.toggle_grip |= k == pg.K_g
                ev.toggle_ff |= k == pg.K_m
                ev.learn_payload |= k == pg.K_p
                ev.learn_trim |= k == pg.K_t
                ev.stow |= k == pg.K_z
                if k == pg.K_LEFTBRACKET:
                    ev.payload_delta_kg -= 0.1
                if k == pg.K_RIGHTBRACKET:
                    ev.payload_delta_kg += 0.1
            elif e.type == pg.JOYBUTTONDOWN:
                b = e.button
                ev.arm |= b == BTN["start"]
                ev.disarm |= b == BTN["back"]
                ev.toggle_depth |= b == BTN["b"]
                ev.toggle_grip |= b == BTN["x"]
                ev.learn_payload |= b == BTN["y"]
        k = pg.key.get_pressed()
        key = lambda pos, neg: float(k[pos]) - float(k[neg])
        cmd = PilotCmd(
            surge=key(pg.K_w, pg.K_s) - self._axis(AXES["ly"]),
            sway=key(pg.K_d, pg.K_a) + self._axis(AXES["lx"]),
            heave=key(pg.K_r, pg.K_f) - self._axis(AXES["ry"]),
            yaw=key(pg.K_e, pg.K_q) + self._axis(AXES["rx"]),
            pitch=key(pg.K_i, pg.K_k),
            roll=key(pg.K_l, pg.K_j),
            level=bool(k[pg.K_0]),
        )
        ev.joint_rate = [key(pg.K_UP, pg.K_DOWN), key(pg.K_RIGHT, pg.K_LEFT)]
        if self.js:
            nb = self.js.get_numbuttons()
            if nb > BTN["rb"]:
                cmd.roll += float(self.js.get_button(BTN["rb"])) - float(self.js.get_button(BTN["lb"]))
            cmd.level |= nb > BTN["a"] and bool(self.js.get_button(BTN["a"]))
            if self.js.get_numhats():
                hx, hy = self.js.get_hat(0)
                cmd.pitch += hy
                ev.joint_rate[0] += hx
        for f in ("surge", "sway", "heave", "yaw", "pitch", "roll"):
            setattr(cmd, f, max(-1.0, min(1.0, getattr(cmd, f))))
        return cmd, ev

    def hud(self, lines):
        self.screen.fill((10, 25, 40))
        for i, s in enumerate(lines):
            self.screen.blit(self.font.render(s, True, (200, 230, 255)), (10, 8 + 19 * i))
        self.pg.display.flip()

    def close(self):
        self.pg.quit()
