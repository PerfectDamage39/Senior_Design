"""
hud.py - graphical ROV heads-up display drawn with OpenCV.

draw_hud(img, tel, arm_pwm, light_pwm, depth_hist, recording) draws:
  top-left   : status badges (armed / mode / links)
  top-center : scrolling compass tape
  center     : artificial horizon with pitch ladder
  left       : depth gauge + depth history graph
  right      : battery bar + temperature panel
  bottom     : sonar proximity bars, arm joint bars, light levels, message log
Everything scales with frame height so it works at any resolution.
"""
import math
import time

import cv2
import numpy as np

FONT = cv2.FONT_HERSHEY_SIMPLEX
GREEN, AMBER, RED = (120, 255, 120), (0, 190, 255), (70, 70, 255)
WHITE, CYAN, GREY = (255, 255, 255), (255, 220, 90), (150, 150, 150)

# ---- tune these for your vehicle ----
BATT_MIN_V, BATT_MAX_V = 12.0, 16.8       # empty / full pack (4S Li-ion/LiPo)
TEMP_WARN_C, TEMP_BAD_C = 40.0, 50.0
SONAR_MAX_M = 5.0
SONAR_WARN_M, SONAR_BAD_M = 1.5, 0.5
PWM_MIN, PWM_MAX = 1100, 1900


def _text(img, s, org, scale=0.5, color=WHITE, thick=1, anchor="l"):
    (w, _), _ = cv2.getTextSize(s, FONT, scale, thick)
    x, y = org
    if anchor == "c":
        x -= w // 2
    elif anchor == "r":
        x -= w
    cv2.putText(img, s, (x, y), FONT, scale, (0, 0, 0), thick + 2, cv2.LINE_AA)
    cv2.putText(img, s, (x, y), FONT, scale, color, thick, cv2.LINE_AA)


def _panel(img, x1, y1, x2, y2, alpha=0.5):
    h, w = img.shape[:2]
    x1, y1, x2, y2 = max(0, x1), max(0, y1), min(w, x2), min(h, y2)
    roi = img[y1:y2, x1:x2]
    if roi.size:
        cv2.addWeighted(np.zeros_like(roi), alpha, roi, 1 - alpha, 0, roi)
        cv2.rectangle(img, (x1, y1), (x2, y2), (95, 95, 95), 1)


def _f(v, fmt="{:.1f}"):
    return "--" if v is None else fmt.format(v)


def _temp_color(t):
    if t is None:
        return GREY
    return RED if t >= TEMP_BAD_C else AMBER if t >= TEMP_WARN_C else GREEN


# ---------------------------------------------------------------- widgets
def _badge(img, x, y, label, color, s):
    (w, h), _ = cv2.getTextSize(label, FONT, 0.5 * s, 1)
    cv2.rectangle(img, (x, y), (x + w + 16, y + h + 12), color, -1)
    cv2.putText(img, label, (x + 8, y + h + 5), FONT, 0.5 * s, (0, 0, 0), 1, cv2.LINE_AA)
    return x + w + 24


def _status(img, t, recording, s):
    now = time.time()
    x, y = int(14 * s), int(14 * s)
    x = _badge(img, x, y, "ARMED" if t["armed"] else "DISARMED", RED if t["armed"] else GREEN, s)
    x = _badge(img, x, y, str(t["mode"]), CYAN, s)
    x = _badge(img, x, y, "LINK" if now - t["last_hb"] < 2 else "NO LINK",
               GREEN if now - t["last_hb"] < 2 else RED, s)
    x = _badge(img, x, y, "SENS" if now - t["last_sensor"] < 2 else "NO SENS",
               GREEN if now - t["last_sensor"] < 2 else AMBER, s)
    if recording and int(now * 2) % 2 == 0:
        _badge(img, x, y, "REC", RED, s)


def _compass(img, heading, cx, y, w, s):
    h = int(44 * s)
    _panel(img, cx - w // 2, y, cx + w // 2, y + h)
    if heading is None:
        _text(img, "HDG --", (cx, y + h // 2 + 6), 0.6 * s, GREY, anchor="c")
        return
    span = 100.0
    ppd = w / span
    names = {0: "N", 90: "E", 180: "S", 270: "W"}
    for d in range(int(heading - span / 2) - 1, int(heading + span / 2) + 2):
        if d % 5:
            continue
        x = int(cx + (d - heading) * ppd)
        if not (cx - w // 2 + 4 < x < cx + w // 2 - 4):
            continue
        dd = d % 360
        tick = int((14 if dd % 15 == 0 else 8) * s)
        cv2.line(img, (x, y + h - 2), (x, y + h - 2 - tick), WHITE, 1)
        if dd in names:
            _text(img, names[dd], (x, y + int(18 * s)), 0.6 * s, AMBER, 2, "c")
        elif dd % 30 == 0:
            _text(img, str(dd), (x, y + int(16 * s)), 0.4 * s, WHITE, 1, "c")
    tri = np.array([[cx, y + h + 2], [cx - 6, y + h + 12], [cx + 6, y + h + 12]])
    cv2.fillPoly(img, [tri], CYAN)
    _text(img, f"{int(heading) % 360:03d}", (cx, y + h + int(30 * s)), 0.6 * s, CYAN, 2, "c")


def _horizon(img, roll, pitch, cx, cy, s):
    R = int(130 * s)
    ppd = 5.0 * s                                   # pixels per degree of pitch
    if roll is None or pitch is None:
        _text(img, "NO ATTITUDE", (cx, cy), 0.6 * s, GREY, anchor="c")
        return
    a = math.radians(-roll)
    ca, sa = math.cos(a), math.sin(a)

    def pt(u, v):
        return (int(cx + u * ca - v * sa), int(cy + u * sa + v * ca))

    for p_line in range(-30, 31, 10):
        v = (pitch - p_line) * ppd
        if abs(v) > R:
            continue
        half = R * (0.9 if p_line == 0 else 0.35)
        gap = 0 if p_line == 0 else 0
        cv2.line(img, pt(-half, v), pt(-gap, v) if gap else pt(half, v), CYAN if p_line == 0 else WHITE, 2 if p_line == 0 else 1, cv2.LINE_AA)
        if p_line:
            _text(img, str(abs(p_line)), pt(half + 14, v), 0.4 * s, WHITE)
    # fixed ROV symbol
    cv2.line(img, (cx - int(34 * s), cy), (cx - int(12 * s), cy), AMBER, 3, cv2.LINE_AA)
    cv2.line(img, (cx + int(12 * s), cy), (cx + int(34 * s), cy), AMBER, 3, cv2.LINE_AA)
    cv2.circle(img, (cx, cy), 3, AMBER, -1)
    # roll arc with pointer
    cv2.ellipse(img, (cx, cy), (R, R), 0, 215, 325, (190, 190, 190), 1, cv2.LINE_AA)
    px = int(cx + R * math.sin(math.radians(roll)))
    py = int(cy - R * math.cos(math.radians(roll)))
    cv2.circle(img, (px, py), int(5 * s), CYAN, -1)
    _text(img, f"R {roll:+.0f}  P {pitch:+.0f}", (cx, cy + R + int(26 * s)), 0.5 * s, WHITE, 1, "c")


def _depth(img, depth, hist, x, y, w, h, s):
    _panel(img, x, y, x + w, y + h)
    _text(img, "DEPTH", (x + w // 2, y + int(20 * s)), 0.5 * s, GREY, anchor="c")
    max_d = max(12.0, math.ceil((depth or 0) * 1.4 / 4) * 4)
    bx1, bx2 = x + int(12 * s), x + int(34 * s)
    by1, by2 = y + int(34 * s), y + h - int(120 * s)
    cv2.rectangle(img, (bx1, by1), (bx2, by2), (110, 110, 110), 1)
    for i in range(0, 5):
        ty = by1 + int((by2 - by1) * i / 4)
        cv2.line(img, (bx2, ty), (bx2 + 6, ty), WHITE, 1)
        _text(img, f"{max_d * i / 4:.0f}", (bx2 + 10, ty + 4), 0.38 * s, GREY)
    if depth is not None:
        fy = by1 + int((by2 - by1) * min(max(depth, 0), max_d) / max_d)
        cv2.rectangle(img, (bx1 + 1, by1 + 1), (bx2 - 1, fy), (230, 160, 40), -1)
        cv2.circle(img, ((bx1 + bx2) // 2, fy), int(5 * s), CYAN, -1)
    _text(img, _f(depth, "{:.2f} m"), (x + w // 2, by2 + int(28 * s)), 0.65 * s, CYAN, 2, "c")
    # sparkline of recent depth
    gx1, gy1, gx2, gy2 = x + int(8 * s), by2 + int(46 * s), x + w - int(8 * s), y + h - int(10 * s)
    cv2.rectangle(img, (gx1, gy1), (gx2, gy2), (80, 80, 80), 1)
    vals = [v for v in hist if v is not None]
    if len(vals) > 2:
        lo, hi = min(vals), max(vals)
        rng = max(hi - lo, 0.5)
        pts = [(int(gx1 + (gx2 - gx1) * i / (len(vals) - 1)),
                int(gy2 - (gy2 - gy1) * (v - lo) / rng * 0.9 - 2)) for i, v in enumerate(vals)]
        cv2.polylines(img, [np.array(pts)], False, GREEN, 1, cv2.LINE_AA)
        _text(img, "60s", (gx1 + 3, gy1 + int(13 * s)), 0.35 * s, GREY)


def _battery(img, volts, amps, x, y, w, s):
    h = int(86 * s)
    _panel(img, x, y, x + w, y + h)
    _text(img, "BATTERY", (x + 10, y + int(20 * s)), 0.5 * s, GREY)
    frac = 0.0 if volts is None else min(max((volts - BATT_MIN_V) / (BATT_MAX_V - BATT_MIN_V), 0), 1)
    col = RED if frac < 0.15 else AMBER if frac < 0.35 else GREEN
    bx1, bx2, by = x + 10, x + w - 10, y + int(32 * s)
    cv2.rectangle(img, (bx1, by), (bx2, by + int(16 * s)), (110, 110, 110), 1)
    cv2.rectangle(img, (bx1 + 1, by + 1), (bx1 + int((bx2 - bx1 - 2) * frac), by + int(16 * s) - 1), col, -1)
    _text(img, f"{_f(volts, '{:.2f}')} V   {_f(amps)} A", (x + 10, y + int(70 * s)), 0.55 * s, col, 1)


def _temps(img, t, x, y, w, s):
    rows = [("Encl T1", (t["enc_temps"] or [None, None])[0]),
            ("Encl T2", (t["enc_temps"] or [None, None, None])[1] if len(t["enc_temps"] or []) > 1 else None),
            ("Encl baro", t["enc_baro_temp"]),
            ("Water", t["water_temp"])]
    h = int((34 + 24 * len(rows)) * s) + (int(24 * s) if t["overtemp"] else 0)
    _panel(img, x, y, x + w, y + h)
    _text(img, "TEMPERATURE", (x + 10, y + int(20 * s)), 0.5 * s, GREY)
    yy = y + int(44 * s)
    for name, v in rows:
        c = GREY if name == "Water" and v is None else _temp_color(v) if name != "Water" else CYAN
        _text(img, name, (x + 10, yy), 0.5 * s, WHITE)
        _text(img, _f(v) + " C", (x + w - 10, yy), 0.55 * s, c, 1, "r")
        yy += int(24 * s)
    if t["overtemp"]:
        _text(img, "ENCLOSURE OVERTEMP!", (x + w // 2, yy), 0.55 * s, RED, 2, "c")


def _sonar(img, t, cx, y, w, s):
    h = int(88 * s)
    _panel(img, cx - w // 2, y, cx + w // 2, y + h)
    _text(img, "SONAR", (cx - w // 2 + 10, y + int(18 * s)), 0.5 * s, GREY)
    for i, (key, label) in enumerate((("sonar_fwd", "FWD"), ("sonar_down", "DOWN"))):
        yy = y + int((38 + 26 * i) * s)
        d = t.get(key)
        _text(img, label, (cx - w // 2 + 10, yy + 4), 0.5 * s, WHITE)
        bx1, bx2 = cx - w // 2 + int(62 * s), cx + w // 2 - int(150 * s)
        cv2.rectangle(img, (bx1, yy - 8), (bx2, yy + 8), (110, 110, 110), 1)
        if d:
            m = d["mm"] / 1000.0
            frac = 1 - min(m, SONAR_MAX_M) / SONAR_MAX_M          # fuller bar = closer
            col = RED if m < SONAR_BAD_M else AMBER if m < SONAR_WARN_M else GREEN
            cv2.rectangle(img, (bx1 + 1, yy - 7), (bx1 + 1 + int((bx2 - bx1 - 2) * frac), yy + 7), col, -1)
            _text(img, f"{m:.2f} m  {d['conf']}%", (cx + w // 2 - 10, yy + 5), 0.5 * s, col, 1, "r")
        else:
            _text(img, "no echo", (cx + w // 2 - 10, yy + 5), 0.5 * s, GREY, 1, "r")


def _arm_and_lights(img, arm_pwm, light_pwm, x, y, s):
    w, h = int(210 * s), int(150 * s)
    _panel(img, x, y, x + w, y + h)
    _text(img, "ARM", (x + 10, y + int(18 * s)), 0.5 * s, GREY)
    _text(img, "LIGHTS", (x + int(120 * s), y + int(18 * s)), 0.5 * s, GREY)
    bh = int(88 * s)
    for i, p in enumerate(arm_pwm):
        bx = x + int((14 + 30 * i) * s)
        by = y + int(30 * s)
        frac = (p - PWM_MIN) / (PWM_MAX - PWM_MIN)
        cv2.rectangle(img, (bx, by), (bx + int(18 * s), by + bh), (110, 110, 110), 1)
        cv2.rectangle(img, (bx + 1, by + bh - int(bh * frac)), (bx + int(18 * s) - 1, by + bh - 1), AMBER, -1)
        _text(img, f"J{i + 1}", (bx + int(9 * s), by + bh + int(18 * s)), 0.42 * s, WHITE, 1, "c")
    for i, p in enumerate(light_pwm):
        bx = x + int((124 + 36 * i) * s)
        by = y + int(30 * s)
        frac = (p - PWM_MIN) / (PWM_MAX - PWM_MIN)
        cv2.rectangle(img, (bx, by), (bx + int(22 * s), by + bh), (110, 110, 110), 1)
        cv2.rectangle(img, (bx + 1, by + bh - int(bh * frac)), (bx + int(22 * s) - 1, by + bh - 1), (80, 240, 255), -1)
        _text(img, f"{int(frac * 100)}%", (bx + int(11 * s), by + bh + int(18 * s)), 0.42 * s, WHITE, 1, "c")


def _log(img, lines, x, y, s):
    for i, line in enumerate(lines[-4:]):
        _text(img, line[:44], (x, y + int(20 * s) * i), 0.45 * s, AMBER)


# ---------------------------------------------------------------- main entry
def draw_hud(img, tel, arm_pwm, light_pwm, depth_hist, recording=False):
    h, w = img.shape[:2]
    s = h / 720.0
    m = int(14 * s)

    _status(img, tel, recording, s)
    _compass(img, tel["heading"], w // 2, m, int(480 * s), s)
    _horizon(img, tel["roll"], tel["pitch"], w // 2, h // 2, s)
    _depth(img, tel["depth"], depth_hist, m, int(70 * s), int(130 * s), int(400 * s), s)

    rw = int(230 * s)
    _battery(img, tel["volts"], tel["amps"], w - rw - m, m, rw, s)
    _temps(img, tel, w - rw - m, m + int(100 * s), rw, s)

    _sonar(img, tel, w // 2, h - int(88 * s) - m, int(520 * s), s)
    _arm_and_lights(img, arm_pwm, light_pwm, m, h - int(150 * s) - m, s)
    _log(img, tel["log"], w - int(330 * s), h - int(86 * s), s)
    return img
