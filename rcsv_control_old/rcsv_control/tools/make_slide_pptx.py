#!/usr/bin/env python3
"""
Editable PowerPoint version of the system diagram: every element is a native shape, and
each component is a NAMED GROUP (click to move it as one piece, double-click into it to
edit a part). No filled background - just outline panels you can delete.

Uses python-pptx (not pptxgenjs) because it can create grouped shapes.
  python tools/make_slide_pptx.py  ->  docs/rcsv_system_slide.pptx
"""
import os
import sys

from pptx import Presentation
from pptx.util import Inches, Pt
from pptx.dml.color import RGBColor
from pptx.enum.shapes import MSO_SHAPE, MSO_CONNECTOR
from pptx.enum.text import PP_ALIGN, MSO_ANCHOR
from pptx.oxml.ns import qn

sys.path.insert(0, os.path.dirname(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from make_slide_diagram import sub_geometry                            # noqa: E402

# same coordinate system as make_slide_diagram.py: 160 x 90 units, y up
S = 13.333 / 160.0


def X(u):
    return Inches(u * S)


def Y(u):
    return Inches((90 - u) * S)


def L(u):
    return Inches(u * S)


C = dict(ink="1F2A37", sub="5B6675", teal="1D9E75", teal_l="9FD8C4", purple="534AB7",
         purple_l="EEEDFE", coral="D85A30", pcb_g="2E7D4F", pcb_b="2A5FA8", silver="C9CED6",
         thr="7FD36B", thr_d="3F7A33", orange="F08A24", gold="E0A800", gold_t="B38600",
         gray="6B7685", panel="C5CCD6", esc="24344A", esc_l="3E5675", dark="3A4350",
         screen="0B2A45", key="5E6773", base="A9B1BC", white="FFFFFF", pin="E6C34A",
         pin2="D7DBE1", chip="14243A", nav_d="1D447C", motor="3A3F46")
FONT = "Calibri"


def rgb(h):
    return RGBColor.from_string(h)


def _strip_style(shp):
    """Remove the default <p:style> so no theme shadow/colour is applied - only our explicit ones."""
    st = shp._element.find(qn("p:style"))
    if st is not None:
        shp._element.remove(st)


def box(shapes, kind, x, y, w, h, fill=None, line=None, lw=0.75, name=None, radius=None,
        rot=None):
    """Shape with bottom-left (x, y) in diagram units."""
    shp = shapes.add_shape(kind, X(x), Y(y + h), L(w), L(h))
    if fill:
        shp.fill.solid()
        shp.fill.fore_color.rgb = rgb(fill)
    else:
        shp.fill.background()
    if line:
        shp.line.color.rgb = rgb(line)
        shp.line.width = Pt(lw)
    else:
        shp.line.fill.background()
    if radius is not None and kind == MSO_SHAPE.ROUNDED_RECTANGLE:
        shp.adjustments[0] = radius
    if rot is not None:
        shp.rotation = rot
    _strip_style(shp)
    if name:
        shp.name = name
    if shp.has_text_frame:
        shp.text_frame.text = ""
    return shp


def text(shapes, x, y, s, size=12, color="ink", bold=False, align="center", w=None, name=None):
    """Single-line text centred (or left-aligned) on point (x, y)."""
    w = w if w is not None else max(6.0, len(s) * size * 0.095)
    left = x - w / 2 if align == "center" else (x if align == "left" else x - w)
    h = size * 0.22                                 # ~1.3 x line height
    tb = shapes.add_textbox(X(left), Y(y + h / 2), L(w), L(h))
    tf = tb.text_frame
    tf.margin_left = tf.margin_right = tf.margin_top = tf.margin_bottom = 0
    tf.word_wrap = True
    tf.vertical_anchor = MSO_ANCHOR.MIDDLE
    p = tf.paragraphs[0]
    p.alignment = {"center": PP_ALIGN.CENTER, "left": PP_ALIGN.LEFT, "right": PP_ALIGN.RIGHT}[align]
    r = p.add_run()
    r.text = s
    r.font.size = Pt(size)
    r.font.bold = bold
    r.font.name = FONT
    r.font.color.rgb = rgb(C.get(color, color))
    if name:
        tb.name = name
    return tb


def line(shapes, p0, p1, color="ink", lw=1.5, arrow_end=False, arrow_both=False, name=None):
    cn = shapes.add_connector(MSO_CONNECTOR.STRAIGHT, X(p0[0]), Y(p0[1]), X(p1[0]), Y(p1[1]))
    _strip_style(cn)
    cn.line.color.rgb = rgb(C.get(color, color))
    cn.line.width = Pt(lw)
    ln = cn.line._get_or_add_ln()
    if arrow_both:
        ln.append(ln.makeelement(qn("a:headEnd"), {"type": "triangle", "w": "med", "len": "med"}))
    if arrow_end or arrow_both:
        ln.append(ln.makeelement(qn("a:tailEnd"), {"type": "triangle", "w": "med", "len": "med"}))
    if name:
        cn.name = name
    return cn


def group(shapes, name):
    g = shapes.add_group_shape()
    g.name = name
    return g.shapes, g


# ----------------------------------------------------------------- components
def laptop(sh, x, y, w):
    g, grp = group(sh, "Laptop")
    h = w * 0.62
    box(g, MSO_SHAPE.ROUNDED_RECTANGLE, x, y + h * 0.22, w, h * 0.78, C["dark"], radius=0.06,
        name="lid")
    box(g, MSO_SHAPE.RECTANGLE, x + w * 0.05, y + h * 0.28, w * 0.9, h * 0.66, C["screen"],
        name="screen")
    cx, cy, s = x + w * 0.38, y + h * 0.6, w * 0.13
    pts = [(0, 0), (1, 0.45), (1, 1.25), (0, 0.8)]
    P = [(cx + px * s, cy - s * 0.5 + py * s) for px, py in pts]
    for i in range(4):
        line(g, P[i], P[(i + 1) % 4], "CFE3F5", 1.0)
        line(g, P[i], (P[i][0] + s * 0.7, P[i][1] - s * 0.25), "CFE3F5", 0.75)
    Q = [(px + s * 0.7, py - s * 0.25) for px, py in P]
    for i in range(4):
        line(g, Q[i], Q[(i + 1) % 4], "FFD24A", 1.25)
    box(g, MSO_SHAPE.OVAL, x + w * 0.73, y + h * 0.68, w * 0.14, w * 0.14, "3C82C8", name="horizon")
    box(g, MSO_SHAPE.TRAPEZOID, x - w * 0.06, y, w * 1.12, h * 0.2, C["base"], line="7D8794",
        name="keyboard base")
    for r in range(3):
        for c in range(10):
            box(g, MSO_SHAPE.RECTANGLE, x + w * (0.08 + c * 0.085), y + h * (0.035 + r * 0.05),
                w * 0.065, h * 0.035, C["key"])
    return grp


def pi_navigator(sh, x, y, w):
    g, grp = group(sh, "Raspberry Pi 4 + Navigator")
    h = w * 0.66
    box(g, MSO_SHAPE.ROUNDED_RECTANGLE, x + 1.6, y - 1.6, w, h, C["pcb_g"], "1F5A38",
        radius=0.05, name="Raspberry Pi")
    for k, (yy, hh) in enumerate([(0.08, 0.24), (0.38, 0.24), (0.68, 0.24)]):
        box(g, MSO_SHAPE.RECTANGLE, x + 1.6 + w - 1.2, y - 1.6 + h * yy, 3.4, h * hh, C["silver"],
            "8E96A3", 0.5, name=["USB", "USB", "Ethernet"][k])
    box(g, MSO_SHAPE.ROUNDED_RECTANGLE, x, y, w, h, C["pcb_b"], C["nav_d"], radius=0.05,
        name="Navigator")
    for i in range(16):
        for j in range(3):
            box(g, MSO_SHAPE.RECTANGLE, x + 2 + i * (w - 4) / 16, y + 1.2 + j * 1.0, 0.6, 0.6,
                C["pin"] if j == 0 else C["pin2"])
    text(g, x + w / 2, y + 5.3, "PWM outputs 1–16", 9, "white")
    box(g, MSO_SHAPE.RECTANGLE, x + w * 0.55, y + h * 0.55, 3.2, 3.2, C["chip"], name="IMU chip")
    text(g, x + w * 0.55 + 1.6, y + h * 0.55 - 1.0, "IMU", 9, "white")
    box(g, MSO_SHAPE.RECTANGLE, x + w * 0.2, y + h * 0.6, 4.5, 3.0, C["chip"])
    for k in range(4):
        box(g, MSO_SHAPE.RECTANGLE, x + 1.5 + k * 3.2, y + h - 2.4, 2.4, 1.4, "F2F2EE")
    box(g, MSO_SHAPE.RECTANGLE, x + w * 0.2, y + h * 0.36, w * 0.6, 0.9, C["nav_d"])
    return grp


def esc_bank(sh, x0, y0):
    g, grp = group(sh, "8 ESCs")
    w = 7.2
    h = w * 0.5
    for r_ in range(4):
        for c_ in range(2):
            x, y = x0 + c_ * 9.5, y0 - r_ * 6.2
            box(g, MSO_SHAPE.ROUNDED_RECTANGLE, x, y, w, h, C["esc"], radius=0.15,
                name=f"ESC {r_ * 2 + c_ + 1}")
            box(g, MSO_SHAPE.RECTANGLE, x + w * 0.15, y + h * 0.3, w * 0.7, h * 0.4, C["esc_l"])
            for k, col in enumerate(["111111", "555555", "888888"]):
                yy = y + h * (0.25 + k * 0.25)
                line(g, (x + w, yy), (x + w + 1.4, yy), col, 1.25)
    return grp


def thruster(sh, x, y, Lw):
    g, grp = group(sh, "U01 thruster")
    H = Lw * 0.5
    line(g, (x - 3, y + H / 2), (x, y + H / 2), "222222", 2.0)
    box(g, MSO_SHAPE.ROUNDED_RECTANGLE, x, y + H * 0.2, Lw * 0.3, H * 0.6, C["motor"],
        radius=0.15, name="motor")
    box(g, MSO_SHAPE.ROUNDED_RECTANGLE, x + Lw * 0.22, y, Lw * 0.78, H, C["thr"], "4F9A3F", 1.0,
        radius=0.2, name="shroud")
    for k in range(3):
        box(g, MSO_SHAPE.OVAL, x + Lw * (0.37 + k * 0.2) - Lw * 0.05, y + H * 0.29, Lw * 0.1,
            H * 0.42, C["thr_d"])
    box(g, MSO_SHAPE.ISOSCELES_TRIANGLE, x + Lw * 0.98, y + H * 0.33, Lw * 0.17, H * 0.34,
        C["orange"], rot=90, name="nose cone")
    return grp


def sub_layout(sh, cx, cy, s):
    g, grp = group(sh, "Sub thruster layout")
    geo = sub_geometry(cx, cy, s)
    for a, b, front in geo["edges"]:
        line(g, a, b, "gold" if front else "gray", 2.5 if front else 1.5)
    f0, fx = geo["front"]
    line(g, f0, fx, "gold", 2.25, arrow_end=True, name="front arrow")
    text(g, fx[0] + 0.8, fx[1] - 0.6, "front", 13, "gold_t", True, "left", w=8)
    for i, p in enumerate(geo["thrusters"]):
        c = box(g, MSO_SHAPE.OVAL, p[0] - 1.9, p[1] - 1.9, 3.8, 3.8, C["thr"], "4F9A3F", 1.0,
                name=f"T{i + 1}")
        tf = c.text_frame
        tf.margin_left = tf.margin_right = tf.margin_top = tf.margin_bottom = 0
        tf.vertical_anchor = MSO_ANCHOR.MIDDLE
        para = tf.paragraphs[0]
        para.alignment = PP_ALIGN.CENTER
        r = para.add_run()
        r.text = str(i + 1)
        r.font.size, r.font.bold, r.font.name = Pt(10), True, FONT
        r.font.color.rgb = rgb(C["ink"])
    return grp


# ----------------------------------------------------------------- slide
def main():
    prs = Presentation()
    prs.slide_width = Inches(13.333)
    prs.slide_height = Inches(7.5)
    slide = prs.slides.add_slide(prs.slide_layouts[6])               # blank
    sh = slide.shapes

    text(sh, 5, 84, "How the RCSV is controlled", 32, "ink", True, "left", w=100, name="Title")
    text(sh, 5, 78.8, "From a keypress to thrust, about 50 times per second", 16, "sub",
         align="left", w=100, name="Subtitle")

    g, _ = group(sh, "Topside panel")
    box(g, MSO_SHAPE.ROUNDED_RECTANGLE, 3, 20, 37, 53, None, C["teal_l"], 1.25, radius=0.05,
        name="topside outline")
    text(g, 21.5, 69, "Topside laptop", 16, "teal", True)
    text(g, 21.5, 32.5, "fly.py", 15, "ink", True)
    text(g, 21.5, 28.2, "keyboard / gamepad in", 12, "sub")
    text(g, 21.5, 24.6, "live 3-D view out", 12, "sub")
    laptop(sh, 7, 37, 29)

    g, _ = group(sh, "On the sub panel")
    box(g, MSO_SHAPE.ROUNDED_RECTANGLE, 45, 20, 112, 53, None, C["panel"], 1.25, radius=0.03,
        name="sub outline")
    text(g, 101, 69, "On the sub", 16, "ink", True)

    pi_navigator(sh, 50, 41, 30)
    g, _ = group(sh, "Pi labels")
    lbl = box(g, MSO_SHAPE.ROUNDED_RECTANGLE, 48.5, 62.2, 34, 4.4, C["purple_l"], radius=0.2,
              name="software tag")
    text(g, 65.5, 64.4, "BlueOS + ArduSub (custom)", 12, "purple", True)
    text(g, 66, 36.6, "Raspberry Pi 4 + Navigator", 13, "ink", True)
    text(g, 66, 33.2, "IMU keeps it level · mixer = Table 2-1", 11, "sub", w=34)

    esc_bank(sh, 93, 59)
    g, _ = group(sh, "ESC labels")
    text(g, 102.5, 33.5, "8 ESCs", 13, "ink", True)
    text(g, 102.5, 30.2, "pulse → motor power", 11, "sub")

    sub_layout(sh, 133, 51, 29)
    text(sh, 134, 32.0, "8 thrusters (T1–T8)", 13, "ink", True, name="thrusters label")
    thruster(sh, 124, 23.0, 12.5)
    text(sh, 140.6, 26.2, "U01 thruster", 11, "sub", align="left", w=12, name="U01 label")

    g, _ = group(sh, "Connections")
    line(g, (37, 50), (49, 52), "ink", 2.25, arrow_both=True, name="tether")
    text(g, 43.5, 57.8, "Ethernet", 11, "ink", True)
    text(g, 43.5, 55.2, "tether", 11, "ink", True)
    line(g, (70, 43.2), (85.5, 43.2), "purple", 2.5, name="PWM bundle")
    for k in range(4):
        line(g, (85.5, 43.2), (92.6, 43 + k * 6.2), "purple", 1.25, arrow_end=True)
    text(g, 87.6, 37.6, "PWM signals 1–8", 11, "purple", True)
    line(g, (112.2, 50), (121, 50), "ink", 2.0, arrow_end=True, name="motor wires")
    text(g, 116.6, 54.2, "3 wires", 10, "sub")
    text(g, 116.6, 52, "each", 10, "sub")

    steps = [("1", "Press a key", "e.g. W = forward"),
             ("2", "fly.py sends 6 numbers", "surge, sway, heave, roll, pitch, yaw"),
             ("3", "ArduSub balances + mixes", "adds IMU correction, splits to T1–T8"),
             ("4", "ESCs spin the thrusters", "the sub moves and stays level")]
    for k, (n, head, subt) in enumerate(steps):
        g, _ = group(sh, f"Step {n}")
        x0 = 5 + k * 38
        col = C["teal"] if k < 2 else (C["purple"] if k == 2 else C["coral"])
        c = box(g, MSO_SHAPE.OVAL, x0 + 0.2, 8.6, 4.8, 4.8, col, name=f"step {n} badge")
        tf = c.text_frame
        tf.margin_left = tf.margin_right = tf.margin_top = tf.margin_bottom = 0
        tf.vertical_anchor = MSO_ANCHOR.MIDDLE
        para = tf.paragraphs[0]
        para.alignment = PP_ALIGN.CENTER
        r = para.add_run()
        r.text = n
        r.font.size, r.font.bold, r.font.name = Pt(14), True, FONT
        r.font.color.rgb = rgb("FFFFFF")
        text(g, x0 + 6.2, 12.5, head, 13, "ink", True, "left", w=28)
        text(g, x0 + 6.2, 9.2, subt, 10.5, "sub", align="left", w=28)
        if k < 3:
            line(g, (x0 + 34.5, 11.0), (x0 + 37.3, 11.0), "sub", 1.25, arrow_end=True)

    out = os.path.join(os.path.dirname(__file__), "..", "docs", "rcsv_system_slide.pptx")
    prs.save(out)
    print(f"wrote {os.path.normpath(out)}")


if __name__ == "__main__":
    main()
