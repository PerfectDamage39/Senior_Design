#!/usr/bin/env python3
"""
Slide-ready system diagram (16:9) with simple drawings of the actual hardware.
  python tools/make_slide_diagram.py  ->  docs/rcsv_system_slide.png / .svg
"""
import os
import sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, Rectangle, Ellipse, Polygon, Circle, FancyArrowPatch

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from vehicle_config import VEHICLE                                   # noqa: E402
from rcsv.allocation import box_corners, thruster_geometry           # noqa: E402

INK = "#1f2a37"
SUB = "#5b6675"
TEAL = "#1d9e75"
TEAL_L = "#e1f5ee"
PURPLE = "#534ab7"
PURPLE_L = "#eeedfe"
CORAL = "#d85a30"
PCB_G = "#2e7d4f"
PCB_B = "#2a5fa8"
SILVER = "#c9ced6"
THR_G = "#7fd36b"
ORANGE = "#f08a24"


def rbox(ax, x, y, w, h, fc, ec="none", r=1.2, lw=1.0, z=1, ls="-"):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle=f"round,pad=0,rounding_size={r}",
                                fc=fc, ec=ec, lw=lw, zorder=z, ls=ls))


def txt(ax, x, y, s, size=15, color=INK, weight="normal", ha="center", va="center", z=10):
    ax.text(x, y, s, fontsize=size, color=color, weight=weight, ha=ha, va=va, zorder=z)


def arrow(ax, p0, p1, color=INK, lw=2.2, style="-|>", rad=0.0, z=5, both=False):
    ax.add_patch(FancyArrowPatch(p0, p1, arrowstyle=("<|-|>" if both else style), mutation_scale=18,
                                 color=color, lw=lw, zorder=z,
                                 connectionstyle=f"arc3,rad={rad}"))


# ----------------------------------------------------------------- hardware drawings
def laptop(ax, x, y, w):
    h = w * 0.62
    rbox(ax, x, y + h * 0.22, w, h * 0.78, "#3a4350", r=1.0, z=2)           # lid
    ax.add_patch(Rectangle((x + w * 0.05, y + h * 0.28), w * 0.9, h * 0.66, fc="#0b2a45", zorder=3))
    # little wireframe sub on the screen, like fly.py's 3-D view
    cx, cy, s = x + w * 0.38, y + h * 0.6, w * 0.13
    pts = np.array([[0, 0], [1, 0.45], [1, 1.25], [0, 0.8], [0, 0]]) * s + [cx, cy - s * 0.5]
    ax.plot(pts[:, 0], pts[:, 1], color="#cfe3f5", lw=1.4, zorder=4)
    ax.plot(pts[:, 0] + s * 0.7, pts[:, 1] - s * 0.25, color="#ffd24a", lw=1.6, zorder=4)
    for i in range(4):
        ax.plot([pts[i, 0], pts[i, 0] + s * 0.7], [pts[i, 1], pts[i, 1] - s * 0.25],
                color="#cfe3f5", lw=1.0, zorder=4)
    ax.add_patch(Circle((x + w * 0.8, y + h * 0.75), w * 0.07, fc="#3c82c8", zorder=4))   # horizon ball
    ax.add_patch(Polygon([[x + w * 0.73, y + h * 0.75], [x + w * 0.87, y + h * 0.75],
                          [x + w * 0.87, y + h * 0.7], [x + w * 0.73, y + h * 0.7]],
                         fc="#7a5530", zorder=4))
    # base / keyboard
    ax.add_patch(Polygon([[x - w * 0.06, y], [x + w * 1.06, y], [x + w * 0.98, y + h * 0.2],
                          [x + w * 0.02, y + h * 0.2]], fc="#a9b1bc", ec="#7d8794", zorder=2))
    for r in range(3):
        for c in range(10):
            ax.add_patch(Rectangle((x + w * (0.08 + c * 0.085), y + h * (0.035 + r * 0.05)),
                                   w * 0.065, h * 0.035, fc="#5e6773", zorder=3))


def pi_navigator(ax, x, y, w):
    h = w * 0.66
    # Raspberry Pi (green), slightly offset so it peeks out under the Navigator
    rbox(ax, x + 1.6, y - 1.6, w, h, PCB_G, ec="#1f5a38", r=1.0, z=2)
    for k, (yy, hh) in enumerate([(0.08, 0.24), (0.38, 0.24), (0.68, 0.24)]):  # USB, USB, Ethernet
        ax.add_patch(Rectangle((x + 1.6 + w - 1.2, y - 1.6 + h * yy), 3.4, h * hh,
                               fc=SILVER, ec="#8e96a3", lw=0.8, zorder=3))
    # Navigator (blue) on top
    rbox(ax, x, y, w, h, PCB_B, ec="#1d447c", r=1.0, z=4)
    for i in range(16):                                                # PWM header, 3 rows
        for j in range(3):
            ax.add_patch(Rectangle((x + 2 + i * (w - 4) / 16, y + 1.2 + j * 1.0), 0.6, 0.6,
                                   fc="#e6c34a" if j == 0 else "#d7dbe1", zorder=5))
    txt(ax, x + w / 2, y + 5.3, "PWM outputs 1–16", 9, "white", z=6)
    ax.add_patch(Rectangle((x + w * 0.55, y + h * 0.55), 3.2, 3.2, fc="#14243a", zorder=5))   # IMU
    txt(ax, x + w * 0.55 + 1.6, y + h * 0.55 - 1.2, "IMU", 9, "white", z=6)
    ax.add_patch(Rectangle((x + w * 0.2, y + h * 0.6), 4.5, 3.0, fc="#14243a", zorder=5))     # chip
    for k in range(4):                                                 # JST connectors
        ax.add_patch(Rectangle((x + 1.5 + k * 3.2, y + h - 2.4), 2.4, 1.4, fc="#f2f2ee", zorder=5))
    ax.add_patch(Rectangle((x + w * 0.2, y + h * 0.42), w * 0.6, 0.9, fc="#1d447c", zorder=5))


def battery(ax, x, y, w):
    h = w * 0.45
    rbox(ax, x, y, w, h, "#3d4652", r=0.8, z=3)
    rbox(ax, x + w * 0.06, y + h * 0.25, w * 0.88, h * 0.5, "#f1c84b", r=0.4, z=4)
    txt(ax, x + w / 2, y + h / 2, "12–16 V", 11, INK, "bold", z=5)
    ax.plot([x + w, x + w + 2.4], [y + h * 0.7, y + h * 0.7], color="#d13b2c", lw=3, zorder=3)
    ax.plot([x + w, x + w + 2.4], [y + h * 0.35, y + h * 0.35], color="#222", lw=3, zorder=3)


def esc(ax, x, y, w):
    h = w * 0.5
    rbox(ax, x, y, w, h, "#24344a", r=0.5, z=3)
    ax.add_patch(Rectangle((x + w * 0.15, y + h * 0.3), w * 0.7, h * 0.4, fc="#3e5675", zorder=4))
    for k, col in enumerate(["#111", "#555", "#888"]):                 # 3 motor wires
        ax.plot([x + w, x + w + 1.4], [y + h * (0.25 + k * 0.25)] * 2, color=col, lw=1.6, zorder=3)


def thruster(ax, x, y, L):
    """Side view of a U01-style thruster: green ducted shroud, orange nose, cable."""
    H = L * 0.5
    ax.plot([x - 3, x], [y + H / 2, y + H / 2], color="#222", lw=2.5, zorder=3)           # cable
    rbox(ax, x, y + H * 0.2, L * 0.3, H * 0.6, "#3a3f46", r=0.5, z=3)                       # motor
    rbox(ax, x + L * 0.22, y, L * 0.78, H, THR_G, ec="#4f9a3f", r=1.2, lw=1.2, z=4)         # shroud
    for k in range(3):
        ax.add_patch(Ellipse((x + L * (0.37 + k * 0.2), y + H * 0.5), L * 0.1, H * 0.42,
                             fc="#3f7a33", zorder=5))
    ax.add_patch(Polygon([[x + L, y + H * 0.3], [x + L + L * 0.14, y + H * 0.5],
                          [x + L, y + H * 0.7]], fc=ORANGE, zorder=5))


def sub_geometry(cx, cy, s):
    """Projected 2-D geometry of the real thruster layout (actual front), shared with the
    PowerPoint builder: corners, edges (with front flag), thruster points, front arrow."""
    corners = box_corners(VEHICLE.layout)
    r, _ = thruster_geometry(VEHICLE.layout)
    cam = np.array([1.0, -0.62, 0.95])                  # front-right-above (vehicle frame)
    fwd = -cam / np.linalg.norm(cam)
    right = np.cross(fwd, [0, 0, 1.0]); right /= np.linalg.norm(right)
    up = np.cross(right, fwd)
    P = lambda p: np.array([cx + s * np.dot(p, right), cy + s * np.dot(p, up)])
    edges = []
    for i in range(8):
        for j in range(i + 1, 8):
            if np.sum(corners[i] != corners[j]) == 1:
                edges.append((P(corners[i]), P(corners[j]), corners[i][0] > 0 and corners[j][0] > 0))
    xf = corners[:, 0].max()
    return dict(edges=edges, thrusters=[P(r[i]) for i in range(8)],
                front=(P(np.array([xf, 0, 0])), P(np.array([xf + 0.42, 0, 0]))))


def sub_wireframe(ax, cx, cy, s):
    """The real thruster layout (vehicle frame, actual front), T1-T8 numbered."""
    g = sub_geometry(cx, cy, s)
    for a, b, front in g["edges"]:
        ax.plot([a[0], b[0]], [a[1], b[1]], color="#e0a800" if front else "#6b7685",
                lw=3.2 if front else 2.0, zorder=4)
    for i, p in enumerate(g["thrusters"]):
        ax.add_patch(Circle(p, 1.9, fc=THR_G, ec="#4f9a3f", lw=1.2, zorder=6))
        txt(ax, p[0], p[1], str(i + 1), 11, INK, "bold", z=7)
    f0, fx = g["front"]
    arrow(ax, f0, fx, "#e0a800", 3.0)
    txt(ax, fx[0] + 0.8, fx[1] - 0.6, "front", 13, "#b38600", "bold", ha="left")


# ----------------------------------------------------------------- slide
def main():
    fig = plt.figure(figsize=(16, 9), dpi=120)
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(0, 160)
    ax.set_ylim(0, 90)
    ax.set_aspect("equal")
    ax.axis("off")
    fig.patch.set_alpha(0.0)

    txt(ax, 5, 84, "How the RCSV is controlled", 30, INK, "bold", ha="left")
    txt(ax, 5, 78.8, "From a keypress to thrust, about 50 times per second", 16, SUB, ha="left")

    # topside panel (outline only - no background fill)
    rbox(ax, 3, 20, 37, 53, "none", ec="#9fd8c4", r=2.0, lw=1.6, z=0)
    txt(ax, 21.5, 69, "Topside laptop", 18, TEAL, "bold")
    laptop(ax, 7, 37, 29)
    txt(ax, 21.5, 32.5, "fly.py", 16, INK, "bold")
    txt(ax, 21.5, 28.2, "keyboard / gamepad in", 13, SUB)
    txt(ax, 21.5, 24.6, "live 3-D view out", 13, SUB)

    # on-the-sub panel (outline only)
    rbox(ax, 45, 20, 112, 53, "none", ec="#c5ccd6", r=2.0, lw=1.6, z=0)
    txt(ax, 101, 69, "On the sub", 18, INK, "bold")

    pi_navigator(ax, 50, 41, 30)
    rbox(ax, 48.5, 62.2, 34, 4.4, PURPLE_L, r=0.8, z=1)
    txt(ax, 65.5, 64.4, "BlueOS + ArduSub (custom)", 12.5, PURPLE, "bold")
    txt(ax, 66, 36.6, "Raspberry Pi 4 + Navigator", 14, INK, "bold")
    txt(ax, 66, 33.2, "IMU keeps it level · mixer = Table 2-1", 11.5, SUB)

    for r_ in range(4):                                                # 8 ESCs, 2 x 4
        for c_ in range(2):
            esc(ax, 93 + c_ * 9.5, 59 - r_ * 6.2, 7.2)
    txt(ax, 102.5, 33.5, "8 ESCs", 14, INK, "bold")
    txt(ax, 102.5, 30.2, "pulse → motor power", 11.5, SUB)

    sub_wireframe(ax, 133, 51, 29)
    txt(ax, 134, 32.0, "8 thrusters (T1–T8)", 14, INK, "bold")
    thruster(ax, 124, 23.0, 12.5)
    txt(ax, 140.6, 26.2, "U01 thruster", 11, SUB, ha="left")

    # connections
    arrow(ax, (37, 50), (49, 52), INK, 3.0, both=True, rad=-0.25)
    txt(ax, 43.5, 57.8, "Ethernet", 12, INK, "bold")
    txt(ax, 43.5, 55.2, "tether", 12, INK, "bold")
    ax.plot([70, 85.5], [43.2, 43.2], color=PURPLE, lw=3.2, zorder=6, solid_capstyle="round")
    for k in range(4):
        arrow(ax, (85.5, 43.2), (92.6, 43 + k * 6.2), PURPLE, 1.6, z=2)
    txt(ax, 87.6, 37.6, "PWM signals 1–8", 11, PURPLE, "bold")
    arrow(ax, (112.2, 50), (121, 50), INK, 2.6)
    txt(ax, 116.6, 54.2, "3 wires", 11, SUB)
    txt(ax, 116.6, 52, "each", 11, SUB)

    # bottom steps
    steps = [("1", "Press a key", "e.g. W = forward"),
             ("2", "fly.py sends 6 numbers", "surge, sway, heave, roll, pitch, yaw"),
             ("3", "ArduSub balances + mixes", "adds IMU correction, splits to T1–T8"),
             ("4", "ESCs spin the thrusters", "the sub moves and stays level")]
    for k, (n, head, sub) in enumerate(steps):
        x0 = 5 + k * 38
        ax.add_patch(Circle((x0 + 2.6, 11.0), 2.4, fc=TEAL if k < 2 else (PURPLE if k == 2 else CORAL),
                            zorder=5))
        txt(ax, x0 + 2.6, 11.0, n, 15, "white", "bold")
        txt(ax, x0 + 6.2, 12.5, head, 14, INK, "bold", ha="left")
        txt(ax, x0 + 6.2, 9.2, sub, 11, SUB, ha="left")
        if k < 3:
            arrow(ax, (x0 + 34.5, 11.0), (x0 + 37.3, 11.0), SUB, 1.6)

    out = os.path.join(os.path.dirname(__file__), "..", "docs", "rcsv_system_slide")
    fig.savefig(out + ".png", dpi=120, transparent=True)
    fig.savefig(out + ".svg", transparent=True)
    print(f"wrote {os.path.normpath(out)}.png and .svg")


if __name__ == "__main__":
    main()
