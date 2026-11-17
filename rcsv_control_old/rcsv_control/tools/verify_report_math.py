#!/usr/bin/env python3
"""
Reproduces the DJH report / hand calc results from code and checks each claim.
Run:  python tools/verify_report_math.py      (writes docs/verification_report.txt)
"""
import itertools
import os
import sys
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from vehicle_config import VEHICLE                                          # noqa: E402
from rcsv.allocation import (build_B, thruster_geometry, verify_against_report,  # noqa
                             report_closed_form_arms, Allocator, null_space_options,
                             ardusub_factor_table, ardusub_axis_scale, DOF_NAMES,
                             DOF_PRETTY, CORNER_NAMES, REPORT_SIGNS, ARDUSUB_AXES,
                             corner_names, report_row_label)

np.set_printoptions(precision=4, suppress=True)
lines = []


def out(s=""):
    print(s)
    lines.append(s)


def fr(f, tol=1e-6):
    return " ".join("F" if x > tol else ("R" if x < -tol else "0") for x in f)


L, S = VEHICLE.layout, VEHICLE.thruster
B = build_B(L, "report")          # report frame: used to check the report
r, u = thruster_geometry(L, "report")
Bv = build_B(L)                    # vehicle frame: x = actual front (layout.front)

out("=" * 78)
out("STEP A - thruster geometry (report sec 2.2.1, frame FLU: x fwd, y port, z up)")
out("=" * 78)
for i in range(8):
    out(f"T{i+1} {CORNER_NAMES[i]:13s} r={r[i]}  u={u[i]}")

out("\nSTEP B - allocation matrix B (w = B f), rows " + ", ".join(DOF_NAMES))
out(str(B))
chk = verify_against_report(B)
out(f"\nSign rows of B vs report eqs 2-1/2-2: {chk}")
out("  -> all True means the report's F/R tables are physically correct.")

ex = np.abs(B[3:, 0])
rc = report_closed_form_arms(L)
out("\nSTEP C - moment-arm magnitudes per thruster (m)")
out(f"  exact  (r x u):          roll {ex[0]:.4f}  pitch {ex[1]:.4f}  yaw {ex[2]:.4f}")
out(f"  report eq 2-2 closed form: roll {rc[0]:.4f}  pitch {rc[1]:.4f}  yaw {rc[2]:.4f}")
out("  pitch/yaw differ: eq 2-2 used the generic-octant force vector [+,+,+] instead of")
out("  each thruster's real direction, so one term per row has the wrong sign.")

out("\nSTEP D - orthogonality: B B^T (diagonal => independent DOFs, report 2.2.2.1)")
out(str(B @ B.T))

alloc = Allocator(B, S)
out("\nSTEP E - reproduce report Table 2-1 (8 active thrusters) from B+ w")
out("  DOF            alloc pattern        report pattern  match")
for k in range(6):
    w = np.zeros(6); w[k] = 1
    f = alloc.raw(w)
    ok = np.all(np.sign(f) == REPORT_SIGNS[k])
    out(f"  {DOF_PRETTY[k]:14s} {fr(f)}   {fr(REPORT_SIGNS[k])}   {ok}")

out("\nSTEP F - reproduce report Table 2-2 (4 active) = B+ w + null-space vector")
for k in range(6):
    w = np.zeros(6); w[k] = 4 * abs(B[k, 0])        # same wrench as 4 thrusters at 1 N
    opts = null_space_options(B, w, S, cost="power")
    fours = [f for _, f in opts if np.sum(np.abs(f) > 1e-6) == 4]
    pats = sorted({fr(f) for f in fours})
    out(f"  {DOF_PRETTY[k]:14s} " + "   or   ".join(pats))

out("\nSTEP G - superposition example (report 2.2.2.3: +z and -θx together)")
w = np.zeros(6); w[2] = 1; w[3] = -0.1
f = alloc.raw(w)
out(f"  f = {f}  ->  wrench back = {B @ f}")

out("\nSTEP H - power comparison 8 vs 4 thrusters (report 2.2.2.2.1 claim #1)")
out("  ideal actuator-disk power ~ T^1.5 ; same +x wrench both ways")
w = np.zeros(6); w[0] = 8 * 0.5 * 5.0                                   # 8 thrusters @5N
f8 = alloc.raw(w)
f4 = [f for _, f in null_space_options(B, w, S, "forward") if np.sum(np.abs(f) > 1e-6) == 4][0]
for eta_rev in (1.0, 0.6):
    p8 = np.sum(np.abs(f8[f8 > 0]) ** 1.5) + np.sum(np.abs(f8[f8 < 0]) ** 1.5) / eta_rev
    p4 = np.sum(np.abs(f4[f4 > 0]) ** 1.5) + np.sum(np.abs(f4[f4 < 0]) ** 1.5) / eta_rev
    out(f"  reverse efficiency {eta_rev:.1f}:  P8/P4 = {p8 / p4:.2f}  (<1 means 8 is cheaper)")
out("  -> momentum theory favours 8; measure current on the test stand to settle it.")

out("\nSTEP I - thruster-loss analysis (report 2.2.2.4, extended to 2 failures)")
ok1 = [k for k in range(1, 9) if np.linalg.matrix_rank(B[:, [i for i in range(8) if i != k - 1]]) == 6]
out(f"  single loss keeps 6 DOF for thrusters: {ok1}")
bad = []
for a, b in itertools.combinations(range(1, 9), 2):
    keep = [i for i in range(8) if i not in (a - 1, b - 1)]
    if np.linalg.matrix_rank(B[:, keep]) < 6:
        bad.append((a, b))
out(f"  double losses that LOSE a DOF: {bad}")
par = np.prod(np.sign(r), axis=1).astype(int)
out(f"  parity sx*sy*sz per thruster: {[int(p) for p in par]}")
out("  -> two failures in the same parity group {1,3,6,8} or {2,4,5,7} lose a DOF.")

out("\nSTEP J - propeller handedness / reaction torque (report Table 2-3 vs hand calc p.9)")
signs = np.sign(r)
walsh = {"sx": signs[:, 0], "sy": signs[:, 1], "sz": signs[:, 2]}
opts = {"report Table 2-3 (CW=2,4,6,8)": np.array([1, -1, 1, -1, 1, -1, 1, -1]),
        "hand calc p.9 (2,4,5,7 opposite)": np.array([1, -1, 1, -1, -1, 1, -1, 1])}
for name, hnd in opts.items():
    out(f"  {name}:")
    for k in range(6):
        w = np.zeros(6); w[k] = 1
        f = alloc.raw(w); f /= np.max(np.abs(f))
        tau = np.sum((hnd * f)[:, None] * u, axis=0)          # sum of drag torques ∝ h f u
        out(f"     {DOF_PRETTY[k]:14s} reaction torque dir ~ {np.round(tau, 3)}")
out("  -> hand-calc handedness: zero reaction torque for ALL translations and only")
out("     same-axis torque when rotating. Table 2-3 couples sway->yaw and heave->pitch.")

out(f"\nSTEP K - ArduSub custom-frame factor table (FRD) for front = '{L.front}'")
F = ardusub_factor_table(Bv)
out("  (each column is a report Table 2-1 row: " + ", ".join(
    f"{a}={report_row_label(F[:, j])}" for j, a in enumerate(ARDUSUB_AXES)) + ")")
out("  motor  " + " ".join(f"{a:>8s}" for a in ARDUSUB_AXES) + "   corner (actual front)")
vn = corner_names(L)
for i in range(8):
    out(f"  {i+1:5d}  " + " ".join(f"{x:8.1f}" for x in F[i]) + f"   {vn[i]}")

sc = ardusub_axis_scale(Bv, S)
out(f"\nSTEP L - control authority, front = '{L.front}', U01 thrusters "
    f"(fwd {S.max_fwd_N} N / rev {S.max_rev_N} N each)")
for a, v in zip(ARDUSUB_AXES, sc):
    unit = "N*m" if a in ("roll", "pitch", "yaw") else "N"
    out(f"  full-stick {a:8s}: {v:7.2f} {unit}")

out("\nSTEP M - hand calc p.30-31 re-done with corrected pitch arm")
g = np.radians(45)
h, l = L.h, L.l
Tz, M = 535.662, 170.873
Fz = Tz / (4 * np.sin(g))
den_rep = 2 * (h * np.cos(g) * np.cos(g) - l * np.sin(g))
den_fix = 2 * (h * np.cos(g) * np.cos(g) + l * np.sin(g))
out(f"  report:    F_req = {Fz:.1f} + {M/abs(den_rep):.1f} = {Fz + M/abs(den_rep):.1f} N")
out(f"  corrected: F_req = {Fz:.1f} + {M/den_fix:.1f} = {Fz + M/den_fix:.1f} N")
out(f"  U01 forward thrust = {S.max_fwd_N} N -> see README design flags.")

os.makedirs(os.path.join(os.path.dirname(__file__), "..", "docs"), exist_ok=True)
with open(os.path.join(os.path.dirname(__file__), "..", "docs", "verification_report.txt"), "w") as fh:
    fh.write("\n".join(lines) + "\n")
