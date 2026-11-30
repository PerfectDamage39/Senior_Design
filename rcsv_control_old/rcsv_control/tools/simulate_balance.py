#!/usr/bin/env python3
"""
Arm pick-up scenario, three controllers on the same simulated vehicle:

  A  "ArduSub-STABILIZE-like": attitude PID + depth hold only (no model) - what you get
     from ArduSub out of the box (its PID integrator slowly absorbs CG/CB offsets).
  B  Arm-aware feedforward, payload UNKNOWN -> operator presses "learn payload" at t=22 s
  C  Arm-aware feedforward, operator enters payload mass when grabbing

The "truth" vehicle deliberately differs from the controller's model (CG 8 mm off,
arm mount 2 cm off-centre, unknown payload) so we test robustness, not a perfect model.
Run:  python tools/simulate_balance.py      -> docs/sim_arm_pickup.png
"""
import copy
import os
import sys
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from vehicle_config import VEHICLE                                  # noqa: E402
from rcsv.arm_model import ArmStateTracker                          # noqa: E402
from rcsv.stabilizer import ArmAwareStabilizer, PilotCmd            # noqa: E402
from rcsv.sim import SimVehicle                                     # noqa: E402
from rcsv.allocation import Allocator, ardusub_axes_to_flu_wrench   # noqa: E402

DT, T_END = 0.02, 44.0
PAYLOAD_MASS, PAYLOAD_VOL = 1.0, 0.0003
PAYLOAD_NET = (PAYLOAD_MASS - 1000 * PAYLOAD_VOL) * 9.81             # 6.87 N

truth = copy.deepcopy(VEHICLE)
truth.mass.r_GV = (0.008, 0.0, -0.020)            # model error: CG 8 mm forward
truth.arm.r_R = (0.10, 0.02, -0.19)               # model error: arm mount 2 cm to port


def run(variant):
    model = copy.deepcopy(VEHICLE)
    if variant == "A":
        model.control.feedforward_moment = False
        model.control.feedforward_force = False
    stab = ArmAwareStabilizer(model)
    stab.set_depth_hold(True, 2.0)
    plant = SimVehicle(truth, seed=1)
    arm_truth = ArmStateTracker(truth.arm)
    arm_model = ArmStateTracker(model.arm)
    alloc = Allocator(stab.B, model.thruster)
    log = {k: [] for k in ("t", "roll", "pitch", "depth", "util", "u_pitch")}
    gripped, learned_trim, learned_pay = False, False, False
    for n in range(int(T_END / DT)):
        t = n * DT
        if 5.0 <= t < 5.0 + DT:
            arm_truth.command(0, 90); arm_model.command(0, 90)
        if 28.0 <= t < 28.0 + DT:
            arm_truth.command(0, 0); arm_model.command(0, 0)
        gripped = 12.0 <= t < 36.0
        if variant == "C":
            stab.payload_net_N = PAYLOAD_NET if gripped else 0.0
        if variant == "B":
            if t >= 36.0 and learned_pay:
                stab.payload_net_N = 0.0           # operator opened gripper -> drop model
        if variant in "BC" and not learned_trim and t >= 4.0:
            stab.learn_trim(); learned_trim = True
        arm_truth.update(DT); arm_model.update(DT)
        att = plant.attitude()
        u = stab.update(DT, att, PilotCmd(), arm_model.geometry(), depth=plant.depth)
        if variant == "B" and not learned_pay and t >= 22.0:
            w, em, eh = stab.learn_payload(arm_model.geometry(), att.roll, att.pitch)
            print(f"  [B] learn payload at t=22 s: estimate {w:.2f} N "
                  f"(moment-based {em:.2f} N, heave-based {eh:.2f} N, truth {PAYLOAD_NET:.2f} N)")
            learned_pay = True
        info = plant.step(DT, u, arm_truth.geometry(), PAYLOAD_NET if gripped else 0.0)
        log["t"].append(t)
        log["roll"].append(np.degrees(plant.eul[0]))
        log["pitch"].append(np.degrees(plant.eul[1]))
        log["depth"].append(plant.depth)
        log["util"].append(alloc.utilisation(info["f"]))
        log["u_pitch"].append(u[1])
    return {k: np.array(v) for k, v in log.items()}


def metrics(lg, t0, t1):
    m = (lg["t"] >= t0) & (lg["t"] < t1)
    return (np.max(np.abs(lg["pitch"][m])), np.max(np.abs(lg["roll"][m])),
            np.max(np.abs(lg["depth"][m] - 2.0)))


if __name__ == "__main__":
    names = {"A": "A: ArduSub-style PID only",
             "B": "B: arm-aware FF + learn payload",
             "C": "C: arm-aware FF + payload entered"}
    logs = {}
    for v in "ABC":
        print(f"running {names[v]}")
        logs[v] = run(v)
    print("\nPeak |pitch| deg / |roll| deg / |depth err| m in each phase")
    phases = [("arm swings out 5-12 s", 5, 12), ("grab 12-22 s", 12, 22),
              ("hold 22-28 s", 22, 28), ("retract 28-36 s", 28, 36), ("release 36-44 s", 36, 44)]
    for name, a, b in phases:
        row = "   ".join(f"{v}: {metrics(logs[v], a, b)[0]:5.1f}/{metrics(logs[v], a, b)[1]:4.1f}/"
                         f"{metrics(logs[v], a, b)[2]:.2f}" for v in "ABC")
        print(f"  {name:22s} {row}")
    print("  peak thruster utilisation: " +
          "  ".join(f"{v}: {100*np.max(logs[v]['util']):.0f}%" for v in "ABC"))

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axs = plt.subplots(4, 1, figsize=(10, 10), sharex=True)
    for v, c, ls in zip("BCA", ("tab:blue", "tab:green", "tab:red"), ("-", "-", "--")):
        lg = logs[v]
        axs[0].plot(lg["t"], lg["pitch"], color=c, ls=ls, label=names[v])
        axs[1].plot(lg["t"], lg["roll"], color=c, ls=ls)
        axs[2].plot(lg["t"], lg["depth"], color=c, ls=ls)
        axs[3].plot(lg["t"], 100 * lg["util"], color=c, ls=ls)
    for ax, lab in zip(axs, ("pitch (deg)", "roll (deg)", "depth (m)", "busiest thruster (%)")):
        ax.set_ylabel(lab); ax.grid(alpha=.3)
        for x, txt in ((5, "arm out"), (12, "grab 1 kg"), (22, "learn (B)"),
                       (28, "retract"), (36, "release")):
            ax.axvline(x, color="k", lw=.6, ls=":")
            if ax is axs[0]:
                ax.text(x + .2, 3.0, txt, fontsize=8, va="bottom")
    axs[0].legend(fontsize=8, loc="lower right")
    axs[2].invert_yaxis()
    axs[3].set_xlabel("time (s)")
    fig.suptitle("RCSV auto-balance during arm pick-up (simulated, placeholder mass properties)")
    fig.tight_layout()
    out = os.path.join(os.path.dirname(__file__), "..", "docs", "sim_arm_pickup.png")
    fig.savefig(out, dpi=130)
    print(f"\nplot -> {os.path.normpath(out)}")
