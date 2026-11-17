"""
Run:  python -m pytest tests      (or:  python tests/test_core.py)
"""
import copy
import os
import sys
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from vehicle_config import VEHICLE
from rcsv.allocation import *
from rcsv.statics import external_wrench, gravity_dir_body, combined_centres
from rcsv.arm_model import forward_kinematics, ArmStateTracker
from rcsv.stabilizer import ArmAwareStabilizer, PilotCmd, Attitude
from rcsv.sim import SimVehicle

B = build_B(VEHICLE.layout, "report")     # report frame for the report checks


def test_report_sign_rows():
    assert all(verify_against_report(B).values())


def test_table_2_1_reproduced():
    a = Allocator(B, VEHICLE.thruster)
    for k in range(6):
        w = np.zeros(6); w[k] = 1
        assert np.all(np.sign(a.raw(w)) == REPORT_SIGNS[k])


def test_independence_orthogonal():
    G = B @ B.T
    assert np.allclose(G - np.diag(np.diag(G)), 0, atol=1e-12)


def test_null_space_is_all_ones_and_parity():
    N = null_space(B)
    assert N.shape == (8, 2)
    par = np.prod(CORNER_SIGNS, axis=1)
    for v in (np.ones(8), par):
        assert np.allclose(B @ v, 0)


def test_four_thruster_options_contain_report_table_2_2():
    w = np.zeros(6); w[0] = 2.0
    pats = [np.sign(np.round(f, 9)) for _, f in null_space_options(B, w, VEHICLE.thruster)]
    assert any(np.array_equal(p, [1, 1, 1, 1, 0, 0, 0, 0]) for p in pats)
    assert any(np.array_equal(p, [0, 0, 0, 0, -1, -1, -1, -1]) for p in pats)


def test_ardusub_factors_match_report_with_frame_flip():
    F = ardusub_factor_table(B)
    rows = {0: (3, +1), 1: (4, -1), 2: (5, -1), 3: (2, +1), 4: (0, +1), 5: (1, -1)}
    for j, (r, s) in rows.items():
        assert np.array_equal(np.sign(F[:, j]), s * REPORT_SIGNS[r])


def test_asymmetric_thrust_no_cross_coupling():
    """fwd/rev asymmetry adds a multiple of all-ones = null space -> no cross-talk."""
    F = ardusub_factor_table(B)
    for j in range(6):
        f = thrust_from_command(F[:, j], VEHICLE.thruster)
        a = flu_wrench_to_ardusub_axes(B @ f)
        off = np.delete(a, j)
        assert np.allclose(off, 0, atol=1e-9)


def test_single_failures_keep_6dof_and_parity_rule():
    par = np.prod(CORNER_SIGNS, axis=1)
    for i in range(8):
        Allocator(B, VEHICLE.thruster, failed=(i + 1,))
    for i in range(8):
        for j in range(i + 1, 8):
            keep = [k for k in range(8) if k not in (i, j)]
            full = np.linalg.matrix_rank(B[:, keep]) == 6
            assert full == (par[i] != par[j])


def test_gravity_direction():
    assert np.allclose(gravity_dir_body(0, 0), [0, 0, -1])
    g = gravity_dir_body(0, np.radians(30))           # nose up -> gravity points aft
    assert g[0] < 0


def test_neutral_level_vehicle_needs_no_balance():
    cfg = copy.deepcopy(VEHICLE)
    cfg.mass.r_GV = (0, 0, 0); cfg.mass.r_BV = (0, 0, 0)
    arm = forward_kinematics(cfg.arm, [0, 0])
    m, _, V, _ = combined_centres(cfg, arm)
    assert abs(m - 1000 * V) < 1e-6                    # placeholders are neutral
    w = external_wrench(cfg, arm, 0.0, 0, 0)
    assert np.allclose(w[:3], 0, atol=1e-9)


def test_arm_forward_pitches_nose_down():
    arm_out = forward_kinematics(VEHICLE.arm, [90, 0])
    w = external_wrench(VEHICLE, arm_out, 5.0, 0, 0)
    a = flu_wrench_to_ardusub_axes(w)
    assert a[1] < 0                                     # FRD pitch moment nose-down


def test_learn_payload_recovers_weight():
    truth = copy.deepcopy(VEHICLE)
    stab = ArmAwareStabilizer(copy.deepcopy(VEHICLE))
    plant = SimVehicle(truth, seed=2)
    arm = ArmStateTracker(VEHICLE.arm); arm.command(0, 90)
    for _ in range(int(4 / 0.02)):
        arm.update(0.02)
    stab.set_depth_hold(True, 2.0)
    for _ in range(int(25 / 0.02)):
        u = stab.update(0.02, plant.attitude(), PilotCmd(), arm.geometry(), plant.depth)
        plant.step(0.02, u, arm.geometry(), 5.0)
    w, em, eh = stab.learn_payload(arm.geometry())
    assert abs(w - 5.0) < 0.5 and abs(em - 5.0) < 0.5


def test_pilot_can_command_tilt():
    """Auto-balance must not fight intentional rotation (R4-P)."""
    stab = ArmAwareStabilizer(copy.deepcopy(VEHICLE))
    plant = SimVehicle(copy.deepcopy(VEHICLE), seed=3)
    arm = forward_kinematics(VEHICLE.arm, [0, 0])
    for n in range(int(6 / 0.02)):
        cmd = PilotCmd(pitch=1.0 if n * 0.02 < 0.6 else 0.0)
        u = stab.update(0.02, plant.attitude(), cmd, arm, plant.depth)
        plant.step(0.02, u, arm, 0.0)
    assert 15 < np.degrees(plant.eul[1]) < 35           # ~27 deg commanded and held


# ---------------------------------------------------------------- ArduSub-mode (fly.py) tests
def _emu_run(seconds, rc_fn, load_N=0.0, r_P=(0.30, -0.08, -0.25), mode="STABILIZE", kick_at=None):
    import dataclasses
    from rcsv.sim import ArduSubEmulator
    cfg = copy.deepcopy(VEHICLE)
    plant = SimVehicle(copy.deepcopy(VEHICLE), seed=4)
    emu = ArduSubEmulator(cfg, 30.0)
    emu.set_mode(mode)
    geom = dataclasses.replace(forward_kinematics(cfg.arm, [0, 0]), r_P=np.array(r_P))
    d0 = plant.depth
    for n in range(int(seconds / 0.02)):
        t = n * 0.02
        if kick_at is not None and abs(t - kick_at) < 0.01:
            plant.w += np.array([0.8, -0.6, 0.5])
        u = emu.update(0.02, plant.attitude(), rc_fn(t))
        plant.step(0.02, u, geom, load_N)
    return plant, plant.depth - d0


def test_stabilize_rejects_unknown_offcentre_load():
    """1 kg off-centre load the controller knows nothing about -> back to level."""
    p, _ = _emu_run(15, lambda t: np.zeros(6), load_N=9.81)
    assert abs(np.degrees(p.eul[0])) < 1.0 and abs(np.degrees(p.eul[1])) < 1.0


def test_stabilize_recovers_from_kick():
    p, _ = _emu_run(6, lambda t: np.zeros(6), kick_at=2.0)
    assert np.all(np.abs(np.degrees(p.eul[:2])) < 1.0)


def test_stabilize_holds_commanded_tilt():
    p, _ = _emu_run(6, lambda t: np.array([0, 0.5, 0, 0, 0, 0]))     # half stick = 15 deg
    assert abs(np.degrees(p.eul[1]) - 15.0) < 2.0


def test_heave_trim_cancels_sinking_without_depth_sensor():
    scale = ardusub_axis_scale(B, VEHICLE.thruster)[3]
    trim = 9.81 / scale
    _, sink_no_trim = _emu_run(10, lambda t: np.zeros(6), load_N=9.81)
    _, sink_trim = _emu_run(10, lambda t: np.array([0, 0, 0, trim, 0, 0]), load_N=9.81)
    assert sink_no_trim > 1.0 and abs(sink_trim) < 0.15


# ---------------------------------------------------------------- visualizer smoke test
def _fake_pygame(rec):
    """Minimal recording stand-in for the parts of pygame the display uses."""
    import types

    class Surf:
        def __init__(self, size=(1400, 820), *a):
            self.size = tuple(int(v) for v in size)
        def get_size(self): return self.size
        def get_width(self): return self.size[0]
        def get_height(self): return self.size[1]
        def fill(self, *a): pass
        def blit(self, *a): rec["ops"] += 1
        def set_clip(self, *a): pass

    class Font:
        def __init__(self, size): self.size = size
        def render(self, t, *a): return Surf((len(t) * self.size * 0.6, self.size * 1.2))

    screen = Surf()
    count = lambda *a, **k: rec.__setitem__("ops", rec["ops"] + 1)
    return types.SimpleNamespace(
        SRCALPHA=65536, RESIZABLE=16, FULLSCREEN=1, Surface=lambda size, *a: Surf(size),
        font=types.SimpleNamespace(SysFont=lambda name, size, *a, **k: Font(size)),
        draw=types.SimpleNamespace(line=count, circle=count, polygon=count, rect=count),
        image=types.SimpleNamespace(frombuffer=lambda b, size, fmt: Surf(size)),
        transform=types.SimpleNamespace(smoothscale=lambda s, size: Surf(size)),
        display=types.SimpleNamespace(get_surface=lambda: screen,
                                      flip=lambda: rec.__setitem__("frames", rec["frames"] + 1))), screen


def _run_fly(argv, n_frames, events, rec):
    import fly
    pg, screen = _fake_pygame(rec)

    class FakeKeys:
        def __init__(s, *a):
            s.n, s.pg, s.screen, s.orbit = 0, pg, screen, (0, 0)
        def read(s):
            s.n += 1
            ev = events.get(s.n, [])
            st = dict(surge=1.0 if s.n < 150 else 0, sway=0, heave=0,
                      yaw=0.5 if 100 < s.n < 150 else 0, pitch=0, roll=0)
            s.orbit = (1, 0) if 250 < s.n < 260 else (0, 0)
            if s.n >= n_frames:
                ev = ev + ["quit"]
            return st, ev, False
        def toggle_fullscreen(s): pass
        def close(s): pass

    real_keys, real_sleep, real_argv = fly.Keys, fly.time.sleep, sys.argv
    try:
        fly.Keys, fly.time.sleep, sys.argv = FakeKeys, (lambda x: None), argv
        fly.main()
    finally:
        fly.Keys, fly.time.sleep, sys.argv = real_keys, real_sleep, real_argv


def test_fly_display_runs_headless_sim():
    """fly.py --sim for 10 s: simulated cameras, HUD, swap, chase view, mode change, reset."""
    rec = {"frames": 0, "ops": 0}
    _run_fly(["fly.py", "--sim"], 500,
             {3: ["arm"], 50: ["load"], 200: ["kick"], 250: ["swap"], 300: ["chase"],
              400: ["2"], 450: ["reset"]}, rec)
    assert rec["frames"] >= 495 and rec["ops"] > 200 * rec["frames"]


def test_camera_feed_reads_video_and_stops_cleanly():
    try:
        import cv2
    except ImportError:
        return                                   # OpenCV not installed: skip
    import tempfile, time
    from rcsv.camera import CameraFeed
    path = os.path.join(tempfile.mkdtemp(), "t.avi")
    vw = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*"MJPG"), 30, (1920, 1080))
    for i in range(30):
        vw.write(np.full((1080, 1920, 3), i * 8, np.uint8))
    vw.release()
    f = CameraFeed(path, "front", rotate=180, max_width=1280).start()
    t0 = time.time()
    while f.latest()[0] is None and time.time() - t0 < 5:
        time.sleep(0.05)
    frame, age, n = f.latest()
    assert frame is not None and frame.shape == (720, 1280, 3) and f.status == "live"
    f.stop()
    assert f._thread is None
    assert CameraFeed("", "down").start().status == "disabled"


def test_fly_display_with_real_video_sources():
    """Same display fed by real CameraFeeds (video files standing in for BlueOS RTSP)."""
    try:
        import cv2
    except ImportError:
        return
    import tempfile
    d = tempfile.mkdtemp()
    for name, size in (("f.avi", (1280, 720)), ("d.avi", (640, 480))):
        vw = cv2.VideoWriter(os.path.join(d, name), cv2.VideoWriter_fourcc(*"MJPG"), 30, size)
        for i in range(30):
            vw.write(np.full((size[1], size[0], 3), 100, np.uint8))
        vw.release()
    rec = {"frames": 0, "ops": 0}
    _run_fly(["fly.py", "--sim", "--front", os.path.join(d, "f.avi"),
              "--down", os.path.join(d, "d.avi")], 120, {3: ["arm"], 60: ["swap"]}, rec)
    assert rec["frames"] >= 115


# ---------------------------------------------------------------- vehicle front (Chasing-M2 style)
def test_front_choice_maps_forward_to_report_rows():
    from rcsv.config import ThrusterLayout
    expect = {"+x": ("+x", "-y"), "-x": ("-x", "+y"), "+y": ("+y", "+x"), "-y": ("-y", "-x")}
    for front, (fwd_row, lat_row) in expect.items():
        F = ardusub_factor_table(build_B(ThrusterLayout(front=front)))
        assert report_row_label(F[:, 4]) == fwd_row, front      # forward
        assert report_row_label(F[:, 5]) == lat_row, front      # lateral (starboard)


def test_side_front_swaps_roll_and_pitch_authority():
    from rcsv.config import ThrusterLayout
    a_x = ardusub_axis_scale(build_B(ThrusterLayout(front="+x")), VEHICLE.thruster)
    a_y = ardusub_axis_scale(build_B(ThrusterLayout(front="+y")), VEHICLE.thruster)
    assert np.isclose(abs(a_x[0]), abs(a_y[1])) and np.isclose(abs(a_x[1]), abs(a_y[0]))
    assert np.allclose(np.abs(a_x[2:]), np.abs(a_y[2:]))     # yaw / heave / surge / sway same


def test_every_front_still_independent_and_flies():
    from rcsv.config import ThrusterLayout
    for front in ("+x", "-x", "+y", "-y"):
        Bv = build_B(ThrusterLayout(front=front))
        G = Bv @ Bv.T
        assert np.allclose(G - np.diag(np.diag(G)), 0, atol=1e-12)
        F = ardusub_factor_table(Bv)
        for j in range(6):                                   # each axis is pure, no cross-talk
            f = thrust_from_command(F[:, j], VEHICLE.thruster)
            a = flu_wrench_to_ardusub_axes(Bv @ f)
            assert np.allclose(np.delete(a, j), 0, atol=1e-9) and a[j] > 0


if __name__ == "__main__":
    fns = [v for k, v in dict(globals()).items() if k.startswith("test_")]
    for f in fns:
        f()
        print(f"PASS {f.__name__}")
    print(f"\nall {len(fns)} tests passed")
