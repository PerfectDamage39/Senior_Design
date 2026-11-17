"""
Live camera feeds for the operator display.

Each CameraFeed runs a background thread that reads frames as fast as they arrive and
keeps ONLY the newest one, so the display never shows stale, queued-up video (the main
cause of "laggy" ROV video). It reconnects by itself if the stream drops (tether glitch,
BlueOS restart, camera unplugged).

Sources (anything OpenCV can open):
  "rtsp://blueos.local:8554/front"   BlueOS Video Streams RTSP (MJPG/YUYV/H264 cameras)
  "udp://..." / "http://..."          other network streams
  "0", "1"                            a local webcam (desk testing on the Mac)
  "some_video.mp4"                    a recorded file (loops)
  ""                                  camera disabled
"""
from __future__ import annotations
import os
import threading
import time

import numpy as np


def _low_latency_env(transport: str):
    # Must be set before the first FFmpeg capture is created. Keeps FFmpeg from buffering.
    os.environ.setdefault(
        "OPENCV_FFMPEG_CAPTURE_OPTIONS",
        f"rtsp_transport;{transport}|fflags;nobuffer|flags;low_delay|max_delay;500000")


class CameraFeed:
    def __init__(self, source: str, name: str, rotate: int = 0, mirror: bool = False,
                 max_width: int = 1280, rtsp_transport: str = "tcp"):
        self.source = (source or "").strip()
        self.name = name
        self.rotate = int(rotate) % 360
        self.mirror = bool(mirror)
        self.max_width = int(max_width)
        self.transport = rtsp_transport
        self._lock = threading.Lock()
        self._frame = None            # newest RGB frame (H x W x 3, uint8)
        self._stamp = 0.0             # time it arrived
        self._count = 0               # frames received (lets the display skip re-conversion)
        self.fps = 0.0
        self.status = "disabled" if not self.source else "connecting"
        self._run = False
        self._thread = None

    # ------------------------------------------------------------------ control
    @property
    def enabled(self):
        return bool(self.source)

    def start(self):
        if not self.enabled or self._thread is not None:
            return self
        _low_latency_env(self.transport)
        self._run = True
        self._thread = threading.Thread(target=self._loop, name=f"cam-{self.name}", daemon=True)
        self._thread.start()
        return self

    def stop(self, timeout=3.0):
        """Stop the reader thread and WAIT for it, so OpenCV is shut down cleanly
        (exiting while a capture thread is still running crashes the program)."""
        self._run = False
        t = self._thread
        if t is not None and t.is_alive():
            t.join(timeout)
        self._thread = None

    def latest(self):
        """(frame, age_seconds, frame_count) - frame is None until the first one arrives."""
        with self._lock:
            if self._frame is None:
                return None, None, self._count
            return self._frame, time.time() - self._stamp, self._count

    # ------------------------------------------------------------------ worker
    def _open(self, cv2):
        src = self.source
        if src.isdigit():
            return cv2.VideoCapture(int(src))
        if "://" in src:
            # time limits so a stream that never answers fails (and retries) instead of
            # leaving us stuck at "connecting" forever
            params = []
            for name, ms in (("CAP_PROP_OPEN_TIMEOUT_MSEC", 6000), ("CAP_PROP_READ_TIMEOUT_MSEC", 5000)):
                if hasattr(cv2, name):
                    params += [getattr(cv2, name), ms]
            try:
                cap = cv2.VideoCapture(src, cv2.CAP_FFMPEG, params) if params else \
                    cv2.VideoCapture(src, cv2.CAP_FFMPEG)
            except TypeError:                                 # older OpenCV
                cap = cv2.VideoCapture(src, cv2.CAP_FFMPEG)
        else:
            cap = cv2.VideoCapture(src)
        try:
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        except Exception:                                   # noqa: BLE001
            pass
        return cap

    def _process(self, cv2, frame):
        if self.rotate == 90:
            frame = cv2.rotate(frame, cv2.ROTATE_90_CLOCKWISE)
        elif self.rotate == 180:
            frame = cv2.rotate(frame, cv2.ROTATE_180)
        elif self.rotate == 270:
            frame = cv2.rotate(frame, cv2.ROTATE_90_COUNTERCLOCKWISE)
        if self.mirror:
            frame = cv2.flip(frame, 1)
        h, w = frame.shape[:2]
        if w > self.max_width:
            nh = int(round(h * self.max_width / w))
            frame = cv2.resize(frame, (self.max_width, nh), interpolation=cv2.INTER_AREA)
        return np.ascontiguousarray(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))

    def _loop(self):
        try:
            import cv2
        except ImportError:
            self.status = "OpenCV missing: pip install opencv-python"
            return
        is_file = not self.source.isdigit() and "://" not in self.source
        t_fps, n_fps = time.time(), 0
        while self._run:
            cap = self._open(cv2)
            if not cap.isOpened():
                self.status = "no signal - retrying"
                cap.release()
                self._sleep(1.5)
                continue
            self.status = "live"
            fails = 0
            while self._run:
                ok, frame = cap.read()
                if not ok or frame is None:
                    if is_file:                             # loop recorded files
                        cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                        ok, frame = cap.read()
                    if not ok or frame is None:
                        fails += 1
                        if fails > 20:
                            break                           # stream died -> reconnect
                        time.sleep(0.02)
                        continue
                fails = 0
                rgb = self._process(cv2, frame)
                with self._lock:
                    self._frame, self._stamp = rgb, time.time()
                    self._count += 1
                n_fps += 1
                now = time.time()
                if now - t_fps >= 1.0:
                    self.fps = n_fps / (now - t_fps)
                    t_fps, n_fps = now, 0
                if is_file:
                    time.sleep(1 / 30)                      # play files at ~real time
            cap.release()
            if self._run:
                self.status = "signal lost - reconnecting"
                self._sleep(1.0)

    def _sleep(self, s):
        t0 = time.time()
        while self._run and time.time() - t0 < s:
            time.sleep(0.05)


def feeds_from_config(cam_cfg):
    """(front, down) CameraFeed objects from a CameraConfig, already started."""
    front = CameraFeed(cam_cfg.front, "front", cam_cfg.front_rotate, cam_cfg.front_mirror,
                       cam_cfg.max_width, cam_cfg.rtsp_transport).start()
    down = CameraFeed(cam_cfg.down, "down", cam_cfg.down_rotate, cam_cfg.down_mirror,
                      cam_cfg.max_width, cam_cfg.rtsp_transport).start()
    return front, down
