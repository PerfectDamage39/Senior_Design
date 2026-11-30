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
# The text above describes the file; Python ignores it when running.

# ======================================================================== libraries
import os           # Lets us set a setting for the video library before it starts
import threading    # Lets each camera be read in the background
import time         # Clock and pausing

import numpy as np  # The video frames are numpy grids of pixel numbers


def _low_latency_env(transport: str):  # Tells the video library not to build up a delay
    # Must be set before the first FFmpeg capture is created. Keeps FFmpeg from buffering.
    os.environ.setdefault(                 # Set this setting (unless the user already set it):
        "OPENCV_FFMPEG_CAPTURE_OPTIONS",   # FFmpeg's options inside OpenCV...
        f"rtsp_transport;{transport}|fflags;nobuffer|flags;low_delay|max_delay;500000")  # ...tcp/udp, no buffering, low delay, at most 0.5 s


class CameraFeed:  # One camera: reads its video in the background and keeps the newest frame
    def __init__(self, source: str, name: str, rotate: int = 0, mirror: bool = False,  # Runs once, when fly.py creates the camera
                 max_width: int = 1280, rtsp_transport: str = "tcp"):  # (more settings: max width, tcp/udp)
        self.source = (source or "").strip()   # Where the video comes from (blank = camera off)
        self.name = name                       # "front" or "down"
        self.rotate = int(rotate) % 360        # How far to turn the picture (0, 90, 180 or 270)
        self.mirror = bool(mirror)             # Whether to flip it left-to-right
        self.max_width = int(max_width)        # Shrink frames wider than this
        self.transport = rtsp_transport        # "tcp" or "udp"
        self._lock = threading.Lock()          # Stops the display reading a frame while it's being replaced
        self._frame = None            # newest RGB frame (H x W x 3, uint8)
        self._stamp = 0.0             # time it arrived
        self._count = 0               # frames received (lets the display skip re-conversion)
        self.fps = 0.0                         # Frames per second actually arriving
        self.status = "disabled" if not self.source else "connecting"  # A word describing what the camera is doing
        self._run = False                      # Whether the background reader should keep going
        self._thread = None                    # The background reader (none yet)

    # ------------------------------------------------------------------ control
    @property  # Lets you write camera.enabled (without brackets), like a setting
    def enabled(self):  # True if the camera has a source (your display checks this)
        return bool(self.source)               # Blank source = off

    def start(self):  # Starts reading video in the background
        if not self.enabled or self._thread is not None:  # If the camera is off, or already running...
            return self                        # ...nothing to do
        _low_latency_env(self.transport)       # Set the low-delay options first
        self._run = True                       # Tell the reader to keep going
        self._thread = threading.Thread(target=self._loop, name=f"cam-{self.name}", daemon=True)  # Make the background reader
        self._thread.start()                   # Start it
        return self                            # Hand back the camera (so fly.py can write CameraFeed(...).start())

    def stop(self, timeout=3.0):  # Stops reading (fly.py calls this when it shuts down)
        """Stop the reader thread and WAIT for it, so OpenCV is shut down cleanly
        (exiting while a capture thread is still running crashes the program)."""
        self._run = False                      # Tell the reader to stop
        t = self._thread                       # The reader
        if t is not None and t.is_alive():     # If it's still running...
            t.join(timeout)                    # ...wait for it to finish (up to 3 s)
        self._thread = None                    # It's gone

    def latest(self):  # Hands back the newest frame (your display calls this every frame)
        """(frame, age_seconds, frame_count) - frame is None until the first one arrives."""
        with self._lock:                       # Don't read while the reader is replacing the frame
            if self._frame is None:            # If nothing has arrived yet...
                return None, None, self._count  # ...no frame
            return self._frame, time.time() - self._stamp, self._count  # The frame, how old it is, and how many have arrived

    # ------------------------------------------------------------------ worker
    def _open(self, cv2):  # Opens the video source with OpenCV
        src = self.source                      # Where the video comes from
        if src.isdigit():                      # A number like "0" means a webcam...
            return cv2.VideoCapture(int(src))  # ...open that webcam
        if "://" in src:                       # A network stream (rtsp://, udp://, http://):
            # time limits so a stream that never answers fails (and retries) instead of
            # leaving us stuck at "connecting" forever
            params = []                        # Extra settings for opening
            for name, ms in (("CAP_PROP_OPEN_TIMEOUT_MSEC", 6000), ("CAP_PROP_READ_TIMEOUT_MSEC", 5000)):  # Give up opening after 6 s, reading after 5 s...
                if hasattr(cv2, name):         # ...if this version of OpenCV supports that setting
                    params += [getattr(cv2, name), ms]  # Add that setting and its time limit
            try:  # Try opening with the time limits (the next line continues onto two lines)
                cap = (cv2.VideoCapture(src, cv2.CAP_FFMPEG, params) if params else  # Open it with FFmpeg, with the time limits if supported...
                       cv2.VideoCapture(src, cv2.CAP_FFMPEG))  # ...or without them if not
            except TypeError:                                 # older OpenCV
                cap = cv2.VideoCapture(src, cv2.CAP_FFMPEG)   # Open it without the time limits
        else:                                  # Anything else is a video file
            cap = cv2.VideoCapture(src)        # Open the file
        try:  # Try to limit the waiting frames
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)  # Keep at most 1 frame waiting (less delay)
        except Exception:                                   # noqa: BLE001
            pass                               # Some sources don't support this; that's fine
        return cap                             # Hand back the opened video

    def _process(self, cv2, frame):  # Turns, flips, shrinks and recolors one frame
        if self.rotate == 90:                  # Turn 90 degrees clockwise
            frame = cv2.rotate(frame, cv2.ROTATE_90_CLOCKWISE)  # (turn it)
        elif self.rotate == 180:               # Turn upside down
            frame = cv2.rotate(frame, cv2.ROTATE_180)  # (turn it)
        elif self.rotate == 270:               # Turn 90 degrees counter-clockwise
            frame = cv2.rotate(frame, cv2.ROTATE_90_COUNTERCLOCKWISE)  # (turn it)
        if self.mirror:                        # Flip left-to-right if asked
            frame = cv2.flip(frame, 1)  # (flip it)
        h, w = frame.shape[:2]                 # The frame's height and width
        if w > self.max_width:                 # If it's too wide...
            nh = int(round(h * self.max_width / w))  # ...work out the new height that keeps its shape
            frame = cv2.resize(frame, (self.max_width, nh), interpolation=cv2.INTER_AREA)  # ...and shrink it
        return np.ascontiguousarray(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))  # OpenCV stores blue-green-red; turn it into red-green-blue

    def _loop(self):  # The background reader: runs until stop() is called
        try:  # Try to load OpenCV
            import cv2                         # Load OpenCV (the video library)
        except ImportError:                    # If it isn't installed...
            self.status = "OpenCV missing: pip install opencv-python"  # ...say how to fix it
            return                             # ...and stop
        is_file = not self.source.isdigit() and "://" not in self.source  # True if the source is a video file
        t_fps, n_fps = time.time(), 0          # For measuring frames per second
        while self._run:                       # Keep going until told to stop:
            cap = self._open(cv2)              # Open the video
            if not cap.isOpened():             # If it didn't open...
                self.status = "no signal - retrying"  # ...say so
                cap.release()                  # ...let it go
                self._sleep(1.5)               # ...wait 1.5 s
                continue                       # ...and try again
            self.status = "live"               # It's working
            fails = 0                          # Frames missed in a row
            while self._run:                   # Read frames until told to stop:
                ok, frame = cap.read()         # Read the next frame
                if not ok or frame is None:    # If there wasn't one:
                    if is_file:                             # loop recorded files
                        cap.set(cv2.CAP_PROP_POS_FRAMES, 0)  # Go back to the start of the file
                        ok, frame = cap.read()  # And read again
                    if not ok or frame is None:  # Still nothing:
                        fails += 1             # Count it
                        if fails > 20:         # After 20 misses in a row...
                            break                           # stream died -> reconnect
                        time.sleep(0.02)       # Otherwise wait a moment
                        continue               # And try again
                fails = 0                      # Got one, so reset the miss count
                rgb = self._process(cv2, frame)  # Turn, flip, shrink and recolor it
                with self._lock:               # While nobody else is reading it...
                    self._frame, self._stamp = rgb, time.time()  # ...replace the newest frame and note when it arrived
                    self._count += 1           # ...and count it
                n_fps += 1                     # One more frame this second
                now = time.time()              # The time now
                if now - t_fps >= 1.0:         # Once a second...
                    self.fps = n_fps / (now - t_fps)  # ...work out frames per second
                    t_fps, n_fps = now, 0      # ...and start counting again
                if is_file:                    # For video files...
                    time.sleep(1 / 30)                      # play files at ~real time
            cap.release()                      # Close the video
            if self._run:                      # If we didn't stop on purpose, the stream dropped:
                self.status = "signal lost - reconnecting"  # Say so
                self._sleep(1.0)               # Wait a second, then reconnect

    def _sleep(self, s):  # Waits s seconds, but stops early if stop() is called
        t0 = time.time()                       # Start the timer
        while self._run and time.time() - t0 < s:  # Until the time is up (or we're told to stop)...
            time.sleep(0.05)                   # ...wait in short steps
