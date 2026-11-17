#!/usr/bin/env python3
"""
Camera bring-up check: connects to the front and down streams from vehicle_config.py,
reports status / resolution / frame rate / delay for 10 s, and saves one snapshot of
each to docs/ so you can confirm which camera is which and that the down camera is
rotated so the sub's FORWARD is at the TOP of the image.

  python tools/camera_check.py                     (or "HW 5: camera check" in VS Code)
  python tools/camera_check.py --front 0           (try the Mac's own webcam)
"""
import argparse
import os
import socket
import sys
import time
from urllib.parse import urlparse

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from vehicle_config import VEHICLE                                     # noqa: E402
from rcsv.camera import CameraFeed                                    # noqa: E402

ROOT = os.path.join(os.path.dirname(__file__), "..")


def probe_rtsp(url, timeout=6.0):
    """
    Ask the RTSP server directly whether it is reachable and whether this stream exists
    (an RTSP DESCRIBE request). Returns a plain-language result.
    """
    u = urlparse(url)
    host, port = u.hostname, u.port or 554
    try:
        ip = socket.gethostbyname(host)
    except OSError:
        return f"can't find '{host}' on the network - is the Ethernet tether connected?"
    try:
        s = socket.create_connection((ip, port), timeout=timeout)
    except OSError as e:
        return (f"video server at {ip}:{port} NOT reachable ({e.__class__.__name__}). "
                "Is BlueOS running? Is port 8554 right?")
    try:
        s.settimeout(timeout)
        req = (f"DESCRIBE {url} RTSP/1.0\r\nCSeq: 1\r\nAccept: application/sdp\r\n"
               "User-Agent: rcsv-camera-check\r\n\r\n")
        s.sendall(req.encode())
        data = b""
        t0 = time.time()
        while b"\r\n" not in data and time.time() - t0 < timeout:
            chunk = s.recv(4096)
            if not chunk:
                break
            data += chunk
    except socket.timeout:
        return (f"video server at {ip}:{port} is reachable but did NOT answer within "
                f"{timeout:.0f} s - the stream may be stuck starting (see README Cameras)")
    except OSError as e:
        return f"video server at {ip}:{port} dropped the connection ({e})"
    finally:
        s.close()
    first = data.split(b"\r\n", 1)[0].decode(errors="replace")
    if " 200 " in first + " ":
        return f"OK - stream exists ({first})"
    if " 404 " in first + " ":
        return (f"server reachable, but NO STREAM at '{u.path}' ({first}). Create it, or fix the "
                "name: the endpoint in the camera manager must end in exactly this path")
    return f"server answered: {first or '(nothing)'}"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--front", default=None)
    ap.add_argument("--down", default=None)
    ap.add_argument("--seconds", type=float, default=10.0)
    a = ap.parse_args()
    c = VEHICLE.cameras
    srcs = {"front": a.front if a.front is not None else c.front,
            "down": a.down if a.down is not None else c.down}
    feeds = {
        "front": CameraFeed(srcs["front"], "front", c.front_rotate, c.front_mirror,
                            c.max_width, c.rtsp_transport).start(),
        "down": CameraFeed(srcs["down"], "down", c.down_rotate, c.down_mirror,
                           c.max_width, c.rtsp_transport).start(),
    }
    print("checking cameras:")
    for k, v in srcs.items():
        print(f"  {k:5s} <- {v or '(disabled)'}")
    print("\nasking the video server directly:")
    for k, v in srcs.items():
        if v and v.lower().startswith("rtsp://"):
            print(f"  {k:5s}: {probe_rtsp(v)}")
    print("\nreceiving video:")
    t0 = time.time()
    try:
        while time.time() - t0 < a.seconds:
            time.sleep(1.0)
            row = []
            for k, f in feeds.items():
                frame, age, n = f.latest()
                if frame is None:
                    row.append(f"{k}: {f.status}")
                else:
                    h, w = frame.shape[:2]
                    row.append(f"{k}: {w}x{h} {f.fps:4.1f} fps, newest frame {age*1000:4.0f} ms old")
            print("  " + "   |   ".join(row))
        print("\nresult:")
        try:
            import cv2
        except ImportError:
            print("  OpenCV missing - run: pip install opencv-python")
            return
        for k, f in feeds.items():
            frame, age, n = f.latest()
            if not f.enabled:
                print(f"  {k}: disabled in vehicle_config.py")
            elif frame is None:
                print(f"  {k}: NO VIDEO ({f.status}). Check BlueOS > Video Streams has a stream"
                      f" whose RTSP endpoint matches {f.source}")
            else:
                out = os.path.join(ROOT, "docs", f"{k}_snapshot.jpg")
                cv2.imwrite(out, cv2.cvtColor(frame, cv2.COLOR_RGB2BGR))
                print(f"  {k}: OK, {f.fps:.0f} fps. Snapshot saved to docs/{k}_snapshot.jpg")
        print("  Down camera: in its snapshot, the sub's FORWARD direction should be at the TOP."
              " If not, set cameras.down_rotate (90/180/270) in vehicle_config.py.")
    finally:
        for f in feeds.values():
            f.stop()


if __name__ == "__main__":
    main()
