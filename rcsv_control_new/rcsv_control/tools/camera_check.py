#!/usr/bin/env python3
"""
Camera bring-up check: connects to the front and down streams from vehicle_config.py,
reports status / resolution / frame rate / delay for 10 s, and saves one snapshot of
each to snapshots/ so you can confirm which camera is which and that the down camera is
rotated so the sub's FORWARD is at the TOP of the image.

  python tools/camera_check.py                     (or "HW 5: camera check" in VS Code)
  python tools/camera_check.py --front 0           (try the Mac's own webcam)
"""
# The text above describes the tool; Python ignores it when running.

# ======================================================================== libraries
import argparse                     # Reads options like --front 0
import os                           # File paths
import socket                       # Low-level network connections
import sys                          # Lets us add the project folder to Python's search path
import time                         # Clock and pausing
from urllib.parse import urlparse   # Splits an address like rtsp://host:port/path into its parts

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))  # Look for modules in the project folder (one level up)
from vehicle_config import VEHICLE                                     # noqa: E402  (the sub's settings)
from rcsv.camera import CameraFeed                                    # noqa: E402  (the same camera reader fly.py uses)

ROOT = os.path.join(os.path.dirname(__file__), "..")  # The project folder


def probe_rtsp(url, timeout=6.0):  # Asks the video server directly whether a stream exists; gives back a plain-language answer
    """
    Ask the RTSP server directly whether it is reachable and whether this stream exists
    (an RTSP DESCRIBE request). Returns a plain-language result.
    """
    u = urlparse(url)  # Split the address into its parts
    host, port = u.hostname, u.port or 554  # The server's name, and its port (554 if none is given)
    try:  # Try looking up the server's address...
        ip = socket.gethostbyname(host)  # ...as an IP address
    except OSError:  # If it can't be found...
        return f"can't find '{host}' on the network - is the Ethernet tether connected?"  # ...probably a cable problem
    try:  # Try connecting to the video server...
        s = socket.create_connection((ip, port), timeout=timeout)  # ...with a time limit
    except OSError as e:  # If it won't connect...
        return (f"video server at {ip}:{port} NOT reachable ({e.__class__.__name__}). "  # ...say so
                "Is BlueOS running? Is port 8554 right?")  # (message continues)
    try:  # Try asking about the stream...
        s.settimeout(timeout)  # ...with a time limit on every step
        req = (f"DESCRIBE {url} RTSP/1.0\r\nCSeq: 1\r\nAccept: application/sdp\r\n"  # The question, in RTSP's format:
               "User-Agent: rcsv-camera-check\r\n\r\n")                            # "describe this stream"
        s.sendall(req.encode())  # Send it
        data = b""  # The reply so far
        t0 = time.time()  # Start the timer
        while b"\r\n" not in data and time.time() - t0 < timeout:  # Until the first line of the reply arrives (or time runs out):
            chunk = s.recv(4096)  # Read some of the reply
            if not chunk:  # If the server closed the connection...
                break  # ...stop reading
            data += chunk  # Add it to the reply
    except socket.timeout:  # If the server never answered...
        return (f"video server at {ip}:{port} is reachable but did NOT answer within "  # ...say so
                f"{timeout:.0f} s - the stream may be stuck starting (see README Cameras)")  # (message continues)
    except OSError as e:  # If the connection dropped...
        return f"video server at {ip}:{port} dropped the connection ({e})"  # ...say so
    finally:  # Whatever happened...
        s.close()  # ...close the connection
    first = data.split(b"\r\n", 1)[0].decode(errors="replace")  # The first line of the reply, as text
    if " 200 " in first + " ":  # 200 = the stream exists
        return f"OK - stream exists ({first})"  # 200 = the stream exists
    if " 404 " in first + " ":  # 404 = the server is there, but no stream by that name
        return (f"server reachable, but NO STREAM at '{u.path}' ({first}). Create it, or fix the "  # 404 = server found, but no stream by that name
                "name: the endpoint in the camera manager must end in exactly this path")  # (message continues)
    return f"server answered: {first or '(nothing)'}"  # Any other answer, shown as it is


def main():  # Connects to both cameras, reports on them for 10 s, and saves a snapshot of each
    ap = argparse.ArgumentParser()  # Set up the option reader
    ap.add_argument("--front", default=None)  # Optional: a different front camera
    ap.add_argument("--down", default=None)  # Optional: a different down camera
    ap.add_argument("--seconds", type=float, default=10.0)  # How long to watch (seconds)
    a = ap.parse_args()  # Read what was typed
    c = VEHICLE.cameras  # The camera settings
    srcs = {"front": a.front if a.front is not None else c.front,  # Where each camera's video comes from:
            "down": a.down if a.down is not None else c.down}     # the typed option, or the setting
    feeds = {  # Start reading both cameras, exactly as fly.py does:
        "front": CameraFeed(srcs["front"], "front", c.front_rotate, c.front_mirror,  # The front camera...
                            c.max_width, c.rtsp_transport).start(),                  # ...started
        "down": CameraFeed(srcs["down"], "down", c.down_rotate, c.down_mirror,       # The down camera...
                           c.max_width, c.rtsp_transport).start(),                   # ...started
    }  # (end of the cameras)
    print("checking cameras:")  # Heading
    for k, v in srcs.items():  # For each camera...
        print(f"  {k:5s} <- {v or '(disabled)'}")  # ...show where its video comes from
    print("\nasking the video server directly:")  # Heading
    for k, v in srcs.items():  # For each camera...
        if v and v.lower().startswith("rtsp://"):  # ...if it's an RTSP stream...
            print(f"  {k:5s}: {probe_rtsp(v)}")  # ...ask the server about it
    print("\nreceiving video:")  # Heading
    t0 = time.time()  # Start the timer
    try:  # Try...
        while time.time() - t0 < a.seconds:  # ...for 10 seconds:
            time.sleep(1.0)  # Wait a second
            row = []  # This second's report
            for k, f in feeds.items():  # For each camera:
                frame, age, n = f.latest()  # Its newest frame
                if frame is None:  # If nothing has arrived...
                    row.append(f"{k}: {f.status}")  # ...report its status
                else:  # Otherwise...
                    h, w = frame.shape[:2]  # ...its size...
                    row.append(f"{k}: {w}x{h} {f.fps:4.1f} fps, newest frame {age*1000:4.0f} ms old")  # ...frame rate and delay
            print("  " + "   |   ".join(row))  # Print both on one line
        print("\nresult:")  # Heading
        try:  # Try loading OpenCV (needed to save the snapshots)...
            import cv2  # OpenCV (the video library)
        except ImportError:  # ...if it isn't installed...
            print("  OpenCV missing - run: pip install opencv-python")  # ...say how to install it
            return  # ...and stop
        os.makedirs(os.path.join(ROOT, "snapshots"), exist_ok=True)  # Make the snapshots folder if it doesn't exist yet
        for k, f in feeds.items():  # For each camera:
            frame, age, n = f.latest()  # Its newest frame
            if not f.enabled:  # If it's turned off in the settings...
                print(f"  {k}: disabled in vehicle_config.py")  # ...say so
            elif frame is None:  # If no video ever arrived...
                print(f"  {k}: NO VIDEO ({f.status}). Check BlueOS > Video Streams has a stream"  # ...say what to check
                      f" whose RTSP endpoint matches {f.source}")  # (message continues)
            else:  # If video arrived:
                out = os.path.join(ROOT, "snapshots", f"{k}_snapshot.jpg")  # Where to save the snapshot
                cv2.imwrite(out, cv2.cvtColor(frame, cv2.COLOR_RGB2BGR))  # Save it (OpenCV wants blue-green-red order)
                print(f"  {k}: OK, {f.fps:.0f} fps. Snapshot saved to snapshots/{k}_snapshot.jpg")  # Report it
        print("  Down camera: in its snapshot, the sub's FORWARD direction should be at the TOP."  # Reminder about orienting
              " If not, set cameras.down_rotate (90/180/270) in vehicle_config.py.")  # (message continues)
    finally:  # Whatever happened...
        for f in feeds.values():  # ...for each camera...
            f.stop()  # ...stop reading video


if __name__ == "__main__":  # Only when run directly ("python tools/camera_check.py")
    main()  # Run the check
