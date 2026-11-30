#!/usr/bin/env python3
"""
Finds out WHY the laptop isn't hearing ArduSub. Checks, in order:
  1. can this Mac reach the Pi (and which of the Mac's IP addresses it uses to do so)
  2. is BlueOS's web server answering
  3. is ArduSub alive - asks BlueOS's own MAVLink web service for the autopilot heartbeat
  4. which MAVLink connection method actually receives ArduSub's heartbeat
Then prints exactly what to put in vehicle_config.py -> link.connection.

  python tools/diagnose_link.py            (or "HW 0: diagnose connection" in VS Code)
"""
import json
import os
import socket
import sys
import time
import urllib.request

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from vehicle_config import VEHICLE                                     # noqa: E402

HOSTS = ["blueos.local", "192.168.2.2", "blueos-wifi.local"]
OK, BAD, INFO = "  [ OK ]", "  [FAIL]", "  [info]"


def resolve(host):
    try:
        return socket.gethostbyname(host)
    except OSError:
        return None


def local_ip_towards(ip):
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect((ip, 14550))
        mine = s.getsockname()[0]
        s.close()
        return mine
    except OSError:
        return None


def http_get(url, timeout=4):
    try:
        with urllib.request.urlopen(url, timeout=timeout) as r:
            return r.status, r.read()
    except Exception as e:                                   # noqa: BLE001
        return None, str(e)


def autopilot_heartbeat_via_blueos(host):
    """BlueOS's mavlink2rest service keeps the latest message from each component."""
    for path in ("/mavlink2rest/mavlink/vehicles/1/components/1/messages/HEARTBEAT",
                 "/mavlink2rest/v1/mavlink/vehicles/1/components/1/messages/HEARTBEAT"):
        code, body = http_get(f"http://{host}{path}")
        if code == 200:
            try:
                d = json.loads(body)
                m = d.get("message", d)
                ap = (m.get("autopilot") or {}).get("type", "?")
                vt = (m.get("mavtype") or {}).get("type", "?")
                st = (m.get("system_status") or {}).get("type", "?")
                freq = ((d.get("status") or {}).get("time") or {}).get("frequency")
                return True, f"autopilot={ap} type={vt} status={st} rate={freq} Hz"
            except Exception:                                # noqa: BLE001
                return True, body[:200]
    return False, "no autopilot heartbeat stored in BlueOS"


def try_mavlink(conn, seconds=6):
    """Open a MAVLink connection, say hello every second, wait for ArduSub's heartbeat."""
    from pymavlink import mavutil
    mm = mavutil.mavlink
    if conn.startswith("tcp:"):
        host, port = conn[4:].split(":")
        try:
            socket.create_connection((host, int(port)), timeout=2).close()
        except OSError as e:
            return False, f"TCP port closed ({e})"
    try:
        m = mavutil.mavlink_connection(conn, source_system=VEHICLE.link.source_system,
                                       source_component=mm.MAV_COMP_ID_MISSIONPLANNER)
    except OSError as e:
        return False, f"could not open ({e}) - is QGroundControl running?"
    seen_other = 0
    t0 = time.time()
    try:
        while time.time() - t0 < seconds:
            try:
                m.mav.heartbeat_send(mm.MAV_TYPE_GCS, mm.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            except OSError:
                pass
            msg = m.recv_match(type="HEARTBEAT", blocking=True, timeout=1.0)
            if msg is None:
                continue
            if msg.autopilot == mm.MAV_AUTOPILOT_ARDUPILOTMEGA:
                return True, (f"ArduSub heartbeat from system {msg.get_srcSystem()} "
                              f"component {msg.get_srcComponent()}")
            seen_other += 1
    finally:
        m.close()
    if seen_other:
        return False, f"got {seen_other} heartbeat(s) but none from the autopilot"
    return False, "nothing received"


def main():
    print("\n=== 1. Network: can this Mac reach the Pi? ===")
    reachable = []
    for h in HOSTS:
        ip = resolve(h)
        if ip is None:
            print(f"{INFO} {h:18s} does not resolve")
            continue
        mine = local_ip_towards(ip)
        print(f"{OK} {h:18s} -> {ip}   (this Mac talks to it from {mine})")
        reachable.append((h, ip, mine))
    if not reachable:
        print(f"{BAD} The Pi can't be found by name or at 192.168.2.2. Check the Ethernet cable/"
              "adapter and the Mac's network settings, and that BlueOS opens in a browser.")
        return

    print("\n=== 2. Is BlueOS answering? ===")
    web = []
    for h, ip, _ in reachable:
        code, _ = http_get(f"http://{h}/")
        print(f"{OK if code else BAD} http://{h}/  ->  {code or 'no answer'}")
        if code:
            web.append(h)
    if not web:
        print(f"{BAD} No BlueOS web page answered - same checks as step 1.")
        return

    print("\n=== 3. Is ArduSub alive? (asking BlueOS itself) ===")
    alive, detail = autopilot_heartbeat_via_blueos(web[0])
    print(f"{OK if alive else BAD} {detail}")
    if not alive:
        print("       -> BlueOS is up but the AUTOPILOT isn't talking. Most likely the custom")
        print("          firmware didn't start. In BlueOS > Autopilot Firmware, click RESTART")
        print("          AUTOPILOT, wait 1 minute, and run this again. If still failing, reinstall")
        print("          the official stable firmware there to confirm the hardware, then we'll")
        print("          look at the build. (Steps 4 will fail until this passes.)")

    print("\n=== 4. Which MAVLink connection method works? (about 6 s each) ===")
    try:
        import pymavlink                                     # noqa: F401
    except ImportError:
        print(f"{BAD} pymavlink not installed in this Python - run: pip install pymavlink")
        return
    host = web[0]
    candidates = [f"udpout:{host}:14550", "udpin:0.0.0.0:14550", f"udpout:{host}:14551",
                  "udpin:0.0.0.0:14551", f"tcp:{host}:5777"]
    working = None
    for c in candidates:
        ok, detail = try_mavlink(c)
        print(f"{OK if ok else BAD} {c:28s} {detail}")
        if ok and working is None:
            working = c
            break

    print("\n=== Result ===")
    print(f"vehicle_config.py currently uses: {VEHICLE.link.connection}")
    if working:
        print(f"WORKS: {working}")
        if working != VEHICLE.link.connection:
            print(f'-> in vehicle_config.py set:  link=LinkConfig(connection="{working}", ...')
        else:
            print("-> your setting is already correct; the earlier failure was probably timing")
            print("   (autopilot was restarting). Run HW 1 again.")
    else:
        print("No method received ArduSub. Fix step 3 first if it failed. If step 3 passed,")
        print("copy this whole output to Claude.")


if __name__ == "__main__":
    main()
