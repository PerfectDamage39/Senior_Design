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
# The text above describes the tool; Python ignores it when running.

# ======================================================================== libraries
import json             # Reads the replies from BlueOS's web service
import os               # File paths
import socket           # Low-level network connections
import sys              # Lets us add the project folder to Python's search path
import time             # Clock
import urllib.request   # Opens web pages

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))  # Look for modules in the project folder (one level up)
from vehicle_config import VEHICLE                                     # noqa: E402  (the sub's settings)

HOSTS = ["blueos.local", "192.168.2.2", "blueos-wifi.local"]  # The usual addresses of the Pi running BlueOS
OK, BAD, INFO = "  [ OK ]", "  [FAIL]", "  [info]"  # Labels printed in front of each result


def resolve(host):  # Turns a name like "blueos.local" into an IP address, or None if it can't be found
    try:  # Try looking it up...
        return socket.gethostbyname(host)  # ...and hand back the address
    except OSError:  # If the name can't be found...
        return None  # ...say so


def local_ip_towards(ip):  # Which of this computer's own addresses it would use to reach ip
    try:  # Try...
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)  # ...making a network socket (nothing is actually sent)...
        s.connect((ip, 14550))  # ...pointing it at the Pi...
        mine = s.getsockname()[0]  # ...and asking which local address it picked
        s.close()  # Close it again
        return mine  # Hand back that address
    except OSError:  # If that failed...
        return None  # ...say so


def http_get(url, timeout=4):  # Opens a web page; gives back (status code, contents) or (None, the error)
    try:  # Try opening it...
        with urllib.request.urlopen(url, timeout=timeout) as r:  # ...with a 4-second time limit...
            return r.status, r.read()  # ...and hand back its status (200 = OK) and contents
    except Exception as e:                                   # noqa: BLE001  (if anything went wrong...)
        return None, str(e)  # ...hand back the error message


def autopilot_heartbeat_via_blueos(host):  # Asks BlueOS itself whether the autopilot is sending heartbeats
    """BlueOS's mavlink2rest service keeps the latest message from each component."""
    for path in ("/mavlink2rest/mavlink/vehicles/1/components/1/messages/HEARTBEAT",       # Where newer BlueOS keeps it...
                 "/mavlink2rest/v1/mavlink/vehicles/1/components/1/messages/HEARTBEAT"):  # ...and older BlueOS
        code, body = http_get(f"http://{host}{path}")  # Ask for it
        if code == 200:  # If BlueOS has one:
            try:  # Try reading the details...
                d = json.loads(body)  # ...the reply as a dictionary
                m = d.get("message", d)  # ...the heartbeat itself
                ap = (m.get("autopilot") or {}).get("type", "?")  # ...which autopilot
                vt = (m.get("mavtype") or {}).get("type", "?")  # ...which vehicle type
                st = (m.get("system_status") or {}).get("type", "?")  # ...its status
                freq = ((d.get("status") or {}).get("time") or {}).get("frequency")  # ...how often it arrives
                return True, f"autopilot={ap} type={vt} status={st} rate={freq} Hz"  # Alive, with the details
            except Exception:                                # noqa: BLE001  (if the reply looks different...)
                return True, body[:200]  # ...still alive; show the start of the reply
    return False, "no autopilot heartbeat stored in BlueOS"  # Neither place had one


def try_mavlink(conn, seconds=6):  # Tries one connection method for 6 s, waiting for ArduSub's heartbeat
    """Open a MAVLink connection, say hello every second, wait for ArduSub's heartbeat."""
    from pymavlink import mavutil  # The MAVLink library
    mm = mavutil.mavlink  # Shorter name for its message and command names
    if conn.startswith("tcp:"):  # For a TCP connection...
        host, port = conn[4:].split(":")  # ...split out the address and port
        try:  # ...try a quick test connection...
            socket.create_connection((host, int(port)), timeout=2).close()  # ...(opened and closed straight away)
        except OSError as e:  # ...if the port is closed...
            return False, f"TCP port closed ({e})"  # ...this method can't work
    try:  # Try opening the MAVLink connection...
        m = mavutil.mavlink_connection(conn, source_system=VEHICLE.link.source_system,  # ...as ID 255...
                                       source_component=mm.MAV_COMP_ID_MISSIONPLANNER)  # ...a ground control station
    except OSError as e:  # If it couldn't open...
        return False, f"could not open ({e}) - is QGroundControl running?"  # ...something else is probably using it
    seen_other = 0  # Heartbeats received that weren't from the autopilot
    t0 = time.time()  # Start the timer
    try:  # Try...
        while time.time() - t0 < seconds:  # ...for 6 seconds:
            try:  # Try saying hello...
                m.mav.heartbeat_send(mm.MAV_TYPE_GCS, mm.MAV_AUTOPILOT_INVALID, 0, 0, 0)  # ..."I'm a ground station"
            except OSError:  # If that failed...
                pass  # ...keep listening anyway
            msg = m.recv_match(type="HEARTBEAT", blocking=True, timeout=1.0)  # Wait up to 1 s for a heartbeat
            if msg is None:  # If none came...
                continue  # ...try again
            if msg.autopilot == mm.MAV_AUTOPILOT_ARDUPILOTMEGA:  # If it's from ArduSub...
                return True, (f"ArduSub heartbeat from system {msg.get_srcSystem()} "  # ...this method works
                              f"component {msg.get_srcComponent()}")  # (and which IDs it came from)
            seen_other += 1  # Otherwise it was another BlueOS service; count it
    finally:  # Whatever happened...
        m.close()  # ...close the connection
    if seen_other:  # If only other services answered...
        return False, f"got {seen_other} heartbeat(s) but none from the autopilot"  # ...say so
    return False, "nothing received"  # Nothing at all


def main():  # Runs the four checks in order
    print("\n=== 1. Network: can this Mac reach the Pi? ===")  # Heading
    reachable = []  # The addresses that worked
    for h in HOSTS:  # Try each usual address:
        ip = resolve(h)  # Look it up
        if ip is None:  # If it can't be found...
            print(f"{INFO} {h:18s} does not resolve")  # ...say so
            continue  # ...and try the next one
        mine = local_ip_towards(ip)  # Which local address would reach it
        print(f"{OK} {h:18s} -> {ip}   (this Mac talks to it from {mine})")  # Report it
        reachable.append((h, ip, mine))  # Remember it
    if not reachable:  # If none worked...
        print(f"{BAD} The Pi can't be found by name or at 192.168.2.2. Check the Ethernet cable/"  # ...say what to check...
              "adapter and the Mac's network settings, and that BlueOS opens in a browser.")  # (message continues)
        return  # ...and stop

    print("\n=== 2. Is BlueOS answering? ===")  # Heading
    web = []  # The addresses whose web page answered
    for h, ip, _ in reachable:  # For each reachable address:
        code, _ = http_get(f"http://{h}/")  # Open BlueOS's main page
        print(f"{OK if code else BAD} http://{h}/  ->  {code or 'no answer'}")  # Report it
        if code:  # If it answered...
            web.append(h)  # ...remember it
    if not web:  # If none answered...
        print(f"{BAD} No BlueOS web page answered - same checks as step 1.")  # ...say so
        return  # ...and stop

    print("\n=== 3. Is ArduSub alive? (asking BlueOS itself) ===")  # Heading
    alive, detail = autopilot_heartbeat_via_blueos(web[0])  # Ask BlueOS
    print(f"{OK if alive else BAD} {detail}")  # Report it
    if not alive:  # If the autopilot isn't talking, explain what to do:
        print("       -> BlueOS is up but the AUTOPILOT isn't talking. Most likely the custom")  # (next line of the message)
        print("          firmware didn't start. In BlueOS > Autopilot Firmware, click RESTART")  # (next line of the message)
        print("          AUTOPILOT, wait 1 minute, and run this again. If still failing, reinstall")  # (next line of the message)
        print("          the official stable firmware there to confirm the hardware, then we'll")  # (next line of the message)
        print("          look at the build. (Steps 4 will fail until this passes.)")  # (next line of the message)

    print("\n=== 4. Which MAVLink connection method works? (about 6 s each) ===")  # Heading
    try:  # Check pymavlink is installed...
        import pymavlink                                     # noqa: F401
    except ImportError:  # ...if not...
        print(f"{BAD} pymavlink not installed in this Python - run: pip install pymavlink")  # ...say how to install it
        return  # ...and stop
    host = web[0]  # The address that worked
    candidates = [f"udpout:{host}:14550", "udpin:0.0.0.0:14550", f"udpout:{host}:14551",  # Connection methods to try...
                  "udpin:0.0.0.0:14551", f"tcp:{host}:5777"]                            # ...in this order
    working = None  # The first method that works
    for c in candidates:  # Try each one:
        ok, detail = try_mavlink(c)  # Test it
        print(f"{OK if ok else BAD} {c:28s} {detail}")  # Report it
        if ok and working is None:  # If it worked...
            working = c  # ...remember it
            break  # ...and stop trying

    print("\n=== Result ===")  # Heading
    print(f"vehicle_config.py currently uses: {VEHICLE.link.connection}")  # What the settings say now
    if working:  # If a method worked:
        print(f"WORKS: {working}")  # Show it
        if working != VEHICLE.link.connection:  # If it's different from the settings...
            print(f'-> in vehicle_config.py set:  link=LinkConfig(connection="{working}", ...')  # ...say what to change
        else:  # If it's already the setting:
            print("-> your setting is already correct; the earlier failure was probably timing")  # (next line of the message)
            print("   (autopilot was restarting). Run HW 1 again.")  # (next line of the message)
    else:  # If nothing worked:
        print("No method received ArduSub. Fix step 3 first if it failed. If step 3 passed,")  # (next line of the message)
        print("copy this whole output to Claude.")  # (next line of the message)


if __name__ == "__main__":  # Only when run directly ("python tools/diagnose_link.py")
    main()  # Run the checks
