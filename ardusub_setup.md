# ArduSub / BlueOS setup for this ROV

## Parameters (BlueOS > Autopilot Firmware > Parameters)
| Parameter | Value | Why |
|---|---|---|
| FRAME_CONFIG | 2 (Vectored 6DOF) | 8 thrusters, full 6-DOF control |
| MOT_n_DIRECTION | 1 or -1 | Fix any thruster that spins the wrong way (do this with props OFF) |
| SERVO9..SERVO13_FUNCTION | 0 (Disabled) | Lets MAV_CMD_DO_SET_SERVO drive arm servos (9-11) and lights (12-13) |
| SERVO9..SERVO13_MIN/MAX/TRIM | 1100 / 1900 / 1500 | Match your servo/light limits |
| FS_GCS_ENABLE | 2 (Disarm) | Disarm if topside heartbeat is lost |
| FS_LEAK_ENABLE | 2 (Surface) | On leak, thrusters drive the ROV to the surface (1 = warn only). Note this keeps thrusters running |
| FS_TEMP_ENABLE | 1 (Warn) | Warn on high autopilot-side temperature |
| FS_PRESS_ENABLE | 1 (Warn) | Warn on enclosure pressure problems |
| BATT_MONITOR | 4 (Analog V+I) | Battery voltage/current on the Navigator power module |

## Hardware notes
- Thruster ESCs plug into Navigator PWM outputs 1-8 (matching the ArduSub motor order for the vectored 6DOF frame).
- Bar30 plugs into the Navigator I2C port; ArduSub auto-detects it. Depth shows up in VFR_HUD and its temperature in SCALED_PRESSURE2.
- Calibrate ESCs / confirm 1100-1900 us range per your ESC datasheet before connecting props.
- Camera: enable the camera in BlueOS > Video Streams and set the endpoint to the topside IP, UDP port 5600 (H.264).
- DS18B20 sensors: add `dtoverlay=w1-gpio,gpiopin=<pin>` to /boot/config.txt (4.7k pull-up to 3.3V on the data line).
- Ping sonars: use /dev/serial/by-id/... names so the two units never swap.
- Run `rov_onboard.py` as a systemd service (or BlueOS Extension) so it starts on boot.

## Importing the parameters
`rov.params` in this folder can be loaded in BlueOS (Autopilot Firmware > Parameters > Load from file),
or in QGroundControl (Vehicle Setup > Parameters > Tools > Load from file). Review each value
against your own vehicle before loading, and check parameter option lists in your ArduSub version,
since enum values can change between releases.

## "Is there ArduSub code to write?"
No. ArduSub is the firmware itself. Your work is configuration (the parameters), wiring, and the
Python scripts. ArduSub also supports Lua scripting on recent versions if you later want
on-vehicle automation, but nothing here needs it.
