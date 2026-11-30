"""
=====================  EDIT THIS FILE WITH YOUR REAL NUMBERS  =====================
This is the only file the team should need to change.
Frame: x fwd, y PORT, z UP, origin = CO = CT (m).
"""
# The text above describes the file; Python ignores it when running.

from rcsv.config import (VehicleConfig, ThrusterLayout, ArmConfig, HullMassConfig,  # The setting types from rcsv/config.py...
                         ControlConfig, LinkConfig, CameraConfig)                   # ...(each one is a bundle of named settings)

IN = 0.0254   # metres per inch (Modeling/Robot_Arm measures in inches)
WT = 0.4536   # kg per Robot_Arm weight unit. ASSUMED lb; set to 1.0 if those weights are already kg

VEHICLE = VehicleConfig(  # All of the sub's settings in one bundle; fly.py and the other files read from this
    layout=ThrusterLayout(  # Where the thrusters are (used to draw the 3-D model)
        l=0.5842, w=0.5842, h=0.381,       # Thruster corner box: length, width, height in metres (hand calc p.27)
        d_p=0.0,                           # Propeller mount distance from each corner
        gamma_deg=45.0, theta_deg=45.0, phi_deg=45.0,  # Thruster mounting angles
        # For the real CAD, list exact prop centres / thrust axes here (8 entries each):
        positions_override=None,           # None = use the box above
        directions_override=None,          # None = use the angles above
        # WHICH FACE IS THE FRONT NOW (Chasing-M2 style). Thrusters keep their numbers/PWM.
        #   "+x" report front (T1-T4 at front)    "-x" report rear  (T5-T8 at front)
        #   "+y" report port  (T1,T4,T5,T8 front)  "-y" report stbd (T2,T3,T6,T7 front)
        front="+y",                         # SET: T1, T4, T5, T8 are at the front
    ),                                      # (end of the thruster layout)
    arm=ArmConfig(  # The robot arm: same numbers as Modeling/Robot_Arm
        r_R=(0.10, 0.0, -0.19),            # PLACEHOLDER servo 1 (base pivot) position, from the centre (metres)
        x_sign=+1.0,                       # Robot_Arm's +x = the sub's forward (-1.0 if the arm reaches aft)
        L1=6.0 * IN,                       # Robot_Arm L1: base to the bend in the bracket
        L2=(1 + 15 / 32) * IN,             # Robot_Arm L2: short leg of the bracket (to servo 2)
        L3=(14 + 5 / 16) * IN,             # Robot_Arm L3: servo 2 to the gripper
        link2_cg_frac=0.5,                 # Link 2's CG halfway along L3 (Robot_Arm f = 0.5)
        mass_kg=dict(                      # Robot_Arm weights:
            servo1=0.201 * WT,             #   W_SERVO1  servo at the base pivot
            link1=0.114 * WT,              #   W_LINK1   the L-shaped bracket (L1 + L2)
            servo2=0.201 * WT,             #   W_SERVO2  servo between the two links
            link2=0.245 * WT,              #   W_LINK2   second link (L3)
            gripper=0.488 * WT,            #   W_GRIPPER gripper at the end of L3
            payload=1.0 * WT,              #   W_PAYLOAD object being held (Space)
        ),
        displaced_kg=dict(),               # Volume of each piece in litres (= kg of water), e.g. gripper=0.10. Empty = arm adds no buoyancy
        theta_rate_dps=5.0,                # Up/Down: 0.5 deg per 0.1 s, like Robot_Arm
        reach_rate_mps=2.5 * IN,           # Left/Right: 0.25 in per 0.1 s, like Robot_Arm
        home_r=None, home_theta_deg=None,  # Z / start-up position. None = Robot_Arm's start position
        servo_min_deg=0.0, servo_max_deg=180.0,  # Moves needing a servo outside 0-180 deg are refused
        joint_speed_dps=60.0,              # How fast the real servos turn (deg/s)
        output="navigator",                # "navigator" (outputs 9/10), "serial" (Robot_Arm's Arduino), or "none"
        servo1_channel=9, servo2_channel=10,     # Navigator outputs for servo 1 (base) and servo 2 (elbow)
        pwm_at_0deg=544, pwm_at_180deg=2400,     # Same signal range as the Arduino Servo library: CHECK YOUR SERVOS
        serial_port="COM3", serial_baud=115200,  # Only used with output="serial" (Robot_Arm ARDUINO_PORT / BAUD)
        gripper_servo_channel=11, gripper_open_pwm=1300, gripper_closed_pwm=1700,  # Gripper servo on output 11
        display_len_unit="in", display_len_m=IN,  # The arm panel shows arm numbers in Robot_Arm's units...
        display_wt_unit="lb", display_wt_kg=WT,   # ...so you can check them against Robot_Arm's printout
    ),                                      # (end of the arm)
    mass=HullMassConfig(  # The sub WITHOUT the arm, for the live CG / CB (all PLACEHOLDERS - put in your CAD numbers)
        mass_kg=12.0,                      # PLACEHOLDER dry mass: frame, hull, thrusters, battery, electronics (kg)
        cg=(0.0, 0.0, -0.05),              # PLACEHOLDER its CG from the centre (m, x fwd, y port, z up)
        displaced_kg=None,                 # kg of water it displaces. None = trimmed neutral with the arm at home, no payload
        cb=(0.0, 0.0, 0.03),               # PLACEHOLDER its CB (centre of the displaced volume, m)
    ),                                      # (end of the mass properties)
    control=ControlConfig(translation_gain=0.6, loop_hz=50.0),  # Keys push at 60%; commands sent 50 times a second
    link=LinkConfig(connection="tcp:192.168.2.2:5777", source_system=255),  # Reach ArduSub through BlueOS over the tether
    # Live cameras: BlueOS > Video Streams, one RTSP stream per camera named "front" / "down".
    # For desk testing with the Mac's own webcam use front="0".
    cameras=CameraConfig(  # The two cameras
        front="rtsp://192.168.2.2:8554/front",
        down="rtsp://192.168.2.2:8554/down",
        front_rotate=0, down_rotate=0,          # rotate the down image so forward = up
        front_mirror=False, down_mirror=False,  # No left-right flipping
        rtsp_transport="tcp", max_width=1280,   # Reliable connection; shrink anything wider than 1280 pixels
    ),                                      # (end of the cameras)
)                                           # (end of the vehicle settings)
