"""
=====================  EDIT THIS FILE WITH YOUR REAL NUMBERS  =====================
This is the only file the team should need to change.
Frame: x fwd, y PORT, z UP, origin = CO = CT (m).
"""
# The text above describes the file; Python ignores it when running.

from rcsv.config import (VehicleConfig, ThrusterLayout, ArmConfig, ArmLink,  # The setting types from rcsv/config.py...
                         ControlConfig, LinkConfig, CameraConfig)            # ...(each one is a bundle of named settings)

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
    arm=ArmConfig(  # The robot arm (drawn folded in the 3-D view)
        r_R=(0.10, 0.0, -0.19),            # PLACEHOLDER arm mount point, from the center (metres)
        links=[                            # The arm's pieces, from the mount outward:
            ArmLink("shoulder", length=0.30,                       # 30 cm upper piece...
                    stowed_deg=0.0, min_deg=-30, max_deg=120,      # ...folded straight down; can move -30 to +120 degrees...
                    servo_channel=9, pwm_at_zero_deg=1500, us_per_deg=8.0),  # ...servo on Navigator output 9, 8 us per degree
            ArmLink("wrist", length=0.10,                          # 10 cm lower piece...
                    stowed_deg=0.0, min_deg=-120, max_deg=120,     # ...folded straight down; can move -120 to +120 degrees...
                    servo_channel=10, pwm_at_zero_deg=1500, us_per_deg=8.0),  # ...servo on Navigator output 10
        ],                                 # (end of the pieces)
        gripper_servo_channel=11, gripper_open_pwm=1300, gripper_closed_pwm=1700,  # Gripper servo on output 11: 1300 open, 1700 closed
        joint_speed_dps=45.0,              # Servos move at about 45 degrees per second
    ),                                      # (end of the arm)
    control=ControlConfig(translation_gain=0.6, loop_hz=50.0),  # Keys push at 60%; commands sent 50 times a second
    link=LinkConfig(connection="tcp:blueos.local:5777", source_system=255),  # Reach ArduSub through BlueOS over the tether
    # Live cameras: BlueOS > Video Streams, one RTSP stream per camera named "front" / "down".
    # For desk testing with the Mac's own webcam use front="0".
    cameras=CameraConfig(  # The two cameras
        front="rtsp://blueos.local:8554/front",  # Front camera stream
        down="rtsp://blueos.local:8554/down",    # Down camera stream
        front_rotate=0, down_rotate=0,          # rotate the down image so forward = up
        front_mirror=False, down_mirror=False,  # No left-right flipping
        rtsp_transport="tcp", max_width=1280,   # Reliable connection; shrink anything wider than 1280 pixels
    ),                                      # (end of the cameras)
)                                           # (end of the vehicle settings)
