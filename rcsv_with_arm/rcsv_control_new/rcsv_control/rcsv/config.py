"""
Configuration data structures for the RCSV control stack.

FRAME CONVENTION (same as the DJH report, Fig. 2-1 / hand calc p.3):
    x = forward (longitudinal), y = PORT / left (lateral), z = UP (vertical)
    origin CO = geometric centre = centre of thrust CT
This is a right-handed "FLU" frame. ArduSub uses FRD (x fwd, y starboard, z down).

These are the TYPES of settings. The actual numbers for your sub are in vehicle_config.py.
Units: SI everywhere (m, s). Angles in config are degrees.
"""
# The text above describes the file; Python ignores it when running.

# ======================================================================== libraries
from dataclasses import dataclass, field  # @dataclass makes simple "bundle of named settings" classes; field sets list defaults
from typing import List, Optional, Tuple   # Labels for what kind of value each setting holds (lists, "or None", groups of numbers)

Vec3 = Tuple[float, float, float]  # A short name for "three numbers" (an x, y, z point or direction)


# ======================================================================== thruster layout (used by allocation.py -> the 3-D view)
@dataclass  # Turns the class below into a bundle of settings with default values
class ThrusterLayout:  # Where the thrusters are and which side is the front
    """Report sec. 2.2.1 geometry: corners of an l x w x h box, plus mount arm d_p."""
    l: float = 0.5842          # m  Length of the thruster box (23 in, hand calc p.27)
    w: float = 0.5842          # m  Width (23 in)
    h: float = 0.381           # m  Height (15 in)
    d_p: float = 0.0           # m  Propeller mount distance from the box corner (hand calc p.27 sets d2 = 0)
    gamma_deg: float = 45.0    # Elevation of each thruster's push direction (degrees, hand calc p.27)
    theta_deg: float = 45.0    # Azimuth (sideways angle) of the push direction
    phi_deg: float = 45.0      # Elevation of the mount arm d2
    # Optional: exact per-thruster positions / thrust directions from CAD (8 x 3, FLU, about CO).
    # If given, these override the idealised symmetric box above.
    positions_override: Optional[List[Vec3]] = None   # 8 exact thruster positions, or None to use the box above
    directions_override: Optional[List[Vec3]] = None  # 8 exact push directions, or None
    # Which REPORT-frame direction is the vehicle's actual front now (Chasing-M2 style).
    # "+x" = report front (thrusters 1-4 at the front), "-x" = 5-8 at the front,
    # "+y" = report port side (1,4,5,8) at the front, "-y" = report starboard (2,3,6,7).
    # Thruster numbers / PWM channels stay attached to the same physical thrusters.
    front: str = "+x"          # Which side of the frame is the front


# ======================================================================== robot arm (used by arm_model.py -> drawn in the 3-D view and the arm panel)
# The arm is the one from Modeling/Robot_Arm: servo 1 at the base, an L-shaped bracket
# (L1 then a short L2 leg at right angles), servo 2 at the end of the bracket, then L3 out to
# the gripper. You drive the GRIPPER POINT (reach r and angle theta) and the program works out
# the two servo angles, exactly like Robot_Arm does.
#
# Robot_Arm's own 2-D frame ("arm frame"): origin = servo 1, x along the arm's swing plane,
# y measured DOWNWARD from the mount (Robot_Arm draws -y so the arm hangs down).
# theta = 0 points along +x, 90 deg straight down, 180 deg along -x.
ARM_PARTS = ("servo1", "link1", "servo2", "link2", "gripper", "payload")  # The pieces that have weight (same as Robot_Arm)


@dataclass  # A bundle of settings
class ArmConfig:  # The robot arm
    # ---- where it is on the sub
    r_R: Vec3 = (0.10, 0.0, -0.19)   # m  Servo 1 (the arm's base pivot), from the sub's centre. PLACEHOLDER
    x_sign: float = +1.0             # +1: Robot_Arm's +x is the sub's FORWARD. -1: it points aft
    # ---- geometry (Robot_Arm L1, L2, L3), metres
    L1: float = 6.0 * 0.0254                 # Base (servo 1) to the bend in the bracket
    L2: float = (1 + 15 / 32) * 0.0254       # The short leg of the bracket (to servo 2)
    L3: float = (14 + 5 / 16) * 0.0254       # Servo 2 to the gripper
    link2_cg_frac: float = 0.5               # Where link 2's own CG sits along L3 (0.5 = middle, like Robot_Arm)
    # ---- weights (kg) and the water each piece pushes aside (kg of water; 0 = ignore its buoyancy)
    mass_kg: dict = field(default_factory=lambda: dict(
        servo1=0.201 * 0.4536, link1=0.114 * 0.4536, servo2=0.201 * 0.4536,
        link2=0.245 * 0.4536, gripper=0.488 * 0.4536, payload=1.0 * 0.4536))
    displaced_kg: dict = field(default_factory=dict)  # e.g. {"gripper": 0.05}: volume (L) of the piece = kg of fresh water
    # ---- driving it (Robot_Arm: Up/Down 0.5 deg per 0.1 s, Left/Right 0.25 in per 0.1 s)
    theta_rate_dps: float = 5.0              # How fast Up/Down swing the gripper point (degrees per second)
    reach_rate_mps: float = 0.25 * 0.0254 / 0.1  # How fast Left/Right shorten/extend the reach (m/s)
    theta_min_deg: float = 0.0               # theta is kept between these (Robot_Arm: 0 to 180)
    theta_max_deg: float = 180.0
    home_r: Optional[float] = None           # m  Z key / start-up reach. None = Robot_Arm's start position
    home_theta_deg: Optional[float] = None   # Z key / start-up angle. None = Robot_Arm's start position
    # ---- the two servos
    servo1_offset_deg: float = 45.0          # Robot_Arm servo_angles(): servo 1 = theta1 + 45 deg
    servo2_offset_deg: float = 225.0         # ...and servo 2 = theta2 + 225 deg - theta1
    servo_min_deg: float = 0.0               # A move that needs a servo outside these is refused
    servo_max_deg: float = 180.0             #   (a standard servo can't go there, so the drawing would lie)
    joint_speed_dps: float = 60.0            # How fast the real servos turn (deg/s); the drawings move at this speed
    # ---- how the servo commands get out
    output: str = "navigator"               # "navigator": PWM on Navigator outputs (MAV_CMD_DO_SET_SERVO)
                                             # "serial": Robot_Arm's Arduino line "s1,s2\n" over pyserial
                                             # "none": drawing / simulation only
    servo1_channel: int = 9                  # Navigator output for servo 1 (base)
    servo2_channel: int = 10                 # Navigator output for servo 2 (elbow)
    pwm_at_0deg: int = 544                   # us at servo 0 deg   (544-2400 = the Arduino Servo library's default,
    pwm_at_180deg: int = 2400                # us at servo 180 deg  so the servos move the same as with Robot_Arm)
    serial_port: str = "COM3"               # "COM3", "/dev/ttyACM0", or "socket://blueos.local:PORT" (BlueOS serial bridge)
    serial_baud: int = 115200
    # ---- gripper (a separate servo on the Navigator; Robot_Arm doesn't drive one)
    gripper_servo_channel: Optional[int] = 11  # Navigator output for the gripper servo (None = no gripper servo)
    gripper_open_pwm: int = 1300
    gripper_closed_pwm: int = 1700
    # ---- units for the arm panel (Robot_Arm prints inches and its own weight unit)
    display_len_unit: str = "in"
    display_len_m: float = 0.0254
    display_wt_unit: str = "lb"
    display_wt_kg: float = 0.4536


# ======================================================================== the sub WITHOUT the arm (used by mass_props.py for the CG / CB)
@dataclass  # A bundle of settings
class HullMassConfig:  # Weight and buoyancy of everything except the arm (frame, hull, thrusters, battery, electronics)
    mass_kg: float = 12.0                  # PLACEHOLDER dry mass of the sub without the arm
    cg: Vec3 = (0.0, 0.0, -0.05)           # m  PLACEHOLDER its centre of gravity, from the centre CO (x fwd, y port, z up)
    displaced_kg: Optional[float] = None   # kg of water the sub (without arm) pushes aside. None = "trimmed neutral
                                           #   with the arm at home and no payload" (README pool-test step 1)
    cb: Vec3 = (0.0, 0.0, 0.03)            # m  PLACEHOLDER its centre of buoyancy (centre of the displaced volume)


# ======================================================================== driving (used by fly.py)
@dataclass  # A bundle of settings
class ControlConfig:  # Driving settings
    translation_gain: float = 0.6         # How strongly W/S, A/D and R/F push (0.6 = 60% of full thrust)
    loop_hz: float = 50.0                 # How many times a second fly.py sends commands


# ======================================================================== connection to ArduSub (used by fly.py -> ardusub_link.py)
@dataclass  # A bundle of settings
class LinkConfig:  # How to reach ArduSub
    connection: str = "tcp:blueos.local:5777"   # Where to reach ArduSub: BlueOS's MAVLink port over the tether
    source_system: int = 255                    # ID this program uses; must equal ArduSub's SYSID_MYGCS setting


# ======================================================================== cameras (used by fly.py -> camera.py)
@dataclass  # A bundle of settings
class CameraConfig:  # The two cameras
    """
    Live video from the two USB cameras, served by BlueOS Video Streams as RTSP
    (MJPG cameras -> rtsp://blueos.local:8554/<stream name>). Any source OpenCV can open
    works: an RTSP/HTTP URL, a video file, or a webcam index like "0" for desk testing.
    "" (empty) disables that camera.
    """
    front: str = "rtsp://blueos.local:8554/front"  # Where the front camera's video comes from
    down: str = "rtsp://blueos.local:8554/down"    # Where the down camera's video comes from
    front_rotate: int = 0              # Turn the front picture 0 / 90 / 180 / 270 degrees clockwise
    down_rotate: int = 0               # Turn the down picture so "forward" is UP on screen
    front_mirror: bool = False         # Flip the front picture left-to-right
    down_mirror: bool = False          # Flip the down picture left-to-right
    rtsp_transport: str = "tcp"        # "tcp" (reliable) or "udp" (lower delay)
    max_width: int = 1280              # Frames wider than this are shrunk when they arrive


# ======================================================================== everything together
@dataclass  # A bundle of settings
class VehicleConfig:  # Every setting for the sub, in one bundle
    layout: ThrusterLayout = field(default_factory=ThrusterLayout)  # Thruster layout settings
    arm: ArmConfig = field(default_factory=ArmConfig)               # Robot arm settings
    mass: HullMassConfig = field(default_factory=HullMassConfig)    # Weight / buoyancy of the sub without the arm
    control: ControlConfig = field(default_factory=ControlConfig)   # Driving settings
    link: LinkConfig = field(default_factory=LinkConfig)            # Connection settings
    cameras: CameraConfig = field(default_factory=CameraConfig)     # Camera settings
