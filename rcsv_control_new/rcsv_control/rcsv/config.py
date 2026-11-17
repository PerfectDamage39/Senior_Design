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


# ======================================================================== robot arm (used by arm_model.py -> drawn in the 3-D view)
@dataclass  # A bundle of settings
class ArmLink:  # One piece of the robot arm
    """One rigid piece of the arm. Its joint rotates about body y (the pitch plane)."""
    name: str                  # A label for the piece, like "shoulder"
    length: float              # m  How long the piece is
    min_deg: float = -90.0     # The joint can't be commanded below this angle
    max_deg: float = 120.0     # ...or above this one
    stowed_deg: float = 0.0    # Joint angle when the arm is folded away (0 = hanging straight down)
    # Servo driven from a Navigator PWM output (None if the arm has its own controller)
    servo_channel: Optional[int] = None  # Which Navigator output the joint's servo is plugged into (None = not driven by fly.py)
    pwm_at_zero_deg: int = 1500  # Servo signal that puts the joint at 0 degrees
    us_per_deg: float = 10.0   # sign gives direction: how much the signal changes per degree


@dataclass  # A bundle of settings
class ArmConfig:  # The robot arm
    """
    Hand calc p.14-16. Joint angle convention: 0 deg = link hanging straight DOWN,
    +90 deg = pointing straight FORWARD (+x). Angles are cumulative along the chain.
    """
    r_R: Vec3 = (0.10, 0.0, -0.19)        # m  Where the arm attaches to the sub, from the center (d_OR) PLACEHOLDER
    links: List[ArmLink] = field(default_factory=lambda: [  # The arm's pieces, from the mount outward (default: two pieces)...
        ArmLink("shoulder", length=0.30, servo_channel=9),  # ...a 30 cm upper piece on Navigator output 9
        ArmLink("wrist", length=0.10, servo_channel=10,     # ...and a 10 cm lower piece on output 10...
                min_deg=-120, max_deg=120),                 # ...that can bend further both ways
    ])                                     # (end of the list)
    gripper_servo_channel: Optional[int] = 11  # Navigator output for the gripper servo (None = no gripper)
    gripper_open_pwm: int = 1300          # Servo signal for "gripper open"
    gripper_closed_pwm: int = 1700        # Servo signal for "gripper closed"
    joint_speed_dps: float = 45.0         # How fast the real servos move (degrees per second); also how fast the keys move them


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
    control: ControlConfig = field(default_factory=ControlConfig)   # Driving settings
    link: LinkConfig = field(default_factory=LinkConfig)            # Connection settings
    cameras: CameraConfig = field(default_factory=CameraConfig)     # Camera settings
