"""
Configuration data structures for the RCSV control stack.

FRAME CONVENTION (same as the DJH report, Fig. 2-1 / hand calc p.3):
    x = forward (longitudinal), y = PORT / left (lateral), z = UP (vertical)
    origin CO = geometric centre = centre of thrust CT  (hand calc p.22: "Let CO = CT")
This is a right-handed "FLU" frame.  ArduSub internally uses FRD (x fwd, y starboard,
z down); conversions happen in exactly one place (allocation.flu_wrench_to_ardusub_axes).

Every default below is either taken from the hand calc (p.27 "Assumed values") or is a
clearly-labelled PLACEHOLDER that must be replaced with CAD / test-stand numbers.
Units: SI everywhere (m, kg, m^3, N, N*m, s).  Angles in config are degrees.
"""
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

Vec3 = Tuple[float, float, float]


@dataclass
class ThrusterLayout:
    """Report sec. 2.2.1 geometry: corners of an l x w x h box, plus mount arm d_p."""
    l: float = 0.5842          # m  (23 in, hand calc p.27)
    w: float = 0.5842          # m  (23 in)
    h: float = 0.381           # m  (15 in)
    d_p: float = 0.0           # m  propeller mount distance (hand calc p.27 sets d2 = 0)
    gamma_deg: float = 45.0    # elevation of thrust vector (hand calc p.27)
    theta_deg: float = 45.0    # azimuth of thrust vector
    phi_deg: float = 45.0      # elevation of mount arm d2
    # Optional: exact per-thruster positions / thrust directions from CAD (8 x 3, FLU, about CO).
    # If given, these override the idealised symmetric box above.
    positions_override: Optional[List[Vec3]] = None
    directions_override: Optional[List[Vec3]] = None
    # Which REPORT-frame direction is the vehicle's actual front now (Chasing-M2 style).
    # "+x" = report front (thrusters 1-4 at the front), "-x" = 5-8 at the front,
    # "+y" = report port side (1,4,5,8) at the front, "-y" = report starboard (2,3,6,7).
    # Thruster numbers / PWM channels stay attached to the same physical thrusters.
    front: str = "+x"


@dataclass
class ThrusterSpec:
    """ApisQueen U01 + bundled bidirectional ESC."""
    max_fwd_N: float = 19.6    # 2 kgf advertised forward thrust @16 V
    max_rev_N: float = 12.0    # PLACEHOLDER - reverse is always weaker; MEASURE on test stand
    pwm_neutral: int = 1500
    pwm_min: int = 1100        # ESC accepts 1000-2000 us; 1100/1900 leaves margin (ArduSub default)
    pwm_max: int = 1900


@dataclass
class VehicleMass:
    """Hand calc p.14-15: vehicle WITHOUT the arm (m_veh, V_veh, d_OGV, d_OBV)."""
    m_veh: float = 9.0                     # kg   PLACEHOLDER (p.27 uses 10 kg total)
    V_veh: float = 0.0096                  # m^3  PLACEHOLDER (chosen so total is neutral)
    r_GV: Vec3 = (0.0, 0.0, -0.020)        # m    vehicle CG wrt CO  PLACEHOLDER (from CAD)
    r_BV: Vec3 = (0.0, 0.0, +0.030)        # m    vehicle CB wrt CO  PLACEHOLDER (from CAD)


@dataclass
class ArmLink:
    """One rigid link of the arm. Joint rotates about body y (pitch plane)."""
    name: str
    length: float              # m
    mass: float                # kg
    volume: float              # m^3 (displaced)
    cg_frac: float = 0.5       # CG location along link (0 = joint, 1 = tip)
    cb_frac: float = 0.5
    min_deg: float = -90.0
    max_deg: float = 120.0
    stowed_deg: float = 0.0
    # Servo driven from a Navigator PWM output (None if the arm has its own controller)
    servo_channel: Optional[int] = None
    pwm_at_zero_deg: int = 1500
    us_per_deg: float = 10.0   # sign gives direction


@dataclass
class ArmConfig:
    """
    Hand calc p.14-16. Joint angle convention: 0 deg = link hanging straight DOWN,
    +90 deg = pointing straight FORWARD (+x). Angles are cumulative along the chain.
    """
    r_R: Vec3 = (0.10, 0.0, -0.19)        # m  arm mount point R wrt CO (d_OR) PLACEHOLDER
    links: List[ArmLink] = field(default_factory=lambda: [
        ArmLink("shoulder", length=0.30, mass=0.50, volume=0.00020, servo_channel=9),
        ArmLink("wrist",    length=0.10, mass=0.20, volume=0.00010, servo_channel=10,
                min_deg=-120, max_deg=120),
    ])
    gripper_mass: float = 0.30            # kg   lumped at the tip (point P)
    gripper_volume: float = 0.00010       # m^3
    gripper_servo_channel: Optional[int] = 11
    gripper_open_pwm: int = 1300
    gripper_closed_pwm: int = 1700
    joint_speed_dps: float = 45.0         # how fast the real servos move (for the model)


@dataclass
class Environment:
    rho: float = 1000.0        # kg/m^3 fresh water (p.27)
    g: float = 9.81


@dataclass
class TetherLoad:
    """Hand calc p.17. Default zero; p.27 worst case was 10 N down + 2 N*m."""
    r_t: Vec3 = (0.0, 0.0, 0.19)          # tether mount wrt CO
    down_force_N: float = 0.0             # world-vertical pull (positive = down)
    body_moment_Nm: Vec3 = (0.0, 0.0, 0.0)


@dataclass
class AxisGains:
    """Cascaded attitude controller: angle P -> rate PID (output in N*m)."""
    angle_P: float             # (rad/s) per rad
    rate_P: float              # N*m per (rad/s)
    rate_I: float              # N*m per rad   (integral of rate error)
    rate_D: float              # N*m per (rad/s^2)
    i_max_Nm: float            # integrator clamp
    max_rate_dps: float        # pilot full-stick rate


@dataclass
class ControlConfig:
    roll:  AxisGains = field(default_factory=lambda: AxisGains(3.0, 4.0, 6.0, 0.0, 8.0, 45.0))
    pitch: AxisGains = field(default_factory=lambda: AxisGains(3.0, 4.0, 6.0, 0.0, 20.0, 45.0))
    yaw:   AxisGains = field(default_factory=lambda: AxisGains(2.0, 3.0, 1.0, 0.0, 5.0, 60.0))
    heading_hold: bool = True
    max_tilt_deg: float = 60.0            # pilot can command roll/pitch up to this (R4-P)
    leash_deg: float = 25.0               # setpoint may not run further than this from actual
    depth_P: float = 60.0                 # N per m
    depth_I: float = 20.0                 # N per (m*s)
    depth_D: float = 40.0                 # N per (m/s)
    depth_i_max_N: float = 40.0
    feedforward_moment: bool = True       # use the hand-calc statics model (the whole point)
    feedforward_force: bool = True        # cancel modelled net weight (payload) in heave
    translation_gain: float = 0.6         # pilot stick -> normalised surge/sway/heave
    loop_hz: float = 50.0


@dataclass
class LinkConfig:
    connection: str = "tcp:blueos.local:5777"   # BlueOS MAVLink TCP port (see README No-heartbeat checklist)
    source_system: int = 255                  # must equal ArduSub SYSID_MYGCS
    attitude_hz: float = 50.0


@dataclass
class CameraConfig:
    """
    Live video from the two USB cameras, served by BlueOS Video Streams as RTSP
    (MJPG cameras -> rtsp://blueos.local:8554/<stream name>). Any source OpenCV can open
    works: an RTSP/HTTP URL, a video file, or a webcam index like "0" for desk testing.
    "" (empty) disables that camera.
    """
    front: str = "rtsp://blueos.local:8554/front"
    down: str = "rtsp://blueos.local:8554/down"
    front_rotate: int = 0              # 0 / 90 / 180 / 270 degrees clockwise
    down_rotate: int = 0               # rotate so "forward" is UP on screen
    front_mirror: bool = False
    down_mirror: bool = False
    rtsp_transport: str = "tcp"        # "tcp" (reliable) or "udp" (lower latency)
    max_width: int = 1280              # frames wider than this are downscaled on arrival
    front_vfov_deg: float = 75.0       # front camera vertical field of view (HUD horizon scale)


@dataclass
class VehicleConfig:
    layout: ThrusterLayout = field(default_factory=ThrusterLayout)
    thruster: ThrusterSpec = field(default_factory=ThrusterSpec)
    mass: VehicleMass = field(default_factory=VehicleMass)
    arm: ArmConfig = field(default_factory=ArmConfig)
    env: Environment = field(default_factory=Environment)
    tether: TetherLoad = field(default_factory=TetherLoad)
    control: ControlConfig = field(default_factory=ControlConfig)
    link: LinkConfig = field(default_factory=LinkConfig)
    cameras: CameraConfig = field(default_factory=CameraConfig)
