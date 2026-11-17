"""
=====================  EDIT THIS FILE WITH YOUR REAL NUMBERS  =====================
This is the only file the team should need to change.  Every value marked PLACEHOLDER
must be replaced from SolidWorks mass properties or a test-stand measurement before
the feedforward model is trusted.  Frame: x fwd, y PORT, z UP, origin = CO = CT (m, kg).

SolidWorks tip: Evaluate > Mass Properties, with the coordinate system set to CO.
  - CG of the vehicle WITHOUT the arm  -> mass.r_GV, total mass -> mass.m_veh
  - "Volume" of the sealed/foam parts  -> mass.V_veh, and its centroid -> mass.r_BV
    (centroid of displaced volume = centre of buoyancy)
"""
from rcsv.config import (VehicleConfig, ThrusterLayout, ThrusterSpec, VehicleMass,
                         ArmConfig, ArmLink, Environment, TetherLoad, ControlConfig,
                         AxisGains, LinkConfig, CameraConfig)

VEHICLE = VehicleConfig(
    layout=ThrusterLayout(
        l=0.5842, w=0.5842, h=0.381,       # thruster corner box (hand calc p.27)
        d_p=0.0,
        gamma_deg=45.0, theta_deg=45.0, phi_deg=45.0,
        # For the real CAD, list exact prop centres / thrust axes here (8 entries each):
        positions_override=None,
        directions_override=None,
        # WHICH FACE IS THE FRONT NOW (Chasing-M2 style). Thrusters keep their numbers/PWM.
        #   "+x" report front (T1-T4 at front)    "-x" report rear  (T5-T8 at front)
        #   "+y" report port  (T1,T4,T5,T8 front)  "-y" report stbd (T2,T3,T6,T7 front)
        front="+y",                         # SET: T1, T4, T5, T8 are at the front
    ),
    thruster=ThrusterSpec(
        max_fwd_N=19.6,                    # ApisQueen U01, 2 kgf
        max_rev_N=12.0,                    # PLACEHOLDER - measure reverse thrust
        pwm_neutral=1500, pwm_min=1100, pwm_max=1900,
    ),
    mass=VehicleMass(
        m_veh=9.0,                         # PLACEHOLDER kg, without arm
        V_veh=0.0096,                      # PLACEHOLDER m^3, without arm
        r_GV=(0.0, 0.0, -0.020),           # PLACEHOLDER vehicle CG
        r_BV=(0.0, 0.0, +0.030),           # PLACEHOLDER vehicle CB (keep CB ABOVE CG!)
    ),
    arm=ArmConfig(
        r_R=(0.10, 0.0, -0.19),            # PLACEHOLDER arm mount point R (d_OR)
        links=[
            ArmLink("shoulder", length=0.30, mass=0.50, volume=0.00020,
                    stowed_deg=0.0, min_deg=-30, max_deg=120,
                    servo_channel=9, pwm_at_zero_deg=1500, us_per_deg=8.0),
            ArmLink("wrist", length=0.10, mass=0.20, volume=0.00010,
                    stowed_deg=0.0, min_deg=-120, max_deg=120,
                    servo_channel=10, pwm_at_zero_deg=1500, us_per_deg=8.0),
        ],
        gripper_mass=0.30, gripper_volume=0.00010,
        gripper_servo_channel=11, gripper_open_pwm=1300, gripper_closed_pwm=1700,
        joint_speed_dps=45.0,
    ),
    env=Environment(rho=1000.0, g=9.81),
    tether=TetherLoad(r_t=(0.0, 0.0, 0.19), down_force_N=0.0, body_moment_Nm=(0, 0, 0)),
    control=ControlConfig(
        #                 angle_P rate_P rate_I rate_D i_max_Nm max_rate_dps
        roll=AxisGains(   3.0,    4.0,   6.0,   0.0,   8.0,     45.0),
        pitch=AxisGains(  3.0,    4.0,   6.0,   0.0,   20.0,    45.0),
        yaw=AxisGains(    2.0,    3.0,   1.0,   0.0,   5.0,     60.0),
        heading_hold=True,
        max_tilt_deg=60.0, leash_deg=25.0,
        depth_P=60.0, depth_I=20.0, depth_D=40.0, depth_i_max_N=40.0,
        feedforward_moment=True, feedforward_force=True,
        translation_gain=0.6, loop_hz=50.0,
    ),
    link=LinkConfig(connection="tcp:blueos.local:5777", source_system=255, attitude_hz=50.0),
    # Live cameras: BlueOS > Video Streams, one RTSP stream per camera named "front" / "down"
    # (README "Cameras"). For desk testing with the Mac's own webcam use front="0".
    cameras=CameraConfig(
        front="rtsp://blueos.local:8554/front",
        down="rtsp://blueos.local:8554/down",
        front_rotate=0, down_rotate=0,          # rotate the down image so forward = up
        front_mirror=False, down_mirror=False,
        rtsp_transport="tcp", max_width=1280, front_vfov_deg=75.0,
    ),
)
