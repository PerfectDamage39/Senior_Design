"""
Hydrostatic / load model -> "balance thrust" (hand calc pp. 10-17, 24-25).

Hand calc p.24-25 splits the required thrust into
    T  = T_Bal  + T_dyn          M_T = M_TBal + M_Tdyn
where T_Bal / M_TBal cancel weight, buoyancy, arm, payload and tether loads ("vehicle
balance") and T_dyn / M_Tdyn create acceleration.  In the controller:
    * T_Bal, M_TBal  -> FEEDFORWARD computed from this module (arm-aware)
    * T_dyn, M_Tdyn  -> PID feedback + pilot commands
Drag (p.13) is velocity dependent and unknown until CFD, so it is left to feedback.

All moments are taken about CO (= CT).  For static balance (sum F = 0) the moment about
any point is the same, and CO is where the thrust moment of eq. 2-2 is defined, so the
report's separate "CT offset from CG" term M_OT (p.10) is handled automatically.
"""
from __future__ import annotations
import numpy as np
from .config import VehicleConfig
from .arm_model import ArmGeometry


def gravity_dir_body(roll, pitch):
    """
    Unit vector of 'down' expressed in the body FLU frame.
    roll/pitch are ArduSub (FRD, aerospace ZYX) Euler angles from the ATTITUDE message.
    This replaces the tan-based form on hand calc p.11-12; the two agree for single-axis
    tilt and differ only at second order for combined roll+pitch.
    """
    sr, cr = np.sin(roll), np.cos(roll)
    sp, cp = np.sin(pitch), np.cos(pitch)
    down_frd = np.array([-sp, sr * cp, cr * cp])
    return down_frd * np.array([1.0, -1.0, -1.0])       # FRD -> FLU


def combined_centres(cfg: VehicleConfig, arm: ArmGeometry):
    """Hand calc p.14 (CG) and p.15 (CB) boxed results."""
    mv, Vv = cfg.mass.m_veh, cfg.mass.V_veh
    rGV, rBV = np.asarray(cfg.mass.r_GV), np.asarray(cfg.mass.r_BV)
    m = mv + arm.m_arm
    V = Vv + arm.V_arm
    r_CG = (mv * rGV + arm.m_arm * arm.r_GA) / m
    r_CB = (Vv * rBV + arm.V_arm * arm.r_BA) / V
    return m, r_CG, V, r_CB


def external_wrench(cfg: VehicleConfig, arm: ArmGeometry, payload_net_N, roll, pitch,
                    extra_moment_flu=None, extra_force_flu=None):
    """
    Sum of all non-thrust, non-drag loads on the vehicle, as a FLU wrench about CO.
    payload_net_N = (payload weight - payload buoyancy), + means it sinks (hand calc F_R).
    """
    gh = gravity_dir_body(roll, pitch)
    g, rho = cfg.env.g, cfg.env.rho
    m, r_CG, V, r_CB = combined_centres(cfg, arm)
    W = m * g * gh                       # p.12
    Bf = -rho * V * g * gh               # p.11
    FP = payload_net_N * gh              # p.16  F_R at point P
    Ft = cfg.tether.down_force_N * gh    # p.17
    F = W + Bf + FP + Ft
    M = (np.cross(r_CG, W) + np.cross(r_CB, Bf) + np.cross(arm.r_P, FP)
         + np.cross(np.asarray(cfg.tether.r_t), Ft) + np.asarray(cfg.tether.body_moment_Nm))
    if extra_moment_flu is not None:
        M = M + extra_moment_flu
    if extra_force_flu is not None:
        F = F + extra_force_flu
    return np.concatenate([F, M])


def balance_wrench(*args, **kwargs):
    """Hand calc p.24-25: T_Bal and M_TBal = minus everything else."""
    return -external_wrench(*args, **kwargs)


def summary(cfg: VehicleConfig, arm: ArmGeometry, payload_net_N=0.0):
    m, r_CG, V, r_CB = combined_centres(cfg, arm)
    net_buoy = cfg.env.rho * V * cfg.env.g - m * cfg.env.g - payload_net_N
    return dict(mass=m, volume=V, r_CG=r_CG, r_CB=r_CB, net_buoyancy_N=net_buoy,
                BG=r_CB - r_CG)
