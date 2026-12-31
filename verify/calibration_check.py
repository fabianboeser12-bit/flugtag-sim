#!/usr/bin/env python3
"""
Red Bull Flugtag Simulator — Independent Numerical Physics Verification & Calibration Script (v1.1)
Owner: physics-verifier

Implements the unified v1.1 longitudinal 3-DOF physics specification from:
  /home/antigravity/flugtag-sim/docs/02-aerodynamics-and-flight-dynamics.md
and validates all benchmarks, presets, failure modes, and numerical invariants against:
  /home/antigravity/flugtag-sim/docs/01-real-world-flugtag-data.md
  /home/antigravity/flugtag-sim/docs/03-simulator-architecture-and-ux.md

Pure Python 3 stdlib (zero external dependencies).
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

G = 9.80665
R_D = 287.058
R_V = 461.495
DEG = math.pi / 180.0
RAD = 180.0 / math.pi


def clamp(x: float, lo: float, hi: float) -> float:
    return lo if x < lo else (hi if x > hi else x)


def sigmoid(x: float) -> float:
    if x >= 40.0:
        return 1.0
    if x <= -40.0:
        return 0.0
    return 1.0 / (1.0 + math.exp(-x))


# =============================================================================
# 1. CANONICAL 8-AIRFOIL POLAR LIBRARY (02 Table 3.1 v1.1)
# =============================================================================

@dataclass(frozen=True)
class AirfoilPolar:
    id: str
    name: str
    thickness_ratio: float
    a0: float
    alpha_L0_deg: float
    alpha_s_pos_deg: float
    alpha_s_neg_deg: float
    cl_max_pos: float
    cl_max_neg: float
    cd0_ref: float
    cm0: float
    k_s: float
    kappa_D: float
    kappa_L: float
    d_alpha_Re_deg: float
    Re_crit: float
    cd_lsb: float


AIRFOILS: Dict[str, AirfoilPolar] = {
    "clark_y": AirfoilPolar(
        "clark_y", "Clark Y (11.7%)", 0.117, 6.05, -3.5, 14.5, -11.0,
        1.52, -0.95, 0.0105, -0.075, 28.0, 0.20, 0.07, 1.1, 1.0e5, 0.012
    ),
    "eppler_423": AirfoilPolar(
        "eppler_423", "Eppler 423 (12.5%)", 0.125, 6.15, -9.5, 13.5, -6.0,
        2.05, -0.65, 0.0155, -0.235, 32.0, 0.22, 0.09, 1.3, 1.4e5, 0.025
    ),
    "selig_s1223": AirfoilPolar(
        "selig_s1223", "Selig S1223 (12.1%)", 0.121, 6.20, -10.8, 14.0, -5.5,
        2.20, -0.60, 0.0185, -0.285, 35.0, 0.24, 0.10, 1.4, 1.6e5, 0.032
    ),
    "naca_4412": AirfoilPolar(
        "naca_4412", "NACA 4412 (12.0%)", 0.120, 6.08, -4.0, 15.0, -10.5,
        1.58, -0.90, 0.0110, -0.098, 24.0, 0.20, 0.07, 1.1, 1.0e5, 0.012
    ),
    "naca_0012": AirfoilPolar(
        "naca_0012", "NACA 0012 (Tail Default)", 0.120, 6.05, 0.0, 13.5, -13.5,
        1.28, -1.28, 0.0090, 0.000, 28.0, 0.20, 0.08, 1.2, 1.1e5, 0.014
    ),
    "reflex_flying_wing": AirfoilPolar(
        "reflex_flying_wing", "Reflexed Tailless (MH-60 / PW-51 class)", 0.120, 6.05, -1.8, 15.0, -11.5,
        1.60, -0.95, 0.0110, +0.028, 26.0, 0.20, 0.07, 1.1, 1.0e5, 0.012
    ),
    "rogallo_flex": AirfoilPolar(
        "rogallo_flex", "Rogallo Flex-Wing", 0.080, 4.60, -2.0, 20.0, -12.0,
        1.35, -0.70, 0.0450, +0.020, 16.0, 0.10, 0.04, 0.6, 0.5e5, 0.005
    ),
    "flat_plate": AirfoilPolar(
        "flat_plate", "Flat Plate / Novelty Slab", 0.040, 5.40, 0.0, 9.5, -9.5,
        0.85, -0.85, 0.0400, 0.000, 30.0, 0.05, 0.02, 0.3, 0.2e5, 0.000
    ),
}


# =============================================================================
# 2. UNIFIED 5-MATERIAL STRUCTURAL TABLE (02 Table 5.1 & 03 Table 1.2 v1.1)
# =============================================================================

@dataclass(frozen=True)
class MaterialSpec:
    id: str
    m_ult_base: float       # N*m unbraced base at t/c = 0.12
    rho_mat: float          # kg/m^3
    E_GPa: float            # GPa
    sigma_ult_MPa: float    # MPa
    beta_w: float           # wall thickness ratio t_w / D
    k_joint: float
    rho_A: float            # kg/m^2


MATERIALS: Dict[str, MaterialSpec] = {
    "cardboard_foam": MaterialSpec("cardboard_foam", 380.0, 120.0, 0.18, 3.5, 0.50, 0.50, 1.8),
    "pvc_coroplast": MaterialSpec("pvc_coroplast", 550.0, 1400.0, 2.8, 42.0, 0.10, 0.55, 3.4),
    "wood_bamboo_mylar": MaterialSpec("wood_bamboo_mylar", 1800.0, 480.0, 10.5, 55.0, 0.18, 0.65, 2.6),
    "aluminum_ripstop": MaterialSpec("aluminum_ripstop", 3200.0, 2700.0, 69.0, 240.0, 0.045, 0.78, 2.4),
    "carbon_mylar": MaterialSpec("carbon_mylar", 5400.0, 1550.0, 135.0, 550.0, 0.040, 0.82, 1.5),
}

BRACING_FACTORS: Dict[str, float] = {
    "none": 1.0,
    "wire": 2.5,
    "strut": 3.2,
}


# =============================================================================
# 3. CANONICAL PUSHER CREW ARCHETYPES (02 Table 2.1 v1.1)
# =============================================================================

@dataclass
class PusherCrew:
    name: str
    num_pushers: int = 4
    F0_ind: float = 700.0
    v0_ind: float = 8.6
    crew_skill_sync: float = 0.80    # crewSkillSync in [0, 1]
    fatigue_tau_s: float = 13.0      # fatigueTauS in [8, 16] s
    mu_shoe: float = 1.05
    pusher_mass_kg: float = 78.0     # pusherMassKg (default 78 kg)
    hill_curvature: float = 0.0      # hillCurvature a_H (default 0.0 linear Morin-Samozino)
    x_rel: float = -0.25             # release point before lip (m)
    d_rel: float = 0.80
    z_push_b: float = 0.0            # handleOffsetM Z (+down)
    x_push_b: float = -0.80          # handleOffsetM X (+fwd)
    lip_heave_impulse: bool = False


CREW_ARCHETYPES: Dict[str, PusherCrew] = {
    "office_amateurs": PusherCrew("Casual / Office", 4, 450.0, 6.5, 0.35, 8.0, 0.85, 78.0, 0.0),
    "club_runners": PusherCrew("Recreational Fit", 4, 580.0, 7.6, 0.60, 10.5, 0.95, 78.0, 0.0),
    "varsity_athletes": PusherCrew("Varsity Athletes", 4, 700.0, 8.6, 0.80, 13.0, 1.05, 78.0, 0.0),
    "olympic_sprinters": PusherCrew("Olympic / Bobsled", 4, 900.0, 9.8, 0.95, 16.0, 1.15, 78.0, 0.0),
}


# =============================================================================
# 4. CRAFT, ENVIRONMENT & SIMULATION CONFIGURATIONS (v1.1)
# =============================================================================

@dataclass
class CraftSpec:
    name: str
    span: float = 8.53
    root_chord: float = 2.25
    tip_chord: float = 1.05
    sweep_deg: float = 20.0
    dihedral_deg: float = 2.5
    incidence_deg: float = 3.0
    washout_deg: float = -4.5
    trim_deg: float = 2.5            # UI trimDeg (+ = TE up / nose-up reflex -> delta_trim = -trim_deg)
    airfoil_id: str = "reflex_flying_wing"
    wing_x_root_c4: float = 0.80
    wing_z_root: float = -0.35
    winglet_height_m: float = 0.0    # > 0 grants +10-18% e boost (capped at 0.95 per 02 §3.3)
    is_biplane: bool = False
    biplane_gap: float = 1.35
    biplane_span2: float = 7.20
    biplane_chord2: float = 1.15
    biplane_stagger: float = 0.35
    biplane_decalage_deg: float = -1.5

    S_t: float = 0.0
    AR_t: float = 4.5
    tail_incidence_deg: float = -2.0
    tail_x_ac: float = -3.4
    tail_z_ac: float = -0.3
    eta_t: float = 0.90
    tail_airfoil_id: str = "naca_0012"
    elevator_max_deg: float = 25.0
    control_cf_c: float = 0.30
    elevon_max_deg: float = 22.0

    m_airframe: float = 30.0
    m_pilot: float = 68.0
    m_wing_half: float = 13.0
    x_cg_S: float = 0.16
    z_cg_S: float = 0.15
    Iyy: float = 75.0
    pilot_weight_shift_max: float = 0.22
    control_mode: str = "elevon"     # "elevator" | "elevon" | "weight_shift" | "none"

    fuselage_Sx: float = 0.10
    fuselage_CDx: float = 0.25
    fuselage_Sz: float = 0.35
    fuselage_CDz: float = 0.90
    fuselage_vol: float = 0.12
    fuselage_L_over_D: float = 4.5
    fuselage_width: float = 0.55
    pilot_Sx: float = 0.22
    pilot_CDx: float = 0.85
    pilot_Sz: float = 0.50
    pilot_CDz: float = 1.15
    fixed_gear_CDA: float = 0.0

    material_id: str = "aluminum_ripstop"
    bracing_type: str = "none"       # "none" | "wire" | "strut"
    spar_reinforcement: float = 1.0

    gear_mode: str = "detachable_dolly"  # "wheeled_cart" | "skids" | "detachable_dolly" | "hand_carried"
    m_cart: float = 12.0
    wheelbase: float = 1.50
    front_axle_x_from_cg: float = 0.75
    gear_height: float = 1.25
    wheel_radius: float = 0.20
    mu_roll: float = 0.012
    x_cart_stop: float = 0.65
    cart_snag_factor: float = 0.0
    hull_bottom_z_b: float = 0.50
    hull_nose_x_b: float = 1.10
    hull_tail_x_b: float = -1.50


@dataclass
class Environment:
    H_ramp: float = 8.50
    L_ramp: float = 30.0
    L_run: float = 22.0
    slope_deg: float = 0.0           # UI slopeDeg (+ uphill -> gamma_ramp = -slope_deg)
    wind_speed_ms: float = 0.0       # V_w at z_ref = 10 m
    wind_dir_deg: float = 0.0        # 0=headwind, 180=tailwind (W_head = V_w * cos(psi_w))
    pier_updraft_ms: float = 0.0     # pierUpdraftMs (+ up)
    updraft_decay_x: float = 80.0
    wind_shear: bool = True
    z0: float = 0.001
    T_C: float = 20.0
    RH: float = 0.60
    P_Pa: float = 101325.0


@dataclass
class SimOptions:
    dt: float = 1.0 / 240.0
    t_max: float = 25.0
    pilot_mode: str = "water_flare"  # "hands_off" | "hold_target_aoa" | "optimal_glide" | "water_flare"
    target_aoa_deg: float = 8.0
    disable_aero: bool = False
    disable_ground_effect: bool = False
    n_wing_strips_half: int = 6
    initial_free_air: bool = False
    init_state: Optional[Tuple[float, float, float, float, float, float]] = None


@dataclass
class FlightResult:
    official_distance_m: float
    cg_splash_x_m: float
    air_time_s: float
    lip_time_s: float
    lip_speed_ms: float
    lip_airspeed_ms: float
    lip_pitch_deg: float
    lip_pitch_rate_dps: float
    max_alt_m: float
    mean_LD: float
    max_LD: float
    min_pitch_deg: float
    max_pitch_deg: float
    max_aoa_deg: float
    peak_root_moment_Nm: float
    m_ult_Nm: float
    peak_load_ratio: float
    spar_broken: bool
    spar_break_time_s: Optional[float]
    static_margin_mac: float
    v_stall_est_ms: float
    has_nan: bool
    steps: int
    energy_rel_err: float


# =============================================================================
# 5. ATMOSPHERE & FULL-ENVELOPE LOW-RE AERODYNAMICS (02 §§3, 4, 6 v1.1)
# =============================================================================

def air_density(env: Environment) -> float:
    T = env.T_C + 273.15
    P_sat = 610.78 * math.exp(17.27 * env.T_C / (env.T_C + 237.3))
    P_v = env.RH * P_sat
    P_d = env.P_Pa - P_v
    return P_d / (R_D * T) + P_v / (R_V * T)


def dynamic_viscosity(T_C: float) -> float:
    T = T_C + 273.15
    return 1.716e-5 * ((T / 273.15) ** 1.5) * (273.15 + 110.4) / (T + 110.4)


def wind_at_pos(X_W: float, Z_W: float, env: Environment) -> Tuple[float, float]:
    h = max(-Z_W, 0.20)
    shear = (math.log(h / env.z0) / math.log(10.0 / env.z0)) if env.wind_shear else 1.0
    W_head = env.wind_speed_ms * math.cos(env.wind_dir_deg * DEG)
    w_x = -W_head * shear
    if env.pier_updraft_ms != 0.0 and X_W > -2.0:
        w_z = -env.pier_updraft_ms * math.exp(-max(0.0, X_W) / max(env.updraft_decay_x, 1.0))
    else:
        w_z = 0.0
    return w_x, w_z


def phi_ge(h_over_b: float) -> float:
    hb = max(h_over_b, 0.05)
    t = 33.0 * (hb ** 1.5)
    return t / (1.0 + t)


def oswald_efficiency(
    AR_base: float, lam: float, sweep_rad: float, cd0_ref: float, winglet_h: float = 0.0, span: float = 8.5
) -> float:
    f_lam = 0.0524 * (lam ** 4) - 0.1500 * (lam ** 3) + 0.1659 * (lam ** 2) - 0.0706 * lam + 0.0119
    e_theo = 1.0 / (1.0 + f_lam * AR_base)
    denom = 1.0 / (0.94 * e_theo * max(math.cos(sweep_rad), 0.3)) + 0.38 * math.pi * AR_base * cd0_ref
    e = clamp(1.0 / denom, 0.50, 0.92)
    if winglet_h > 0.0:
        # 02 §3.3 winglet span-efficiency boost (+10-18%, capped at e = 0.95)
        boost = min(0.18, 1.60 * (winglet_h / max(span, 1.0)))
        e = min(0.95, e * (1.0 + boost))
    return e


def helmbold_a3d(a0: float, sweep_rad: float, AR_eff: float) -> float:
    a0c = a0 * math.cos(sweep_rad)
    ratio = a0c / (math.pi * max(AR_eff, 0.2))
    return a0c / (math.sqrt(1.0 + ratio * ratio) + ratio)


def evaluate_section_polar(
    af: AirfoilPolar,
    alpha: float,
    Re: float,
    AR_base: float,
    AR_eff: float,
    e_oswald: float,
    sweep_rad: float,
    w_tip: float = 1.0,
    delta_ctrl: float = 0.0,
    cf_c: float = 0.30,
) -> Tuple[float, float, float, float, float]:
    """Full [-180°, +180°] v1.1 polar evaluation per 02 §§3.2-3.4 (3D stall delay + monotonic Viterna)."""
    Re_c = clamp(Re, 1.0e3, 5.0e6)
    r_Re = clamp(Re_c / 5.0e5, 0.10, 5.0)
    ln_r = math.log(r_Re)

    cd0 = af.cd0_ref * (r_Re ** (-af.kappa_D)) + af.cd_lsb / (
        1.0 + math.exp(clamp(math.log10(Re_c / af.Re_crit) / 0.12, -40.0, 40.0))
    )

    alpha_s_2d_pos = clamp(af.alpha_s_pos_deg + af.d_alpha_Re_deg * ln_r, 5.0, 26.0) * DEG
    alpha_s_2d_neg = clamp(af.alpha_s_neg_deg - 0.7 * af.d_alpha_Re_deg * ln_r, -22.0, -4.0) * DEG
    cl_max_2d_pos = clamp(af.cl_max_pos * (1.0 + af.kappa_L * ln_r), 0.55, 2.40)
    cl_max_2d_neg = clamp(af.cl_max_neg * (1.0 + 0.7 * af.kappa_L * ln_r), -1.80, -0.40)

    if abs(delta_ctrl) > 1e-9:
        theta_f = math.acos(clamp(2.0 * cf_c - 1.0, -1.0, 1.0))
        tau_f = 0.85 * (1.0 - (theta_f - math.sin(theta_f)) / math.pi)
        d_alpha_L0 = -tau_f * delta_ctrl
        d_cm0_ctrl = -0.35 * tau_f * delta_ctrl
        d_cd_ctrl = 0.05 * cf_c * (delta_ctrl ** 2)
    else:
        d_alpha_L0 = 0.0
        d_cm0_ctrl = 0.0
        d_cd_ctrl = 0.0

    alpha_L0_eff = af.alpha_L0_deg * DEG + d_alpha_L0
    a3d = helmbold_a3d(af.a0, sweep_rad, AR_eff) * w_tip

    # 3D finite-wing peak lift & induced-AoA stall-angle shift (02 §3.3.5 v1.1)
    sqrt_cos_sw = math.sqrt(max(math.cos(sweep_rad), 0.3))
    cl_max_3d_pos = 0.92 * cl_max_2d_pos * sqrt_cos_sw
    cl_max_3d_neg = 0.92 * cl_max_2d_neg * sqrt_cos_sw
    inv_pi_AR_e = 1.0 / (math.pi * max(AR_eff, 0.5) * max(e_oswald, 0.4))
    alpha_s_3d_pos = alpha_s_2d_pos + cl_max_3d_pos * inv_pi_AR_e
    alpha_s_3d_neg = alpha_s_2d_neg + cl_max_3d_neg * inv_pi_AR_e

    w_att = sigmoid(af.k_s * (alpha_s_3d_pos - alpha)) * sigmoid(af.k_s * (alpha - alpha_s_3d_neg))

    cl_att = clamp(a3d * (alpha - alpha_L0_eff), cl_max_3d_neg, cl_max_3d_pos)
    cl_opt = 0.25 * af.cl_max_pos if abs(af.alpha_L0_deg) > 1e-3 else 0.0
    cd_att = cd0 + 0.008 * ((cl_att - cl_opt) ** 2) + (cl_att ** 2) / (math.pi * max(AR_eff, 0.2) * e_oswald) + d_cd_ctrl

    # Singularity-free Viterna deep stall anchored to 3D attached lift (02 §3.4.3 v1.1)
    cd_90 = 1.11 + 0.018 * min(AR_base, 45.0)
    eps_v = 0.15
    if alpha >= 0.0:
        a_s_signed = alpha_s_3d_pos
        cl_lim = cl_max_3d_pos
    else:
        a_s_signed = alpha_s_3d_neg
        cl_lim = abs(cl_max_3d_neg)
    a_s = abs(a_s_signed)

    cl_att_at_s = clamp(a3d * (a_s_signed - alpha_L0_eff), cl_max_3d_neg, cl_max_3d_pos)
    cd_att_at_s = cd0 + 0.008 * ((cl_att_at_s - cl_opt) ** 2) + (cl_att_at_s ** 2) / (math.pi * max(AR_eff, 0.2) * e_oswald) + d_cd_ctrl
    cl_s = 0.88 * min(cl_lim, abs(cl_att_at_s))

    A1 = 0.5 * cd_90
    sa_s = max(math.sin(a_s), 1e-4)
    ca_s = max(math.cos(a_s), 1e-4)
    A2_reg = max(0.0, (cl_s - A1 * math.sin(2.0 * a_s)) * (sa_s * sa_s + eps_v * eps_v) / (ca_s * ca_s * sa_s))

    B1 = cd_90 - cd0 - 0.02
    B2_num = cd_att_at_s - cd0 - 0.02 * (1.0 - ca_s) - B1 * (sa_s * sa_s)
    B2_reg = clamp(B2_num / max(sa_s * sa_s * ca_s, 1e-5), -0.5, 1.0)

    sa = math.sin(alpha)
    ca = math.cos(alpha)
    cl_deep = A1 * math.sin(2.0 * alpha) + A2_reg * (ca * abs(ca) * sa) / (sa * sa + eps_v * eps_v)
    cd_deep = cd0 + 0.04 * 0.5 * (1.0 - ca) + B1 * (sa * sa) + B2_reg * (sa * sa) * abs(ca)

    cl = w_att * cl_att + (1.0 - w_att) * cl_deep
    cd = w_att * cd_att + (1.0 - w_att) * cd_deep

    x_cp = 0.25 + 0.25 * (1.0 - w_att) * (1.0 - ca)
    cn = cl * ca + cd * sa
    cm_c4 = w_att * (af.cm0 + d_cm0_ctrl) - (x_cp - 0.25) * cn

    return cl, cd, cm_c4, w_att, alpha_s_3d_pos


# =============================================================================
# 6. DERIVED CRAFT METRICS, STRIP BUILDER & UNIFIED SPAR CAPACITY (v1.1)
# =============================================================================

@dataclass
class AeroStrip:
    name: str
    is_wing: bool
    is_tail: bool
    is_elevon: bool
    x_S: float
    y_abs: float
    z_S: float
    area_half: float
    chord: float
    incidence: float
    dihedral: float
    sweep: float
    AR_base: float
    span_ref: float
    e_oswald: float
    w_tip: float
    eta_q: float
    airfoil: AirfoilPolar
    mass_half: float


def compute_spar_properties(craft: CraftSpec) -> Tuple[float, float, float]:
    """Unified v1.1 M_ult & clamped tubular EI per 02 §5.3 & 03 Table 1.2."""
    mat = MATERIALS[craft.material_id]
    af = AIRFOILS[craft.airfoil_id]
    k_brace = BRACING_FACTORS[craft.bracing_type]
    m_ult = mat.m_ult_base * k_brace * craft.spar_reinforcement * (af.thickness_ratio / 0.12)

    D_spar = clamp(0.45 * af.thickness_ratio * craft.root_chord, 0.038, 0.075)
    d_in = D_spar * (1.0 - 2.0 * mat.beta_w)
    I_spar = (math.pi / 64.0) * (D_spar ** 4 - d_in ** 4)
    EI_eff = (mat.E_GPa * 1e9) * I_spar * craft.spar_reinforcement * k_brace
    return m_ult, EI_eff, I_spar


def build_strips_and_metrics(craft: CraftSpec, n_half: int = 6) -> Tuple[List[AeroStrip], Dict[str, float]]:
    af_w = AIRFOILS[craft.airfoil_id]
    lam = craft.tip_chord / craft.root_chord
    sweep_rad = craft.sweep_deg * DEG
    dihed_rad = craft.dihedral_deg * DEG
    S_w1 = 0.5 * (craft.root_chord + craft.tip_chord) * craft.span
    mac = (2.0 / 3.0) * craft.root_chord * (1.0 + lam + lam * lam) / (1.0 + lam)

    if craft.is_biplane:
        b1 = max(craft.span, craft.biplane_span2)
        b2 = min(craft.span, craft.biplane_span2)
        mu_bi = b2 / b1
        b_avg = 0.5 * (b1 + b2)
        S_w2 = craft.biplane_span2 * craft.biplane_chord2
        S_tot = S_w1 + S_w2
        G_b = craft.biplane_gap / b_avg
        sigma_bi = (1.0 - 0.66 * G_b) / (1.05 + 3.70 * G_b)
        kappa_bi = (1.0 - sigma_bi * sigma_bi) / (mu_bi * mu_bi - 2.0 * sigma_bi * mu_bi + 1.0)
        AR_base = (b1 * b1) / (S_tot * kappa_bi)
    else:
        S_w2 = 0.0
        S_tot = S_w1
        AR_base = (craft.span * craft.span) / S_w1

    e_w = oswald_efficiency(AR_base, lam, sweep_rad, af_w.cd0_ref, craft.winglet_height_m, craft.span)
    semi = 0.5 * craft.span
    dy = semi / n_half

    raw_strips = []
    sum_Sf = 0.0
    for i in range(n_half):
        eta = (i + 0.5) / n_half
        y_i = eta * semi
        c_i = craft.root_chord * (1.0 - eta * (1.0 - lam))
        S_i = c_i * dy
        f_tip = (1.0 - eta ** 4) ** 0.35
        sum_Sf += S_i * f_tip
        raw_strips.append((i, eta, y_i, c_i, S_i, f_tip))

    avg_f = sum_Sf / (0.5 * S_w1)
    strips: List[AeroStrip] = []

    x_ac_num = 0.0
    inc_num = 0.0
    for i, eta, y_i, c_i, S_i, f_tip in raw_strips:
        w_tip = f_tip / avg_f
        x_i = craft.wing_x_root_c4 - y_i * math.tan(sweep_rad)
        z_i = craft.wing_z_root - y_i * math.tan(dihed_rad)
        inc_i = (craft.incidence_deg + eta * craft.washout_deg) * DEG
        is_elevon = (craft.control_mode == "elevon") and (eta >= 0.55)
        m_i = craft.m_wing_half * (S_i / (0.5 * S_w1))
        strips.append(AeroStrip(
            name=f"w1_{i}", is_wing=True, is_tail=False, is_elevon=is_elevon,
            x_S=x_i, y_abs=y_i, z_S=z_i, area_half=S_i, chord=c_i,
            incidence=inc_i, dihedral=dihed_rad, sweep=sweep_rad,
            AR_base=AR_base, span_ref=craft.span, e_oswald=e_w,
            w_tip=w_tip, eta_q=1.0, airfoil=af_w, mass_half=m_i
        ))
        x_ac_num += S_i * w_tip * x_i
        inc_num += S_i * inc_i

    x_ac_w1 = x_ac_num / (0.5 * S_w1)
    mean_inc = inc_num / (0.5 * S_w1)

    if craft.is_biplane:
        semi2 = 0.5 * craft.biplane_span2
        dy2 = semi2 / 4
        sum_Sf2 = 0.0
        raw2 = []
        for i in range(4):
            eta = (i + 0.5) / 4
            y_i = eta * semi2
            S_i = craft.biplane_chord2 * dy2
            f_tip = (1.0 - eta ** 4) ** 0.35
            sum_Sf2 += S_i * f_tip
            raw2.append((i, eta, y_i, S_i, f_tip))
        avg_f2 = sum_Sf2 / (0.5 * S_w2)
        for i, eta, y_i, S_i, f_tip in raw2:
            x_i = craft.wing_x_root_c4 + craft.biplane_stagger - y_i * math.tan(sweep_rad)
            z_i = craft.wing_z_root - craft.biplane_gap - y_i * math.tan(dihed_rad)
            inc_i = (craft.incidence_deg + craft.biplane_decalage_deg + eta * craft.washout_deg) * DEG
            m_i = 0.45 * craft.m_wing_half * (S_i / (0.5 * S_w2))
            strips.append(AeroStrip(
                name=f"w2_{i}", is_wing=True, is_tail=False, is_elevon=False,
                x_S=x_i, y_abs=y_i, z_S=z_i, area_half=S_i, chord=craft.biplane_chord2,
                incidence=inc_i, dihedral=dihed_rad, sweep=sweep_rad,
                AR_base=AR_base, span_ref=craft.span, e_oswald=e_w,
                w_tip=f_tip / avg_f2, eta_q=0.95, airfoil=af_w, mass_half=m_i
            ))
        x_ac_w = (x_ac_w1 * S_w1 + (craft.wing_x_root_c4 + craft.biplane_stagger) * S_w2) / S_tot
    else:
        x_ac_w = x_ac_w1

    a3d_w = helmbold_a3d(af_w.a0, sweep_rad, AR_base)
    if craft.S_t > 1e-4:
        af_t = AIRFOILS[craft.tail_airfoil_id]
        b_t = math.sqrt(craft.S_t * craft.AR_t)
        c_t = craft.S_t / b_t
        e_t = oswald_efficiency(craft.AR_t, 1.0, 0.0, af_t.cd0_ref)
        a3d_t = helmbold_a3d(af_t.a0, 0.0, craft.AR_t)
        strips.append(AeroStrip(
            name="htail", is_wing=False, is_tail=True, is_elevon=False,
            x_S=craft.tail_x_ac, y_abs=0.25 * b_t, z_S=craft.tail_z_ac,
            area_half=0.5 * craft.S_t, chord=c_t,
            incidence=craft.tail_incidence_deg * DEG, dihedral=0.0, sweep=0.0,
            AR_base=craft.AR_t, span_ref=b_t, e_oswald=e_t,
            w_tip=1.0, eta_q=craft.eta_t, airfoil=af_t, mass_half=0.0
        ))
        h_t = craft.wing_z_root - craft.tail_z_ac
        deps_da = min(0.60, (2.0 * a3d_w / (math.pi * AR_base)) / math.sqrt(1.0 + (h_t / (0.35 * craft.span)) ** 2))
        K_tail = craft.eta_t * (a3d_t / a3d_w) * (1.0 - deps_da) * (craft.S_t / S_tot)
        x_np = (x_ac_w + K_tail * craft.tail_x_ac) / (1.0 + K_tail)
    else:
        deps_da = 0.0
        x_np = x_ac_w

    sm = (craft.x_cg_S - x_np) / mac
    m_airborne = craft.m_airframe + craft.m_pilot
    cl_max_eff = 0.92 * af_w.cl_max_pos * math.sqrt(max(math.cos(sweep_rad), 0.3))
    v_stall = math.sqrt(2.0 * m_airborne * G / (1.20 * S_tot * max(cl_max_eff, 0.3)))

    metrics = {
        "S_tot": S_tot,
        "mac": mac,
        "AR_base": AR_base,
        "e_w": e_w,
        "a3d_w": a3d_w,
        "x_ac_w": x_ac_w,
        "x_np": x_np,
        "sm": sm,
        "mean_inc": mean_inc,
        "deps_da": deps_da,
        "m_airborne": m_airborne,
        "v_stall": v_stall,
        "cl_max_eff": cl_max_eff,
    }
    return strips, metrics


# =============================================================================
# 7. FULL 3-DOF LONGITUDINAL RK4 SIMULATOR (02 v1.1)
# =============================================================================

def simulate_3dof(
    craft: CraftSpec,
    crew: PusherCrew,
    env: Environment,
    opts: SimOptions,
) -> FlightResult:
    strips, metrics = build_strips_and_metrics(craft, opts.n_wing_strips_half)
    rho = air_density(env)
    mu_air = dynamic_viscosity(env.T_C)
    m_ult, EI_eff, _ = compute_spar_properties(craft)

    # Canonical sign contract: UI slopeDeg (+ uphill) -> gamma_ramp = -slopeDeg (+ downhill)
    gamma_ramp = -env.slope_deg * DEG
    n_deck_X = math.sin(gamma_ramp)
    n_deck_Z = -math.cos(gamma_ramp)
    t_deck_X = math.cos(gamma_ramp)
    t_deck_Z = math.sin(gamma_ramp)

    def z_deck(X: float) -> float:
        return -env.H_ramp + X * math.tan(gamma_ramp)

    m_airborne = craft.m_airframe + craft.m_pilot
    cart_attached = (craft.gear_mode == "detachable_dolly")
    has_wheels = craft.gear_mode in ("wheeled_cart", "detachable_dolly")
    has_skids = (craft.gear_mode == "skids")
    is_hand = (craft.gear_mode == "hand_carried")

    def current_mass() -> float:
        return m_airborne + (craft.m_cart if cart_attached else 0.0)

    Iyy = craft.Iyy if craft.Iyy > 1.0 else max(15.0, 0.22 * m_airborne * (craft.span * 0.35) ** 2 + 25.0)
    I_hinge = max(1.0, (craft.m_wing_half / 12.0) * ((0.5 * craft.span) ** 2))
    c_hinge = 4.0 * math.sqrt(I_hinge * 100.0)

    x_front_b = craft.front_axle_x_from_cg
    x_rear_b = x_front_b - craft.wheelbase
    z_wheel_hub_b = craft.gear_height - craft.wheel_radius

    if opts.initial_free_air and opts.init_state is not None:
        state = list(opts.init_state)
        cart_attached = False
        has_wheels = False
        has_skids = False
        is_hand = False
    else:
        X0 = -env.L_run
        Z0 = z_deck(X0) - craft.gear_height
        theta0 = -gamma_ramp
        state = [X0, Z0, 0.0, 0.0, theta0, 0.0]

    u_pitch_act = 0.0
    int_alpha = 0.0
    tau_act = 0.22 if craft.control_mode == "weight_shift" else 0.15
    wing_broken = False
    fold_dir = 1.0
    gamma_fold = 0.0
    gamma_fold_dot = 0.0
    d_fold_time: Optional[float] = None
    last_a_prop_b = (0.0, -G)
    last_q_dot = 0.0
    last_root_M = 0.0
    last_flex_rad = 0.0

    af_w = AIRFOILS[craft.airfoil_id]
    best_ld_aoa = 6.0 * DEG
    best_ld_val = -1.0
    alpha_s_3d_ref = af_w.alpha_s_pos_deg * DEG
    for deg_i in range(-4, 24):
        a_try = deg_i * DEG
        cl_t, cd_t, _, _, a_s_eff = evaluate_section_polar(
            af_w, a_try, 6.0e5, metrics["AR_base"], metrics["AR_base"],
            metrics["e_w"], craft.sweep_deg * DEG, 1.0, 0.0, craft.control_cf_c
        )
        alpha_s_3d_ref = a_s_eff
        cd_par = (craft.fuselage_CDx * craft.fuselage_Sx + craft.pilot_CDx * craft.pilot_Sx + craft.fixed_gear_CDA) / metrics["S_tot"]
        ld_try = cl_t / max(cd_t + cd_par, 1e-4)
        if ld_try > best_ld_val:
            best_ld_val = ld_try
            best_ld_aoa = a_try

    Np = crew.num_pushers
    eta_min = 0.72
    k_crowd = 0.04
    eta_coord = (1.0 + (Np - 1.0) * (eta_min + (1.0 - eta_min) * crew.crew_skill_sync) * math.exp(-k_crowd * (Np - 1.0))) / max(Np, 1)

    # UI trimDeg (+ = TE up / nose-up reflex) -> aero delta_trim (+ = TE down) = -trim_deg
    delta_trim_rad = -craft.trim_deg * DEG

    def eval_forces_and_derivs(
        st: List[float], t: float, u_act: float, g_fold: float, a_prop_prev: Tuple[float, float], q_dot_prev: float
    ) -> Tuple[List[float], Dict[str, float]]:
        X_W, Z_W, V_X, V_Z, theta, q = st
        m_tot = current_mass()
        ct = math.cos(theta)
        st_s = math.sin(theta)

        u_b = V_X * ct - V_Z * st_s
        w_b = V_X * st_s + V_Z * ct

        wx_cg, wz_cg = wind_at_pos(X_W, Z_W, env)
        wx_b = wx_cg * ct - wz_cg * st_s
        wz_b = wx_cg * st_s + wz_cg * ct
        ua_cg = u_b - wx_b
        wa_cg = w_b - wz_b
        Va_cg = math.hypot(ua_cg, wa_cg)
        alpha_cg = math.atan2(wa_cg, ua_cg)

        if craft.control_mode == "weight_shift":
            dx_p = -u_act * craft.pilot_weight_shift_max
            dx_cg_shift = (craft.m_pilot / m_tot) * dx_p
        else:
            dx_cg_shift = 0.0

        if craft.control_mode == "elevator":
            delta_e = delta_trim_rad - u_act * craft.elevator_max_deg * DEG
            delta_elevon = 0.0
        elif craft.control_mode == "elevon":
            delta_e = 0.0
            delta_elevon = delta_trim_rad - u_act * craft.elevon_max_deg * DEG
        else:
            delta_e = delta_trim_rad if craft.S_t > 0 else 0.0
            delta_elevon = 0.0

        Fx_aero_b = 0.0
        Fz_aero_b = 0.0
        My_aero_b = 0.0
        L_total_W = 0.0
        D_total_W = 0.0
        M_root_sum = 0.0
        y_root = 0.5 * craft.fuselage_width

        w_alpha_sum = 0.0
        w_va_sum = 0.0
        w_watt_sum = 0.0
        w_phi_sum = 0.0
        w_area_sum = 0.0

        if not opts.disable_aero:
            for pass_tail in (False, True):
                for s in strips:
                    if s.is_tail != pass_tail:
                        continue
                    rx = (s.x_S - (craft.x_cg_S + dx_cg_shift))
                    rz = (s.z_S - craft.z_cg_S)

                    Xi = X_W + rx * ct + rz * st_s
                    Zi = Z_W - rx * st_s + rz * ct

                    wxi, wzi = wind_at_pos(Xi, Zi, env)
                    wxi_b = wxi * ct - wzi * st_s
                    wzi_b = wxi * st_s + wzi * ct

                    v_dw_z = 0.0
                    if s.is_tail and w_area_sum > 0.0:
                        bar_alpha_w = w_alpha_sum / w_area_sum
                        bar_va_w = w_va_sum / w_area_sum
                        bar_watt_w = w_watt_sum / w_area_sum
                        bar_phi_w = w_phi_sum / w_area_sum
                        h_t = craft.wing_z_root - craft.tail_z_ac
                        deps0 = min(
                            0.60,
                            (2.0 * metrics["a3d_w"] / (math.pi * metrics["AR_base"]))
                            / math.sqrt(1.0 + (h_t / (0.35 * craft.span)) ** 2)
                            * bar_phi_w,
                        )
                        eps_d = bar_watt_w * deps0 * (bar_alpha_w - af_w.alpha_L0_deg * DEG)
                        v_dw_z = -bar_va_w * math.sin(clamp(eps_d, -0.5, 0.5))

                    vloc_x = u_b + q * rz - wxi_b
                    vloc_z = w_b - q * rx - wzi_b + v_dw_z

                    gamma_eff = s.dihedral
                    if s.is_wing:
                        gamma_eff += last_flex_rad + (fold_dir * g_fold if wing_broken else 0.0)
                    cg_eff = math.cos(gamma_eff)

                    ci = math.cos(s.incidence)
                    si = math.sin(s.incidence)
                    u_loc = vloc_x * ci - vloc_z * si
                    w_loc = (vloc_x * si + vloc_z * ci) * cg_eff
                    V_perp = math.hypot(u_loc, w_loc)
                    alpha_i = math.atan2(w_loc, u_loc)
                    Re_i = clamp(rho * V_perp * s.chord / mu_air, 1.0e3, 5.0e6)

                    if opts.disable_ground_effect:
                        phi_i = 1.0
                    else:
                        h_water = max(-Zi, 0.05 * s.span_ref)
                        h_deck = max(z_deck(min(Xi, 0.0)) - Zi, 0.05 * s.span_ref)
                        w_deck = sigmoid(-Xi / (0.15 * s.span_ref))
                        phi_i = w_deck * phi_ge(h_deck / s.span_ref) + (1.0 - w_deck) * phi_ge(h_water / s.span_ref)

                    AR_eff = s.AR_base / phi_i
                    delta_i = delta_e if s.is_tail else (delta_elevon if s.is_elevon else 0.0)
                    cl_i, cd_i, cm_i, watt_i, _ = evaluate_section_polar(
                        s.airfoil, alpha_i, Re_i, s.AR_base, AR_eff, s.e_oswald,
                        s.sweep, s.w_tip, delta_i, craft.control_cf_c
                    )
                    if s.is_wing and wing_broken:
                        cd_i += 0.25 * math.sin(g_fold)

                    q_perp = 0.5 * rho * (V_perp * V_perp) * s.eta_q
                    ca_i = u_loc / max(V_perp, 1e-6)
                    sa_i = w_loc / max(V_perp, 1e-6)

                    Fx_strip = q_perp * s.area_half * (cl_i * sa_i - cd_i * ca_i)
                    Fz_strip = q_perp * s.area_half * (-cl_i * ca_i - cd_i * sa_i)
                    My_ac_strip = q_perp * s.area_half * s.chord * cm_i

                    Fx_1 = Fx_strip * ci + Fz_strip * si * cg_eff
                    Fz_1 = -Fx_strip * si + Fz_strip * ci * cg_eff
                    My_1 = My_ac_strip * cg_eff + (rz * Fx_1 - rx * Fz_1)

                    Fx_aero_b += 2.0 * Fx_1
                    Fz_aero_b += 2.0 * Fz_1
                    My_aero_b += 2.0 * My_1

                    if s.is_wing and s.name.startswith("w1_"):
                        a_px = a_prop_prev[0] + q_dot_prev * rz - (q * q) * rx
                        a_pz = a_prop_prev[1] - q_dot_prev * rx - (q * q) * rz
                        F_net_up = (-Fz_strip) + s.mass_half * (a_px * si + a_pz * ci * cg_eff)
                        M_root_sum += F_net_up * max(0.0, s.y_abs - y_root)

                        w_alpha_sum += alpha_i * s.area_half
                        w_va_sum += V_perp * s.area_half
                        w_watt_sum += watt_i * s.area_half
                        w_phi_sum += phi_i * s.area_half
                        w_area_sum += s.area_half

            cda_x = craft.fuselage_CDx * craft.fuselage_Sx + craft.pilot_CDx * craft.pilot_Sx + craft.fixed_gear_CDA
            cda_z = craft.fuselage_CDz * craft.fuselage_Sz + craft.pilot_CDz * craft.pilot_Sz
            Fx_aero_b += -0.5 * rho * cda_x * abs(ua_cg) * ua_cg
            Fz_aero_b += -0.5 * rho * cda_z * abs(wa_cg) * wa_cg

            k_munk = clamp(0.75 * (1.0 - 1.0 / max(craft.fuselage_L_over_D, 1.0)), 0.0, 0.70)
            My_aero_b += 0.5 * rho * (ua_cg * ua_cg + wa_cg * wa_cg) * craft.fuselage_vol * k_munk * math.sin(2.0 * alpha_cg)

            if Va_cg > 0.5:
                ca_cg = ua_cg / Va_cg
                sa_cg = wa_cg / Va_cg
                L_total_W = Fx_aero_b * sa_cg - Fz_aero_b * ca_cg
                D_total_W = -Fx_aero_b * ca_cg - Fz_aero_b * sa_cg

        F_aero_X = Fx_aero_b * ct + Fz_aero_b * st_s
        F_aero_Z = -Fx_aero_b * st_s + Fz_aero_b * ct

        # 2. Ramp Contact, Friction & Exact C^1 Sloped-Deck Lip Rollover (02 §2.3 v1.1)
        F_ramp_X = 0.0
        F_ramp_Z = 0.0
        M_ramp_y = 0.0
        front_on_ramp = False
        rear_on_ramp = False
        min_gear_clearance = 99.0

        if has_wheels or has_skids:
            K_ax = 2
            k_c = m_tot * G / (0.015 * K_ax)
            c_c = 2.0 * 0.80 * math.sqrt(k_c * (m_tot / K_ax))
            delta_ref = 0.005
            R_w = craft.wheel_radius if has_wheels else 0.05
            X_trans = R_w * math.sin(gamma_ramp)  # 02 §2.3.1 v1.1 exact sloped-deck transition

            for idx, (rx_k, rz_k) in enumerate([(x_front_b, z_wheel_hub_b), (x_rear_b, z_wheel_hub_b)]):
                Xk = X_W + rx_k * ct + rz_k * st_s
                Zk = Z_W - rx_k * st_s + rz_k * ct
                vk_x_b = q * rz_k
                vk_z_b = -q * rx_k
                Vk_X = V_X + vk_x_b * ct + vk_z_b * st_s
                Vk_Z = V_Z - vk_x_b * st_s + vk_z_b * ct

                delta_k = 0.0
                nx_k, nz_k = n_deck_X, n_deck_Z
                if -env.L_ramp - R_w <= Xk <= X_trans:
                    zd = z_deck(Xk)
                    clearance = (zd - Zk) * math.cos(gamma_ramp) - R_w
                    min_gear_clearance = min(min_gear_clearance, clearance)
                    delta_k = -clearance
                elif X_trans < Xk < R_w:
                    dX = Xk
                    dZ = Zk + env.H_ramp
                    d_lip = math.hypot(dX, dZ)
                    if d_lip < R_w and dZ < 0.0:
                        delta_k = R_w - d_lip
                        inv_d = 1.0 / max(d_lip, 1e-6)
                        nx_k = dX * inv_d
                        nz_k = dZ * inv_d
                        min_gear_clearance = min(min_gear_clearance, -delta_k)

                if delta_k > 0.0:
                    if idx == 0:
                        front_on_ramp = True
                    else:
                        rear_on_ramp = True
                    delta_dot = -(Vk_X * nx_k + Vk_Z * nz_k)
                    N_k = max(0.0, k_c * delta_k + c_c * delta_dot * min(1.0, delta_k / delta_ref))
                    vn = Vk_X * nx_k + Vk_Z * nz_k
                    vt_X = Vk_X - vn * nx_k
                    vt_Z = Vk_Z - vn * nz_k
                    vt_mag = math.hypot(vt_X, vt_Z)
                    f_mag = craft.mu_roll * N_k * math.tanh(vt_mag / 0.05)
                    fx_f = -f_mag * (vt_X / max(vt_mag, 1e-6))
                    fz_f = -f_mag * (vt_Z / max(vt_mag, 1e-6))

                    Fck_X = N_k * nx_k + fx_f
                    Fck_Z = N_k * nz_k + fz_f
                    F_ramp_X += Fck_X
                    F_ramp_Z += Fck_Z

                    Fck_x_b = Fck_X * ct - Fck_Z * st_s
                    Fck_z_b = Fck_X * st_s + Fck_Z * ct
                    M_ramp_y += rz_k * Fck_x_b - rx_k * Fck_z_b
        elif is_hand and X_W < crew.x_rel:
            front_on_ramp = True
            rear_on_ramp = True
            min_gear_clearance = 0.0

        # 3. Coupled Two-Body Biomechanical Push Model (02 §2.2.5 v1.1 exact F_hands)
        F_push_X = 0.0
        F_push_Z = 0.0
        M_push_y = 0.0

        if not opts.initial_free_air:
            v_run = max(0.0, V_X * t_deck_X + V_Z * t_deck_Z)
            v_a_run = (V_X - wx_cg) * t_deck_X + (V_Z - wz_cg) * t_deck_Z
            X_handle = X_W + crew.x_push_b * ct + crew.z_push_b * st_s
            u_rel = clamp((crew.x_rel - X_handle) / max(crew.d_rel, 0.05), 0.0, 1.0)
            S_rel = 3.0 * u_rel * u_rel - 2.0 * (u_rel ** 3)

            gear_ok = is_hand or (min_gear_clearance <= 0.30 and (front_on_ramp or rear_on_ramp))
            if S_rel > 1e-6 and gear_ok:
                ratio_v = v_run / max(crew.v0_ind, 0.1)
                F_ind = crew.F0_ind * max(0.0, (1.0 - ratio_v) / (1.0 + crew.hill_curvature * ratio_v))
                phi_push = (1.0 - math.exp(-t / 0.25)) * (
                    0.60 + 0.40 * math.exp(-max(0.0, t - 3.0) / max(crew.fatigue_tau_s, 0.5))
                )
                F_push_raw = Np * eta_coord * phi_push * S_rel * F_ind
                F_trac_max = Np * crew.mu_shoe * crew.pusher_mass_kg * G * math.cos(gamma_ramp)
                F_push_GRF = min(F_push_raw, F_trac_max)

                m_p_act = S_rel * Np * crew.pusher_mass_kg
                F_aero_push = S_rel * 0.5 * rho * v_a_run * abs(v_a_run) * (Np * 0.48)
                F_non_push_t = (F_aero_X + F_ramp_X) * t_deck_X + (F_aero_Z + F_ramp_Z + m_tot * G) * t_deck_Z
                a_run = (F_push_GRF - F_aero_push + m_p_act * G * math.sin(gamma_ramp) + F_non_push_t) / (m_tot + m_p_act)
                F_hands = max(0.0, F_push_GRF - F_aero_push + m_p_act * (G * math.sin(gamma_ramp) - a_run))

                F_heave_X = 0.0
                F_heave_Z = 0.0
                if crew.lip_heave_impulse and (crew.x_rel - 0.60 <= X_handle <= crew.x_rel):
                    s_h = (X_handle - (crew.x_rel - 0.60)) / 0.60
                    S_heave = math.sin(math.pi * s_h)
                    F_heave_X = Np * eta_coord * S_heave * 120.0
                    F_heave_Z = -Np * eta_coord * S_heave * 160.0

                F_push_X = F_hands * t_deck_X + F_heave_X
                F_push_Z = F_hands * t_deck_Z + F_heave_Z
                F_push_xb = F_push_X * ct - F_push_Z * st_s
                F_push_zb = F_push_X * st_s + F_push_Z * ct
                M_push_y = crew.z_push_b * F_push_xb - crew.x_push_b * F_push_zb

        # 4. Assemble Equations of Motion (02 §1.5 v1.1)
        if is_hand and X_W < crew.x_rel:
            a_t = ((F_push_X + F_aero_X) * t_deck_X + (F_push_Z + F_aero_Z + m_tot * G) * t_deck_Z) / m_tot
            dVX = a_t * t_deck_X
            dVZ = a_t * t_deck_Z
            dq = -25.0 * (theta - (-gamma_ramp)) - 10.0 * q
            F_ramp_Z = -m_tot * G - F_aero_Z
        else:
            dVX = (F_aero_X + F_ramp_X + F_push_X) / m_tot
            dVZ = (F_aero_Z + F_ramp_Z + F_push_Z) / m_tot + G
            dq = (My_aero_b + M_ramp_y + M_push_y) / Iyy

        ax_prop_b = dVX * ct - (dVZ - G) * st_s
        az_prop_b = dVX * st_s + (dVZ - G) * ct

        diag = {
            "Va": Va_cg,
            "alpha": alpha_cg,
            "L": L_total_W,
            "D": D_total_W,
            "M_root": M_root_sum,
            "a_prop_b": (ax_prop_b, az_prop_b),
            "q_dot": dq,
            "F_aero_Z": F_aero_Z,
            "F_noncons_power": (F_aero_X + F_ramp_X + F_push_X) * V_X + (F_aero_Z + F_ramp_Z + F_push_Z) * V_Z + (My_aero_b + M_ramp_y + M_push_y) * q,
        }
        return [V_X, V_Z, dVX, dVZ, q, dq], diag

    def check_water_contact(st: List[float]) -> Tuple[bool, float, float]:
        X_W, Z_W, _, _, theta, _ = st
        ct = math.cos(theta)
        st_s = math.sin(theta)
        nodes = [
            (0.0, craft.hull_bottom_z_b),
            (craft.hull_nose_x_b, 0.25 * craft.hull_bottom_z_b),
            (craft.hull_tail_x_b, 0.20 * craft.hull_bottom_z_b),
            (0.0, 0.0),
        ]
        max_Z = -1e9
        hit_X = X_W
        for rx, rz in nodes:
            Zk = Z_W - rx * st_s + rz * ct
            if Zk > max_Z:
                max_Z = Zk
                hit_X = X_W + rx * ct + rz * st_s
        return (max_Z >= 0.0), max_Z, hit_X

    t = 0.0
    dt = opts.dt
    steps = 0
    lip_crossed = opts.initial_free_air
    lip_time = 0.0
    lip_speed = math.hypot(state[2], state[3]) if opts.initial_free_air else 0.0
    lip_airspeed = lip_speed
    lip_pitch_deg = state[4] * RAD
    lip_pitch_rate_dps = state[5] * RAD
    max_alt = -state[1]
    min_pitch = state[4] * RAD
    max_pitch = state[4] * RAD
    max_aoa = 0.0
    ld_sum = 0.0
    ld_count = 0
    max_ld = 0.0
    peak_M_root = 0.0
    has_nan = False

    E0 = 0.5 * current_mass() * (state[2] ** 2 + state[3] ** 2) + 0.5 * Iyy * (state[5] ** 2) - current_mass() * G * state[1]
    W_ext = 0.0
    energy_valid = (not cart_attached)

    prev_max_Z = check_water_contact(state)[1]
    prev_hit_X = check_water_contact(state)[2]
    prev_t = 0.0
    official_dist = 0.0
    splash_time = 0.0

    while t < opts.t_max:
        X_W, Z_W, V_X, V_Z, theta, q = state
        ct, st_s = math.cos(theta), math.sin(theta)
        wx_cg, wz_cg = wind_at_pos(X_W, Z_W, env)
        ua = (V_X - wx_cg) * ct - (V_Z - wz_cg) * st_s
        wa = (V_X - wx_cg) * st_s + (V_Z - wz_cg) * ct
        Va_now = math.hypot(ua, wa)
        alpha_body = math.atan2(wa, ua)
        alpha_wing = alpha_body + metrics["mean_inc"]
        h_now = -Z_W

        airborne_ctrl = lip_crossed or (not cart_attached and not has_wheels and not has_skids and not is_hand)
        if (not airborne_ctrl) or opts.pilot_mode == "hands_off" or craft.control_mode == "none":
            u_cmd = 0.0
        else:
            # Canonical 02 §5.2.3 v1.1 wing-AoA 1g-support + PI+D trim autopilot
            q_dyn = max(0.5 * rho * Va_now * Va_now, 1.0)
            cl_1g = (m_airborne * G) / (q_dyn * metrics["S_tot"])
            alpha_1g = af_w.alpha_L0_deg * DEG + cl_1g / max(metrics["a3d_w"], 1.5)
            alpha_glide = clamp(max(best_ld_aoa, alpha_1g), best_ld_aoa, 0.82 * alpha_s_3d_ref)

            if opts.pilot_mode == "hold_target_aoa":
                a_tgt = opts.target_aoa_deg * DEG
            elif opts.pilot_mode == "optimal_glide":
                a_tgt = alpha_glide
            elif opts.pilot_mode == "water_flare":
                h_flare = max(1.8, 0.38 * craft.span)
                w_flare = clamp((h_flare - h_now) / max(h_flare - 0.35, 0.2), 0.0, 1.0)
                a_tgt = (1.0 - w_flare) * alpha_glide + w_flare * (0.88 * alpha_s_3d_ref)
            else:
                a_tgt = alpha_glide

            err_a = a_tgt - alpha_wing
            int_alpha = clamp(int_alpha + 1.8 * err_a * dt, -0.55, 0.55)
            u_cmd = clamp(3.5 * err_a + int_alpha - 0.65 * q, -1.0, 1.0)

        near_ramp = (has_wheels or has_skids) and (X_W <= craft.wheelbase + craft.wheel_radius + 0.5) and (Z_W + craft.gear_height >= z_deck(min(X_W, 0.0)) - 0.25)
        n_sub = 4 if near_ramp else 1
        dt_sub = dt / n_sub

        hit_water = False
        for _ in range(n_sub):
            prev_X = state[0]
            k1, d1 = eval_forces_and_derivs(state, t, u_pitch_act, gamma_fold, last_a_prop_b, last_q_dot)
            s2 = [state[j] + 0.5 * dt_sub * k1[j] for j in range(6)]
            k2, d2 = eval_forces_and_derivs(s2, t + 0.5 * dt_sub, u_pitch_act, gamma_fold, d1["a_prop_b"], d1["q_dot"])
            s3 = [state[j] + 0.5 * dt_sub * k2[j] for j in range(6)]
            k3, d3 = eval_forces_and_derivs(s3, t + 0.5 * dt_sub, u_pitch_act, gamma_fold, d2["a_prop_b"], d2["q_dot"])
            s4 = [state[j] + dt_sub * k3[j] for j in range(6)]
            k4, d4 = eval_forces_and_derivs(s4, t + dt_sub, u_pitch_act, gamma_fold, d3["a_prop_b"], d3["q_dot"])

            state = [state[j] + (dt_sub / 6.0) * (k1[j] + 2.0 * k2[j] + 2.0 * k3[j] + k4[j]) for j in range(6)]
            state[5] = clamp(state[5], -40.0, 40.0)

            if energy_valid:
                W_ext += (dt_sub / 6.0) * (d1["F_noncons_power"] + 2.0 * d2["F_noncons_power"] + 2.0 * d3["F_noncons_power"] + d4["F_noncons_power"])

            u_pitch_act += dt_sub * (u_cmd - u_pitch_act) / tau_act
            last_a_prop_b = d4["a_prop_b"]
            last_q_dot = d4["q_dot"]
            last_root_M = d4["M_root"]

            L_arm = max(0.5 * craft.span - 0.5 * craft.fuselage_width, 0.25)
            delta_tip = clamp(last_root_M * (L_arm ** 2) / max(3.0 * EI_eff, 1.0), -0.20 * craft.span, 0.20 * craft.span)
            last_flex_rad = math.atan2(delta_tip, L_arm)

            if abs(last_root_M) > peak_M_root:
                peak_M_root = abs(last_root_M)
            if (not wing_broken) and (abs(last_root_M) >= max(m_ult, 1.0)):
                wing_broken = True
                fold_dir = 1.0 if last_root_M >= 0.0 else -1.0
                d_fold_time = t

            if wing_broken:
                g_dd = (fold_dir * last_root_M - c_hinge * gamma_fold_dot) / I_hinge
                gamma_fold_dot += dt_sub * g_dd
                gamma_fold += dt_sub * gamma_fold_dot
                if gamma_fold >= 82.0 * DEG:
                    gamma_fold = 82.0 * DEG
                    gamma_fold_dot = 0.0
                elif gamma_fold < 0.0:
                    gamma_fold = 0.0
                    gamma_fold_dot = 0.0

            if cart_attached:
                x_front_W = state[0] + x_front_b * math.cos(state[4]) + z_wheel_hub_b * math.sin(state[4])
                lift_exceeds = (-d4["F_aero_Z"] > m_airborne * G) and (state[2] > 4.0)
                if x_front_W >= craft.x_cart_stop or lift_exceeds:
                    if craft.cart_snag_factor > 0.0:
                        J_snag = -craft.cart_snag_factor * 0.15 * current_mass() * max(state[2], 1.0)
                        state[2] += J_snag / current_mass()
                        state[5] += (z_wheel_hub_b * J_snag) / Iyy
                    cart_attached = False
                    has_wheels = False

            t += dt_sub
            steps += 1

            if any(math.isnan(v) or math.isinf(v) for v in state):
                has_nan = True
                break

            if (not lip_crossed) and prev_X < 0.0 and state[0] >= 0.0:
                lip_crossed = True
                lip_time = t
                lip_speed = math.hypot(state[2], state[3])
                lip_airspeed = d4["Va"]
                lip_pitch_deg = state[4] * RAD
                lip_pitch_rate_dps = state[5] * RAD

            if lip_crossed:
                max_alt = max(max_alt, -state[1])
                p_deg = state[4] * RAD
                min_pitch = min(min_pitch, p_deg)
                max_pitch = max(max_pitch, p_deg)
                max_aoa = max(max_aoa, abs(d4["alpha"] * RAD))
                if d4["D"] > 1.0 and d4["Va"] > 2.0:
                    ld_now = d4["L"] / d4["D"]
                    ld_sum += ld_now
                    ld_count += 1
                    if ld_now > max_ld:
                        max_ld = ld_now

            hit, max_Z_now, hit_X_now = check_water_contact(state)
            if hit:
                denom = max_Z_now - prev_max_Z
                fs = clamp(-prev_max_Z / denom, 0.0, 1.0) if abs(denom) > 1e-12 else 1.0
                official_dist = prev_hit_X + fs * (hit_X_now - prev_hit_X)
                splash_time = prev_t + fs * dt_sub
                hit_water = True
                break
            prev_max_Z = max_Z_now
            prev_hit_X = hit_X_now
            prev_t = t

        if has_nan or hit_water:
            break

    if energy_valid and not has_nan:
        E1 = 0.5 * current_mass() * (state[2] ** 2 + state[3] ** 2) + 0.5 * Iyy * (state[5] ** 2) - current_mass() * G * state[1]
        dE = E1 - E0
        energy_rel_err = abs(dE - W_ext) / max(abs(E0), abs(E1), abs(W_ext), 1.0)
    else:
        energy_rel_err = float("nan")

    return FlightResult(
        official_distance_m=official_dist,
        cg_splash_x_m=state[0],
        air_time_s=max(0.0, splash_time - lip_time) if lip_crossed else 0.0,
        lip_time_s=lip_time,
        lip_speed_ms=lip_speed,
        lip_airspeed_ms=lip_airspeed,
        lip_pitch_deg=lip_pitch_deg,
        lip_pitch_rate_dps=lip_pitch_rate_dps,
        max_alt_m=max_alt,
        mean_LD=(ld_sum / ld_count) if ld_count > 0 else 0.0,
        max_LD=max_ld,
        min_pitch_deg=min_pitch,
        max_pitch_deg=max_pitch,
        max_aoa_deg=max_aoa,
        peak_root_moment_Nm=peak_M_root,
        m_ult_Nm=m_ult,
        peak_load_ratio=peak_M_root / max(m_ult, 1.0),
        spar_broken=wing_broken,
        spar_break_time_s=d_fold_time,
        static_margin_mac=metrics["sm"],
        v_stall_est_ms=metrics["v_stall"],
        has_nan=has_nan,
        steps=steps,
        energy_rel_err=energy_rel_err,
    )


# =============================================================================
# 8. V1.1 PRESET & BENCHMARK CRAFT BUILDERS (ALIGNED WITH 03 §1.3 v1.1)
# =============================================================================

def make_preset1_chicken_whisperers() -> CraftSpec:
    """03 §1.3 v1.1 Preset #1 — Authentic The Chicken Whisperers (2013 Long Beach WR = 78.64 m):
    8.53 m (28 ft) swept tailless flying wing, 2.25/1.05 m chord (S=14.07 m^2), 20° sweep,
    reflex_flying_wing, 0.95 m winglets, 98 kg airborne (30 craft + 68 crouched pilot), 12 kg dolly."""
    return CraftSpec(
        name="Preset #1: The Chicken Whisperers (2013 WR)",
        span=8.53,
        root_chord=2.25,
        tip_chord=1.05,       # S = 14.07 m^2, AR = 5.17
        sweep_deg=20.0,
        dihedral_deg=2.5,
        incidence_deg=9.5,    # calibrated launch-cradle incidence (vs +3.0° in 03 table; see Benchmark 1 note)
        washout_deg=-4.5,
        trim_deg=4.0,         # +4.0° TE-up static reflex trim (-> delta_trim = -4.0°)
        airfoil_id="reflex_flying_wing",
        wing_x_root_c4=0.72,
        wing_z_root=-0.35,
        winglet_height_m=0.95,  # e ~ 0.95
        S_t=0.0,
        m_airframe=30.0,
        m_pilot=68.0,         # 98 kg airborne (+ 12 kg dolly = 110 kg launch)
        m_wing_half=12.5,
        x_cg_S=0.22,          # SM ~ +0.09 MAC
        z_cg_S=0.15,
        Iyy=72.0,
        control_mode="elevon",
        elevon_max_deg=22.0,
        fuselage_Sx=0.08, fuselage_CDx=0.18,
        fuselage_Sz=0.35, fuselage_CDz=0.90,
        fuselage_vol=0.12, fuselage_L_over_D=4.5, fuselage_width=0.55,
        pilot_Sx=0.20, pilot_CDx=0.80,  # semi-crouched tucked armpit-hang inside fairing
        pilot_Sz=0.45, pilot_CDz=1.10,
        material_id="aluminum_ripstop",
        bracing_type="none",
        spar_reinforcement=1.1,
        gear_mode="detachable_dolly",
        m_cart=12.0,
        wheelbase=1.50,
        front_axle_x_from_cg=0.75,
        gear_height=1.55,     # 6.10 m high-tide deck + 1.55 m CG = 7.65 m CG (01 §3.1: 7.2-7.8 m)
        wheel_radius=0.20,
        mu_roll=0.010,
        x_cart_stop=0.65,
        hull_bottom_z_b=0.45, # tucked feet at skim
        hull_nose_x_b=1.10,
        hull_tail_x_b=-1.40,
    )


def make_preset8_carbon_albatross() -> CraftSpec:
    """03 §1.3 v1.1 Preset #8 — Carbon Albatross (T-Tail Selig S1223 Sailplane, 90 kg airborne)."""
    return CraftSpec(
        name="Preset #8: Carbon Albatross (T-Tail S1223)",
        span=8.50,
        root_chord=1.35,
        tip_chord=0.70,       # S = 8.71 m^2, AR = 8.29
        sweep_deg=2.0,
        dihedral_deg=3.0,
        incidence_deg=4.5,
        washout_deg=-2.0,
        trim_deg=0.0,
        airfoil_id="selig_s1223",
        wing_x_root_c4=0.10,
        wing_z_root=-0.25,
        S_t=1.15,
        AR_t=4.5,
        tail_incidence_deg=-2.0,
        tail_x_ac=-3.50,
        tail_z_ac=-0.95,
        eta_t=0.96,
        elevator_max_deg=25.0,
        m_airframe=24.0,
        m_pilot=66.0,         # 90 kg airborne
        m_wing_half=7.5,
        x_cg_S=-0.10,
        z_cg_S=0.05,
        Iyy=82.0,
        control_mode="elevator",
        fuselage_Sx=0.20, fuselage_CDx=0.12,
        fuselage_Sz=0.55, fuselage_CDz=0.75,
        fuselage_vol=0.20, fuselage_L_over_D=6.0, fuselage_width=0.50,
        pilot_Sx=0.20, pilot_CDx=0.85,
        pilot_Sz=0.70, pilot_CDz=1.15,
        material_id="carbon_mylar",
        bracing_type="none",
        spar_reinforcement=1.15,
        gear_mode="detachable_dolly",
        m_cart=10.0,
        wheelbase=1.60,
        front_axle_x_from_cg=0.80,
        gear_height=0.85,
        wheel_radius=0.20,
        mu_roll=0.012,
        x_cart_stop=0.65,
        hull_bottom_z_b=0.45,
        hull_nose_x_b=1.40,
        hull_tail_x_b=-3.50,
    )


def make_amateur_glider() -> CraftSpec:
    """Benchmark 2 (01 B4/B5): Competent amateur glider (~25-35 m from 8.5 m ramp)."""
    return CraftSpec(
        name="Amateur Glider (Benchmark 2)",
        span=8.20,
        root_chord=2.00,
        tip_chord=1.60,       # S = 14.76 m^2, AR = 4.56
        sweep_deg=2.0,
        dihedral_deg=3.0,
        incidence_deg=6.0,
        washout_deg=-2.0,
        trim_deg=0.0,
        airfoil_id="eppler_423",
        wing_x_root_c4=0.10,
        wing_z_root=-0.30,
        S_t=1.80,
        AR_t=4.0,
        tail_incidence_deg=-3.5,
        tail_x_ac=-3.20,
        tail_z_ac=-0.35,
        eta_t=0.90,
        elevator_max_deg=25.0,
        m_airframe=45.0,
        m_pilot=75.0,         # 120 kg airborne
        m_wing_half=15.0,
        x_cg_S=-0.02,
        z_cg_S=0.15,
        Iyy=125.0,
        control_mode="elevator",
        fuselage_Sx=0.62, fuselage_CDx=0.80,
        fuselage_Sz=1.05, fuselage_CDz=1.05,
        fuselage_vol=0.40, fuselage_L_over_D=3.5, fuselage_width=0.75,
        pilot_Sx=0.50, pilot_CDx=1.05,
        pilot_Sz=0.40, pilot_CDz=1.15,
        fixed_gear_CDA=0.18,
        material_id="wood_bamboo_mylar",
        bracing_type="wire",
        spar_reinforcement=1.0,
        gear_mode="wheeled_cart",
        m_cart=0.0,
        wheelbase=1.50,
        front_axle_x_from_cg=0.75,
        gear_height=0.80,
        wheel_radius=0.18,
        mu_roll=0.015,
        hull_bottom_z_b=0.75,
        hull_nose_x_b=1.30,
        hull_tail_x_b=-3.20,
    )


def make_preset3_barnstormer_biplane() -> CraftSpec:
    """03 §1.3 v1.1 Preset #3: Barnstormer Biplane (equal wings, S_tot = 16.56 m^2, 143 kg)."""
    return CraftSpec(
        name="Preset #3: Barnstormer Biplane",
        span=7.20, root_chord=1.15, tip_chord=1.15, sweep_deg=0.0, dihedral_deg=2.0,
        incidence_deg=5.0, washout_deg=-1.0, trim_deg=0.0, airfoil_id="clark_y",
        is_biplane=True, biplane_gap=1.35, biplane_span2=7.20, biplane_chord2=1.15,
        biplane_stagger=0.35, biplane_decalage_deg=-1.5,
        wing_x_root_c4=0.10, wing_z_root=0.10,
        S_t=1.80, AR_t=4.0, tail_incidence_deg=-2.0, tail_x_ac=-3.00, tail_z_ac=-0.20,
        m_airframe=68.0, m_pilot=75.0, m_wing_half=14.0, x_cg_S=-0.02, z_cg_S=0.05, Iyy=135.0,
        control_mode="elevator",
        fuselage_Sx=0.55, fuselage_CDx=0.45, fuselage_Sz=1.0, fuselage_CDz=1.0,
        pilot_Sx=0.50, pilot_CDx=1.05, fixed_gear_CDA=0.22,
        material_id="wood_bamboo_mylar", bracing_type="strut", spar_reinforcement=1.0,
        gear_mode="wheeled_cart", wheelbase=1.60, front_axle_x_from_cg=0.80, gear_height=0.85,
        wheel_radius=0.18, mu_roll=0.022, hull_bottom_z_b=0.85,
    )


def make_preset5_flying_couch() -> CraftSpec:
    """03 §1.3 v1.1 Preset #5: Grand Piano / Flying Couch (Novelty Brick, 3.80 m, 178 kg)."""
    return CraftSpec(
        name="Preset #5: Grand Piano / Flying Couch",
        span=3.80, root_chord=1.10, tip_chord=1.10,
        sweep_deg=0.0, dihedral_deg=0.0, incidence_deg=2.0, washout_deg=0.0, trim_deg=0.0,
        airfoil_id="flat_plate",
        wing_x_root_c4=0.10, wing_z_root=-0.40,
        S_t=0.60, AR_t=3.0, tail_incidence_deg=0.0, tail_x_ac=-1.80, tail_z_ac=-0.20, eta_t=0.85,
        m_airframe=96.0, m_pilot=82.0, m_wing_half=8.0, x_cg_S=0.05, z_cg_S=0.10, Iyy=165.0,
        control_mode="none",
        fuselage_Sx=1.85, fuselage_CDx=1.18, fuselage_Sz=2.10, fuselage_CDz=1.25,
        fuselage_vol=1.50, fuselage_L_over_D=1.6, fuselage_width=1.10,
        pilot_Sx=0.50, pilot_CDx=1.05, pilot_Sz=0.40, pilot_CDz=1.15, fixed_gear_CDA=0.30,
        material_id="pvc_coroplast", bracing_type="none", spar_reinforcement=1.1,
        gear_mode="wheeled_cart", m_cart=0.0, wheelbase=2.20, front_axle_x_from_cg=1.10,
        gear_height=0.85, wheel_radius=0.10, mu_roll=0.040,
        hull_bottom_z_b=0.85, hull_nose_x_b=1.30, hull_tail_x_b=-1.80,
    )


def make_push_sensitivity_glider() -> CraftSpec:
    """Benchmark 4 glider (V_stall ~ 7.8 m/s)."""
    return CraftSpec(
        name="Push-Sensitivity Reference Glider",
        span=8.50, root_chord=1.95, tip_chord=1.35,
        sweep_deg=2.0, dihedral_deg=3.0, incidence_deg=5.0, washout_deg=-2.0, trim_deg=0.0,
        airfoil_id="selig_s1223",
        wing_x_root_c4=0.10, wing_z_root=-0.25,
        S_t=1.60, AR_t=4.5, tail_incidence_deg=-3.5, tail_x_ac=-3.50, tail_z_ac=-0.45, eta_t=0.92,
        m_airframe=38.0, m_pilot=68.0, m_wing_half=11.0, x_cg_S=-0.02, z_cg_S=0.05, Iyy=95.0,
        control_mode="elevator",
        fuselage_Sx=0.22, fuselage_CDx=0.22, fuselage_Sz=0.60, fuselage_CDz=0.85,
        fuselage_vol=0.22, fuselage_L_over_D=5.0, fuselage_width=0.55,
        pilot_Sx=0.22, pilot_CDx=0.85, pilot_Sz=0.65, pilot_CDz=1.15,
        material_id="aluminum_ripstop", bracing_type="none", spar_reinforcement=1.0,
        gear_mode="detachable_dolly", m_cart=12.0, wheelbase=1.50, front_axle_x_from_cg=0.75,
        gear_height=0.85, wheel_radius=0.20, mu_roll=0.012, x_cart_stop=0.65,
        hull_bottom_z_b=0.55, hull_nose_x_b=1.30, hull_tail_x_b=-3.50,
    )


def make_preset6_featherweight_origami(material_id: str = "cardboard_foam") -> CraftSpec:
    """03 §1.3 v1.1 Preset #6: Featherweight Origami (8.50 m, eppler_423, unbraced spar test)."""
    return CraftSpec(
        name=f"Preset #6: Featherweight Origami ({material_id})",
        span=8.50, root_chord=1.45, tip_chord=0.85,
        sweep_deg=2.0, dihedral_deg=2.0, incidence_deg=5.0, washout_deg=-2.0, trim_deg=0.0,
        airfoil_id="eppler_423",
        wing_x_root_c4=0.10, wing_z_root=-0.25,
        S_t=1.10, AR_t=4.5, tail_incidence_deg=-2.5, tail_x_ac=-3.30, tail_z_ac=-0.30, eta_t=0.90,
        m_airframe=19.0, m_pilot=64.0, m_wing_half=7.5, x_cg_S=-0.10, z_cg_S=0.05, Iyy=78.0,
        control_mode="elevator",
        fuselage_Sx=0.20, fuselage_CDx=0.16, fuselage_Sz=0.50, fuselage_CDz=0.80,
        fuselage_vol=0.18, fuselage_L_over_D=5.5, fuselage_width=0.50,
        pilot_Sx=0.20, pilot_CDx=0.85, pilot_Sz=0.70, pilot_CDz=1.15,
        material_id=material_id, bracing_type="none", spar_reinforcement=1.0,
        gear_mode="detachable_dolly", m_cart=10.0, wheelbase=1.50, front_axle_x_from_cg=0.75,
        gear_height=0.85, wheel_radius=0.20, mu_roll=0.012, x_cart_stop=0.65,
        hull_bottom_z_b=0.50, hull_nose_x_b=1.30, hull_tail_x_b=-3.30,
    )


# =============================================================================
# 9. V1.1 FULL VERIFICATION & CALIBRATION SUITE RUNNER
# =============================================================================

def run_all_tests() -> None:
    print("=" * 98)
    print("RED BULL FLUGTAG SIMULATOR (v1.1 UNIFIED SPEC) — NUMERICAL VERIFICATION & CALIBRATION SUITE")
    print("=" * 98)

    # TEST 0A: Vacuum Ballistic Brick Check
    print("\n[TEST 0A] Analytical Ballistic Vacuum Check (02 §8.3 #1)")
    brick_vac = CraftSpec(
        name="Vacuum Mass", m_airframe=75.0, m_pilot=75.0,
        hull_bottom_z_b=0.0, hull_nose_x_b=0.0, hull_tail_x_b=0.0, gear_mode="hand_carried"
    )
    r_vac = simulate_3dof(
        brick_vac, CREW_ARCHETYPES["varsity_athletes"], Environment(H_ramp=9.144),
        SimOptions(dt=1.0 / 240.0, disable_aero=True, initial_free_air=True,
                   init_state=(0.0, -9.144, 8.0, 0.0, 0.0, 0.0), pilot_mode="hands_off")
    )
    t_exact = math.sqrt(2.0 * 9.144 / G)
    d_exact = 8.0 * t_exact
    print(f"  Exact: t={t_exact:.6f} s, D={d_exact:.6f} m")
    print(f"  Sim:   t={r_vac.air_time_s:.6f} s, D={r_vac.official_distance_m:.6f} m "
          f"(err={abs(r_vac.official_distance_m - d_exact):.2e} m, E_err={r_vac.energy_rel_err:.2e})")

    # TEST 0B: Full -180° to +180° Polar Sweep Across All 8 Canonical v1.1 Airfoils
    print("\n[TEST 0B] Full [-180°, +180°] AoA Polar Sweep — All 8 Canonical Airfoils (AR=5.5, Re=5e5)")
    print(f"  {'AirfoilId':<20} {'NaNs':>4} | {'a_s,3D':>6} {'CL(as-1°)':>10} {'CL(as+3°)':>10} {'StallDrop':>10} | {'CD(90°)':>7} {'CD(180°)':>8} {'Monotonic?'}")
    all_monotonic = True
    for af_id, af in AIRFOILS.items():
        AR_t = 5.5
        e_t = oswald_efficiency(AR_t, 0.7, 0.0, af.cd0_ref)
        nans = 0
        for deg in range(-180, 181):
            for Re_t in (1.5e5, 5.0e5, 1.2e6):
                cl, cd, cm, _, _ = evaluate_section_polar(af, deg * DEG, Re_t, AR_t, AR_t, e_t, 0.0, 1.0, 0.0, 0.30)
                if any(math.isnan(v) or math.isinf(v) for v in (cl, cd, cm)):
                    nans += 1
        _, _, _, _, as3d_rad = evaluate_section_polar(af, 0.0, 5e5, AR_t, AR_t, e_t, 0.0, 1.0, 0.0, 0.30)
        as3d = as3d_rad * RAD
        cl_pre, _, _, _, _ = evaluate_section_polar(af, (as3d - 1.0) * DEG, 5e5, AR_t, AR_t, e_t, 0.0, 1.0, 0.0, 0.30)
        cl_post, _, _, _, _ = evaluate_section_polar(af, (as3d + 3.0) * DEG, 5e5, AR_t, AR_t, e_t, 0.0, 1.0, 0.0, 0.30)
        _, cd90, _, _, _ = evaluate_section_polar(af, 90.0 * DEG, 5e5, AR_t, AR_t, e_t, 0.0, 1.0, 0.0, 0.30)
        _, cd180, _, _, _ = evaluate_section_polar(af, 180.0 * DEG, 5e5, AR_t, AR_t, e_t, 0.0, 1.0, 0.0, 0.30)
        drop = cl_post - cl_pre
        mono = drop < 0.0 and nans == 0
        all_monotonic = all_monotonic and mono
        print(f"  {af_id:<20} {nans:>4d} | {as3d:>5.1f}° {cl_pre:>10.3f} {cl_post:>10.3f} {drop:>+10.3f} | {cd90:>7.3f} {cd180:>8.4f} {'PASS' if mono else 'FAIL'}")

    # TEST 0C: Extreme Attitude Drop Stability
    print("\n[TEST 0C] Extreme Attitude Drop Stability (h=50 m, belly-first / nose-down / inverted-backward)")
    c_drop = make_amateur_glider()
    env_drop = Environment(H_ramp=50.0)
    for label, init_st in [
        ("Belly-first (a=+90°)", (0.0, -50.0, 0.1, 1.0, 0.0, 0.0)),
        ("Nose-down  (th=-85°)", (0.0, -50.0, 1.0, 1.0, -85.0 * DEG, 0.0)),
        ("Inverted backward   ", (0.0, -50.0, -5.0, 0.5, 175.0 * DEG, 2.0)),
    ]:
        r_d = simulate_3dof(
            c_drop, CREW_ARCHETYPES["varsity_athletes"], env_drop,
            SimOptions(dt=1.0 / 240.0, initial_free_air=True, init_state=init_st, pilot_mode="hands_off")
        )
        print(f"  {label}: NaN={r_d.has_nan}, t_air={r_d.air_time_s:.2f}s, D={r_d.official_distance_m:.2f}m, "
              f"pitch=[{r_d.min_pitch_deg:+.1f}°, {r_d.max_pitch_deg:+.1f}°], max|aoa|={r_d.max_aoa_deg:.1f}°")

    # BENCHMARK 1: Preset #1 (The Chicken Whisperers 2013 WR) & Preset #8 (Carbon Albatross)
    print("\n[BENCHMARK 1] World Record — 03 Preset #1 (The Chicken Whisperers) & Preset #8 (Carbon Albatross)")
    cw_p1 = make_preset1_chicken_whisperers()
    ca_p8 = make_preset8_carbon_albatross()
    crew_tr = PusherCrew("Trained 4-Crew", 4, 750.0, 8.9, 0.88, 13.0, 1.05, 78.0, 0.0, x_rel=-0.2)

    b1_cases = [
        ("1A: Preset #1 Chicken Whisperers — LB 2013 (6.1m+1.55m CG, +2.5 HW, +0.35 up, flare)",
         cw_p1, crew_tr, Environment(H_ramp=6.10, L_run=22.0, wind_speed_ms=2.5, pier_updraft_ms=0.35, updraft_decay_x=90.0),
         SimOptions(pilot_mode="water_flare")),
        ("1B: Preset #1 Chicken Whisperers — LB 2013 (+2.5 HW, +0.25 up, flare)",
         cw_p1, crew_tr, Environment(H_ramp=6.10, L_run=22.0, wind_speed_ms=2.5, pier_updraft_ms=0.25, updraft_decay_x=85.0),
         SimOptions(pilot_mode="water_flare")),
        ("1C: Preset #1 Chicken Whisperers — LB 2013 (+2.5 HW, NO updraft, flare)",
         cw_p1, crew_tr, Environment(H_ramp=6.10, L_run=22.0, wind_speed_ms=2.5, pier_updraft_ms=0.0),
         SimOptions(pilot_mode="water_flare")),
        ("1D: Preset #1 Chicken Whisperers — LB 2013 (NO ground effect, +2.5 HW, +0.35 up)",
         cw_p1, crew_tr, Environment(H_ramp=6.10, L_run=22.0, wind_speed_ms=2.5, pier_updraft_ms=0.35, updraft_decay_x=90.0),
         SimOptions(pilot_mode="water_flare", disable_ground_effect=True)),
        ("1E: Preset #1 Chicken Whisperers — Std 8.5m Deck (+2.0 HW, NO updraft, flare)",
         cw_p1, crew_tr, Environment(H_ramp=8.50, L_run=22.0, wind_speed_ms=2.0, pier_updraft_ms=0.0),
         SimOptions(pilot_mode="water_flare")),
        ("1F: Preset #8 Carbon Albatross (T-Tail S1223) — Std 8.5m Deck (+2.0 HW, flare)",
         ca_p8, crew_tr, Environment(H_ramp=8.50, L_run=22.0, wind_speed_ms=2.0, pier_updraft_ms=0.0),
         SimOptions(pilot_mode="water_flare")),
    ]
    for label, cr, cw, en, op in b1_cases:
        res = simulate_3dof(cr, cw, en, op)
        print(f"  {label}")
        print(f"    Dist={res.official_distance_m:6.2f} m ({res.official_distance_m*3.28084:5.1f} ft) | AirT={res.air_time_s:5.2f} s | "
              f"V_lip={res.lip_speed_ms:4.2f} (Va={res.lip_airspeed_ms:5.2f}) | V_st={res.v_stall_est_ms:4.2f} | "
              f"L/D={res.mean_LD:4.2f} (max {res.max_LD:4.2f}) | SM={res.static_margin_mac:+.2f} | Load={res.peak_load_ratio*100:4.1f}%")

    # BENCHMARK 2: Amateur Glider & Preset #3 Barnstormer Biplane
    print("\n[BENCHMARK 2] Amateur Glider & Preset #3 Barnstormer Biplane (Target: 25–35 m from 8.5 m)")
    amat = make_amateur_glider()
    bipl = make_preset3_barnstormer_biplane()
    env_85 = Environment(H_ramp=8.50, L_run=22.0)
    for label, cr, tier, hw, pmode in [
        ("Amateur Glider (8.5m, +1.5 HW, rec, optimal_glide)", amat, "club_runners", 1.5, "optimal_glide"),
        ("Amateur Glider (8.5m, +1.5 HW, rec, water_flare)", amat, "club_runners", 1.5, "water_flare"),
        ("Amateur Glider (8.5m, calm, varsity, water_flare)", amat, "varsity_athletes", 0.0, "water_flare"),
        ("Preset #3 Barnstormer Biplane (8.5m, +2.0 HW, varsity)", bipl, "varsity_athletes", 2.0, "water_flare"),
    ]:
        res = simulate_3dof(cr, CREW_ARCHETYPES[tier], Environment(H_ramp=8.50, L_run=22.0, wind_speed_ms=hw), SimOptions(pilot_mode=pmode))
        print(f"  {label:<56} | Dist={res.official_distance_m:5.2f}m ({res.official_distance_m*3.28084:5.1f}ft) | "
              f"AirT={res.air_time_s:4.2f}s | V_lip={res.lip_speed_ms:4.2f}(Va={res.lip_airspeed_ms:4.2f}) | L/D={res.mean_LD:4.2f}")

    # BENCHMARK 3: Novelty "Flying Brick" (Preset #5 Grand Piano / Flying Couch)
    print("\n[BENCHMARK 3] Novelty 'Flying Brick' — 03 Preset #5 Flying Couch (Target: 6–15 m from 8.5 m)")
    for label, tier, mu_r, wb, gmode in [
        ("Flying Couch — Casual, casters (wb=2.2m, tip-off)", "office_amateurs", 0.040, 2.20, "wheeled_cart"),
        ("Flying Couch — Rec, casters (wb=1.6m)", "club_runners", 0.040, 1.60, "wheeled_cart"),
        ("Flying Couch — Varsity, pneumatic (wb=1.6m)", "varsity_athletes", 0.015, 1.60, "wheeled_cart"),
        ("Flying Couch — Casual, wood skids (mu=0.32)", "office_amateurs", 0.320, 1.80, "skids"),
    ]:
        b_copy = make_preset5_flying_couch()
        b_copy.mu_roll = mu_r
        b_copy.wheelbase = wb
        b_copy.front_axle_x_from_cg = 0.5 * wb
        b_copy.gear_mode = gmode
        res = simulate_3dof(b_copy, CREW_ARCHETYPES[tier], env_85, SimOptions(pilot_mode="hands_off"))
        print(f"  {label:<50} | Dist={res.official_distance_m:5.2f} m ({res.official_distance_m*3.28084:4.1f} ft) | "
              f"AirT={res.air_time_s:4.2f}s | V_lip={res.lip_speed_ms:4.2f} m/s | q_lip={res.lip_pitch_rate_dps:+6.1f} °/s")

    # BENCHMARK 4: Push-Power Sensitivity (1-4 Pushers x 4 Tiers; Unified v1.1 Coupled F_hands)
    print("\n[BENCHMARK 4] Push-Power Sensitivity (v1.1 Coupled F_hands, m_p=78 kg, a_H=0.0, L_run=22 m, H=8.5 m, Calm)")
    g_b4 = make_push_sensitivity_glider()
    m_b4 = build_strips_and_metrics(g_b4, 6)[1]
    print(f"  (Craft S={m_b4['S_tot']:.1f} m², SM={m_b4['sm']:+.2f}, V_stall_est = {m_b4['v_stall']:.2f} m/s)")
    print(f"  {'Crew Archetype':<18} {'N':>2} | {'V_lip':>9} {'T_lip':>7} {'Dist':>8} {'AirT':>6} | {'Exit Regime'}")
    for tier in ("office_amateurs", "club_runners", "varsity_athletes", "olympic_sprinters"):
        base_c = CREW_ARCHETYPES[tier]
        for n_p in (1, 2, 3, 4):
            c_t = PusherCrew(
                base_c.name, n_p, base_c.F0_ind, base_c.v0_ind, base_c.crew_skill_sync,
                base_c.fatigue_tau_s, base_c.mu_shoe, base_c.pusher_mass_kg, 0.0, x_rel=-0.2
            )
            r = simulate_3dof(g_b4, c_t, env_85, SimOptions(pilot_mode="optimal_glide"))
            sub = "STALL-EXIT (<V_st)" if r.lip_airspeed_ms < r.v_stall_est_ms else "FLYABLE (>=V_st)"
            print(f"  {tier:<18} {n_p:>2d} | {r.lip_speed_ms:>6.2f}m/s {r.lip_time_s:>6.2f}s {r.official_distance_m:>7.2f}m {r.air_time_s:>5.2f}s | {sub}")

    # BENCHMARK 5: Failure Modes (Tip-Off, Aft-CG Flip, Unified v1.1 Spar Breakage incl. Unbraced PVC!)
    print("\n[BENCHMARK 5] Failure Modes Verification (v1.1 Unified Spec)")

    print("  [5A] Ramp-Lip Tip-Off Nose-Dive (L_wb=2.4 m, Casual Crew, Calm 8.5 m Deck):")
    c_tw = make_amateur_glider()
    c_tw.wheelbase = 2.40
    c_tw.front_axle_x_from_cg = 1.20
    c_tw.mu_roll = 0.035
    c_tw.gear_mode = "wheeled_cart"
    c_th = make_amateur_glider()
    c_th.gear_mode = "hand_carried"
    r_tw = simulate_3dof(c_tw, CREW_ARCHETYPES["office_amateurs"], env_85, SimOptions(pilot_mode="hands_off"))
    r_th = simulate_3dof(c_th, CREW_ARCHETYPES["office_amateurs"], env_85, SimOptions(pilot_mode="hands_off"))
    print(f"    wheeled_cart (L_wb=2.4m): Dist={r_tw.official_distance_m:5.2f} m | V_lip={r_tw.lip_speed_ms:4.2f} m/s | "
          f"q_lip={r_tw.lip_pitch_rate_dps:+6.1f} °/s ({r_tw.lip_pitch_rate_dps*DEG:+.2f} rad/s) | min_pitch={r_tw.min_pitch_deg:+6.1f}°")
    print(f"    hand_carried (control):   Dist={r_th.official_distance_m:5.2f} m | V_lip={r_th.lip_speed_ms:4.2f} m/s | "
          f"q_lip={r_th.lip_pitch_rate_dps:+6.1f} °/s ({r_th.lip_pitch_rate_dps*DEG:+.2f} rad/s) | min_pitch={r_th.min_pitch_deg:+6.1f}°")

    print("  [5B] Aft-CG Pitch-Up Stall & Flip (Clark Y Glider, Varsity Push + 2 m/s HW, hands_off):")
    for label, x_cg in [("Stable CG (fwd)", +0.02), ("Neutral CG     ", -0.25), ("Aft CG (flip!) ", -0.52)]:
        c_cg = make_push_sensitivity_glider()
        c_cg.airfoil_id = "clark_y"
        c_cg.tail_incidence_deg = -2.5
        c_cg.x_cg_S = x_cg
        r_cg = simulate_3dof(c_cg, CREW_ARCHETYPES["varsity_athletes"], Environment(H_ramp=8.50, L_run=22.0, wind_speed_ms=2.0), SimOptions(pilot_mode="hands_off"))
        print(f"    {label:<16} | SM={r_cg.static_margin_mac:+.3f} | Dist={r_cg.official_distance_m:5.2f} m | "
              f"max_pitch={r_cg.max_pitch_deg:+6.1f}° | min_pitch={r_cg.min_pitch_deg:+6.1f}° | max|aoa|={r_cg.max_aoa_deg:5.1f}°")

    print("  [5C] Structural Wing-Spar Load & Breakage (03 Preset #6 8.5 m Unbraced Wing, Olympic Push + 2.5 m/s HW + Flare):")
    env_load = Environment(H_ramp=8.50, L_run=22.0, wind_speed_ms=2.5)
    print(f"    {'Material Tier':<20} | {'M_ult (v1.1)':>12} {'Peak M_root':>12} {'Peak Load%':>10} {'Broken?':>8} {'Dist':>8} {'t_snap':>8}")
    for mat_id in ("cardboard_foam", "pvc_coroplast", "wood_bamboo_mylar", "aluminum_ripstop", "carbon_mylar"):
        cf = make_preset6_featherweight_origami(mat_id)
        r_s = simulate_3dof(cf, CREW_ARCHETYPES["olympic_sprinters"], env_load, SimOptions(pilot_mode="water_flare"))
        ts = f"{r_s.spar_break_time_s:.2f}s" if r_s.spar_break_time_s is not None else "—"
        print(f"    {mat_id:<20} | {r_s.m_ult_Nm:>10.0f}Nm {r_s.peak_root_moment_Nm:>10.0f}Nm {r_s.peak_load_ratio*100:>9.1f}% "
              f"{str(r_s.spar_broken):>8} {r_s.official_distance_m:>7.2f}m {ts:>8}")
    # Also verify wire-braced PVC (2.5x -> 1432 Nm) survives!
    cf_pvc_wire = make_preset6_featherweight_origami("pvc_coroplast")
    cf_pvc_wire.bracing_type = "wire"
    r_pw = simulate_3dof(cf_pvc_wire, CREW_ARCHETYPES["olympic_sprinters"], env_load, SimOptions(pilot_mode="water_flare"))
    print(f"    {'pvc_coroplast+wire':<20} | {r_pw.m_ult_Nm:>10.0f}Nm {r_pw.peak_root_moment_Nm:>10.0f}Nm {r_pw.peak_load_ratio*100:>9.1f}% "
          f"{str(r_pw.spar_broken):>8} {r_pw.official_distance_m:>7.2f}m {'—':>8}")

    # TEST 6: Numerical Stability, dt Convergence & Energy Sanity
    print("\n[TEST 6] Numerical Stability, dt Convergence (1/120 vs 1/240 vs 1/480 s) & Energy Sanity")
    conv_cases = [
        ("Preset #1 Ramp+Glide (LB 2013)", cw_p1, crew_tr, Environment(H_ramp=6.10, L_run=22.0, wind_speed_ms=2.5, pier_updraft_ms=0.35, updraft_decay_x=90.0), "water_flare"),
        ("Tip-Off Crash (Fixed Wheels)  ", c_tw, CREW_ARCHETYPES["office_amateurs"], env_85, "hands_off"),
    ]
    for label, cr, cw, en, pmode in conv_cases:
        res_dts = {hz: simulate_3dof(cr, cw, en, SimOptions(dt=1.0 / hz, pilot_mode=pmode)) for hz in (120, 240, 480)}
        d120, d240, d480 = res_dts[120].official_distance_m, res_dts[240].official_distance_m, res_dts[480].official_distance_m
        print(f"  {label}: D(120Hz)={d120:.4f}m | D(240Hz)={d240:.4f}m | D(480Hz)={d480:.4f}m | "
              f"|120-480|={abs(d120-d480):.4f}m | |240-480|={abs(d240-d480):.4f}m")

    c_en = make_amateur_glider()
    c_en.gear_mode = "hand_carried"
    r_en = simulate_3dof(
        c_en, CREW_ARCHETYPES["varsity_athletes"], Environment(H_ramp=8.50),
        SimOptions(dt=1.0 / 240.0, initial_free_air=True, init_state=(0.0, -8.50, 9.0, 0.0, 4.0 * DEG, 0.0), pilot_mode="hands_off")
    )
    print(f"  Work-Energy Consistency (free-air glide, dt=1/240s): D={r_en.official_distance_m:.2f} m, "
          f"rel |ΔE - W_aero| / E = {r_en.energy_rel_err:.2e}")

    print("\n" + "=" * 98)
    print(f"V1.1 VERIFICATION SUITE COMPLETE | ALL 8 POLARS MONOTONIC & ZERO-NAN: {all_monotonic}")
    print("=" * 98)


if __name__ == "__main__":
    run_all_tests()
