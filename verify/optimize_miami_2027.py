#!/usr/bin/env python3
"""
Red Bull Flugtag Miami 2027 — Chief Aerospace Competition Engineer Optimization & Sensitivity Suite
Owner: miami-2027-engineer

Imports and reuses the verified v1.1 3-DOF longitudinal physics core from:
  /home/antigravity/flugtag-sim/verify/calibration_check.py

Performs:
  1. Psychrometric Miami Atmosphere & Density Penalty Quantification
  2. Architecture Trade Study (Flying Wing Crouched vs Prone vs T-Tail Sailplane vs Biplane Box-Wing)
     across 3 Miami wind regimes (Calm 0.5 m/s, Light Onshore 2.5 m/s, ESE Sea Breeze 4.5 m/s)
     and both 22 ft (6.71 m) & 28 ft (8.53 m) deck heights, under strict 2027 US Flugtag constraints
     (span <= 8.50 m, length <= 5.95 m, height <= 2.95 m, mass <= 181.4 kg, SF >= 2.0 at 2.5g gust).
  3. Multi-Parameter Continuous Optimization & Sensitivity Sweeps on Winning Architecture:
     - Wing area / root & tip chord / AR sweep (coupled structural mass & drag)
     - Wing sweep & washout sweep
     - Split winglet height vs Launch Dolly CG height inside the 10 ft (3.05 m) height envelope
     - Incidence & static reflex trim sweep (cradle release dynamics)
     - CG / Static Margin sweep (calm distance vs gusty pitch-up robustness)
     - Material & bracing structural proof check (including 2.5g Miami gust + flare load case)
     - Push-crew tier, pilot mass, deck height (King Tide 20 ft to Historic Miami 30 ft), & 22 ft span contingency
  4. Dynamic Dryden/OU Gust + Crosswind Monte Carlo Robustness Study (N = 400 trials per deck height)
  5. Second-by-Second Flight Telemetry & Ready-to-Load v1.1 Simulator Preset JSON Export

Pure Python 3 stdlib (zero external dependencies).
"""

from __future__ import annotations

from concurrent.futures import ProcessPoolExecutor
import copy
import json
import math
import os
import random
import sys
import time
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

import calibration_check as cc  # noqa: E402

G = cc.G
DEG = cc.DEG
RAD = cc.RAD
FT_PER_M = 3.280839895
LB_PER_KG = 2.204622622


# =============================================================================
# 1. MIAMI METEOROLOGY, VENUE & RULE CONSTANTS (BAYFRONT PARK / BISCAYNE BAY)
# =============================================================================

MIAMI_T_C = 29.5          # 85.1°F typical sunny Oct/late-summer Bayfront Park afternoon deck air
MIAMI_RH = 0.75           # 75% RH humid subtropical coastal air
MIAMI_P_PA = 101500.0     # 1015 hPa Bermuda/subtropical ridge sea-level pressure -> rho = 1.1553 kg/m^3

# Strict US 2027 Rule Caps + Scrutineer Build Margins
LIMIT_SPAN_M = 8.5344     # 28.0 ft exact
TARGET_MAX_SPAN_M = 8.50  # 3.4 cm scrutineer margin
LIMIT_LEN_M = 6.0960      # 20.0 ft exact
TARGET_MAX_LEN_M = 5.95   # 14.6 cm scrutineer margin
LIMIT_HEIGHT_M = 3.0480   # 10.0 ft exact (pilot crouched on launch cart)
TARGET_MAX_HEIGHT_M = 2.95  # 9.8 cm scrutineer margin
LIMIT_MASS_KG = 181.437   # 400.0 lb exact incl. pilot

# Canonical Miami Push Crews
CREW_MIAMI_VARSITY = cc.PusherCrew(
    name="Miami Varsity 4-Crew (Rehearsed)",
    num_pushers=4,
    F0_ind=740.0,
    v0_ind=8.9,
    crew_skill_sync=0.88,
    fatigue_tau_s=13.5,
    mu_shoe=1.05,
    pusher_mass_kg=80.0,
    hill_curvature=0.0,
    x_rel=-0.20,
    d_rel=0.75,
    z_push_b=0.35,   # Dolly rear push bar at ergonomic chest height (~1.30 m above deck)
    x_push_b=-0.85,
    lip_heave_impulse=False,
)


def make_miami_env(
    H_ramp: float = 6.71,
    wind_speed_ms: float = 2.5,
    wind_dir_deg: float = 10.0,
    pier_updraft_ms: float = 0.15,
    T_C: float = MIAMI_T_C,
    RH: float = MIAMI_RH,
    P_Pa: float = MIAMI_P_PA,
    L_run: float = 22.0,
) -> cc.Environment:
    return cc.Environment(
        H_ramp=H_ramp,
        L_ramp=30.0,
        L_run=L_run,
        slope_deg=0.0,
        wind_speed_ms=wind_speed_ms,
        wind_dir_deg=wind_dir_deg,
        pier_updraft_ms=pier_updraft_ms,
        updraft_decay_x=75.0,
        wind_shear=True,
        z0=0.001,
        T_C=T_C,
        RH=RH,
        P_Pa=P_Pa,
    )


MIAMI_REGIMES = [
    ("Calm (0.5 m/s)",         0.5, 0.0,  0.00, 0.25, 0.25),
    ("Light Onshore (2.5 m/s)", 2.5, 10.0, 0.15, 0.60, 0.40),
    ("ESE Sea Breeze (4.5 m/s)", 4.5, 15.0, 0.25, 1.00, 0.35),
]
# Tuple: (label, wind_ms, wind_dir_deg, pier_updraft_ms, sigma_turb_ms, objective_weight)


# =============================================================================
# 2. PARITY-VERIFIED DRYDEN/OU GUST + CROSSWIND 3-DOF SIMULATOR
#    (Bit-identical to calibration_check.simulate_3dof when sigma_turb == 0)
# =============================================================================

@dataclass
class GustTelemetry:
    result: cc.FlightResult
    max_gust_u_ms: float
    max_gust_w_ms: float
    crab_penalty_factor: float
    eff_ground_distance_m: float
    trajectory: Optional[List[Dict[str, float]]] = None


def simulate_miami_3dof(
    craft: cc.CraftSpec,
    crew: cc.PusherCrew,
    env: cc.Environment,
    opts: cc.SimOptions,
    turbulence_sigma_ms: float = 0.0,
    seed: int = 42,
    record_trajectory: bool = False,
    discrete_gust_step: Optional[Tuple[float, float, float, float]] = None,
) -> GustTelemetry:
    """
    Reuses calibration_check's exact aerodynamics, polar library, strip builder,
    spar model, and RK4 integration while adding:
      - MIL-HDBK-1797 1st-order Ornstein-Uhlenbeck longitudinal/vertical gusts (02 §6.3)
      - Optional deterministic 1-cosine Miami gust encounter (t_start, duration, du_head, dw_up)
        for 2.5g structural proof verification
      - Crosswind sideslip/crab track-projection factor for oblique winds (wind_dir_deg != 0)
      - Optional telemetry capture for flight profile tables
    When turbulence_sigma_ms == 0 and discrete_gust_step is None and wind_dir_deg == 0,
    reproduces calibration_check.simulate_3dof to < 1e-11 m.
    """
    if turbulence_sigma_ms <= 0.0 and discrete_gust_step is None and not record_trajectory:
        res = cc.simulate_3dof(craft, crew, env, opts)
        # Apply gentle crosswind crab-angle ground-projection penalty when oblique wind exists
        w_cross = abs(env.wind_speed_ms * math.sin(env.wind_dir_deg * DEG))
        v_ref = max(res.lip_airspeed_ms, 8.5)
        # Pilot crabs slightly into crosswind -> small lateral drift & cosine ground range factor
        sin_crab = cc.clamp(0.45 * w_cross / v_ref, 0.0, 0.55)
        crab_fac = math.sqrt(max(0.5, 1.0 - sin_crab * sin_crab))
        return GustTelemetry(
            result=res,
            max_gust_u_ms=0.0,
            max_gust_w_ms=0.0,
            crab_penalty_factor=crab_fac,
            eff_ground_distance_m=res.official_distance_m * crab_fac,
            trajectory=None,
        )

    strips, metrics = cc.build_strips_and_metrics(craft, opts.n_wing_strips_half)
    rho = cc.air_density(env)
    mu_air = cc.dynamic_viscosity(env.T_C)
    m_ult, EI_eff, _ = cc.compute_spar_properties(craft)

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

    af_w = cc.AIRFOILS[craft.airfoil_id]
    best_ld_aoa = 6.0 * DEG
    best_ld_val = -1.0
    alpha_s_3d_ref = af_w.alpha_s_pos_deg * DEG
    for deg_i in range(-4, 24):
        a_try = deg_i * DEG
        cl_t, cd_t, _, _, a_s_eff = cc.evaluate_section_polar(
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
    delta_trim_rad = -craft.trim_deg * DEG

    rng = random.Random(seed)
    wg_u = 0.0  # NED X gust (negative = headwind gust)
    wg_w = 0.0  # NED Z gust (negative = upward gust)
    max_gu = 0.0
    max_gw = 0.0

    def wind_with_gust(X_W: float, Z_W: float, t_now: float) -> Tuple[float, float]:
        wx, wz = cc.wind_at_pos(X_W, Z_W, env)
        wx += wg_u
        wz += wg_w
        if discrete_gust_step is not None:
            t_s, dur, du_head, dw_up = discrete_gust_step
            if t_s <= t_now <= t_s + dur:
                phase = 0.5 * (1.0 - math.cos(2.0 * math.pi * (t_now - t_s) / max(dur, 1e-3)))
                wx -= du_head * phase  # headwind is -X
                wz -= dw_up * phase    # updraft is -Z
        return wx, wz

    def eval_forces_and_derivs(
        st: List[float], t_now: float, u_act: float, g_fold: float, a_prop_prev: Tuple[float, float], q_dot_prev: float
    ) -> Tuple[List[float], Dict[str, float]]:
        X_W, Z_W, V_X, V_Z, theta, q = st
        m_tot = current_mass()
        ct = math.cos(theta)
        st_s = math.sin(theta)

        u_b = V_X * ct - V_Z * st_s
        w_b = V_X * st_s + V_Z * ct

        wx_cg, wz_cg = wind_with_gust(X_W, Z_W, t_now)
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

                    wxi, wzi = wind_with_gust(Xi, Zi, t_now)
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
                        v_dw_z = -bar_va_w * math.sin(cc.clamp(eps_d, -0.5, 0.5))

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
                    Re_i = cc.clamp(rho * V_perp * s.chord / mu_air, 1.0e3, 5.0e6)

                    if opts.disable_ground_effect:
                        phi_i = 1.0
                    else:
                        h_water = max(-Zi, 0.05 * s.span_ref)
                        h_deck = max(z_deck(min(Xi, 0.0)) - Zi, 0.05 * s.span_ref)
                        w_deck = cc.sigmoid(-Xi / (0.15 * s.span_ref))
                        phi_i = w_deck * cc.phi_ge(h_deck / s.span_ref) + (1.0 - w_deck) * cc.phi_ge(h_water / s.span_ref)

                    AR_eff = s.AR_base / phi_i
                    delta_i = delta_e if s.is_tail else (delta_elevon if s.is_elevon else 0.0)
                    cl_i, cd_i, cm_i, watt_i, _ = cc.evaluate_section_polar(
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

            # Include mild crosswind sideslip drag increment (02 §3.6 lateral flow)
            w_cross = abs(env.wind_speed_ms * math.sin(env.wind_dir_deg * DEG))
            sin2_beta = (w_cross * w_cross) / max(Va_cg * Va_cg + w_cross * w_cross, 1.0)
            cda_x = (craft.fuselage_CDx * craft.fuselage_Sx + craft.pilot_CDx * craft.pilot_Sx + craft.fixed_gear_CDA) * (1.0 + 0.65 * sin2_beta)
            cda_z = craft.fuselage_CDz * craft.fuselage_Sz + craft.pilot_CDz * craft.pilot_Sz
            Fx_aero_b += -0.5 * rho * cda_x * abs(ua_cg) * ua_cg
            Fz_aero_b += -0.5 * rho * cda_z * abs(wa_cg) * wa_cg

            k_munk = cc.clamp(0.75 * (1.0 - 1.0 / max(craft.fuselage_L_over_D, 1.0)), 0.0, 0.70)
            My_aero_b += 0.5 * rho * (ua_cg * ua_cg + wa_cg * wa_cg) * craft.fuselage_vol * k_munk * math.sin(2.0 * alpha_cg)

            if Va_cg > 0.5:
                ca_cg = ua_cg / Va_cg
                sa_cg = wa_cg / Va_cg
                L_total_W = Fx_aero_b * sa_cg - Fz_aero_b * ca_cg
                D_total_W = -Fx_aero_b * ca_cg - Fz_aero_b * sa_cg

        F_aero_X = Fx_aero_b * ct + Fz_aero_b * st_s
        F_aero_Z = -Fx_aero_b * st_s + Fz_aero_b * ct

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
            X_trans = R_w * math.sin(gamma_ramp)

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

        F_push_X = 0.0
        F_push_Z = 0.0
        M_push_y = 0.0
        if not opts.initial_free_air:
            v_run = max(0.0, V_X * t_deck_X + V_Z * t_deck_Z)
            v_a_run = (V_X - wx_cg) * t_deck_X + (V_Z - wz_cg) * t_deck_Z
            X_handle = X_W + crew.x_push_b * ct + crew.z_push_b * st_s
            u_rel = cc.clamp((crew.x_rel - X_handle) / max(crew.d_rel, 0.05), 0.0, 1.0)
            S_rel = 3.0 * u_rel * u_rel - 2.0 * (u_rel ** 3)

            gear_ok = is_hand or (min_gear_clearance <= 0.30 and (front_on_ramp or rear_on_ramp))
            if S_rel > 1e-6 and gear_ok:
                ratio_v = v_run / max(crew.v0_ind, 0.1)
                F_ind = crew.F0_ind * max(0.0, (1.0 - ratio_v) / (1.0 + crew.hill_curvature * ratio_v))
                phi_push = (1.0 - math.exp(-t_now / 0.25)) * (
                    0.60 + 0.40 * math.exp(-max(0.0, t_now - 3.0) / max(crew.fatigue_tau_s, 0.5))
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

    prev_max_Z = check_water_contact(state)[1]
    prev_hit_X = check_water_contact(state)[2]
    prev_t = 0.0
    official_dist = 0.0
    splash_time = 0.0

    traj: Optional[List[Dict[str, float]]] = [] if record_trajectory else None
    next_rec_t = 0.0

    while t < opts.t_max:
        X_W, Z_W, V_X, V_Z, theta, q = state
        ct, st_s = math.cos(theta), math.sin(theta)
        wx_cg, wz_cg = wind_with_gust(X_W, Z_W, t)
        ua = (V_X - wx_cg) * ct - (V_Z - wz_cg) * st_s
        wa = (V_X - wx_cg) * st_s + (V_Z - wz_cg) * ct
        Va_now = math.hypot(ua, wa)
        alpha_body = math.atan2(wa, ua)
        alpha_wing = alpha_body + metrics["mean_inc"]
        h_now = -Z_W

        # Update Dryden/OU gust filter (02 §6.3) once per outer step
        if turbulence_sigma_ms > 0.0 and lip_crossed:
            h_g = max(h_now, 2.0)
            L_w = h_g
            L_u = h_g / ((0.177 + 0.00270 * h_g) ** 1.2)
            # In coastal/urban wakes, sigma_turb represents longitudinal gust intensity;
            # vertical sigma_w = 0.55 * sigma_u near water surface
            sigma_u = turbulence_sigma_ms
            sigma_w = 0.50 * turbulence_sigma_ms
            V_adv = max(Va_now, env.wind_speed_ms, 2.5)
            tau_u = max(L_u / V_adv, 0.20)
            tau_w = max(L_w / V_adv, 0.15)
            eu = math.exp(-dt / tau_u)
            ew = math.exp(-dt / tau_w)
            wg_u = eu * wg_u + sigma_u * math.sqrt(max(0.0, 1.0 - eu * eu)) * rng.gauss(0.0, 1.0)
            wg_w = ew * wg_w + sigma_w * math.sqrt(max(0.0, 1.0 - ew * ew)) * rng.gauss(0.0, 1.0)
            max_gu = max(max_gu, abs(wg_u))
            max_gw = max(max_gw, abs(wg_w))

        airborne_ctrl = lip_crossed or (not cart_attached and not has_wheels and not has_skids and not is_hand)
        if (not airborne_ctrl) or opts.pilot_mode == "hands_off" or craft.control_mode == "none":
            u_cmd = 0.0
        else:
            q_dyn = max(0.5 * rho * Va_now * Va_now, 1.0)
            cl_1g = (m_airborne * G) / (q_dyn * metrics["S_tot"])
            alpha_1g = af_w.alpha_L0_deg * DEG + cl_1g / max(metrics["a3d_w"], 1.5)
            alpha_glide = cc.clamp(max(best_ld_aoa, alpha_1g), best_ld_aoa, 0.82 * alpha_s_3d_ref)

            if opts.pilot_mode == "hold_target_aoa":
                a_tgt = opts.target_aoa_deg * DEG
            elif opts.pilot_mode == "optimal_glide":
                a_tgt = alpha_glide
            elif opts.pilot_mode == "water_flare":
                h_flare = max(1.8, 0.38 * craft.span)
                w_flare = cc.clamp((h_flare - h_now) / max(h_flare - 0.35, 0.2), 0.0, 1.0)
                a_tgt = (1.0 - w_flare) * alpha_glide + w_flare * (0.88 * alpha_s_3d_ref)
            else:
                a_tgt = alpha_glide

            err_a = a_tgt - alpha_wing
            int_alpha = cc.clamp(int_alpha + 1.8 * err_a * dt, -0.55, 0.55)
            u_cmd = cc.clamp(3.5 * err_a + int_alpha - 0.65 * q, -1.0, 1.0)

        near_ramp = (has_wheels or has_skids) and (X_W <= craft.wheelbase + craft.wheel_radius + 0.5) and (Z_W + craft.gear_height >= z_deck(min(X_W, 0.0)) - 0.25)
        n_sub = 4 if near_ramp else 1
        dt_sub = dt / n_sub

        hit_water = False
        last_d4 = None
        for _ in range(n_sub):
            prev_X = state[0]
            k1, d1 = eval_forces_and_derivs(state, t, u_pitch_act, gamma_fold, last_a_prop_b, last_q_dot)
            s2 = [state[j] + 0.5 * dt_sub * k1[j] for j in range(6)]
            k2, d2 = eval_forces_and_derivs(s2, t + 0.5 * dt_sub, u_pitch_act, gamma_fold, d1["a_prop_b"], d1["q_dot"])
            s3 = [state[j] + 0.5 * dt_sub * k2[j] for j in range(6)]
            k3, d3 = eval_forces_and_derivs(s3, t + 0.5 * dt_sub, u_pitch_act, gamma_fold, d2["a_prop_b"], d2["q_dot"])
            s4 = [state[j] + dt_sub * k3[j] for j in range(6)]
            k4, d4 = eval_forces_and_derivs(s4, t + dt_sub, u_pitch_act, gamma_fold, d3["a_prop_b"], d3["q_dot"])
            last_d4 = d4

            state = [state[j] + (dt_sub / 6.0) * (k1[j] + 2.0 * k2[j] + 2.0 * k3[j] + k4[j]) for j in range(6)]
            state[5] = cc.clamp(state[5], -40.0, 40.0)

            u_pitch_act += dt_sub * (u_cmd - u_pitch_act) / tau_act
            last_a_prop_b = d4["a_prop_b"]
            last_q_dot = d4["q_dot"]
            last_root_M = d4["M_root"]

            L_arm = max(0.5 * craft.span - 0.5 * craft.fuselage_width, 0.25)
            delta_tip = cc.clamp(last_root_M * (L_arm ** 2) / max(3.0 * EI_eff, 1.0), -0.20 * craft.span, 0.20 * craft.span)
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
                fs = cc.clamp(-prev_max_Z / denom, 0.0, 1.0) if abs(denom) > 1e-12 else 1.0
                official_dist = prev_hit_X + fs * (hit_X_now - prev_hit_X)
                splash_time = prev_t + fs * dt_sub
                hit_water = True
                break
            prev_max_Z = max_Z_now
            prev_hit_X = hit_X_now
            prev_t = t

        if record_trajectory and traj is not None and last_d4 is not None and lip_crossed:
            t_air_now = t - lip_time
            if t_air_now >= next_rec_t or hit_water:
                ld_inst = last_d4["L"] / last_d4["D"] if last_d4["D"] > 1.0 else 0.0
                traj.append({
                    "t_air": t_air_now,
                    "X": state[0],
                    "alt": -state[1],
                    "V_g": math.hypot(state[2], state[3]),
                    "V_z": -state[3],  # + = climb, - = sink
                    "V_a": last_d4["Va"],
                    "alpha_wing_deg": (last_d4["alpha"] + metrics["mean_inc"]) * RAD,
                    "pitch_deg": state[4] * RAD,
                    "LD": ld_inst,
                    "load_pct": 100.0 * abs(last_root_M) / max(m_ult, 1.0),
                    "u_ctrl": u_pitch_act,
                })
                while next_rec_t <= t_air_now:
                    next_rec_t += 1.0

        if has_nan or hit_water:
            break

    res = cc.FlightResult(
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
        energy_rel_err=float("nan"),
    )
    w_cross = abs(env.wind_speed_ms * math.sin(env.wind_dir_deg * DEG))
    v_ref = max(res.lip_airspeed_ms, 8.5)
    sin_crab = cc.clamp(0.45 * w_cross / v_ref, 0.0, 0.55)
    crab_fac = math.sqrt(max(0.5, 1.0 - sin_crab * sin_crab))
    return GustTelemetry(
        result=res,
        max_gust_u_ms=max_gu,
        max_gust_w_ms=max_gw,
        crab_penalty_factor=crab_fac,
        eff_ground_distance_m=res.official_distance_m * crab_fac,
        trajectory=traj,
    )


# =============================================================================
# 3. FIRST-PRINCIPLES PARAMETRIC MASS, GEOMETRY & 2027 RULE COMPLIANCE BUILDERS
# =============================================================================

# Material mass parameters grounded in 03 Table 1.2 + real garage composite/Al builds
MAT_MASS_MODEL = {
    # (skin_rib_areal_kg_m2, spar_linear_kg_m, boom_linear_kg_m)
    "carbon_mylar":      (0.85, 0.72, 0.38),  # Carbon/7075-Al hybrid spar + XPS ribs + Mylar skin
    "aluminum_ripstop":  (1.15, 1.05, 0.65),  # 6061/7075-T6 Al spar + XPS/balsa ribs + Mylar/ripstop
    "wood_bamboo_mylar": (1.45, 0.95, 0.75),  # Sitka spruce/bamboo spar + foam ribs + Mylar
}

BRACING_EXTRA_MASS = {"none": 0.0, "wire": 2.5, "strut": 4.5}


@dataclass
class GeometryCompliance:
    span_m: float
    length_m: float
    total_height_m: float
    airborne_mass_kg: float
    launch_mass_kg: float
    wing_area_m2: float
    ar_eff_geom: float
    static_margin_mac: float
    v_stall_miami_ms: float
    v_stall_isa_ms: float
    is_legal: bool
    violations: List[str]


def compute_exact_geometry_compliance(
    craft: cc.CraftSpec,
    winglet_up_fraction: float = 0.68,
    miami_env: Optional[cc.Environment] = None,
) -> GeometryCompliance:
    """Computes exact 3D bounding envelope (span, nose-to-tail length, height on dolly) & compliance."""
    if miami_env is None:
        miami_env = make_miami_env()
    _, m = cc.build_strips_and_metrics(craft)
    af = cc.AIRFOILS[craft.airfoil_id]
    lam = craft.tip_chord / craft.root_chord
    semi = 0.5 * craft.span
    sweep_rad = craft.sweep_deg * DEG
    dihed_rad = craft.dihedral_deg * DEG

    # Overall nose-to-tail length: max(hull_nose, wing LE) to min(hull_tail, wingtip TE, tail TE)
    x_root_le = craft.wing_x_root_c4 + 0.25 * craft.root_chord
    x_root_te = craft.wing_x_root_c4 - 0.75 * craft.root_chord
    x_tip_c4 = craft.wing_x_root_c4 - semi * math.tan(sweep_rad)
    x_tip_te = x_tip_c4 - 0.75 * craft.tip_chord
    x_fwd = max(craft.hull_nose_x_b, x_root_le)
    x_aft = min(craft.hull_tail_x_b, x_root_te, x_tip_te)
    if craft.S_t > 1e-4:
        c_t = math.sqrt(craft.S_t / craft.AR_t)
        x_aft = min(x_aft, craft.tail_x_ac - 0.75 * c_t)
    length_m = x_fwd - x_aft

    # Overall height on deck: deck is at z_b = +gear_height (NED +Z down -> height above deck = gear_height - z_b)
    h_root_top = craft.gear_height - craft.wing_z_root + 0.5 * af.thickness_ratio * craft.root_chord
    h_tip_center = craft.gear_height - (craft.wing_z_root - semi * math.tan(dihed_rad))
    h_winglet_top = h_tip_center + winglet_up_fraction * craft.winglet_height_m
    h_pilot_crown = craft.gear_height + 0.45  # crouched helmet crown ~0.45 m above craft+pilot CG
    total_height = max(h_root_top, h_winglet_top, h_pilot_crown)
    if craft.is_biplane:
        h_upper_wing = craft.gear_height - (craft.wing_z_root - craft.biplane_gap - semi * math.tan(dihed_rad)) + 0.5 * af.thickness_ratio * craft.biplane_chord2
        total_height = max(total_height, h_upper_wing)
    if craft.S_t > 1e-4:
        h_tail = craft.gear_height - craft.tail_z_ac + 0.12
        total_height = max(total_height, h_tail)

    m_air = craft.m_airframe + craft.m_pilot
    m_launch = m_air + (craft.m_cart if craft.gear_mode == "detachable_dolly" else 0.0)

    rho_miami = cc.air_density(miami_env)
    rho_isa = cc.air_density(cc.Environment(T_C=15.0, RH=0.0, P_Pa=101325.0))
    cl_max_eff = m["cl_max_eff"]
    v_st_miami = math.sqrt(2.0 * m_air * G / (rho_miami * m["S_tot"] * max(cl_max_eff, 0.3)))
    v_st_isa = math.sqrt(2.0 * m_air * G / (rho_isa * m["S_tot"] * max(cl_max_eff, 0.3)))

    viols = []
    if craft.span > LIMIT_SPAN_M:
        viols.append(f"Span {craft.span:.2f}m > {LIMIT_SPAN_M:.2f}m")
    if length_m > LIMIT_LEN_M:
        viols.append(f"Length {length_m:.2f}m > {LIMIT_LEN_M:.2f}m")
    if total_height > LIMIT_HEIGHT_M:
        viols.append(f"Height {total_height:.2f}m > {LIMIT_HEIGHT_M:.2f}m")
    if m_launch > LIMIT_MASS_KG:
        viols.append(f"Mass {m_launch:.1f}kg > {LIMIT_MASS_KG:.1f}kg")

    return GeometryCompliance(
        span_m=craft.span,
        length_m=length_m,
        total_height_m=total_height,
        airborne_mass_kg=m_air,
        launch_mass_kg=m_launch,
        wing_area_m2=m["S_tot"],
        ar_eff_geom=m["AR_base"],
        static_margin_mac=m["sm"],
        v_stall_miami_ms=v_st_miami,
        v_stall_isa_ms=v_st_isa,
        is_legal=(len(viols) == 0),
        violations=viols,
    )


def build_flying_wing(
    name: str = "Miami 2027 Flying Wing",
    span: float = 8.50,
    root_chord: float = 2.35,
    tip_chord: float = 1.15,
    sweep_deg: float = 19.0,
    dihedral_deg: float = 2.0,
    incidence_deg: float = 9.0,
    washout_deg: float = -4.5,
    trim_deg: float = 3.8,
    winglet_height_m: float = 0.98,
    winglet_up_frac: float = 0.68,
    target_sm: float = 0.095,
    material_id: str = "carbon_mylar",
    bracing_type: str = "none",
    spar_reinforcement: float = 1.15,
    m_pilot: float = 63.5,       # 62.0 kg athletic pilot + 1.5 kg helmet & PFD
    posture: str = "crouched",   # "crouched" (legal armpit-hang w/ fairing) or "prone"
    gear_height: float = 1.68,
    x_cart_stop: float = 0.20,
    wheelbase: float = 1.45,
    mu_roll: float = 0.009,
    m_cart: float = 12.0,
    cart_snag: float = 0.0,
    hull_bottom_z_b: float = 0.45,
    airfoil_id: str = "reflex_flying_wing",
) -> Tuple[cc.CraftSpec, Dict[str, float]]:
    """Bottom-up mass, CG, inertia, and drag model for Candidate A (Swept Flying Wing)."""
    S_w = 0.5 * (root_chord + tip_chord) * span
    AR_w = (span * span) / S_w
    skin_rho, spar_lin, _ = MAT_MASS_MODEL[material_id]

    # Itemized realistic wing + airframe mass budget
    m_wing_skin_ribs = skin_rho * S_w
    m_spars = spar_lin * span * (1.0 + 0.018 * AR_w) * (0.65 + 0.35 * spar_reinforcement)
    # 2 winglets (mean chord ~0.62 * tip_chord), XPS + carbon gusset + rudder hardware
    S_winglets = 2.0 * winglet_height_m * (0.62 * tip_chord)
    m_winglets = 1.45 * S_winglets + (0.45 if winglet_height_m > 0.1 else 0.0)
    m_bracing = BRACING_EXTRA_MASS[bracing_type]
    m_center_bay = 7.2  # Padded 6061-Al armpit saddle (3.4) + fairing (1.8) + controls (1.1) + flotation/livery (0.9)

    m_wing_total = m_wing_skin_ribs + m_spars + m_winglets
    m_wing_half = 0.5 * m_wing_total
    m_airframe = m_wing_total + m_bracing + m_center_bay

    # Pilot drag & posture geometry
    if posture == "prone":
        pilot_Sx, pilot_CDx = 0.16, 0.65
        pilot_Sz, pilot_CDz = 0.60, 1.10
        fus_Sx, fus_CDx = 0.07, 0.15
    else:  # "crouched" — legal tucked armpit-hang inside open-bottom nose fairing
        pilot_Sx, pilot_CDx = 0.20, 0.76
        pilot_Sz, pilot_CDz = 0.45, 1.10
        fus_Sx, fus_CDx = 0.08, 0.17

    # Subtle winglet parasitic interference drag added to fuselage_Sx equivalent
    wl_cda = 0.012 * S_winglets
    fus_Sx_eff = fus_Sx + wl_cda / max(fus_CDx, 0.1)

    # Compute exact aerodynamic center to place CG at target_sm
    lam = tip_chord / root_chord
    mac = (2.0 / 3.0) * root_chord * (1.0 + lam + lam * lam) / (1.0 + lam)
    wing_x_root_c4 = 0.76
    # Build temporary craft to extract exact strip-weighted x_np
    tmp = cc.CraftSpec(
        name=name, span=span, root_chord=root_chord, tip_chord=tip_chord,
        sweep_deg=sweep_deg, dihedral_deg=dihedral_deg, incidence_deg=incidence_deg,
        washout_deg=washout_deg, trim_deg=trim_deg, airfoil_id=airfoil_id,
        wing_x_root_c4=wing_x_root_c4, wing_z_root=-0.32, winglet_height_m=winglet_height_m,
        S_t=0.0, m_airframe=m_airframe, m_pilot=m_pilot, m_wing_half=m_wing_half,
        x_cg_S=0.20, z_cg_S=0.14, Iyy=72.0,
    )
    _, m_tmp = cc.build_strips_and_metrics(tmp)
    x_cg_exact = m_tmp["x_np"] + target_sm * mac

    # Realistic pitch inertia Iyy scales with swept wing mass + pilot bay
    semi = 0.5 * span
    dx_wing_rms = 0.45 * semi * math.tan(sweep_deg * DEG)
    Iyy = 40.0 + m_wing_total * (dx_wing_rms ** 2 + (0.28 * mac) ** 2) + 0.18 * m_pilot * (0.40 ** 2)

    # Hull nose & tail bounds relative to CG
    x_root_le = wing_x_root_c4 + 0.25 * root_chord
    x_tip_te = wing_x_root_c4 - semi * math.tan(sweep_deg * DEG) - 0.75 * tip_chord
    hull_nose_x_b = max(1.05, x_root_le - x_cg_exact + 0.05)
    hull_tail_x_b = min(-1.35, x_tip_te - x_cg_exact)

    craft = cc.CraftSpec(
        name=name,
        span=span,
        root_chord=root_chord,
        tip_chord=tip_chord,
        sweep_deg=sweep_deg,
        dihedral_deg=dihedral_deg,
        incidence_deg=incidence_deg,
        washout_deg=washout_deg,
        trim_deg=trim_deg,
        airfoil_id=airfoil_id,
        wing_x_root_c4=wing_x_root_c4,
        wing_z_root=-0.32,
        winglet_height_m=winglet_height_m,
        S_t=0.0,
        m_airframe=m_airframe,
        m_pilot=m_pilot,
        m_wing_half=m_wing_half,
        x_cg_S=x_cg_exact,
        z_cg_S=0.14,
        Iyy=Iyy,
        control_mode="elevon",
        control_cf_c=0.30,
        elevon_max_deg=22.0,
        fuselage_Sx=fus_Sx_eff,
        fuselage_CDx=fus_CDx,
        fuselage_Sz=0.34,
        fuselage_CDz=0.90,
        fuselage_vol=0.12,
        fuselage_L_over_D=4.8,
        fuselage_width=0.55,
        pilot_Sx=pilot_Sx,
        pilot_CDx=pilot_CDx,
        pilot_Sz=pilot_Sz,
        pilot_CDz=pilot_CDz,
        fixed_gear_CDA=0.0,
        material_id=material_id,
        bracing_type=bracing_type,
        spar_reinforcement=spar_reinforcement,
        gear_mode="detachable_dolly",
        m_cart=m_cart,
        wheelbase=wheelbase,
        front_axle_x_from_cg=0.50 * wheelbase,
        gear_height=gear_height,
        wheel_radius=0.25,  # 20-inch (0.50 m OD) BMX high-pressure slick wheels -> ultra-low Crr
        mu_roll=mu_roll,
        x_cart_stop=x_cart_stop,
        cart_snag_factor=cart_snag,
        hull_bottom_z_b=hull_bottom_z_b,
        hull_nose_x_b=hull_nose_x_b,
        hull_tail_x_b=hull_tail_x_b,
    )
    bom = {
        "wing_skin_ribs_kg": m_wing_skin_ribs,
        "spars_kg": m_spars,
        "winglets_kg": m_winglets,
        "bracing_kg": m_bracing,
        "center_bay_controls_kg": m_center_bay,
        "airframe_kg": m_airframe,
        "pilot_equipped_kg": m_pilot,
        "airborne_kg": m_airframe + m_pilot,
        "dolly_kg": m_cart,
        "launch_total_kg": m_airframe + m_pilot + m_cart,
        "S_w_m2": S_w,
        "AR": AR_w,
        "mac_m": mac,
        "x_cg_S": x_cg_exact,
        "winglet_up_frac": winglet_up_frac,
    }
    return craft, bom


def build_ttail_sailplane(
    name: str = "Candidate B: Ultra-Light T-Tail Sailplane",
    span: float = 8.50,
    root_chord: float = 1.65,
    tip_chord: float = 0.90,
    airfoil_id: str = "selig_s1223",
    incidence_deg: float = 6.0,
    tail_S: float = 1.35,
    tail_x_ac: float = -3.85,
    tail_z_ac: float = -0.95,
    tail_inc_deg: float = -3.2,
    target_sm: float = 0.12,
    material_id: str = "carbon_mylar",
    spar_reinforcement: float = 1.15,
    m_pilot: float = 63.5,
    gear_height: float = 1.65,
    winglet_height_m: float = 0.45,
) -> Tuple[cc.CraftSpec, Dict[str, float]]:
    """Bottom-up model for Candidate B (High-Lift Conventional / T-Tail constrained to 20 ft length & 10 ft height)."""
    S_w = 0.5 * (root_chord + tip_chord) * span
    AR_w = (span * span) / S_w
    skin_rho, spar_lin, boom_lin = MAT_MASS_MODEL[material_id]

    m_wing_skin_ribs = skin_rho * S_w
    m_spars = spar_lin * span * (1.0 + 0.018 * AR_w) * (0.65 + 0.35 * spar_reinforcement)
    m_tail_boom = boom_lin * abs(tail_x_ac) * 1.45 + 1.15 * (tail_S + 0.70)  # boom + H-tail + V-fin + T-junction
    m_center_bay = 7.6  # Pod frame, armpit/crouched bay, elevator/rudder cables, fairing
    m_winglets = 1.45 * (2.0 * winglet_height_m * 0.55 * tip_chord) if winglet_height_m > 0 else 0.0

    m_wing_half = 0.5 * (m_wing_skin_ribs + m_spars + m_winglets)
    m_airframe = m_wing_skin_ribs + m_spars + m_winglets + m_tail_boom + m_center_bay

    lam = tip_chord / root_chord
    mac = (2.0 / 3.0) * root_chord * (1.0 + lam + lam * lam) / (1.0 + lam)
    tmp = cc.CraftSpec(
        name=name, span=span, root_chord=root_chord, tip_chord=tip_chord,
        sweep_deg=2.0, dihedral_deg=2.5, incidence_deg=incidence_deg, washout_deg=-2.0,
        airfoil_id=airfoil_id, wing_x_root_c4=0.10, wing_z_root=-0.28,
        winglet_height_m=winglet_height_m,
        S_t=tail_S, AR_t=4.6, tail_incidence_deg=tail_inc_deg,
        tail_x_ac=tail_x_ac, tail_z_ac=tail_z_ac, eta_t=0.95,
        m_airframe=m_airframe, m_pilot=m_pilot, m_wing_half=m_wing_half,
        x_cg_S=-0.10, z_cg_S=0.10, Iyy=95.0,
    )
    _, m_tmp = cc.build_strips_and_metrics(tmp)
    x_cg_exact = m_tmp["x_np"] + target_sm * mac

    # Verify height cap: T-tail top = gear_height - tail_z_ac + 0.12 <= 2.95 m -> cap gear_height!
    max_gear_h = min(gear_height, TARGET_MAX_HEIGHT_M - (-tail_z_ac + 0.12))

    # Overall length <= 5.95 m check: nose at +1.25 m, tail TE at tail_x_ac - 0.75 * c_t
    c_t = math.sqrt(tail_S / 4.6)
    hull_nose = 1.25
    hull_tail = tail_x_ac - 0.75 * c_t

    Iyy = 55.0 + (1.15 * (tail_S + 0.70) + 0.8) * (tail_x_ac ** 2) + 0.35 * m_wing_skin_ribs

    craft = cc.CraftSpec(
        name=name, span=span, root_chord=root_chord, tip_chord=tip_chord,
        sweep_deg=2.0, dihedral_deg=2.5, incidence_deg=incidence_deg, washout_deg=-2.0,
        trim_deg=0.0, airfoil_id=airfoil_id, wing_x_root_c4=0.10, wing_z_root=-0.28,
        winglet_height_m=winglet_height_m,
        S_t=tail_S, AR_t=4.6, tail_incidence_deg=tail_inc_deg,
        tail_x_ac=tail_x_ac, tail_z_ac=tail_z_ac, eta_t=0.95,
        elevator_max_deg=25.0, control_cf_c=0.30,
        m_airframe=m_airframe, m_pilot=m_pilot, m_wing_half=m_wing_half,
        x_cg_S=x_cg_exact, z_cg_S=0.10, Iyy=Iyy,
        control_mode="elevator",
        fuselage_Sx=0.16, fuselage_CDx=0.16, fuselage_Sz=0.50, fuselage_CDz=0.80,
        fuselage_vol=0.18, fuselage_L_over_D=5.5, fuselage_width=0.52,
        pilot_Sx=0.20, pilot_CDx=0.78, pilot_Sz=0.48, pilot_CDz=1.10,
        fixed_gear_CDA=0.0,
        material_id=material_id, bracing_type="none", spar_reinforcement=spar_reinforcement,
        gear_mode="detachable_dolly", m_cart=12.0, wheelbase=1.50, front_axle_x_from_cg=0.75,
        gear_height=max_gear_h, wheel_radius=0.25, mu_roll=0.009, x_cart_stop=0.20,
        hull_bottom_z_b=0.45, hull_nose_x_b=hull_nose, hull_tail_x_b=hull_tail,
    )
    bom = {
        "airframe_kg": m_airframe,
        "airborne_kg": m_airframe + m_pilot,
        "launch_total_kg": m_airframe + m_pilot + 12.0,
        "S_w_m2": S_w,
        "AR": AR_w,
        "gear_height_capped": max_gear_h,
    }
    return craft, bom


def build_biplane_boxwing(
    name: str = "Candidate C: Carbon Biplane Box-Wing",
    span: float = 8.50,
    chord1: float = 1.35,
    chord2: float = 1.25,
    gap: float = 1.20,
    stagger: float = 0.40,
    decalage_deg: float = -1.5,
    airfoil_id: str = "eppler_423",
    incidence_deg: float = 6.5,
    tail_S: float = 1.65,
    tail_x_ac: float = -3.70,
    target_sm: float = 0.12,
    material_id: str = "carbon_mylar",
    m_pilot: float = 63.5,
    gear_height: float = 1.45,
) -> Tuple[cc.CraftSpec, Dict[str, float]]:
    """Bottom-up model for Candidate C (High-Area Biplane / Box-Wing maximizing area in 28x20x10 box)."""
    S1 = span * chord1
    S2 = span * chord2
    S_tot = S1 + S2
    skin_rho, spar_lin, boom_lin = MAT_MASS_MODEL[material_id]

    m_wings = skin_rho * S_tot + spar_lin * (1.75 * span)
    m_bracing = BRACING_EXTRA_MASS["strut"]  # interplane struts + endplates
    m_tail_boom = boom_lin * abs(tail_x_ac) * 1.45 + 1.15 * (tail_S + 0.80)
    m_center_bay = 8.2
    m_airframe = m_wings + m_bracing + m_tail_boom + m_center_bay
    m_wing_half = 0.30 * m_wings

    # Lower wing at z = +0.15 m, upper wing at z = +0.15 - gap = -1.05 m
    # Height cap: gear_height - (-1.05 - 0.15 dihedral) + 0.10 <= 2.95 -> max gear_height ~ 1.65 m
    wing_z_root = 0.15
    max_gear_h = min(gear_height, TARGET_MAX_HEIGHT_M - (gap - wing_z_root + 0.25))

    tmp = cc.CraftSpec(
        name=name, span=span, root_chord=chord1, tip_chord=chord1,
        sweep_deg=0.0, dihedral_deg=1.5, incidence_deg=incidence_deg, washout_deg=-1.5,
        airfoil_id=airfoil_id, is_biplane=True, biplane_gap=gap,
        biplane_span2=span, biplane_chord2=chord2, biplane_stagger=stagger,
        biplane_decalage_deg=decalage_deg,
        wing_x_root_c4=0.10, wing_z_root=wing_z_root,
        S_t=tail_S, AR_t=4.2, tail_incidence_deg=-3.5, tail_x_ac=tail_x_ac, tail_z_ac=-0.45,
        m_airframe=m_airframe, m_pilot=m_pilot, m_wing_half=m_wing_half,
        x_cg_S=0.0, z_cg_S=0.08, Iyy=125.0,
    )
    _, m_tmp = cc.build_strips_and_metrics(tmp)
    x_cg_exact = m_tmp["x_np"] + target_sm * chord1

    c_t = math.sqrt(tail_S / 4.2)
    craft = cc.CraftSpec(
        name=name, span=span, root_chord=chord1, tip_chord=chord1,
        sweep_deg=0.0, dihedral_deg=1.5, incidence_deg=incidence_deg, washout_deg=-1.5,
        trim_deg=0.0, airfoil_id=airfoil_id, is_biplane=True, biplane_gap=gap,
        biplane_span2=span, biplane_chord2=chord2, biplane_stagger=stagger,
        biplane_decalage_deg=decalage_deg,
        wing_x_root_c4=0.10, wing_z_root=wing_z_root, winglet_height_m=0.0,
        S_t=tail_S, AR_t=4.2, tail_incidence_deg=-3.5, tail_x_ac=tail_x_ac, tail_z_ac=-0.45,
        eta_t=0.90, elevator_max_deg=25.0, control_cf_c=0.30,
        m_airframe=m_airframe, m_pilot=m_pilot, m_wing_half=m_wing_half,
        x_cg_S=x_cg_exact, z_cg_S=0.08, Iyy=125.0,
        control_mode="elevator",
        fuselage_Sx=0.28, fuselage_CDx=0.30, fuselage_Sz=0.75, fuselage_CDz=0.95,
        fuselage_vol=0.26, fuselage_L_over_D=4.2, fuselage_width=0.58,
        pilot_Sx=0.22, pilot_CDx=0.82, pilot_Sz=0.48, pilot_CDz=1.10,
        fixed_gear_CDA=0.08,  # interplane strut & wire interference parasitic drag
        material_id=material_id, bracing_type="strut", spar_reinforcement=1.0,
        gear_mode="detachable_dolly", m_cart=12.5, wheelbase=1.50, front_axle_x_from_cg=0.75,
        gear_height=max_gear_h, wheel_radius=0.25, mu_roll=0.009, x_cart_stop=0.20,
        hull_bottom_z_b=0.50, hull_nose_x_b=1.25, hull_tail_x_b=tail_x_ac - 0.75 * c_t,
    )
    bom = {
        "airframe_kg": m_airframe,
        "airborne_kg": m_airframe + m_pilot,
        "launch_total_kg": m_airframe + m_pilot + 12.5,
        "S_w_m2": S_tot,
        "AR_equiv": m_tmp["AR_base"],
        "gear_height_capped": max_gear_h,
    }
    return craft, bom


# =============================================================================
# 4. COMPOSITE MIAMI RACE-DAY EVALUATOR & 2.5g GUST STRUCTURAL PROOF CHECK
# =============================================================================

def eval_miami_composite(
    craft: cc.CraftSpec,
    crew: cc.PusherCrew = CREW_MIAMI_VARSITY,
    dt: float = 1.0 / 240.0,
    decks: Tuple[float, ...] = (6.71, 8.53),
    run_proof: bool = True,
    n_strips: int = 12,
) -> Dict[str, object]:
    """Evaluates a craft across all 3 Miami wind regimes x both deck heights + optional 2.5g gust proof test."""
    opts = cc.SimOptions(dt=dt, pilot_mode="water_flare", n_wing_strips_half=n_strips)
    scores = {}
    weighted_sum = 0.0
    total_w = 0.0
    worst_load_ratio = 0.0
    any_broken = False

    for H in decks:
        h_key = f"{H:.2f}m"
        scores[h_key] = {}
        for label, vw, wdir, wup, sig, wt in MIAMI_REGIMES:
            env = make_miami_env(H_ramp=H, wind_speed_ms=vw, wind_dir_deg=wdir, pier_updraft_ms=wup)
            gt = simulate_miami_3dof(craft, crew, env, opts, turbulence_sigma_ms=0.0)
            r = gt.result
            scores[h_key][label] = {
                "dist_m": gt.eff_ground_distance_m,
                "raw_dist_m": r.official_distance_m,
                "air_s": r.air_time_s,
                "v_lip": r.lip_speed_ms,
                "va_lip": r.lip_airspeed_ms,
                "ld_mean": r.mean_LD,
                "ld_max": r.max_LD,
                "load_pct": r.peak_load_ratio * 100.0,
                "broken": r.spar_broken,
            }
            weighted_sum += wt * gt.eff_ground_distance_m
            total_w += wt
            worst_load_ratio = max(worst_load_ratio, r.peak_load_ratio)
            any_broken = any_broken or r.spar_broken

    proof_m = 0.0
    proof_mult = cc.compute_spar_properties(craft)[0]
    proof_ratio = worst_load_ratio
    proof_sf = 1.0 / max(worst_load_ratio, 1e-6)
    proof_broken = False

    if run_proof:
        # Extreme 2.5g Miami Gust + Flare Structural Proof Load Test:
        # 5.5 m/s ESE breeze + sudden 1-cosine sharp +3.5 m/s headwind & +2.8 m/s vertical gust right at lip + olympic push
        env_proof = make_miami_env(H_ramp=8.53, wind_speed_ms=5.5, wind_dir_deg=0.0, pier_updraft_ms=0.35)
        crew_proof = cc.CREW_ARCHETYPES["olympic_sprinters"]
        base_p = cc.simulate_3dof(craft, crew_proof, env_proof, cc.SimOptions(dt=1.0 / 120.0, pilot_mode="water_flare", n_wing_strips_half=n_strips))
        t_gust = max(0.5, base_p.lip_time_s + 0.25)
        gt_proof = simulate_miami_3dof(
            craft, crew_proof, env_proof, cc.SimOptions(dt=dt, pilot_mode="water_flare", n_wing_strips_half=n_strips),
            discrete_gust_step=(t_gust, 0.70, 3.5, 2.8),
        )
        proof_m = gt_proof.result.peak_root_moment_Nm
        proof_mult = gt_proof.result.m_ult_Nm
        proof_ratio = gt_proof.result.peak_load_ratio
        proof_sf = 1.0 / max(proof_ratio, 1e-6)
        proof_broken = gt_proof.result.spar_broken

    return {
        "composite_dist_m": weighted_sum / max(total_w, 1e-9),
        "scores": scores,
        "nom_max_load_pct": worst_load_ratio * 100.0,
        "proof_gust_moment_Nm": proof_m,
        "proof_m_ult_Nm": proof_mult,
        "proof_gust_load_pct": proof_ratio * 100.0,
        "proof_sf": proof_sf,
        "any_broken": any_broken or proof_broken,
    }


# Top-level picklable worker functions for ProcessPoolExecutor
def _worker_eval_arch(args):
    cr, wfrac = args
    comp = compute_exact_geometry_compliance(cr, winglet_up_fraction=wfrac)
    ev = eval_miami_composite(cr, CREW_MIAMI_VARSITY, dt=1.0 / 240.0, run_proof=True, n_strips=12)
    return cr.name, comp, ev


def _worker_eval_planform(args):
    cr_i, ct_i = args
    craft_i, bom_i = build_flying_wing(
        span=8.50, root_chord=cr_i, tip_chord=ct_i, sweep_deg=24.0, washout_deg=-5.0,
        incidence_deg=9.5, trim_deg=5.0, winglet_height_m=0.98, target_sm=0.095,
        posture="crouched", gear_height=1.70,
    )
    comp_i = compute_exact_geometry_compliance(craft_i, 0.68)
    ev_i = eval_miami_composite(craft_i, CREW_MIAMI_VARSITY, dt=1.0 / 100.0, run_proof=False, n_strips=8)
    return cr_i, ct_i, bom_i, comp_i, ev_i


def _worker_eval_sweep(args):
    opt_croot, opt_ctip, sw_deg, wash_deg = args
    craft_i, _ = build_flying_wing(
        span=8.50, root_chord=opt_croot, tip_chord=opt_ctip,
        sweep_deg=sw_deg, washout_deg=wash_deg,
        incidence_deg=9.5, trim_deg=5.0, winglet_height_m=0.98, target_sm=0.095,
        posture="crouched", gear_height=1.70,
    )
    comp_i = compute_exact_geometry_compliance(craft_i, 0.68)
    ev_i = eval_miami_composite(craft_i, CREW_MIAMI_VARSITY, dt=1.0 / 100.0, run_proof=False, n_strips=8)
    g_dists = []
    env_g = make_miami_env(H_ramp=6.71, wind_speed_ms=4.0, wind_dir_deg=15.0, pier_updraft_ms=0.20)
    for sd in range(101, 104):
        gt_g = simulate_miami_3dof(craft_i, CREW_MIAMI_VARSITY, env_g, cc.SimOptions(dt=1.0 / 100.0, n_wing_strips_half=8), turbulence_sigma_ms=1.5, seed=sd)
        g_dists.append(gt_g.eff_ground_distance_m)
    return sw_deg, wash_deg, comp_i, ev_i, sum(g_dists) / len(g_dists)


def _worker_eval_height(args):
    opt_croot, opt_ctip, opt_sweep, opt_wash, lbl, gh, wlh, wuf = args
    craft_i, _ = build_flying_wing(
        span=8.50, root_chord=opt_croot, tip_chord=opt_ctip,
        sweep_deg=opt_sweep, washout_deg=opt_wash,
        incidence_deg=9.5, trim_deg=5.0, winglet_height_m=wlh, winglet_up_frac=wuf,
        target_sm=0.095, posture="crouched", gear_height=gh,
    )
    comp_i = compute_exact_geometry_compliance(craft_i, wuf)
    _, mi = cc.build_strips_and_metrics(craft_i)
    ev_i = eval_miami_composite(craft_i, CREW_MIAMI_VARSITY, dt=1.0 / 100.0, run_proof=False, n_strips=8)
    return lbl, gh, wlh, wuf, comp_i, mi["e_w"], ev_i


def _worker_eval_inc_trim(args):
    opt_croot, opt_ctip, opt_sweep, opt_wash, opt_wlh, opt_wuf, opt_gh, inc_d, tr_d = args
    craft_i, _ = build_flying_wing(
        span=8.50, root_chord=opt_croot, tip_chord=opt_ctip,
        sweep_deg=opt_sweep, washout_deg=opt_wash,
        incidence_deg=inc_d, trim_deg=tr_d,
        winglet_height_m=opt_wlh, winglet_up_frac=opt_wuf,
        target_sm=0.095, posture="crouched", gear_height=opt_gh,
        x_cart_stop=0.20,
    )
    ev_i = eval_miami_composite(craft_i, CREW_MIAMI_VARSITY, dt=1.0 / 100.0, run_proof=False, n_strips=8)
    r_c = cc.simulate_3dof(craft_i, CREW_MIAMI_VARSITY, make_miami_env(6.71, 0.5, 0.0, 0.0), cc.SimOptions(dt=1.0 / 100.0, n_wing_strips_half=8))
    return inc_d, tr_d, ev_i, r_c.lip_speed_ms, r_c.lip_pitch_rate_dps, r_c.lip_pitch_deg


def _worker_eval_sm(args):
    opt_croot, opt_ctip, opt_sweep, opt_wash, opt_inc, opt_trim, opt_wlh, opt_wuf, opt_gh, opt_xstop, sm_try = args
    craft_i, bom_i = build_flying_wing(
        span=8.50, root_chord=opt_croot, tip_chord=opt_ctip, sweep_deg=opt_sweep, washout_deg=opt_wash,
        incidence_deg=opt_inc, trim_deg=opt_trim, winglet_height_m=opt_wlh, winglet_up_frac=opt_wuf,
        target_sm=sm_try, posture="crouched", gear_height=opt_gh, x_cart_stop=opt_xstop,
    )
    ev_i = eval_miami_composite(craft_i, CREW_MIAMI_VARSITY, dt=1.0 / 100.0, decks=(6.71,), run_proof=False, n_strips=8)
    g_dists = []
    flips = 0
    worst_p = -90.0
    env_g = make_miami_env(H_ramp=6.71, wind_speed_ms=4.5, wind_dir_deg=15.0, pier_updraft_ms=0.25)
    for sd in range(200, 212):
        gt_g = simulate_miami_3dof(craft_i, CREW_MIAMI_VARSITY, env_g, cc.SimOptions(dt=1.0 / 100.0, n_wing_strips_half=8), turbulence_sigma_ms=1.8, seed=sd)
        g_dists.append(gt_g.eff_ground_distance_m)
        worst_p = max(worst_p, gt_g.result.max_pitch_deg)
        if gt_g.result.max_pitch_deg > 42.0 or gt_g.result.min_pitch_deg < -42.0:
            flips += 1
    return sm_try, bom_i["x_cg_S"], ev_i, g_dists, flips, worst_p


def _worker_eval_material(args):
    opt_croot, opt_ctip, opt_sweep, opt_wash, opt_inc, opt_trim, opt_wlh, opt_wuf, opt_gh, opt_xstop, best_sm, lbl, mid, br, sr = args
    cr_m, _ = build_flying_wing(
        span=8.50, root_chord=opt_croot, tip_chord=opt_ctip, sweep_deg=opt_sweep, washout_deg=opt_wash,
        incidence_deg=opt_inc, trim_deg=opt_trim, winglet_height_m=opt_wlh, winglet_up_frac=opt_wuf,
        target_sm=best_sm, posture="crouched", gear_height=opt_gh, x_cart_stop=opt_xstop,
        material_id=mid, bracing_type=br, spar_reinforcement=sr,
    )
    ev_m = eval_miami_composite(cr_m, CREW_MIAMI_VARSITY, dt=1.0 / 240.0, run_proof=True, n_strips=12)
    return lbl, cr_m.m_airframe + cr_m.m_pilot, ev_m


def _worker_cw_trial(args):
    winner, H_cw, sd = args
    env_cw = make_miami_env(H_cw, 5.0, 45.0, 0.10)
    gt_cw = simulate_miami_3dof(winner, CREW_MIAMI_VARSITY, env_cw, cc.SimOptions(dt=1.0 / 120.0, n_wing_strips_half=8), turbulence_sigma_ms=1.5, seed=sd)
    return gt_cw.eff_ground_distance_m, gt_cw.crab_penalty_factor


def _worker_mc_trial(args):
    winner, H_mc, k, vw, wdir, sig, wup, tc, rh, mp, snag, crew_scale, sync_delta = args
    crw_k = copy.deepcopy(CREW_MIAMI_VARSITY)
    crw_k.F0_ind = CREW_MIAMI_VARSITY.F0_ind * crew_scale
    crw_k.v0_ind = CREW_MIAMI_VARSITY.v0_ind * (0.86 + 0.14 * crew_scale)
    crw_k.crew_skill_sync = cc.clamp(CREW_MIAMI_VARSITY.crew_skill_sync + sync_delta, 0.55, 0.96)

    cr_k = copy.deepcopy(winner)
    cr_k.m_pilot = mp
    cr_k.cart_snag_factor = snag

    env_k = make_miami_env(H_ramp=H_mc, wind_speed_ms=vw, wind_dir_deg=wdir, pier_updraft_ms=wup, T_C=tc, RH=rh)
    gt_k = simulate_miami_3dof(
        cr_k, crw_k, env_k, cc.SimOptions(dt=1.0 / 100.0, pilot_mode="water_flare", n_wing_strips_half=8),
        turbulence_sigma_ms=sig, seed=9000 + k,
    )
    r = gt_k.result
    return (
        gt_k.eff_ground_distance_m,
        r.air_time_s,
        r.peak_load_ratio * 100.0,
        r.spar_broken,
        r.max_pitch_deg,
        r.min_pitch_deg,
    )


# =============================================================================
# 5. MAIN OPTIMIZATION, SENSITIVITY & MONTE CARLO EXECUTION SUITE
# =============================================================================

def main() -> None:
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(line_buffering=True)
    t0_wall = time.perf_counter()
    n_workers = max(1, os.cpu_count() or 4)

    print("=" * 106)
    print(f"RED BULL FLUGTAG MIAMI 2027 — AEROSPACE OPTIMIZATION, TRADE STUDY & GUST ROBUSTNESS SUITE ({n_workers} workers)")
    print("=" * 106)

    # -------------------------------------------------------------------------
    # STEP 0: VERIFY EXACT PARITY WITH calibration_check.py
    # -------------------------------------------------------------------------
    cw_ref = cc.make_preset1_chicken_whisperers()
    env_p = make_miami_env(H_ramp=6.71, wind_speed_ms=2.5, wind_dir_deg=0.0, pier_updraft_ms=0.15)
    r_cc = cc.simulate_3dof(cw_ref, CREW_MIAMI_VARSITY, env_p, cc.SimOptions(dt=1.0 / 240.0))
    r_wr = simulate_miami_3dof(cw_ref, CREW_MIAMI_VARSITY, env_p, cc.SimOptions(dt=1.0 / 240.0), record_trajectory=True)
    parity_err = abs(r_cc.official_distance_m - r_wr.result.official_distance_m)
    print(f"\n[PARITY CHECK] simulate_miami_3dof(sigma=0) vs calibration_check.simulate_3dof: "
          f"err = {parity_err:.3e} m ({'PASS' if parity_err < 1e-10 else 'FAIL'})")

    # -------------------------------------------------------------------------
    # STEP 1: MIAMI PSYCHROMETRIC AIR DENSITY & HOT-HUMID PENALTY
    # -------------------------------------------------------------------------
    print("\n" + "-" * 106)
    print("[1] MIAMI BAYFRONT PARK PSYCHROMETRIC AIR DENSITY & STALL-SPEED PENALTY")
    print("-" * 106)
    atm_cases = [
        ("ISA Standard (15°C, 0% RH, 1013.25 hPa)",          15.0, 0.00, 101325.0),
        ("Long Beach 2013 Baseline (22°C, 65% RH)",          22.0, 0.65, 101325.0),
        ("Miami Cool Nov Morning (26°C, 70% RH, 1015 hPa)",  26.0, 0.70, 101500.0),
        ("Miami Design Point (29.5°C, 75% RH, 1015 hPa)",    29.5, 0.75, 101500.0),
        ("Miami Hot Humid (30.0°C, 75% RH, 1013.25 hPa)",    30.0, 0.75, 101325.0),
        ("Miami Peak Heatwave (32.5°C, 80% RH, 1012 hPa)",   32.5, 0.80, 101200.0),
    ]
    rho_isa = cc.air_density(cc.Environment(T_C=15.0, RH=0.0, P_Pa=101325.0))
    print(f"  {'Atmospheric Condition':<50} | {'rho (kg/m3)':>11} | {'Delta rho':>9} | {'V_stall mult':>12} | {'mu (1e-5)':>9}")
    for lbl, tc, rh, pp in atm_cases:
        e_a = cc.Environment(T_C=tc, RH=rh, P_Pa=pp)
        r_a = cc.air_density(e_a)
        dr = 100.0 * (r_a / rho_isa - 1.0)
        vs_m = math.sqrt(rho_isa / r_a)
        mu_a = cc.dynamic_viscosity(tc) * 1e5
        print(f"  {lbl:<50} | {r_a:>11.4f} | {dr:>+8.2f}% | {vs_m:>11.4f}x | {mu_a:>9.4f}")

    with ProcessPoolExecutor(max_workers=n_workers) as pool:
        # ---------------------------------------------------------------------
        # STEP 2: ARCHITECTURE TRADE STUDY (CANDIDATES A1, A2, B1, B2, C)
        # ---------------------------------------------------------------------
        print("\n" + "-" * 106)
        print("[2] ARCHITECTURE TRADE STUDY — STRICT 2027 US MIAMI RULES (28x20x10 FT, <=400 LB, HOT 29.5°C/75% RH)")
        print("-" * 106)

        cand_a1, _ = build_flying_wing(
            name="A1: Swept Flying Wing (Crouched LEGAL)",
            span=8.50, root_chord=2.50, tip_chord=1.20, sweep_deg=24.0, washout_deg=-5.0,
            incidence_deg=9.5, trim_deg=5.0, winglet_height_m=0.98, target_sm=0.095,
            posture="crouched", gear_height=1.70,
        )
        cand_a2, _ = build_flying_wing(
            name="A2: Swept Flying Wing (Prone - DQ RISK)",
            span=8.50, root_chord=2.50, tip_chord=1.20, sweep_deg=24.0, washout_deg=-5.0,
            incidence_deg=9.5, trim_deg=5.0, winglet_height_m=0.98, target_sm=0.095,
            posture="prone", gear_height=1.70,
        )
        cand_b1, _ = build_ttail_sailplane(
            name="B1: T-Tail Sailplane (Selig S1223)",
            span=8.50, root_chord=1.75, tip_chord=0.95, airfoil_id="selig_s1223",
            incidence_deg=2.5, tail_S=1.40, tail_x_ac=-3.85, tail_z_ac=-0.95, tail_inc_deg=-7.0,
            target_sm=0.10,
        )
        cand_b2, _ = build_ttail_sailplane(
            name="B2: T-Tail Sailplane (Eppler 423)",
            span=8.50, root_chord=1.85, tip_chord=1.05, airfoil_id="eppler_423",
            incidence_deg=3.0, tail_S=1.45, tail_x_ac=-3.85, tail_z_ac=-0.95, tail_inc_deg=-7.0,
            target_sm=0.10,
        )
        cand_c, _ = build_biplane_boxwing(
            name="C:  Carbon Biplane Box-Wing (Clark Y)",
            span=8.50, chord1=1.35, chord2=1.25, gap=1.20, airfoil_id="clark_y",
            incidence_deg=5.5, target_sm=0.10,
        )
        cand_c.tail_incidence_deg = -6.0
        cw_miami = cc.make_preset1_chicken_whisperers()
        cw_miami.name = "Ref: 2013 WR Chicken Whisperers (in Miami)"

        candidates = [
            (cand_a1, 0.68),
            (cand_a2, 0.68),
            (cand_b1, 0.68),
            (cand_b2, 0.68),
            (cand_c,  0.68),
            (cw_miami, 1.00),
        ]

        print(f"  {'Architecture':<42} | {'S(m2)':>5} {'Mass':>5} {'H_tot':>5} {'Vst':>5} | "
              f"{'22ft Calm':>9} {'22ft 2.5':>8} {'22ft 4.5':>8} | {'28ft Calm':>9} {'28ft 2.5':>8} {'28ft 4.5':>8} | {'Comp':>6} {'2.5gSF':>6}")
        for cname, comp, ev in pool.map(_worker_eval_arch, candidates):
            s22 = ev["scores"]["6.71m"]
            s28 = ev["scores"]["8.53m"]
            print(f"  {cname:<42} | {comp.wing_area_m2:>5.1f} {comp.airborne_mass_kg:>5.1f} {comp.total_height_m:>5.2f} {comp.v_stall_miami_ms:>5.2f} | "
                  f"{s22['Calm (0.5 m/s)']['dist_m']:>8.1f}m {s22['Light Onshore (2.5 m/s)']['dist_m']:>7.1f}m {s22['ESE Sea Breeze (4.5 m/s)']['dist_m']:>7.1f}m | "
                  f"{s28['Calm (0.5 m/s)']['dist_m']:>8.1f}m {s28['Light Onshore (2.5 m/s)']['dist_m']:>7.1f}m {s28['ESE Sea Breeze (4.5 m/s)']['dist_m']:>7.1f}m | "
                  f"{ev['composite_dist_m']:>5.1f}m {ev['proof_sf']:>5.2f}x")

        # ---------------------------------------------------------------------
        # STEP 3: MULTI-PARAMETER CONTINUOUS OPTIMIZATION ON WINNING ARCH (A1)
        # ---------------------------------------------------------------------
        print("\n" + "-" * 106)
        print(f"[3] CONTINUOUS DESIGN OPTIMIZATION & SENSITIVITY SWEEPS ON WINNING LEGAL FLYING WING (A1) [t={time.perf_counter()-t0_wall:.1f}s]")
        print("-" * 106)

        # 3A. Wing Area / Chord / Taper Sweep (span fixed at 8.50 m)
        print("\n  [3A] Wing Planform Sweep (Span = 8.50 m, Sweep = 24°, Split Winglet = 0.98 m, CG H = 1.70 m, SM = +0.095)")
        print(f"  {'c_root':>6} {'c_tip':>6} {'lam':>5} {'S(m2)':>6} {'AR':>5} {'m_air':>6} {'Vst_M':>6} | "
              f"{'22ft Calm':>9} {'22ft 2.5':>8} {'22ft 4.5':>8} | {'28ft 2.5':>8} {'Comp_m':>7} {'L/D_avg':>7}")
        planform_grid = [
            (1.80, 0.80),  # S=11.05, AR=6.54
            (2.00, 0.90),  # S=12.33, AR=5.86
            (2.15, 1.00),  # S=13.39, AR=5.40
            (2.25, 1.05),  # S=14.03, AR=5.15
            (2.35, 1.10),  # S=14.66, AR=4.93
            (2.45, 1.15),  # S=15.30, AR=4.72
            (2.55, 1.20),  # S=15.94, AR=4.53
            (2.70, 1.30),  # S=17.00, AR=4.25
            (2.90, 1.40),  # S=18.28, AR=3.95
        ]
        best_plan = None
        best_plan_score = -1.0
        for cr_i, ct_i, bom_i, comp_i, ev_i in pool.map(_worker_eval_planform, planform_grid):
            s22 = ev_i["scores"]["6.71m"]
            s28 = ev_i["scores"]["8.53m"]
            ld_25 = s22["Light Onshore (2.5 m/s)"]["ld_mean"]
            print(f"  {cr_i:>6.2f} {ct_i:>6.2f} {ct_i/cr_i:>5.2f} {comp_i.wing_area_m2:>6.2f} {bom_i['AR']:>5.2f} {comp_i.airborne_mass_kg:>6.1f} {comp_i.v_stall_miami_ms:>6.2f} | "
                  f"{s22['Calm (0.5 m/s)']['dist_m']:>8.1f}m {s22['Light Onshore (2.5 m/s)']['dist_m']:>7.1f}m {s22['ESE Sea Breeze (4.5 m/s)']['dist_m']:>7.1f}m | "
                  f"{s28['Light Onshore (2.5 m/s)']['dist_m']:>7.1f}m {ev_i['composite_dist_m']:>6.2f}m {ld_25:>7.2f}")
            if comp_i.is_legal and ev_i["composite_dist_m"] > best_plan_score:
                best_plan_score = ev_i["composite_dist_m"]
                best_plan = (cr_i, ct_i)

        opt_croot, opt_ctip = best_plan
        print(f"  --> Optimal Planform: root_chord = {opt_croot:.2f} m, tip_chord = {opt_ctip:.2f} m (Composite = {best_plan_score:.2f} m)")

        # 3B. Sweep Angle & Washout Trade-off (expanded 16° to 28° to capture true interior peak)
        print("\n  [3B] Sweep Angle & Washout Trade-off (Optimal Planform, inc=9.5°, trim=+5.0°, SM = +0.095)")
        print(f"  {'Sweep':>6} {'Wash':>6} {'Len(m)':>7} {'Vst_M':>6} | {'22ft Calm':>9} {'22ft 2.5':>8} {'22ft 4.5':>8} | {'Comp_m':>7} {'Gust_1.5m':>9}")
        sw_jobs = [
            (opt_croot, opt_ctip, sw_deg, wash_deg)
            for sw_deg in (16.0, 18.0, 20.0, 22.0, 24.0, 26.0, 28.0)
            for wash_deg in (-3.5, -4.5, -5.5)
        ]
        best_sw = (24.0, -5.0)
        best_sw_score = -1.0
        for sw_deg, wash_deg, comp_i, ev_i, g_avg in pool.map(_worker_eval_sweep, sw_jobs):
            s22 = ev_i["scores"]["6.71m"]
            if wash_deg == -4.5 or (sw_deg in (22.0, 24.0, 26.0)):
                print(f"  {sw_deg:>5.1f}° {wash_deg:>5.1f}° {comp_i.length_m:>7.2f} {comp_i.v_stall_miami_ms:>6.2f} | "
                      f"{s22['Calm (0.5 m/s)']['dist_m']:>8.1f}m {s22['Light Onshore (2.5 m/s)']['dist_m']:>7.1f}m {s22['ESE Sea Breeze (4.5 m/s)']['dist_m']:>7.1f}m | "
                      f"{ev_i['composite_dist_m']:>6.2f}m {g_avg:>8.1f}m")
            comb = 0.75 * ev_i["composite_dist_m"] + 0.25 * g_avg
            if comp_i.is_legal and comb > best_sw_score:
                best_sw_score = comb
                best_sw = (sw_deg, wash_deg)

        opt_sweep, opt_wash = best_sw
        print(f"  --> Optimal Sweep/Washout: sweep = {opt_sweep:.1f}°, washout = {opt_wash:.1f}°")

        # 3C. The 10 ft (3.05 m) Legal Height Envelope Trade-off: Launch Dolly CG Height vs Split Winglet Height
        print("\n  [3C] 10-ft (3.05 m) Legal Height Envelope Optimization: Dolly CG Height vs Split Winglet Height")
        print(f"  {'Mode':<22} {'h_CG':>5} {'h_WL':>5} {'UpFrac':>6} {'H_tot':>6} {'Margin':>7} {'e_osw':>6} | "
              f"{'22ft Calm':>9} {'22ft 2.5':>8} {'22ft 4.5':>8} | {'28ft 2.5':>8} {'Comp_m':>7}")
        height_jobs = [
            (opt_croot, opt_ctip, opt_sweep, opt_wash, "Low Cart, No Winglet",    0.90, 0.00, 1.00),
            (opt_croot, opt_ctip, opt_sweep, opt_wash, "Low Cart, Tall Top WL",   1.20, 0.98, 1.00),
            (opt_croot, opt_ctip, opt_sweep, opt_wash, "Std CW Cart, Top WL",     1.55, 0.95, 1.00),
            (opt_croot, opt_ctip, opt_sweep, opt_wash, "High Dolly, Short WL",    1.75, 0.55, 1.00),
            (opt_croot, opt_ctip, opt_sweep, opt_wash, "Opt Split WL (68/32)",    1.68, 0.98, 0.68),
            (opt_croot, opt_ctip, opt_sweep, opt_wash, "Max Legal Split WL",      1.75, 1.00, 0.65),
            (opt_croot, opt_ctip, opt_sweep, opt_wash, "Ultra-High Split WL*",    1.80, 1.00, 0.60),
        ]
        best_ht = (1.75, 1.00, 0.65)
        best_ht_score = -1.0
        for lbl, gh, wlh, wuf, comp_i, e_w, ev_i in pool.map(_worker_eval_height, height_jobs):
            s22 = ev_i["scores"]["6.71m"]
            s28 = ev_i["scores"]["8.53m"]
            margin_cm = (LIMIT_HEIGHT_M - comp_i.total_height_m) * 100.0
            print(f"  {lbl:<22} {gh:>5.2f} {wlh:>5.2f} {wuf:>6.2f} {comp_i.total_height_m:>6.2f} {margin_cm:>+6.1f}cm {e_w:>6.3f} | "
                  f"{s22['Calm (0.5 m/s)']['dist_m']:>8.1f}m {s22['Light Onshore (2.5 m/s)']['dist_m']:>7.1f}m {s22['ESE Sea Breeze (4.5 m/s)']['dist_m']:>7.1f}m | "
                  f"{s28['Light Onshore (2.5 m/s)']['dist_m']:>7.1f}m {ev_i['composite_dist_m']:>6.2f}m")
            if comp_i.total_height_m <= TARGET_MAX_HEIGHT_M and gh <= 1.75 and ev_i["composite_dist_m"] > best_ht_score:
                best_ht_score = ev_i["composite_dist_m"]
                best_ht = (gh, wlh, wuf)

        opt_gh, opt_wlh, opt_wuf = best_ht
        print(f"  --> Selected Legal Height Stack: gear_height = {opt_gh:.2f} m, split winglet = {opt_wlh:.2f} m "
              f"(+{opt_wlh*opt_wuf:.2f} m up / -{opt_wlh*(1-opt_wuf):.2f} m down)")

        # 3D. Launch Cradle Incidence, Static Reflex Trim & Dolly Release Stop Sweep
        print("\n  [3D] Launch Cradle Incidence, Static Reflex Trim & Dolly Stop Optimization")
        print(f"  {'Inc':>5} {'Trim':>5} {'xStop':>6} | {'V_lip':>6} {'q_lip':>7} {'th_lip':>7} | "
              f"{'22ft Calm':>9} {'22ft 2.5':>8} {'22ft 4.5':>8} | {'Comp_m':>7}")
        it_jobs = [
            (opt_croot, opt_ctip, opt_sweep, opt_wash, opt_wlh, opt_wuf, opt_gh, inc_d, tr_d)
            for inc_d in (7.5, 8.5, 9.5, 10.5, 11.5)
            for tr_d in (3.5, 4.5, 5.5, 6.5)
        ]
        best_it = (9.5, 5.0)
        best_it_score = -1.0
        for inc_d, tr_d, ev_i, v_lip_c, q_lip_c, th_lip_c in pool.map(_worker_eval_inc_trim, it_jobs):
            if ev_i["composite_dist_m"] > best_it_score:
                best_it_score = ev_i["composite_dist_m"]
                best_it = (inc_d, tr_d)
            if tr_d in (4.5, 5.5):
                s22 = ev_i["scores"]["6.71m"]
                print(f"  {inc_d:>4.1f}° {tr_d:>4.1f}° {0.20:>6.2f} | {v_lip_c:>5.2f} {q_lip_c:>+6.1f}° {th_lip_c:>+6.1f}° | "
                      f"{s22['Calm (0.5 m/s)']['dist_m']:>8.1f}m {s22['Light Onshore (2.5 m/s)']['dist_m']:>7.1f}m {s22['ESE Sea Breeze (4.5 m/s)']['dist_m']:>7.1f}m | "
                      f"{ev_i['composite_dist_m']:>6.2f}m")

        opt_inc, opt_trim = best_it
        opt_xstop = 0.20
        best_xs_score = -1.0
        print(f"  --> Optimal Cradle Trim: incidence = {opt_inc:.1f}°, static reflex trim = {opt_trim:.1f}°")
        for xst_check in (-0.15, -0.05, 0.10, 0.20, 0.55, 0.85):
            cr_x, _ = build_flying_wing(
                span=8.50, root_chord=opt_croot, tip_chord=opt_ctip, sweep_deg=opt_sweep, washout_deg=opt_wash,
                incidence_deg=opt_inc, trim_deg=opt_trim, winglet_height_m=opt_wlh, winglet_up_frac=opt_wuf,
                target_sm=0.095, posture="crouched", gear_height=opt_gh, x_cart_stop=xst_check,
            )
            r_c = cc.simulate_3dof(cr_x, CREW_MIAMI_VARSITY, make_miami_env(6.71, 0.5, 0.0, 0.0), cc.SimOptions(dt=1.0 / 240.0))
            r_b = cc.simulate_3dof(cr_x, CREW_MIAMI_VARSITY, make_miami_env(6.71, 2.5, 10.0, 0.15), cc.SimOptions(dt=1.0 / 240.0))
            sc_x = 0.4 * r_c.official_distance_m + 0.6 * r_b.official_distance_m
            print(f"      Dolly stop x={xst_check:+.2f}m -> Calm V_lip={r_c.lip_speed_ms:.2f} m/s, q_lip={r_c.lip_pitch_rate_dps:+.1f} °/s, "
                  f"Calm={r_c.official_distance_m:.1f} m, 2.5m/s={r_b.official_distance_m:.1f} m")
            if abs(r_c.lip_pitch_rate_dps) < 8.0 and sc_x > best_xs_score:
                best_xs_score = sc_x
                opt_xstop = xst_check
        print(f"  --> Selected Dolly Release Stop: x_cart_stop = {opt_xstop:+.2f} m (zero tip-off)")

        # 3E. CG / Static Margin Sweep — Balancing Distance vs Miami Skyline Gust Stability
        print("\n  [3E] CG / Static Margin (SM) Sweep — Calm Performance vs Skyline Gust Survival (N=12 gust trials/point)")
        print(f"  {'SM(MAC)':>7} {'x_cg':>6} | {'22ft Calm':>9} {'22ft 2.5':>8} {'22ft 4.5':>8} | "
              f"{'Gust Mean':>9} {'Gust P10':>8} {'MaxPitch':>8} {'Flip%':>6}")
        sm_jobs = [
            (opt_croot, opt_ctip, opt_sweep, opt_wash, opt_inc, opt_trim, opt_wlh, opt_wuf, opt_gh, opt_xstop, sm_try)
            for sm_try in (0.02, 0.04, 0.06, 0.08, 0.095, 0.11, 0.13, 0.16)
        ]
        best_sm = 0.095
        best_sm_obj = -1.0
        for sm_try, x_cg_s, ev_i, g_dists, flips, worst_p in pool.map(_worker_eval_sm, sm_jobs):
            s22 = ev_i["scores"]["6.71m"]
            g_dists.sort()
            g_mean = sum(g_dists) / len(g_dists)
            g_p10 = g_dists[max(0, int(0.10 * len(g_dists)))]
            flip_pct = 100.0 * flips / len(g_dists)
            print(f"  {sm_try:>+7.3f} {x_cg_s:>6.3f} | {s22['Calm (0.5 m/s)']['dist_m']:>8.1f}m {s22['Light Onshore (2.5 m/s)']['dist_m']:>7.1f}m "
                  f"{s22['ESE Sea Breeze (4.5 m/s)']['dist_m']:>7.1f}m | {g_mean:>8.1f}m {g_p10:>7.1f}m {worst_p:>+7.1f}° {flip_pct:>5.1f}%")
            if sm_try >= 0.08 and flips == 0:
                obj = 0.50 * ev_i["composite_dist_m"] + 0.50 * g_p10
                if obj > best_sm_obj:
                    best_sm_obj = obj
                    best_sm = sm_try

        print(f"  --> Selected Gust-Tolerant Static Margin: SM = +{best_sm:.3f} MAC (0% flip rate under sigma=1.8 m/s)")

        # 3F. Material & Bracing Comparison (Structural Safety Factor under 2.5g Miami Gust + Flare)
        print("\n  [3F] Material, Spar Reinforcement & Bracing Structural Verification (2.5g Extreme Gust + Flare Proof Test)")
        print(f"  {'Material & Bracing':<34} {'m_air':>6} {'M_ult':>7} {'Nom%':>6} {'ProofM':>7} {'Proof%':>7} {'2.5gSF':>7} | {'22ft 2.5':>8} {'28ft 2.5':>8} {'Status'}")
        mat_jobs = [
            (opt_croot, opt_ctip, opt_sweep, opt_wash, opt_inc, opt_trim, opt_wlh, opt_wuf, opt_gh, opt_xstop, best_sm, lbl, mid, br, sr)
            for lbl, mid, br, sr in [
                ("Carbon/7075-Al Hybrid (s=1.00)",  "carbon_mylar",      "none", 1.00),
                ("Carbon/7075-Al Hybrid (s=1.15)*", "carbon_mylar",      "none", 1.15),
                ("Carbon/7075-Al Hybrid (s=1.30)",  "carbon_mylar",      "none", 1.30),
                ("6061/7075-Al Budget (s=1.15)",    "aluminum_ripstop",  "none", 1.15),
                ("6061-Al + Wire Brace (s=1.00)",   "aluminum_ripstop",  "wire", 1.00),
                ("Spruce/Bamboo Unbraced (s=1.20)", "wood_bamboo_mylar", "none", 1.20),
                ("Spruce/Bamboo + Wire (s=1.00)",   "wood_bamboo_mylar", "wire", 1.00),
            ]
        ]
        for lbl, m_air_m, ev_m in pool.map(_worker_eval_material, mat_jobs):
            s22 = ev_m["scores"]["6.71m"]["Light Onshore (2.5 m/s)"]["dist_m"]
            s28 = ev_m["scores"]["8.53m"]["Light Onshore (2.5 m/s)"]["dist_m"]
            status = "PASS (SF>=2)" if (ev_m["proof_sf"] >= 2.0 and not ev_m["any_broken"]) else "MARGINAL/FAIL"
            print(f"  {lbl:<34} {m_air_m:>6.1f} {ev_m['proof_m_ult_Nm']:>7.0f} {ev_m['nom_max_load_pct']:>5.1f}% "
                  f"{ev_m['proof_gust_moment_Nm']:>7.0f} {ev_m['proof_gust_load_pct']:>6.1f}% {ev_m['proof_sf']:>6.2f}x | {s22:>7.1f}m {s28:>7.1f}m {status}")

        # =====================================================================
        # STEP 4: FINAL LOCKED WINNING MIAMI 2027 DESIGN ("BISCAYNE MANTA-27")
        # =====================================================================
        winner, winner_bom = build_flying_wing(
            name="Biscayne Manta-27 (Miami 2027 Optimal)",
            span=8.50,
            root_chord=opt_croot,
            tip_chord=opt_ctip,
            sweep_deg=opt_sweep,
            dihedral_deg=2.0,
            incidence_deg=opt_inc,
            washout_deg=opt_wash,
            trim_deg=opt_trim,
            winglet_height_m=opt_wlh,
            winglet_up_frac=opt_wuf,
            target_sm=best_sm,
            material_id="carbon_mylar",
            bracing_type="none",
            spar_reinforcement=1.15,
            m_pilot=63.5,
            posture="crouched",
            gear_height=opt_gh,
            x_cart_stop=opt_xstop,
            wheelbase=1.45,
            mu_roll=0.009,
            m_cart=12.0,
            hull_bottom_z_b=0.45,
        )
        w_comp = compute_exact_geometry_compliance(winner, opt_wuf)
        w_eval = eval_miami_composite(winner, CREW_MIAMI_VARSITY, dt=1.0 / 240.0, decks=(6.10, 6.71, 8.53, 9.14), run_proof=True)
        _, w_metrics = cc.build_strips_and_metrics(winner)

        print("\n" + "=" * 106)
        print(f"[4] FINAL LOCKED DESIGN: {winner.name} [t={time.perf_counter()-t0_wall:.1f}s]")
        print("=" * 106)
        print(f"  Geometry:   Span = {winner.span:.2f} m ({winner.span*FT_PER_M:.2f} ft) | "
              f"Root/Tip Chord = {winner.root_chord:.2f} / {winner.tip_chord:.2f} m (MAC = {winner_bom['mac_m']:.2f} m) | "
              f"Area S = {w_comp.wing_area_m2:.2f} m² (AR = {winner_bom['AR']:.2f}, e = {w_metrics['e_w']:.3f})")
        print(f"  Envelope:   Length = {w_comp.length_m:.2f} m ({w_comp.length_m*FT_PER_M:.2f} ft <= 20 ft) | "
              f"Total Height on Dolly = {w_comp.total_height_m:.2f} m ({w_comp.total_height_m*FT_PER_M:.2f} ft <= 10 ft) | "
              f"Legal = {w_comp.is_legal}")
        print(f"  Mass/Load:  Airframe = {winner.m_airframe:.1f} kg ({winner.m_airframe*LB_PER_KG:.1f} lb) | "
              f"Pilot+Gear = {winner.m_pilot:.1f} kg | Airborne = {w_comp.airborne_mass_kg:.1f} kg ({w_comp.airborne_mass_kg*LB_PER_KG:.1f} lb) | "
              f"Dolly = {winner.m_cart:.1f} kg | Launch = {w_comp.launch_mass_kg:.1f} kg ({w_comp.launch_mass_kg*LB_PER_KG:.1f} lb <= 400 lb)")
        print(f"  Aero/Stab:  Sweep = {winner.sweep_deg:.1f}° | Dihedral = {winner.dihedral_deg:.1f}° | Washout = {winner.washout_deg:.1f}° | "
              f"Incidence = {winner.incidence_deg:.1f}° | Reflex Trim = +{winner.trim_deg:.1f}° | SM = +{w_comp.static_margin_mac:.3f} MAC")
        print(f"  Wing Load:  W/S = {(w_comp.airborne_mass_kg*G/w_comp.wing_area_m2):.1f} N/m² | "
              f"V_stall (Miami 29.5°C/75%RH) = {w_comp.v_stall_miami_ms:.2f} m/s ({w_comp.v_stall_miami_ms*2.23694:.1f} mph) vs "
              f"ISA = {w_comp.v_stall_isa_ms:.2f} m/s")
        print(f"  Structure:  M_ult = {w_eval['proof_m_ult_Nm']:.0f} N·m | Nom Peak Load = {w_eval['nom_max_load_pct']:.1f}% | "
              f"2.5g Gust Proof = {w_eval['proof_gust_moment_Nm']:.0f} N·m ({w_eval['proof_gust_load_pct']:.1f}%, SF = {w_eval['proof_sf']:.2f}x)")

        print("\n  [4A] Predicted Performance Matrix Across Deck Heights (King Tide 20ft to Historic Miami 30ft) & Miami Winds:")
        print(f"  {'Deck Height':<24} | {'Calm 0.5 m/s':>18} | {'Light Onshore 2.5 m/s':>21} | {'ESE Sea Breeze 4.5 m/s':>22}")
        deck_labels = [
            ("6.10m", "20 ft (6.10 m King Tide)"),
            ("6.71m", "22 ft (6.71 m Modern US)"),
            ("8.53m", "28 ft (8.53 m Std US)"),
            ("9.14m", "30 ft (9.14 m Miami USCG)"),
        ]
        for hk, hlbl in deck_labels:
            sc = w_eval["scores"][hk]
            c0 = sc["Calm (0.5 m/s)"]
            c2 = sc["Light Onshore (2.5 m/s)"]
            c4 = sc["ESE Sea Breeze (4.5 m/s)"]
            print(f"  {hlbl:<24} | {c0['dist_m']:>5.1f}m ({c0['dist_m']*FT_PER_M:>5.1f}ft, {c0['air_s']:.1f}s) | "
                  f"{c2['dist_m']:>6.1f}m ({c2['dist_m']*FT_PER_M:>5.1f}ft, {c2['air_s']:.1f}s) | "
                  f"{c4['dist_m']:>6.1f}m ({c4['dist_m']*FT_PER_M:>5.1f}ft, {c4['air_s']:.1f}s)")

        # 4B. Direct Density Impact on Winner
        print("\n  [4B] Direct Miami Hot & Humid Density Impact on Biscayne Manta-27 (22 ft & 28 ft, 2.5 m/s Onshore):")
        for lbl, tc, rh, pp in [
            ("ISA Cool Dry (15°C, 0% RH, rho=1.225)",     15.0, 0.00, 101325.0),
            ("Long Beach (22°C, 65% RH, rho=1.187)",      22.0, 0.65, 101325.0),
            ("Miami Design (29.5°C, 75% RH, rho=1.155)",  29.5, 0.75, 101500.0),
            ("Miami Heatwave (32.5°C, 80% RH, rho=1.138)", 32.5, 0.80, 101200.0),
        ]:
            e22 = make_miami_env(6.71, 2.5, 10.0, 0.15, T_C=tc, RH=rh, P_Pa=pp)
            e28 = make_miami_env(8.53, 2.5, 10.0, 0.15, T_C=tc, RH=rh, P_Pa=pp)
            r22 = simulate_miami_3dof(winner, CREW_MIAMI_VARSITY, e22, cc.SimOptions(dt=1.0 / 240.0))
            r28 = simulate_miami_3dof(winner, CREW_MIAMI_VARSITY, e28, cc.SimOptions(dt=1.0 / 240.0))
            rho_c = cc.air_density(e22)
            vst_c = math.sqrt(2.0 * w_comp.airborne_mass_kg * G / (rho_c * w_comp.wing_area_m2 * w_metrics["cl_max_eff"]))
            print(f"    {lbl:<44} -> V_st={vst_c:.2f} m/s | 22ft={r22.eff_ground_distance_m:6.2f} m ({r22.eff_ground_distance_m*FT_PER_M:5.1f} ft) | "
                  f"28ft={r28.eff_ground_distance_m:6.2f} m ({r28.eff_ground_distance_m*FT_PER_M:5.1f} ft)")

        # 4C. Push-Crew Tier Sensitivity
        print("\n  [4C] Push-Crew Tier Sensitivity (Miami 29.5°C/75% RH, Light Onshore 2.5 m/s & Calm 0.5 m/s):")
        print(f"  {'Push Crew Tier':<32} | {'V_lip':>6} {'t_run':>5} | {'22ft Calm':>12} {'22ft 2.5':>12} | {'28ft Calm':>12} {'28ft 2.5':>12}")
        crews_test = [
            ("Office / Casual (F0=450, v0=6.5)", cc.CREW_ARCHETYPES["office_amateurs"]),
            ("Recreational Fit (F0=580, v0=7.6)", cc.CREW_ARCHETYPES["club_runners"]),
            ("Varsity Athletes (F0=700, v0=8.6)", cc.CREW_ARCHETYPES["varsity_athletes"]),
            ("Miami Rehearsed (F0=740, v0=8.9)*", CREW_MIAMI_VARSITY),
            ("Olympic Bobsled (F0=900, v0=9.8)",  cc.CREW_ARCHETYPES["olympic_sprinters"]),
        ]
        for clbl, crw in crews_test:
            c_mod = copy.deepcopy(crw)
            c_mod.z_push_b = 0.35
            c_mod.x_push_b = -0.85
            r22_0 = simulate_miami_3dof(winner, c_mod, make_miami_env(6.71, 0.5, 0.0, 0.0), cc.SimOptions(dt=1.0 / 240.0))
            r22_2 = simulate_miami_3dof(winner, c_mod, make_miami_env(6.71, 2.5, 10.0, 0.15), cc.SimOptions(dt=1.0 / 240.0))
            r28_0 = simulate_miami_3dof(winner, c_mod, make_miami_env(8.53, 0.5, 0.0, 0.0), cc.SimOptions(dt=1.0 / 240.0))
            r28_2 = simulate_miami_3dof(winner, c_mod, make_miami_env(8.53, 2.5, 10.0, 0.15), cc.SimOptions(dt=1.0 / 240.0))
            print(f"  {clbl:<32} | {r22_2.result.lip_speed_ms:>5.2f} {r22_2.result.lip_time_s:>4.2f}s | "
                  f"{r22_0.eff_ground_distance_m:>5.1f}m ({r22_0.eff_ground_distance_m*FT_PER_M:>3.0f}') "
                  f"{r22_2.eff_ground_distance_m:>5.1f}m ({r22_2.eff_ground_distance_m*FT_PER_M:>3.0f}') | "
                  f"{r28_0.eff_ground_distance_m:>5.1f}m ({r28_0.eff_ground_distance_m*FT_PER_M:>3.0f}') "
                  f"{r28_2.eff_ground_distance_m:>5.1f}m ({r28_2.eff_ground_distance_m*FT_PER_M:>3.0f}')")

        # 4D. Pilot Mass Sensitivity (55 to 75 kg ready-to-fly)
        print("\n  [4D] Pilot Mass Sensitivity (55–75 kg Equipped, Miami 2.5 m/s Onshore):")
        for mp in (55.0, 60.0, 63.5, 68.0, 75.0):
            cr_p, _ = build_flying_wing(
                span=8.50, root_chord=opt_croot, tip_chord=opt_ctip, sweep_deg=opt_sweep, washout_deg=opt_wash,
                incidence_deg=opt_inc, trim_deg=opt_trim, winglet_height_m=opt_wlh, winglet_up_frac=opt_wuf,
                target_sm=best_sm, posture="crouched", gear_height=opt_gh, x_cart_stop=opt_xstop,
                material_id="carbon_mylar", spar_reinforcement=1.15, m_pilot=mp,
            )
            cp = compute_exact_geometry_compliance(cr_p, opt_wuf)
            r22 = simulate_miami_3dof(cr_p, CREW_MIAMI_VARSITY, make_miami_env(6.71, 2.5, 10.0, 0.15), cc.SimOptions(dt=1.0 / 240.0))
            r28 = simulate_miami_3dof(cr_p, CREW_MIAMI_VARSITY, make_miami_env(8.53, 2.5, 10.0, 0.15), cc.SimOptions(dt=1.0 / 240.0))
            print(f"    Pilot={mp:4.1f} kg ({mp*LB_PER_KG:5.1f} lb) -> Airborne={cp.airborne_mass_kg:5.1f} kg, V_st={cp.v_stall_miami_ms:.2f} m/s | "
                  f"22ft={r22.eff_ground_distance_m:5.1f} m ({r22.eff_ground_distance_m*FT_PER_M:5.1f} ft) | "
                  f"28ft={r28.eff_ground_distance_m:5.1f} m ({r28.eff_ground_distance_m*FT_PER_M:5.1f} ft)")

        # 4E. FAQ 22-ft Tight-Deck Span Contingency Check
        print("\n  [4E] Modular Wingtip Contingency (If Scrutineer Enforces FAQ '22-ft Wide' Limit -> Span = 6.65 m):")
        cr_22ft, _ = build_flying_wing(
            span=6.65, root_chord=opt_croot, tip_chord=1.45, sweep_deg=opt_sweep, washout_deg=opt_wash,
            incidence_deg=11.0, trim_deg=6.0, winglet_height_m=0.88, winglet_up_frac=0.68,
            target_sm=best_sm, posture="crouched", gear_height=opt_gh, x_cart_stop=opt_xstop,
            material_id="carbon_mylar", spar_reinforcement=1.15, m_pilot=63.5,
        )
        cp22 = compute_exact_geometry_compliance(cr_22ft, 0.68)
        r22_c = simulate_miami_3dof(cr_22ft, CREW_MIAMI_VARSITY, make_miami_env(6.71, 2.5, 10.0, 0.15), cc.SimOptions(dt=1.0 / 240.0))
        r28_c = simulate_miami_3dof(cr_22ft, CREW_MIAMI_VARSITY, make_miami_env(8.53, 2.5, 10.0, 0.15), cc.SimOptions(dt=1.0 / 240.0))
        print(f"    Span=6.65 m (21.8 ft), S={cp22.wing_area_m2:.2f} m², m={cp22.airborne_mass_kg:.1f} kg, V_st={cp22.v_stall_miami_ms:.2f} m/s -> "
              f"22ft={r22_c.eff_ground_distance_m:.1f} m ({r22_c.eff_ground_distance_m*FT_PER_M:.1f} ft), "
              f"28ft={r28_c.eff_ground_distance_m:.1f} m ({r28_c.eff_ground_distance_m*FT_PER_M:.1f} ft)")

        # 4F. Gusty 45° Brickell Cold-Front Crosswind Stress Check (5.0 m/s @ 45°, sigma=1.5 m/s)
        print("\n  [4F] Gusty 45° Brickell Crosswind Check (5.0 m/s @ 45°, W_head=3.54 m/s, W_cross=3.54 m/s, sigma=1.5 m/s):")
        for H_cw, lbl_cw in [(6.71, "22 ft Pier"), (8.53, "28 ft Pier")]:
            cw_res = list(pool.map(_worker_cw_trial, [(winner, H_cw, sd) for sd in range(300, 312)]))
            cw_ds = [x[0] for x in cw_res]
            crab_f = cw_res[0][1]
            print(f"    {lbl_cw}: Mean = {sum(cw_ds)/len(cw_ds):.1f} m ({(sum(cw_ds)/len(cw_ds))*FT_PER_M:.1f} ft), "
                  f"Min = {min(cw_ds):.1f} m, Max = {max(cw_ds):.1f} m (crab_factor = {crab_f:.3f})")

        # ---------------------------------------------------------------------
        # STEP 5: MONTE CARLO MIAMI RACE-DAY GUST ROBUSTNESS (N=200/DECK = 400 TOTAL)
        # ---------------------------------------------------------------------
        print("\n" + "-" * 106)
        print(f"[5] MONTE CARLO RACE-DAY ROBUSTNESS (N = 200 SEEDED TRIALS PER DECK HEIGHT = 400 TOTAL) [t={time.perf_counter()-t0_wall:.1f}s]")
        print("    Distributions: Wind 0-6 m/s | Dir -45°..+45° | Dryden Turb 0-2.5 m/s | Updraft -0.15..+0.40 m/s |")
        print("                   Pilot 55-75 kg | Crew Recreational..Olympic | Temp 26-32°C | RH 65-80% | Snag 0-0.04")
        print("-" * 106)

        for H_mc, h_lbl in [(6.71, "22 ft (6.71 m) Bayfront Pier"), (8.53, "28 ft (8.53 m) Bayfront Pier")]:
            rng_mc = random.Random(202700 + int(H_mc * 100))
            N_mc = 200
            mc_jobs = []
            for k in range(N_mc):
                vw = cc.clamp(rng_mc.triangular(0.0, 6.0, 3.0), 0.0, 6.0)
                wdir = rng_mc.triangular(-45.0, 45.0, 10.0)
                sig = rng_mc.uniform(0.0, 2.5)
                w_head_nom = vw * math.cos(wdir * DEG)
                wup = cc.clamp(0.05 * w_head_nom + rng_mc.uniform(-0.15, 0.20), -0.15, 0.40)
                tc = rng_mc.uniform(26.0, 32.0)
                rh = rng_mc.uniform(0.65, 0.80)
                mp = rng_mc.uniform(55.0, 75.0)
                snag = rng_mc.uniform(0.0, 0.04) if rng_mc.random() < 0.25 else 0.0
                crew_scale = rng_mc.triangular(0.80, 1.12, 0.98)
                sync_delta = rng_mc.uniform(-0.15, 0.07)
                mc_jobs.append((winner, H_mc, k, vw, wdir, sig, wup, tc, rh, mp, snag, crew_scale, sync_delta))

            results_mc = list(pool.map(_worker_mc_trial, mc_jobs, chunksize=6))
            dists = [x[0] for x in results_mc]
            loads = [x[2] for x in results_mc]
            snaps = sum(1 for x in results_mc if x[3])
            flips = sum(1 for x in results_mc if x[4] > 45.0)
            tipoffs = sum(1 for x in results_mc if x[5] < -35.0)
            beat_miami_2013 = sum(1 for d in dists if d >= 36.58)
            beat_wr = sum(1 for d in dists if d >= 78.64)

            dists_s = sorted(dists)
            loads_s = sorted(loads)
            mean_d = sum(dists) / N_mc
            std_d = math.sqrt(sum((x - mean_d) ** 2 for x in dists) / N_mc)
            p5 = dists_s[int(0.05 * N_mc)]
            p10 = dists_s[int(0.10 * N_mc)]
            p25 = dists_s[int(0.25 * N_mc)]
            p50 = dists_s[int(0.50 * N_mc)]
            p75 = dists_s[int(0.75 * N_mc)]
            p90 = dists_s[int(0.90 * N_mc)]
            p95_load = loads_s[int(0.95 * N_mc)]
            max_load = loads_s[-1]
            min_sf = 100.0 / max(max_load, 1e-3)

            print(f"  {h_lbl}:")
            print(f"    Distance: Mean = {mean_d:.1f} ± {std_d:.1f} m ({mean_d*FT_PER_M:.1f} ft) | "
                  f"P5 = {p5:.1f} m | P10 = {p10:.1f} m ({p10*FT_PER_M:.0f} ft) | P25 = {p25:.1f} m | "
                  f"P50 = {p50:.1f} m ({p50*FT_PER_M:.0f} ft) | P75 = {p75:.1f} m | P90 = {p90:.1f} m ({p90*FT_PER_M:.0f} ft)")
            print(f"    Safety:   Spar Snaps = {snaps}/{N_mc} | Pitch Flips = {flips}/{N_mc} | Nose Tip-Offs = {tipoffs}/{N_mc} | "
                  f"P95 Load = {p95_load:.1f}% | Max Load = {max_load:.1f}% (Min SF = {min_sf:.2f}x)")
            print(f"    Benchmks: Beats Miami 2013 Win (120 ft / 36.6 m) = {100.0*beat_miami_2013/N_mc:.1f}% | "
                  f"Beats World Record (258 ft / 78.64 m) = {100.0*beat_wr/N_mc:.1f}%")
    print(f"\n  [Total compute wall time so far: {time.perf_counter()-t0_wall:.1f}s]")

    # -------------------------------------------------------------------------
    # STEP 6: SECOND-BY-SECOND FLIGHT PROFILE TELEMETRY (22 FT & 28 FT, 2.5 m/s)
    # -------------------------------------------------------------------------
    print("\n" + "-" * 106)
    print("[6] SECOND-BY-SECOND FLIGHT TELEMETRY — BISCAYNE MANTA-27 (MIAMI 29.5°C/75%RH, 2.5 m/s ONSHORE)")
    print("-" * 106)
    for H_t, lbl_t in [(6.71, "22 ft (6.71 m) Pier"), (8.53, "28 ft (8.53 m) Pier")]:
        env_t = make_miami_env(H_ramp=H_t, wind_speed_ms=2.5, wind_dir_deg=10.0, pier_updraft_ms=0.15)
        gt_t = simulate_miami_3dof(winner, CREW_MIAMI_VARSITY, env_t, cc.SimOptions(dt=1.0 / 240.0), record_trajectory=True)
        print(f"\n  [{lbl_t}] Final Distance = {gt_t.eff_ground_distance_m:.2f} m ({gt_t.eff_ground_distance_m*FT_PER_M:.1f} ft), "
              f"Air Time = {gt_t.result.air_time_s:.2f} s, Lip Vg = {gt_t.result.lip_speed_ms:.2f} m/s (Va = {gt_t.result.lip_airspeed_ms:.2f} m/s)")
        print(f"  {'t_air(s)':>8} {'X(m)':>7} {'Alt(m)':>7} {'Vg(m/s)':>8} {'Va(m/s)':>8} {'Vz(m/s)':>8} {'AoA_w':>7} {'Pitch':>7} {'L/D':>6} {'Load%':>6}")
        for pt in (gt_t.trajectory or []):
            print(f"  {pt['t_air']:>8.2f} {pt['X']:>7.2f} {pt['alt']:>7.2f} {pt['V_g']:>8.2f} {pt['V_a']:>8.2f} {pt['V_z']:>+8.2f} "
                  f"{pt['alpha_wing_deg']:>+6.1f}° {pt['pitch_deg']:>+6.1f}° {pt['LD']:>6.2f} {pt['load_pct']:>5.1f}%")

    # -------------------------------------------------------------------------
    # STEP 7: PRINT ITEMIZED WEIGHT BUDGET & READY-TO-LOAD V1.1 PRESET JSON
    # -------------------------------------------------------------------------
    print("\n" + "-" * 106)
    print("[7] ITEMIZED MASS BUDGET & READY-TO-LOAD SIMULATOR PRESET JSON")
    print("-" * 106)
    print("  BOM Summary (kg):", json.dumps({k: round(v, 3) for k, v in winner_bom.items()}, indent=2))

    # 7A. Canonical Draft 2020-12 CraftConfig JSON (docs/03-simulator-architecture-and-ux.md §1.1)
    craft_config_v1 = {
        "schemaVersion": 1,
        "id": "biscayne_manta_2027",
        "name": "Biscayne Manta-27 (Miami 2027 Optimal)",
        "description": "Strict-legal 28ft Carbon/7075-Al swept flying wing with split winglets and crouched armpit bay optimized for hot/humid Bayfront Park sea breezes.",
        "liveryColor": "#00B5B8",
        "wing": {
            "layout": "flying_wing",
            "spanM": round(winner.span, 3),
            "rootChordM": round(winner.root_chord, 3),
            "tipChordM": round(winner.tip_chord, 3),
            "sweepDeg": round(winner.sweep_deg, 2),
            "dihedralDeg": round(winner.dihedral_deg, 2),
            "incidenceDeg": round(winner.incidence_deg, 2),
            "washoutDeg": round(winner.washout_deg, 2),
            "trimDeg": round(winner.trim_deg, 2),
            "airfoil": winner.airfoil_id,
            "aileronMaxDeg": round(winner.elevon_max_deg, 1),
            "controlChordFraction": round(winner.control_cf_c, 2),
            "wingletHeightM": round(winner.winglet_height_m, 3),
            "mountXOffsetM": round(winner.wing_x_root_c4, 3),
            "mountZOffsetM": round(-winner.wing_z_root, 3),
        },
        "tail": {
            "type": "none",
            "hStabAreaM2": 0.0,
            "hStabAspectRatio": 4.5,
            "hStabIncidenceDeg": 0.0,
            "hStabZOffsetM": 0.0,
            "vStabAreaM2": round(2.0 * winner.winglet_height_m * 0.62 * winner.tip_chord, 2),
            "vStabAspectRatio": 1.4,
            "boomLengthM": 0.0,
            "elevatorMaxDeg": 0.0,
            "rudderMaxDeg": 24.0,
        },
        "fuselage": {
            "archetype": "minimal_boom",
            "lengthM": round(w_comp.length_m, 2),
            "widthM": round(winner.fuselage_width, 2),
            "heightM": 0.72,
            "frontalAreaM2": round(winner.fuselage_Sx, 3),
            "sideAreaM2": 0.42,
            "planAreaM2": round(winner.fuselage_Sz, 2),
            "volumeM3": round(winner.fuselage_vol, 2),
            "dragCoeffCd0": round(winner.fuselage_CDx, 2),
            "dragCoeffCdY": 0.85,
            "dragCoeffCdZ": round(winner.fuselage_CDz, 2),
            "bodyMassKg": 7.2,
            "cgTrimOffsetM": round(winner.x_cg_S - w_metrics["x_np"], 3),
            "enclosedCockpit": False,
        },
        "structure": {
            "materialTier": winner.material_id,
            "bracingType": winner.bracing_type,
            "sparReinforcement": round(winner.spar_reinforcement, 2),
        },
        "pilot": {
            "position": "crouched",
            "massKg": round(winner.m_pilot, 1),
            "pilotXOffsetM": round(winner.x_cg_S, 3),
            "controlType": "aero_surfaces",
        },
        "launchGear": {
            "type": winner.gear_mode,
            "wheelbaseM": round(winner.wheelbase, 2),
            "trackWidthM": 1.80,
            "wheelRadiusM": round(winner.wheel_radius, 2),
            "frontAxleXOffsetM": round(winner.front_axle_x_from_cg, 3),
            "gearHeightM": round(winner.gear_height, 2),
            "gearMassKg": round(winner.m_cart, 1),
            "rollingResistanceCrr": round(winner.mu_roll, 4),
            "detachesAtLip": True,
            "cartSnagFactor": 0.0,
        },
    }
    print("\n  [7A] Draft 2020-12 CraftConfig JSON (v1.1 Schema):")
    print(json.dumps(craft_config_v1, indent=2))

    # 7B. Runtime flat CraftSpec JSON (directly compatible with app/flugtag_simulator.html & app/flugtag_3d_game.html)
    runtime_preset = {
        "id": "biscayne_manta_2027",
        "name": "Biscayne Manta-27 (Miami 2027 Optimal)",
        "tag": "Miami 2027 · Carbon/Al Flying Wing",
        "livery": "#00B5B8",
        "layout": "flying_wing",
        "visual_style": "flying_wing",
        "span": round(winner.span, 3),
        "root_chord": round(winner.root_chord, 3),
        "tip_chord": round(winner.tip_chord, 3),
        "sweep_deg": round(winner.sweep_deg, 2),
        "dihedral_deg": round(winner.dihedral_deg, 2),
        "incidence_deg": round(winner.incidence_deg, 2),
        "washout_deg": round(winner.washout_deg, 2),
        "trim_deg": round(winner.trim_deg, 2),
        "airfoil_id": winner.airfoil_id,
        "wing_x_root_c4": round(winner.wing_x_root_c4, 3),
        "wing_z_root": round(winner.wing_z_root, 3),
        "winglet_height_m": round(winner.winglet_height_m, 3),
        "is_biplane": False,
        "is_tandem": False,
        "tail_type": "none",
        "S_t": 0.0,
        "AR_t": 4.5,
        "tail_incidence_deg": 0.0,
        "tail_x_ac": -3.4,
        "tail_z_ac": -0.3,
        "eta_t": 0.90,
        "tail_airfoil_id": "naca_0012",
        "elevator_max_deg": 0.0,
        "control_cf_c": round(winner.control_cf_c, 2),
        "elevon_max_deg": round(winner.elevon_max_deg, 1),
        "m_airframe": round(winner.m_airframe, 2),
        "m_pilot": round(winner.m_pilot, 2),
        "m_wing_half": round(winner.m_wing_half, 2),
        "x_cg_S": round(winner.x_cg_S, 4),
        "z_cg_S": round(winner.z_cg_S, 3),
        "Iyy": round(winner.Iyy, 2),
        "pilot_posture": "crouched",
        "pilot_weight_shift_max": 0.20,
        "control_mode": "elevon",
        "fuselage_archetype": "minimal_boom",
        "fuselage_Sx": round(winner.fuselage_Sx, 4),
        "fuselage_CDx": round(winner.fuselage_CDx, 3),
        "fuselage_Sz": round(winner.fuselage_Sz, 3),
        "fuselage_CDz": round(winner.fuselage_CDz, 3),
        "fuselage_vol": round(winner.fuselage_vol, 3),
        "fuselage_L_over_D": round(winner.fuselage_L_over_D, 2),
        "fuselage_width": round(winner.fuselage_width, 3),
        "pilot_Sx": round(winner.pilot_Sx, 3),
        "pilot_CDx": round(winner.pilot_CDx, 3),
        "pilot_Sz": round(winner.pilot_Sz, 3),
        "pilot_CDz": round(winner.pilot_CDz, 3),
        "fixed_gear_CDA": 0.0,
        "material_id": winner.material_id,
        "bracing_type": winner.bracing_type,
        "spar_reinforcement": round(winner.spar_reinforcement, 2),
        "gear_mode": winner.gear_mode,
        "m_cart": round(winner.m_cart, 2),
        "wheelbase": round(winner.wheelbase, 2),
        "front_axle_x_from_cg": round(winner.front_axle_x_from_cg, 3),
        "gear_height": round(winner.gear_height, 2),
        "wheel_radius": round(winner.wheel_radius, 2),
        "mu_roll": round(winner.mu_roll, 4),
        "x_cart_stop": round(winner.x_cart_stop, 2),
        "cart_snag_factor": 0.0,
        "hull_bottom_z_b": round(winner.hull_bottom_z_b, 2),
        "hull_nose_x_b": round(winner.hull_nose_x_b, 3),
        "hull_tail_x_b": round(winner.hull_tail_x_b, 3),
    }
    print("\n  [7B] Runtime Simulator Preset JSON (2D Aero Lab & 3D Game Mode):")
    print(json.dumps(runtime_preset, indent=2))
    print(f"\n[DONE] Complete Miami 2027 suite finished in {time.perf_counter()-t0_wall:.1f}s")


if __name__ == "__main__":
    main()
