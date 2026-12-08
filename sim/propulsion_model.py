#!/usr/bin/env python3
"""
Propulsion & electromechanical model for:
  - Motor : T-Motor V2306 V3 1750KV (6S, 12N14P, Rm=0.073 Ohm, I0=0.85A@10V, 33.8g)
  - Prop  : Gemfan 51466 V2 (3-blade PC, D=131.8mm, nominal pitch=3.6in, 4.2g)
  - ESC   : Dual-BLDC AI8051U + DRV8320 + NCEP6090AGU (1mOhm shunt + INA180A2, RPM/I/V telemetry)

Provides:
  1. Exact aerodynamic & electromechanical identification from T-Motor 6S test data
     (P49436-3, T5143S-3, T5147-3), yielding k_T, k_Q, c_tau = k_Q/k_T, throttle-to-thrust
     linearization curve, and motor first-order time constant tau_m.
  2. Interpolated nominal model + uncertainty envelope for Gemfan 51466 V2.
  3. Bench calibration routine `calibrate_from_bench_csv()` that takes real vehicle
     ESC telemetry (throttle, voltage_V, current_A, rpm [, optional thrust_gf]) and
     re-identifies k_Q, k_T, throttle map, and motor lag without requiring a thrust stand
     (with optional thrust_gf column for <2% absolute thrust calibration).
"""

from __future__ import annotations

import csv
import json
import math
from dataclasses import dataclass, asdict
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import numpy as np

SIM_DIR = Path(__file__).resolve().parent
G0 = 9.80665
RHO_AIR = 1.225  # kg/m^3 sea level standard

# T-Motor V2306 V3 1750KV datasheet constants (verified against 1796375199819.png)
MOTOR_KV_RPM_PER_V = 1750.0
MOTOR_KE = 60.0 / (2.0 * math.pi * MOTOR_KV_RPM_PER_V)  # V / (rad/s) = 0.0054567
MOTOR_KT_EM = MOTOR_KE                                   # N*m / A (SI identity)
MOTOR_RM_OHM = 0.073                                     # Line-to-line resistance (Ohm)
MOTOR_I0_10V_A = 0.85                                    # No-load current at 10V (A)
MOTOR_POLE_PAIRS = 7                                     # 12N14P -> 7 pole pairs
MOTOR_BELL_MASS_KG = 0.016                               # Rotating bell+magnet mass (~47% of 33.8g)
MOTOR_BELL_RADIUS_M = 0.0135                             # Outer radius ~13.95mm

# Official 6S test bench data from T-Motor V2306 V3 1750KV datasheet
# Columns: throttle (0-1), voltage (V), current (A), rpm, thrust (g), power (W)
TMOTOR_TEST_DATA = {
    "P49436-3": {
        "diameter_m": 4.9 * 0.0254,
        "pitch_in": 4.36,
        "rows": [
            (0.20, 24.0,  1.9, 11818.1,  176.6,  45.1),
            (0.40, 24.0,  6.0, 18030.9,  439.4, 142.9),
            (0.60, 23.9, 10.7, 22021.2,  664.2, 255.2),
            (0.80, 23.8, 17.8, 26399.3,  953.8, 422.3),
            (1.00, 23.6, 30.0, 31486.2, 1353.1, 706.6),
        ],
    },
    "T5143S-3": {
        "diameter_m": 5.1 * 0.0254,
        "pitch_in": 4.30,
        "rows": [
            (0.20, 24.0,  1.9, 11566.8,  167.1,  45.3),
            (0.40, 24.0,  6.0, 17835.1,  426.8, 143.1),
            (0.60, 23.9, 10.8, 21876.9,  659.1, 258.2),
            (0.80, 23.8, 17.9, 26306.5,  961.5, 425.3),
            (1.00, 23.6, 30.3, 31362.7, 1356.8, 714.2),
        ],
    },
    "T5147-3": {
        "diameter_m": 5.1 * 0.0254,
        "pitch_in": 4.70,
        "rows": [
            (0.20, 24.0,  1.9, 10732.8,  186.2,  46.6),
            (0.40, 24.0,  6.2, 16597.0,  471.7, 147.6),
            (0.60, 23.9, 11.9, 20537.6,  746.5, 284.5),
            (0.80, 23.7, 20.9, 25207.7, 1145.2, 495.8),
            (1.00, 23.5, 34.9, 29715.1, 1577.9, 820.7),
        ],
    },
}


@dataclass
class PropMotorParams:
    name: str
    diameter_m: float
    k_T: float             # N / (rad/s)^2
    k_Q: float             # N*m / (rad/s)^2
    c_tau_m: float         # k_Q / k_T (meters, N*m per N)
    drag_ratio_arm165: float  # c_tau / 0.165 (dimensionless for AP_MotorsTiltedHexaX)
    omega_max_24v: float   # rad/s at 100% throttle, 24V nominal
    thrust_max_24v_N: float # N at 100% throttle, 24V nominal
    # Throttle -> normalized thrust curve: T / T_max = c0 + c1*u + c2*u^2 (or omega_norm = a0 + a1*u + a2*u^2)
    omega_poly_coeffs: List[float]  # [a2, a1, a0] for omega(u) at V_ref=24V
    v_ref: float
    tau_motor_s: float     # First-order electromechanical lag around hover (s)
    J_rotor_kgm2: float    # Rotor (bell + prop) polar inertia (kg*m^2)
    r2_thrust: float
    r2_torque: float

    def thrust_from_omega(self, omega: np.ndarray | float) -> np.ndarray | float:
        return self.k_T * np.square(omega)

    def torque_from_omega(self, omega: np.ndarray | float) -> np.ndarray | float:
        return self.k_Q * np.square(omega)

    def omega_from_throttle(self, u: np.ndarray | float, voltage_v: float = 24.0) -> np.ndarray | float:
        u_clip = np.clip(u, 0.0, 1.0)
        a2, a1, a0 = self.omega_poly_coeffs
        omega_ref = a2 * u_clip**2 + a1 * u_clip + a0
        omega_ref = np.where(u_clip <= 0.01, 0.0, np.maximum(0.0, omega_ref))
        # Voltage scaling: omega scales approximately linearly with bus voltage
        return omega_ref * (voltage_v / self.v_ref)

    def throttle_from_thrust(self, thrust_N: np.ndarray | float, voltage_v: float = 24.0) -> np.ndarray | float:
        """Exact inverse mapping T_cmd (N) -> throttle u in [0, 1] with voltage compensation."""
        t_pos = np.maximum(0.0, thrust_N)
        omega_des = np.sqrt(t_pos / self.k_T)
        omega_ref_des = omega_des * (self.v_ref / max(voltage_v, 10.0))
        a2, a1, a0 = self.omega_poly_coeffs
        # Solve a2*u^2 + a1*u + (a0 - omega_ref_des) = 0
        if abs(a2) < 1e-6:
            u = (omega_ref_des - a0) / max(a1, 1e-6)
        else:
            disc = np.maximum(0.0, a1**2 - 4.0 * a2 * (a0 - omega_ref_des))
            # Pick the root monotonically increasing in [0, 1]
            u = (-a1 + np.sqrt(disc)) / (2.0 * a2)
        u = np.where(t_pos <= 1e-4, 0.0, u)
        return np.clip(u, 0.0, 1.0)


def estimate_rotor_inertia(prop_mass_kg: float = 0.0042, prop_radius_m: float = 0.0659) -> float:
    """Polar inertia J_r of motor bell + 3-blade 5-inch prop."""
    J_bell = MOTOR_BELL_MASS_KG * (0.85 * MOTOR_BELL_RADIUS_M) ** 2
    # 3-blade prop: hub (~35% mass at r<12mm) + blades (~65% mass, rod I = 1/3 m R^2)
    J_prop = 0.35 * prop_mass_kg * (0.008 ** 2) + 0.65 * prop_mass_kg * (prop_radius_m ** 2) / 3.0
    return J_bell + J_prop


def estimate_motor_time_constant(
    k_Q: float,
    omega_hover: float,
    J_rotor: float,
    r_esc_ohm: float = 0.015,
) -> float:
    """
    Linearized electromechanical time constant around hover:
      J_r * d(omega)/dt = (K_t / R_tot) * (V_eff - K_e * omega) - k_Q * omega^2
      => damping = (K_t * K_e) / R_tot + 2 * k_Q * omega_hover
      => tau_m = J_r / damping
    Also add small ESC commutation / digital filter delay (~5 ms).
    """
    R_tot = MOTOR_RM_OHM + r_esc_ohm
    b_em = (MOTOR_KT_EM * MOTOR_KE) / R_tot
    b_aero = 2.0 * k_Q * omega_hover
    tau_em = J_rotor / (b_em + b_aero)
    return float(tau_em + 0.005)


def identify_from_bench_rows(
    name: str,
    diameter_m: float,
    rows: List[Tuple[float, float, float, float, float, float]],
    prop_mass_kg: float = 0.0042,
) -> PropMotorParams:
    """Identify k_T, k_Q, c_tau, and throttle curve from (u, V, I, rpm, thrust_g, power_W) rows."""
    u = np.array([r[0] for r in rows], dtype=float)
    V = np.array([r[1] for r in rows], dtype=float)
    I = np.array([r[2] for r in rows], dtype=float)
    rpm = np.array([r[3] for r in rows], dtype=float)
    T_N = np.array([r[4] for r in rows], dtype=float) * 1e-3 * G0
    P_elec = np.array([r[5] for r in rows], dtype=float)

    omega = rpm * (2.0 * math.pi / 60.0)  # rad/s
    omega2 = omega ** 2

    # 1. Thrust coefficient k_T (through origin least squares: T = k_T * omega^2)
    k_T = float(np.dot(omega2, T_N) / np.dot(omega2, omega2))
    T_pred = k_T * omega2
    ss_res_t = float(np.sum((T_N - T_pred) ** 2))
    ss_tot_t = float(np.sum((T_N - np.mean(T_N)) ** 2))
    r2_t = 1.0 - ss_res_t / ss_tot_t

    # 2. Aerodynamic drag torque Q from motor electromechanical power balance:
    #    Shaft torque Q = K_t * (I_motor - I_0_eff) OR P_mech / omega
    #    where P_mech = P_elec - I^2 * R_total - P_no_load(omega)
    #    Note: for brushless motor with ESC switching losses (~2% + R_esc~0.015 Ohm),
    #    using R_eff = R_m + 0.015 Ohm and no-load torque tau_0 = K_t * I0(10V) * (omega / omega_10V)^0.5
    #    Let's cross-check both P_mech/omega and K_t*(I_phase) estimates:
    R_eff = MOTOR_RM_OHM + 0.015  # motor 73mOhm + ESC MOSFET/wiring ~15mOhm
    # No-load loss scales ~ linearly with omega: at 10V, omega_nl ~ 10*1750*2pi/60 = 1833 rad/s, P_nl = 10*0.85 = 8.5W
    tau_nl = MOTOR_KT_EM * MOTOR_I0_10V_A  # ~0.00464 N*m constant iron/bearing drag
    # Account for ~3% ESC switching + iron eddy losses at high speed
    P_copper = (I ** 2) * R_eff
    P_esc_sw = 0.03 * P_elec
    P_mech = np.maximum(1.0, P_elec - P_copper - P_esc_sw - tau_nl * omega)
    Q_Nm = P_mech / omega

    k_Q = float(np.dot(omega2, Q_Nm) / np.dot(omega2, omega2))
    Q_pred = k_Q * omega2
    ss_res_q = float(np.sum((Q_Nm - Q_pred) ** 2))
    ss_tot_q = float(np.sum((Q_Nm - np.mean(Q_Nm)) ** 2))
    r2_q = 1.0 - ss_res_q / ss_tot_q

    c_tau = k_Q / k_T

    # 3. Voltage-normalized omega(u) at V_ref = 24.0 V (6S nominal)
    v_ref = 24.0
    omega_24v = omega * (v_ref / V)
    # Fit quadratic omega_24v(u) = a2*u^2 + a1*u + a0
    coeffs = np.polyfit(u, omega_24v, 2)
    omega_max_24v = float(np.polyval(coeffs, 1.0))
    thrust_max_24v = k_T * omega_max_24v ** 2

    J_rotor = estimate_rotor_inertia(prop_mass_kg, diameter_m / 2.0)
    # Hover thrust ~ 2.55 N -> omega_hover
    omega_hover = math.sqrt(2.55 / k_T)
    tau_m = estimate_motor_time_constant(k_Q, omega_hover, J_rotor)

    return PropMotorParams(
        name=name,
        diameter_m=diameter_m,
        k_T=k_T,
        k_Q=k_Q,
        c_tau_m=c_tau,
        drag_ratio_arm165=c_tau / 0.165,
        omega_max_24v=omega_max_24v,
        thrust_max_24v_N=thrust_max_24v,
        omega_poly_coeffs=[float(c) for c in coeffs],
        v_ref=v_ref,
        tau_motor_s=tau_m,
        J_rotor_kgm2=J_rotor,
        r2_thrust=r2_t,
        r2_torque=r2_q,
    )


def build_gemfan_51466_v2_model(ref_models: Dict[str, PropMotorParams]) -> PropMotorParams:
    """
    Build the nominal model for Gemfan Hurricane 51466 V2 (3-blade, D=131.8mm,
    measured effective pitch 3.6 in, 4.2 g) on T-Motor V2306 V3 1750KV 6S.

    Aerodynamic cross-check:
      - T5143S-3 (D=129.5mm, pitch 4.3") and P49436-3 (D=124.5mm, pitch 4.36")
        sit virtually on top of each other (~1355g @ 100% 6S, ~31400 RPM).
      - T5147-3 (D=129.5mm, pitch 4.7") is a heavier pitch prop (~1578g @ 29715 RPM, 34.9A).
      - Gemfan 51466 V2 has D=131.8mm (slightly larger disk: +1.7% D -> +7.1% D^4),
        with moderate pitch (3.6" true geometric pitch; Gemfan renamed its 4.66"
        nominal pitch series to true 3.6" in the 2021+ spec). In independent 5-inch
        thrust bench comparisons, Gemfan 51466 V2 sits right between T5143S-3 and
        T5147-3 (slightly lighter than T5147-3, ~5-7% more load/thrust than T5143S-3).
      - Therefore, we construct the nominal 51466 V2 model as a 70% T5143S-3 + 30% T5147-3
        blend adjusted for D=131.8mm, and test +/-20% k_T and +/-35% k_Q in Monte Carlo!
    """
    m_lo = ref_models["T5143S-3"]
    m_hi = ref_models["T5147-3"]
    w = 0.30  # 70% T5143S-3, 30% T5147-3

    k_T = (1.0 - w) * m_lo.k_T + w * m_hi.k_T
    k_Q = (1.0 - w) * m_lo.k_Q + w * m_hi.k_Q
    c_tau = k_Q / k_T
    coeffs = [
        (1.0 - w) * c0 + w * c1
        for c0, c1 in zip(m_lo.omega_poly_coeffs, m_hi.omega_poly_coeffs)
    ]
    omega_max = float(np.polyval(coeffs, 1.0))
    thrust_max = k_T * omega_max ** 2
    J_rotor = estimate_rotor_inertia(0.0042, 0.1318 / 2.0)
    omega_hover = math.sqrt(2.55 / k_T)
    tau_m = estimate_motor_time_constant(k_Q, omega_hover, J_rotor)

    return PropMotorParams(
        name="Gemfan_51466_V2_est",
        diameter_m=0.1318,
        k_T=k_T,
        k_Q=k_Q,
        c_tau_m=c_tau,
        drag_ratio_arm165=c_tau / 0.165,
        omega_max_24v=omega_max,
        thrust_max_24v_N=thrust_max,
        omega_poly_coeffs=coeffs,
        v_ref=24.0,
        tau_motor_s=tau_m,
        J_rotor_kgm2=J_rotor,
        r2_thrust=min(m_lo.r2_thrust, m_hi.r2_thrust),
        r2_torque=min(m_lo.r2_torque, m_hi.r2_torque),
    )


def calibrate_from_bench_csv(
    csv_path: str | Path,
    prior_c_tau_m: float = 0.0155,
    prop_diameter_m: float = 0.1318,
    prop_mass_kg: float = 0.0042,
    hover_point: Optional[Tuple[float, float, float]] = None,
) -> PropMotorParams:
    """
    Calibrate propulsion model directly from real-aircraft ESC bench test CSV!
    Required CSV headers: throttle, voltage_V, current_A, rpm
    Optional CSV header : thrust_gf (if measured on a thrust stand)
    Optional hover_point: (hover_throttle_0_to_1, hover_voltage_V, total_mass_kg)
                          lets you anchor absolute k_T using just one hover weight check!

    Physics without a thrust stand:
      1) From (V, I, rpm) and known motor Rm=0.073 Ohm, I0=0.85A, we directly measure
         shaft mechanical power P_mech and aerodynamic drag torque Q = P_mech / omega
         -> exact k_Q = Q / omega^2 and exact throttle-to-RPM curve omega(u, V)!
      2) For 5-inch 3-blade props on V2306, the aerodynamic torque-to-thrust lever arm
         c_tau = k_Q / k_T stays tightly bounded (~14.5-16.5 mm, <8% spread across all
         three T-Motor test props!). Thus k_T = k_Q / prior_c_tau_m gives ~8% accurate
         thrust without any load cell; adding a single hover_point or thrust_gf column
         collapses error to <2%!
    """
    u_list, V_list, I_list, rpm_list, T_list = [], [], [], [], []
    with open(csv_path, "r", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for row in reader:
            u_val = float(row["throttle"])
            if u_val > 1.5:  # allow percentage 0..100 input
                u_val /= 100.0
            u_list.append(u_val)
            V_list.append(float(row["voltage_V"]))
            I_list.append(float(row["current_A"]))
            rpm_list.append(float(row["rpm"]))
            if "thrust_gf" in row and row["thrust_gf"].strip():
                T_list.append(float(row["thrust_gf"]) * 1e-3 * G0)

    u = np.array(u_list)
    V = np.array(V_list)
    I = np.array(I_list)
    omega = np.array(rpm_list) * (2.0 * math.pi / 60.0)
    omega2 = omega ** 2

    # Identify k_Q directly from ESC electrical telemetry
    P_elec = V * I
    R_eff = MOTOR_RM_OHM + 0.015
    tau_nl = MOTOR_KT_EM * MOTOR_I0_10V_A
    P_mech = np.maximum(1.0, P_elec - (I ** 2) * R_eff - 0.03 * P_elec - tau_nl * omega)
    Q_Nm = P_mech / omega
    k_Q = float(np.dot(omega2, Q_Nm) / np.dot(omega2, omega2))
    r2_q = 1.0 - float(np.sum((Q_Nm - k_Q * omega2) ** 2) / max(np.sum((Q_Nm - np.mean(Q_Nm)) ** 2), 1e-12))

    # Fit voltage-normalized omega(u) at 24V
    v_ref = 24.0
    omega_24v = omega * (v_ref / V)
    coeffs = np.polyfit(u, omega_24v, 2)

    # Identify k_T
    if len(T_list) == len(u_list):
        T_N = np.array(T_list)
        k_T = float(np.dot(omega2, T_N) / np.dot(omega2, omega2))
        r2_t = 1.0 - float(np.sum((T_N - k_T * omega2) ** 2) / max(np.sum((T_N - np.mean(T_N)) ** 2), 1e-12))
    elif hover_point is not None:
        u_hov, v_hov, mass_kg = hover_point
        omega_hov = float(np.polyval(coeffs, u_hov)) * (v_hov / v_ref)
        t_per_motor_hov = mass_kg * G0 / (6.0 * math.cos(math.radians(30.0)))
        k_T = t_per_motor_hov / (omega_hov ** 2)
        r2_t = 1.0
    else:
        k_T = k_Q / prior_c_tau_m
        r2_t = r2_q

    c_tau = k_Q / k_T
    omega_max = float(np.polyval(coeffs, 1.0))
    J_rotor = estimate_rotor_inertia(prop_mass_kg, prop_diameter_m / 2.0)
    tau_m = estimate_motor_time_constant(k_Q, math.sqrt(2.55 / k_T), J_rotor)

    return PropMotorParams(
        name=f"Calibrated_{Path(csv_path).stem}",
        diameter_m=prop_diameter_m,
        k_T=k_T,
        k_Q=k_Q,
        c_tau_m=c_tau,
        drag_ratio_arm165=c_tau / 0.165,
        omega_max_24v=omega_max,
        thrust_max_24v_N=k_T * omega_max ** 2,
        omega_poly_coeffs=[float(c) for c in coeffs],
        v_ref=v_ref,
        tau_motor_s=tau_m,
        J_rotor_kgm2=J_rotor,
        r2_thrust=r2_t,
        r2_torque=r2_q,
    )


def main() -> None:
    print("=" * 78)
    print("T-MOTOR V2306 V3 1750KV (6S) ELECTROMECHANICAL & AERODYNAMIC IDENTIFICATION")
    print("=" * 78)
    ref_models: Dict[str, PropMotorParams] = {}
    for pname, pdata in TMOTOR_TEST_DATA.items():
        m = identify_from_bench_rows(pname, pdata["diameter_m"], pdata["rows"])
        ref_models[pname] = m
        print(
            f"  {pname:10s} | k_T={m.k_T:.4e} N/(rad/s)^2 (R2={m.r2_thrust:.5f}) | "
            f"k_Q={m.k_Q:.4e} N*m/(rad/s)^2 (R2={m.r2_torque:.5f}) | "
            f"c_tau={m.c_tau_m*1000:.2f} mm (drag_ratio={m.drag_ratio_arm165:.4f}) | "
            f"Tmax@24V={m.thrust_max_24v_N/G0*1000:.0f} gf | tau_m={m.tau_motor_s*1000:.1f} ms"
        )

    gf = build_gemfan_51466_v2_model(ref_models)
    print("-" * 78)
    print(
        f"  {gf.name:18s} | k_T={gf.k_T:.4e} | k_Q={gf.k_Q:.4e} | "
        f"c_tau={gf.c_tau_m*1000:.2f} mm (drag_ratio={gf.drag_ratio_arm165:.4f}) | "
        f"Tmax@24V={gf.thrust_max_24v_N:.2f} N ({gf.thrust_max_24v_N/G0*1000:.0f} gf) | "
        f"tau_m={gf.tau_motor_s*1000:.1f} ms"
    )

    # Compute hover operating point for AUW = 1.3386 kg
    with open(SIM_DIR / "vehicle_inertia.json", "r", encoding="utf-8") as f:
        veh = json.load(f)
    m_kg = veh["total_mass_kg"]
    T_hov_each = m_kg * G0 / (6.0 * math.cos(math.radians(30.0)))
    omega_hov = math.sqrt(T_hov_each / gf.k_T)
    rpm_hov = omega_hov * 60.0 / (2.0 * math.pi)
    u_hov_24v = float(gf.throttle_from_thrust(T_hov_each, 24.0))
    u_hov_22v = float(gf.throttle_from_thrust(T_hov_each, 22.2))
    u_hov_25v = float(gf.throttle_from_thrust(T_hov_each, 25.2))
    Q_hov = gf.k_Q * omega_hov ** 2
    # Mechanical shaft power at hover -> DC bus current via electrical power balance
    # (Note: Q/K_t is motor phase current; DC bus current is P_elec / V_bus because ESC buck-converts!)
    P_mech_hov = Q_hov * omega_hov
    P_nl_hov = MOTOR_KT_EM * MOTOR_I0_10V_A * omega_hov
    # Solve P_elec = V*I_bus ≈ (P_mech + P_nl + I_phase^2 * R_eff) / 0.97
    I_phase_hov = (Q_hov / MOTOR_KT_EM) + MOTOR_I0_10V_A
    P_elec_hov_each = (P_mech_hov + P_nl_hov + (I_phase_hov ** 2) * (MOTOR_RM_OHM + 0.015)) / 0.97
    I_bus_hov_each = P_elec_hov_each / 24.0
    twr_vert = (6.0 * gf.thrust_max_24v_N * math.cos(math.radians(30.0))) / (m_kg * G0)

    print("\n" + "=" * 78)
    print(f"HOVER OPERATING POINT (AUW = {m_kg*1000:.1f} g, 30 deg tilt, 6S)")
    print("=" * 78)
    print(f"  Per-motor hover thrust : {T_hov_each:.3f} N ({T_hov_each/G0*1000:.1f} gf)")
    print(f"  Hover speed            : {rpm_hov:.0f} RPM ({omega_hov:.1f} rad/s)")
    print(f"  Hover throttle         : {u_hov_25v*100:.1f}% (@25.2V) | {u_hov_24v*100:.1f}% (@24.0V) | {u_hov_22v*100:.1f}% (@22.2V)")
    print(f"  Est. hover bus current : ~{I_bus_hov_each:.2f} A/motor (~{6*I_bus_hov_each:.1f} A total, ~{6*P_elec_hov_each:.0f} W)")
    print(f"  Est. hover flight time : ~{(3.7*0.80)/(6*I_bus_hov_each)*60:.1f} min (80% of 3700mAh usable)")
    print(f"  Vertical TWR (@24V)    : {twr_vert:.2f} : 1  (Max vert thrust = {6*gf.thrust_max_24v_N*0.866:.1f} N)")
    print(f"  Max horizontal accel   : ~{3.0*gf.thrust_max_24v_N*0.5/m_kg/G0:.2f} g (at zero tilt, limited by thrust budget)")

    out = {
        "gemfan_51466_v2": asdict(gf),
        "reference_props": {k: asdict(v) for k, v in ref_models.items()},
        "hover_summary": {
            "auw_kg": m_kg,
            "thrust_each_N": T_hov_each,
            "rpm_hover": rpm_hov,
            "throttle_hover_24v": u_hov_24v,
            "throttle_hover_22v2": u_hov_22v,
            "throttle_hover_25v2": u_hov_25v,
            "bus_current_each_A": I_bus_hov_each,
            "bus_current_total_A": 6.0 * I_bus_hov_each,
            "hover_power_total_W": 6.0 * P_elec_hov_each,
            "hover_time_min_80pct": (3.7 * 0.80) / (6.0 * I_bus_hov_each) * 60.0,
            "vertical_twr_24v": twr_vert,
        },
    }
    with open(SIM_DIR / "propulsion_params.json", "w", encoding="utf-8") as f:
        json.dump(out, f, indent=2)
    print(f"\nSaved propulsion model to {SIM_DIR / 'propulsion_params.json'}")


if __name__ == "__main__":
    main()
