#!/usr/bin/env python3
"""
Exact geometry, mass, center of gravity, inertia tensor, and 6-DoF wrench
allocation matrix extraction from Hexarotor_V30_FullAssembly.FCStd.

Coordinate conventions:
  - CAD frame: X = Right, Y = Forward (nose), Z = Up
  - Body FRD frame (ArduPilot standard):
        x_FRD = +y_CAD  (Forward)
        y_FRD = +x_CAD  (Right)
        z_FRD = -z_CAD  (Down)
    Note: det(R_CAD_to_FRD) = +1 (proper right-handed rotation).
"""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Dict, List, Tuple

import numpy as np

SIM_DIR = Path(__file__).resolve().parent
RAW_PARTS_JSON = SIM_DIR / "cad_parts_raw.json"
# PETG under-slung battery tray (separate part, not in cad_parts_raw.json); built by
# cad/battery_tray/build_tray.py, which writes volume / mass @0.70 g/cm^3 / CoM / bbox here.
BATTERY_TRAY_REPORT = SIM_DIR.parent / "model" / "BatteryTray" / "report.json"

# Rotation matrix mapping a vector in CAD (Right, Forward, Up) to FRD (Forward, Right, Down)
R_CAD_TO_FRD = np.array([
    [0.0, 1.0, 0.0],
    [1.0, 0.0, 0.0],
    [0.0, 0.0, -1.0],
], dtype=float)

# Effective densities (g/cm^3) backed by design specs & script_5_fem_simulation.py
MATERIAL_DENSITY_G_CM3 = {
    "carbon": 1.55,          # 3K carbon fiber plate (2.0mm / 1.5mm / prop guards)
    "standoff_alu": 2.70,    # M3 aluminum standoffs
    "motor_mount_pacf": 1.15, # PA12-CF / PA6-CF (from script_5_fem_simulation.py: 1150 kg/m^3)
    "guard_print_40": 0.65,  # PETG/PLA 40% infill + perimeters (from guard-frame-link-design.md)
    "tpu_skid": 0.50,        # TPU 95A ~25-30% infill landing skids
    "petg_skid": 1.27,       # PETG 60mm arched-rib landing skids (3.2mm ribs = 100% solid perimeters)
}

# Mapping from CAD Arm index (0..5) to ArduPilot slot / ESC node / spin / CAD tilt
# Verified directly from Hexarotor_V30_FullAssembly.FCStd B-rep normals:
#   Arm0 (+X_cad -> +90deg FRD): node 1, arm B, CW  (spin=-1), CAD f_t = +0.5 => sigma_CAD = -1
#   Arm1 (+60deg_cad -> +30deg FRD): node 5, arm A, CCW (spin=+1), CAD f_t = -0.5 => sigma_CAD = +1
#   Arm2 (+120deg_cad -> -30deg FRD): node 3, arm F, CW  (spin=-1), CAD f_t = +0.5 => sigma_CAD = -1
#   Arm3 (180deg_cad -> -90deg FRD): node 2, arm E, CCW (spin=+1), CAD f_t = -0.5 => sigma_CAD = +1
#   Arm4 (-120deg_cad -> -150deg FRD): node 6, arm D, CW  (spin=-1), CAD f_t = +0.5 => sigma_CAD = -1
#   Arm5 (-60deg_cad -> +150deg FRD): node 4, arm C, CCW (spin=+1), CAD f_t = -0.5 => sigma_CAD = +1
CAD_ARM_TO_NODE = [
    {"cad_arm": 0, "node": 1, "ap_slot": 0, "arm": "B", "theta_frd_deg": 90.0,   "spin": -1, "sigma_cad": -1, "sigma_ap_code": +1},
    {"cad_arm": 3, "node": 2, "ap_slot": 1, "arm": "E", "theta_frd_deg": -90.0,  "spin": +1, "sigma_cad": +1, "sigma_ap_code": -1},
    {"cad_arm": 2, "node": 3, "ap_slot": 2, "arm": "F", "theta_frd_deg": -30.0,  "spin": -1, "sigma_cad": -1, "sigma_ap_code": +1},
    {"cad_arm": 5, "node": 4, "ap_slot": 3, "arm": "C", "theta_frd_deg": 150.0,  "spin": +1, "sigma_cad": +1, "sigma_ap_code": -1},
    {"cad_arm": 1, "node": 5, "ap_slot": 4, "arm": "A", "theta_frd_deg": 30.0,   "spin": +1, "sigma_cad": +1, "sigma_ap_code": -1},
    {"cad_arm": 4, "node": 6, "ap_slot": 5, "arm": "D", "theta_frd_deg": -150.0, "spin": -1, "sigma_cad": -1, "sigma_ap_code": +1},
]


def classify_cad_part(name: str) -> str:
    if name.startswith("Carbon_") or name.startswith("PropGuard_"):
        return "carbon"
    if name.startswith("Center_Standoff"):
        return "standoff_alu"
    if name.startswith("MotorMount_"):
        return "motor_mount_pacf"
    if name.startswith("GuardFrame_") or name.startswith("GuardLink_"):
        return "guard_print_40"
    if name.startswith("TPU_Landing_Skid"):
        return "tpu_skid"
    if name.startswith("PETG_Landing_Skid"):
        return "petg_skid"
    raise ValueError(f"Unclassified CAD part: {name}")


def box_inertia(mass_kg: float, lx: float, ly: float, lz: float) -> np.ndarray:
    """Principal inertia tensor of a solid cuboid (kg*m^2)."""
    return (mass_kg / 12.0) * np.diag([ly**2 + lz**2, lx**2 + lz**2, lx**2 + ly**2])


def cyl_inertia_local_z(mass_kg: float, radius: float, height: float) -> np.ndarray:
    """Inertia tensor of solid cylinder aligned with local z-axis."""
    ixx = mass_kg * (3.0 * radius**2 + height**2) / 12.0
    izz = 0.5 * mass_kg * radius**2
    return np.diag([ixx, ixx, izz])


def rotation_from_z_to_vec(v: np.ndarray) -> np.ndarray:
    """Return a 3x3 rotation matrix whose 3rd column is unit vector v."""
    z = v / np.linalg.norm(v)
    ref = np.array([1.0, 0.0, 0.0]) if abs(z[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    x = np.cross(ref, z)
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    return np.column_stack([x, y, z])


def parallel_axis_shift(I_com: np.ndarray, mass_kg: float, r_rel: np.ndarray) -> np.ndarray:
    """Shift inertia tensor from body's own COM to a reference point via r_rel = com - ref."""
    r2 = float(np.dot(r_rel, r_rel))
    return I_com + mass_kg * (r2 * np.eye(3) - np.outer(r_rel, r_rel))


def build_vehicle_mass_model(
    battery_mass_kg: float = 0.538,
    battery_offset_frd_m: Tuple[float, float, float] = (0.0, 0.0, 0.026),
    motor_mass_kg: float = 0.0338,
    prop_mass_kg: float = 0.0042,
    electronics_mass_scale: float = 1.0,
) -> Dict:
    """
    Assemble full 3D rigid-body mass, CoG, inertia tensor, and rotor geometry
    in FRD body coordinates (origin initially at CAD origin: center of baseplate bottom).
    """
    with open(RAW_PARTS_JSON, "r", encoding="utf-8") as f:
        raw_parts = json.load(f)

    # Collect rigid-body components in FRD (origin = CAD origin = center of baseplate bottom face)
    components: List[Dict] = []
    category_mass = {}

    for p in raw_parts:
        cat = classify_cad_part(p["name"])
        rho = MATERIAL_DENSITY_G_CM3[cat]  # g/cm^3
        vol_cm3 = p["vol_mm3"] / 1000.0
        mass_kg = vol_cm3 * rho * 1e-3
        com_cad_m = np.array(p["com_mm"], dtype=float) * 1e-3
        com_frd_m = R_CAD_TO_FRD @ com_cad_m
        # I_mm5 * rho_g_cm3 * 1e-12 -> kg*m^2
        I_cad = np.array(p["I_mm5"], dtype=float) * rho * 1e-12
        I_frd = R_CAD_TO_FRD @ I_cad @ R_CAD_TO_FRD.T
        components.append({
            "name": p["name"],
            "category": f"cad_{cat}",
            "mass_kg": mass_kg,
            "com_frd_m": com_frd_m,
            "I_com_frd": I_frd,
        })
        category_mass[cat] = category_mass.get(cat, 0.0) + mass_kg

    # Exact rotor mounting geometry from CAD (measured via freecadcmd on MotorMount top face)
    # All 6 motor mount top centers lie at r_xy = 0.165 m, z_CAD = +0.0215 m => z_FRD = -0.0215 m
    tilt_rad = math.radians(30.0)
    arm_r = 0.165
    mount_z_frd = -0.0215

    rotors = []
    for m in CAD_ARM_TO_NODE:
        th = math.radians(m["theta_frd_deg"])
        er = np.array([math.cos(th), math.sin(th), 0.0])
        et = np.array([-math.sin(th), math.cos(th), 0.0])
        ez = np.array([0.0, 0.0, 1.0])
        # Thrust force unit vector in FRD (pointing roughly -z_FRD = UP)
        # Verified from CAD: f_t = -sigma_cad * sin(30), f_z = -cos(30)
        f_unit = -m["sigma_cad"] * math.sin(tilt_rad) * et - math.cos(tilt_rad) * ez
        mount_pos = arm_r * er + mount_z_frd * ez

        # Motor V2306 V3: D=27.9mm (R=13.95mm), total height=30.3mm (stator+bell ~18mm, shaft ~12mm)
        # Motor COM sits ~10 mm above mounting face along thrust axis; prop hub sits ~23 mm above mounting face
        motor_com = mount_pos + 0.010 * f_unit
        prop_pos = mount_pos + 0.023 * f_unit

        R_rot = rotation_from_z_to_vec(f_unit)
        I_motor_local = cyl_inertia_local_z(motor_mass_kg, radius=0.014, height=0.018)
        I_motor = R_rot @ I_motor_local @ R_rot.T

        # Gemfan 51466 V2: D=131.8mm (R=65.9mm), mass=4.2g, approximate thin disk/blades Izz ~ 0.35*m*R^2
        r_prop = 0.0659
        I_prop_local = np.diag([
            0.175 * prop_mass_kg * r_prop**2,
            0.175 * prop_mass_kg * r_prop**2,
            0.35 * prop_mass_kg * r_prop**2,
        ])
        I_prop = R_rot @ I_prop_local @ R_rot.T

        components.append({
            "name": f"Motor_Node{m['node']}_Arm{m['arm']}",
            "category": "propulsion_motor",
            "mass_kg": motor_mass_kg,
            "com_frd_m": motor_com,
            "I_com_frd": I_motor,
        })
        components.append({
            "name": f"Prop_Node{m['node']}_Arm{m['arm']}",
            "category": "propulsion_prop",
            "mass_kg": prop_mass_kg,
            "com_frd_m": prop_pos,
            "I_com_frd": I_prop,
        })
        rotors.append({
            "node": m["node"],
            "ap_slot": m["ap_slot"],
            "arm": m["arm"],
            "theta_frd_deg": m["theta_frd_deg"],
            "spin": m["spin"],
            "sigma_cad": m["sigma_cad"],
            "sigma_ap_code": m["sigma_ap_code"],
            "mount_pos_frd_m": mount_pos,
            "prop_pos_frd_m": prop_pos,
            "thrust_unit_frd": f_unit,
        })

    # Battery: Gens Ace 6S 3700mAh 75C, 538 g, L=141mm (along Forward X_FRD), W=44mm (Y_FRD), H=43mm (Z_FRD)
    # Hangs in BatteryTray_PETG under Carbon_BasePlate_2mm: battery top at z_CAD=-4.5 mm (tray boss height),
    # so z_FRD in [+0.0045, +0.0475], COM at +0.026 m
    bat_com = np.array(battery_offset_frd_m, dtype=float)
    I_bat = box_inertia(battery_mass_kg, lx=0.141, ly=0.044, lz=0.043)
    components.append({
        "name": "Battery_6S_3700mAh",
        "category": "battery",
        "mass_kg": battery_mass_kg,
        "com_frd_m": bat_com,
        "I_com_frd": I_bat,
    })

    # BatteryTray_PETG: mass and CoM from the CAD report, inertia approximated by its bounding box
    with open(BATTERY_TRAY_REPORT, "r", encoding="utf-8") as f:
        tray = json.load(f)
    # FDM reality: the report's mass_g_at_0.70 (equivalent-density) understates this thin-walled
    # part. Ground truth comes from an actual Bambu Studio slice (X2D 0.4 nozzle, 0.20 mm,
    # 3 walls, 40 % grid infill, PETG 1.25 g/cm^3): 31.55 cm^3 -> 39.44 g, 260 layers, 1 h 54 m.
    # Keep factor = 39.44 / 43.67 (report solid mass at 1.27 g/cm^3).
    TRAY_CORE_INFILL_KEEP = 0.9032
    tray_mass_kg = tray["mass_g_at_solid_1.27"] * TRAY_CORE_INFILL_KEEP * 1e-3
    tray_com_frd = R_CAD_TO_FRD @ (np.array(tray["com_mm"], dtype=float) * 1e-3)
    tray_size_cad_m = np.array(tray["bbox_mm"]["size"], dtype=float) * 1e-3   # (x, y, z) CAD
    components.append({
        "name": "BatteryTray_PETG",
        "category": "battery_tray",
        "mass_kg": tray_mass_kg,
        "com_frd_m": tray_com_frd,
        # FRD axes: x_FRD = y_CAD (length), y_FRD = x_CAD (width), z_FRD = z_CAD (height)
        "I_com_frd": box_inertia(tray_mass_kg, lx=tray_size_cad_m[1], ly=tray_size_cad_m[0], lz=tray_size_cad_m[2]),
    })

    # Electronics & hardware (from netlists in Fully_Actuated_Hexacopter/)
    # 1) 3x Dual-BLDC ESC boards (~20g each = 60g), mounted symmetrically at R=55mm, z_CAD=6mm (z_FRD=-6mm)
    for k in range(3):
        ang = math.radians(k * 120.0 + 30.0)
        m_esc = 0.020 * electronics_mass_scale
        com_esc = np.array([0.055 * math.cos(ang), 0.055 * math.sin(ang), -0.006])
        components.append({
            "name": f"DualESC_{k}",
            "category": "electronics",
            "mass_kg": m_esc,
            "com_frd_m": com_esc,
            "I_com_frd": box_inertia(m_esc, 0.040, 0.030, 0.008),
        })

    # 2) PDB + XT60 + electrolytic caps (~30g), center z_CAD=5mm (z_FRD=-5mm)
    m_pdb = 0.030 * electronics_mass_scale
    components.append({
        "name": "PDB_XT60",
        "category": "electronics",
        "mass_kg": m_pdb,
        "com_frd_m": np.array([0.0, 0.0, -0.005]),
        "I_com_frd": box_inertia(m_pdb, 0.045, 0.045, 0.008),
    })

    # 3) Flight controller + dual IMU module + ELRS/ToF/OF (~35g), center z_CAD=18mm (z_FRD=-18mm)
    m_fc = 0.035 * electronics_mass_scale
    components.append({
        "name": "FC_IMU_Sensors",
        "category": "electronics",
        "mass_kg": m_fc,
        "com_frd_m": np.array([0.0, 0.0, -0.018]),
        "I_com_frd": box_inertia(m_fc, 0.044, 0.044, 0.012),
    })

    # 4) Fasteners (108 M3 guard screws + 24 motor screws + center screws + battery straps) ~45g
    # ~35g distributed around prop guards (r=0.165, z_CAD=35mm => z_FRD=-35mm), ~10g straps at battery
    m_fast_guard = 0.035 * electronics_mass_scale
    for k in range(6):
        ang = math.radians(k * 60.0 + 30.0)
        mf = m_fast_guard / 6.0
        components.append({
            "name": f"GuardFasteners_{k}",
            "category": "hardware",
            "mass_kg": mf,
            "com_frd_m": np.array([0.165 * math.cos(ang), 0.165 * math.sin(ang), -0.035]),
            "I_com_frd": cyl_inertia_local_z(mf, 0.070, 0.025),
        })
    m_strap = 0.010 * electronics_mass_scale
    components.append({
        "name": "BatteryStraps",
        "category": "hardware",
        "mass_kg": m_strap,
        "com_frd_m": np.array([0.0, 0.0, 0.024]),
        "I_com_frd": box_inertia(m_strap, 0.100, 0.046, 0.045),
    })

    # Aggregate total mass and CoG
    total_mass = sum(c["mass_kg"] for c in components)
    cog_frd = sum(c["mass_kg"] * c["com_frd_m"] for c in components) / total_mass

    # Aggregate inertia tensor about total CoG
    J_cog = np.zeros((3, 3), dtype=float)
    for c in components:
        r_rel = c["com_frd_m"] - cog_frd
        J_cog += parallel_axis_shift(c["I_com_frd"], c["mass_kg"], r_rel)

    # Mass breakdown by category
    breakdown = {}
    for c in components:
        breakdown[c["category"]] = breakdown.get(c["category"], 0.0) + c["mass_kg"]

    # Express rotor force application points relative to vehicle CoG
    for r in rotors:
        r["r_rel_cog_m"] = r["prop_pos_frd_m"] - cog_frd

    return {
        "total_mass_kg": float(total_mass),
        "cog_frd_m": cog_frd,
        "J_cog_kgm2": J_cog,
        "mass_breakdown_kg": breakdown,
        "rotors": rotors,
    }


def build_allocation_matrix(
    rotors: List[Dict],
    c_tau_m: float,
    include_z_offset: bool = True,
    use_ap_code_sigma: bool = False,
) -> np.ndarray:
    """
    Build 6x6 physical allocation matrix B mapping rotor thrusts T = [T1..T6]^T (Newtons)
    to body-FRD wrench W = [Fx, Fy, Fz, Mx, My, Mz]^T (N and N*m):
        W = B @ T
    where c_tau_m = k_Q / k_T (meters) is the reaction torque per Newton of thrust.
    """
    B = np.zeros((6, 6), dtype=float)
    tilt_rad = math.radians(30.0)
    for i, r in enumerate(rotors):
        if use_ap_code_sigma:
            th = math.radians(r["theta_frd_deg"])
            et = np.array([-math.sin(th), math.cos(th), 0.0])
            ez = np.array([0.0, 0.0, 1.0])
            f_unit = -r["sigma_ap_code"] * math.sin(tilt_rad) * et - math.cos(tilt_rad) * ez
        else:
            f_unit = r["thrust_unit_frd"]

        pos = r["r_rel_cog_m"].copy()
        if not include_z_offset:
            pos[2] = 0.0

        # Reaction torque vector:
        # Rotor thrusts along f_unit (approx -ez).
        # Spin convention in FRD (Z down): CW (spin=-1) creates CCW reaction torque along +up (-ez -> +f_unit?),
        # wait: verify carefully!
        # CW propeller viewed from ABOVE rotates clockwise around +z_FRD (Down).
        # Wait: right-hand rule around +z_FRD (thumb pointing DOWN): fingers curl CLOCKWISE when viewed from ABOVE!
        # So CW rotor angular velocity vector is along +u_down = -f_unit.
        # Aerodynamic drag torque on the AIRFRAME opposes rotor spin, so it points along -u_down = +f_unit (i.e. CCW = -z_FRD = -Mz)!
        # Let's check AP_MotorsTiltedHexaX.cpp line 67-69:
        #   down = -f_unit (approx +ez); spin = -1 (CW), +1 (CCW)
        #   tau_drag = spin * drag_ratio * down = (-1) * (+ez) = -ez (for CW) -> -Mz! MATCHES 100%!
        down_unit = -f_unit
        tau_drag = r["spin"] * c_tau_m * down_unit

        B[0:3, i] = f_unit
        B[3:6, i] = np.cross(pos, f_unit) + tau_drag
    return B


def main() -> None:
    model = build_vehicle_mass_model()
    m = model["total_mass_kg"]
    cog = model["cog_frd_m"]
    J = model["J_cog_kgm2"]

    print("=" * 72)
    print("FULL ASSEMBLY MASS, CoG & INERTIA SUMMARY (FRD: X=Fwd, Y=Right, Z=Down)")
    print("=" * 72)
    for k, v in sorted(model["mass_breakdown_kg"].items()):
        print(f"  {k:22s}: {v*1000:7.1f} g ({v/m*100:5.1f}%)")
    print("-" * 72)
    print(f"  Total Mass (AUW)      : {m:.4f} kg ({m*1000:.1f} g)")
    print(f"  CoG in FRD (rel base) : x={cog[0]*1000:+.2f} mm, y={cog[1]*1000:+.2f} mm, z={cog[2]*1000:+.2f} mm")
    print(f"    -> CoG is {cog[2]*1000:.2f} mm BELOW baseplate bottom (CAD z = {-cog[2]*1000:+.2f} mm)")
    prop_z_avg = np.mean([r["r_rel_cog_m"][2] for r in model["rotors"]])
    print(f"    -> Rotor prop plane z_rel_CoG = {prop_z_avg*1000:+.2f} mm ({-prop_z_avg*1000:.2f} mm ABOVE CoG!)")
    print("\nInertia Tensor J about CoG (kg*m^2):")
    for row in J:
        print("   ", "  ".join(f"{val:+.6e}" for val in row))
    eigvals = np.linalg.eigvalsh(J)
    print(f"  Principal moments (kg*m^2): {eigvals[0]:.6f}, {eigvals[1]:.6f}, {eigvals[2]:.6f}")

    # Example allocation matrix check with c_tau ~ 0.014 m (will be calibrated in propulsion_model.py)
    c_tau_est = 0.014
    B_cad_3d = build_allocation_matrix(model["rotors"], c_tau_est, include_z_offset=True, use_ap_code_sigma=False)
    B_cad_2d = build_allocation_matrix(model["rotors"], c_tau_est, include_z_offset=False, use_ap_code_sigma=False)
    B_ap_2d = build_allocation_matrix(model["rotors"], c_tau_est, include_z_offset=False, use_ap_code_sigma=True)

    print("\n" + "=" * 72)
    print(f"6x6 ALLOCATION MATRIX DIAGNOSTICS (c_tau = {c_tau_est*1000:.1f} mm = N*m/N)")
    print("=" * 72)
    for label, B in [
        ("CAD Exact (with z_CoG offset)", B_cad_3d),
        ("CAD Planar (z=0)", B_cad_2d),
        ("AP_MotorsTiltedHexaX.cpp (sigma flipped, z=0)", B_ap_2d),
    ]:
        # Scale moments by 1/arm_r for dimensionless condition number
        S = np.diag([1.0, 1.0, 1.0, 1.0 / 0.165, 1.0 / 0.165, 1.0 / 0.165])
        Bn = S @ B
        rank = int(np.linalg.matrix_rank(Bn))
        svals = np.linalg.svd(Bn, compute_uv=False)
        cond = svals[0] / svals[-1]
        print(f"  {label}:")
        print(f"    rank={rank}, cond={cond:.3f}, sigma_min={svals[-1]:.4f}, sigma_max={svals[0]:.4f}")
        print(f"    Yaw row Mz/T (N*m/N): {np.round(B[5, :], 4)}")

    # Check parasitic pitch/roll moment if using 2D allocator when generating Fx=5N
    B_inv_2d = np.linalg.inv(B_cad_2d)
    T_cmd = B_inv_2d @ np.array([5.0, 0.0, -m * 9.81, 0.0, 0.0, 0.0])
    W_actual = B_cad_3d @ T_cmd
    print(f"\n  [CoG Z-offset Coupling Check] Request Fx=+5N, hover Fz, M=0 via planar (z=0) allocator:")
    print(f"    Actual achieved wrench: Fx={W_actual[0]:+.2f}N, Fy={W_actual[1]:+.2f}N, Fz={W_actual[2]:+.2f}N, "
          f"Mx={W_actual[3]:+.4f}N*m, My={W_actual[4]:+.4f}N*m, Mz={W_actual[5]:+.4f}N*m")
    print(f"    -> Parasitic Pitch Moment My = {W_actual[4]:+.4f} N*m (= z_rel * Fx = {prop_z_avg*5.0:+.4f} N*m)!")

    # Save JSON summary
    out = {
        "total_mass_kg": m,
        "cog_frd_m": cog.tolist(),
        "J_cog_kgm2": J.tolist(),
        "prop_z_rel_cog_m": float(prop_z_avg),
        "mass_breakdown_kg": model["mass_breakdown_kg"],
        "rotors": [
            {
                k: (v.tolist() if isinstance(v, np.ndarray) else v)
                for k, v in r.items()
            }
            for r in model["rotors"]
        ],
    }
    with open(SIM_DIR / "vehicle_inertia.json", "w", encoding="utf-8") as f:
        json.dump(out, f, indent=2)
    print(f"\nSaved vehicle geometry & inertia summary to {SIM_DIR / 'vehicle_inertia.json'}")


if __name__ == "__main__":
    main()
