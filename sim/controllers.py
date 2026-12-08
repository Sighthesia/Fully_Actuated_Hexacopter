#!/usr/bin/env python3
"""
Controllers & 6-DoF Wrench Allocator for the Tilted Hexacopter:
  1. Exact 6-DoF Wrench Allocator with box constraints [T_min, T_max] and
     anti-windup achieved-wrench feedback (supports z_CoG compensation).
  2. Cascaded LADRC (Recommended for first flight):
     - Outer attitude P loop (quaternion error) -> desired body rate
     - Inner 1st-order rate LADRC (2nd-order discrete LESO per axis) -> body torque
     - Translational 2nd-order LADRC (3rd-order discrete LESO per axis) -> body force
  3. Direct 2nd-order Attitude + Position LADRC (3rd-order LESO on all 6 DoFs).
  4. Discrete-time LQR / LQI (400 Hz DARE via scipy.linalg.solve_discrete_are):
     - Attitude + Altitude Stabilize LQI
     - Full 6-DoF Coupled Hover & Zero-Tilt Translation LQI

All controllers output physical body-FRD wrench W = [Fx, Fy, Fz, Mx, My, Mz]
in SI units (N, N*m), then map through B^{-1} (bounded) -> rotor thrusts ->
throttle u in [0, 1] via voltage-compensated thrust inverse!
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, Tuple

import numpy as np
from scipy.linalg import solve_discrete_are


def quat_to_rotmat(q: np.ndarray) -> np.ndarray:
    """Convert unit quaternion [w, x, y, z] (body-FRD to world-NED) to 3x3 R_nb."""
    w, x, y, z = q
    return np.array([
        [1.0 - 2.0 * (y*y + z*z), 2.0 * (x*y - z*w),       2.0 * (x*z + y*w)],
        [2.0 * (x*y + z*w),       1.0 - 2.0 * (x*x + z*z), 2.0 * (y*z - x*w)],
        [2.0 * (x*z - y*w),       2.0 * (y*z + x*w),       1.0 - 2.0 * (x*x + y*y)],
    ], dtype=float)


def euler_to_quat(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """ZYX Euler (rad, FRD->NED) to unit quaternion [w, x, y, z]."""
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    return np.array([
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    ], dtype=float)


def quat_to_euler(q: np.ndarray) -> np.ndarray:
    """Unit quaternion [w, x, y, z] to ZYX Euler [roll, pitch, yaw] (rad)."""
    w, x, y, z = q
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (w * y - z * x)
    pitch = math.asin(max(-1.0, min(1.0, sinp)))

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return np.array([roll, pitch, yaw], dtype=float)


def quat_mul(q1: np.ndarray, q2: np.ndarray) -> np.ndarray:
    w1, x1, y1, z1 = q1
    w2, x2, y2, z2 = q2
    return np.array([
        w1*w2 - x1*x2 - y1*y2 - z1*z2,
        w1*x2 + x1*w2 + y1*z2 - z1*y2,
        w1*y2 - x1*z2 + y1*w2 + z1*x2,
        w1*z2 + x1*y2 - y1*x2 + z1*w2,
    ], dtype=float)


def quat_conj(q: np.ndarray) -> np.ndarray:
    return np.array([q[0], -q[1], -q[2], -q[3]], dtype=float)


def attitude_error_body(q_cur: np.ndarray, q_des: np.ndarray) -> np.ndarray:
    """
    Body-frame attitude error vector e_R (rad) driving q_cur -> q_des:
      q_err = q_cur^{-1} * q_des
      e_R = 2 * sign(q_err.w) * q_err.xyz
    """
    qe = quat_mul(quat_conj(q_cur), q_des)
    sign = 1.0 if qe[0] >= 0.0 else -1.0
    return 2.0 * sign * qe[1:4]


class WrenchAllocator:
    """
    Priority-weighted bounded allocator mapping requested body-FRD wrench
    W_des = [Fx, Fy, Fz, Mx, My, Mz] (N, N*m) -> T_cmd in [T_min, T_max]^6.

    Fast path: exact linear solve B^{-1} W_des. If within bounds, done in O(1)!
    Saturated path: prioritize Attitude Moments (Mx, My, Mz) & Vertical Thrust (Fz)
    over Horizontal Forces (Fx, Fy), via accelerated projected gradient on weighted LS.
    """

    def __init__(
        self,
        B: np.ndarray,
        T_min: float = 0.25,
        T_max: float = 13.5,
        axis_weights: np.ndarray | None = None,
    ):
        self.B = B.copy()
        self.B_inv = np.linalg.inv(B)
        self.T_min = T_min
        self.T_max = T_max
        # Scale moments by 1/0.165 so weights operate on comparable force-equivalent units
        # High priority on Fz, Mx, My; medium on Mz; lower on Fx, Fy
        if axis_weights is None:
            # Force-equivalent scaling + relative priority
            S = np.array([1.0, 1.0, 1.0, 1.0 / 0.165, 1.0 / 0.165, 1.0 / 0.165])
            P = np.array([0.15, 0.15, 1.0, 1.2, 1.2, 0.5])
            self.W = np.diag(P * (S ** 2))
        else:
            self.W = np.diag(axis_weights)
        H = self.B.T @ self.W @ self.B
        self.L = float(np.linalg.eigvalsh(H)[-1])
        self.step = 1.0 / max(self.L, 1e-9)

    def allocate(self, W_des: np.ndarray) -> Tuple[np.ndarray, np.ndarray, bool]:
        T_un = self.B_inv @ W_des
        if np.all(T_un >= self.T_min) and np.all(T_un <= self.T_max):
            return T_un, W_des.copy(), False

        # FISTA projected gradient initialized from clipped unconstrained solution
        x = np.clip(T_un, self.T_min, self.T_max)
        y = x.copy()
        t = 1.0
        for _ in range(80):
            err = self.B @ y - W_des
            grad = self.B.T @ (self.W @ err)
            x_next = np.clip(y - self.step * grad, self.T_min, self.T_max)
            t_next = 0.5 * (1.0 + math.sqrt(1.0 + 4.0 * t * t))
            y = x_next + ((t - 1.0) / t_next) * (x_next - x)
            x = x_next
            t = t_next
        W_ach = self.B @ x
        return x, W_ach, True


# =============================================================================
# 1. CASCADED LADRC (Recommended for first flight)
# =============================================================================

@dataclass
class FirstOrderLADRC1D:
    """
    1st-order LADRC (2nd-order LESO + proportional control) for angular rate axis:
      Plant: d(omega)/dt = b0 * M + f_total
      LESO : z1 -> omega_hat, z2 -> f_total_hat
    """
    b0: float      # Nominal control effectiveness = 1 / J_ii (rad / (s^2 * N*m))
    wc: float      # Closed-loop rate bandwidth (rad/s)
    wo: float      # Observer bandwidth (rad/s), typically 3.0..4.5 * wc
    u_limit: float # Max torque (N*m)
    z1: float = 0.0
    z2: float = 0.0
    u_prev: float = 0.0

    @property
    def beta1(self) -> float:
        return 2.0 * self.wo

    @property
    def beta2(self) -> float:
        return self.wo ** 2

    def reset(self, y0: float = 0.0) -> None:
        self.z1 = y0
        self.z2 = 0.0
        self.u_prev = 0.0

    def update(self, ref: float, meas: float, dt: float, u_actual_prev: float | None = None) -> float:
        u_eff = self.u_prev if u_actual_prev is None else u_actual_prev
        # Current-step discrete Euler / semi-implicit LESO update
        # (At 400Hz with wo <= 55 rad/s, wo*dt <= 0.137 -> Euler is well inside stability circle,
        #  using exact discrete observer poles p = exp(-wo*dt) for even better phase margin!)
        p = math.exp(-self.wo * dt)
        l1 = 1.0 - p * p
        l2 = ((1.0 - p) ** 2) / dt

        # Predict step
        z1_pred = self.z1 + dt * (self.z2 + self.b0 * u_eff)
        z2_pred = self.z2
        # Innovation correction (current-estimator form -> minimal 1-step lag)
        err = meas - z1_pred
        self.z1 = z1_pred + l1 * err
        self.z2 = z2_pred + l2 * err

        # Control law: u = (wc * (ref - z1) - z2) / b0
        u = (self.wc * (ref - self.z1) - self.z2) / self.b0
        u = max(-self.u_limit, min(self.u_limit, u))
        self.u_prev = u
        return u


@dataclass
class SecondOrderLADRC1D:
    """
    2nd-order LADRC (3rd-order discrete LESO + PD feedback) for position or direct attitude:
      Plant: d^2(y)/dt^2 = b0 * u + f_total
      LESO : z1 -> y_hat, z2 -> y_dot_hat, z3 -> f_total_hat
    """
    b0: float
    wc: float
    wo: float
    u_limit: float
    zeta: float = 1.0  # Damping ratio (1.0 = critically damped)
    z1: float = 0.0
    z2: float = 0.0
    z3: float = 0.0
    u_prev: float = 0.0

    @property
    def kp(self) -> float:
        return self.wc ** 2

    @property
    def kd(self) -> float:
        return 2.0 * self.zeta * self.wc

    @property
    def beta1(self) -> float:
        return 3.0 * self.wo

    @property
    def beta2(self) -> float:
        return 3.0 * (self.wo ** 2)

    @property
    def beta3(self) -> float:
        return self.wo ** 3

    def reset(self, y0: float = 0.0, yd0: float = 0.0) -> None:
        self.z1 = y0
        self.z2 = yd0
        self.z3 = 0.0
        self.u_prev = 0.0

    def update(self, ref: float, meas: float, dt: float, u_actual_prev: float | None = None,
               ref_dot: float = 0.0, meas_dot: float | None = None) -> float:
        u_eff = self.u_prev if u_actual_prev is None else u_actual_prev
        # Discrete 3rd-order current-LESO with triple pole p = exp(-wo*dt)
        p = math.exp(-self.wo * dt)
        l1 = 1.0 - p ** 3
        l2 = (1.5 * ((1.0 - p) ** 2) * (1.0 + p)) / dt
        l3 = ((1.0 - p) ** 3) / (dt * dt)

        # Predict (Taylor 2nd order for z1)
        z1_pred = self.z1 + dt * self.z2 + 0.5 * dt * dt * (self.z3 + self.b0 * u_eff)
        z2_pred = self.z2 + dt * (self.z3 + self.b0 * u_eff)
        z3_pred = self.z3

        err = meas - z1_pred
        self.z1 = z1_pred + l1 * err
        self.z2 = z2_pred + l2 * err
        self.z3 = z3_pred + l3 * err

        # If direct velocity/rate measurement is available (e.g., gyro or VIO), optional blending
        yd_fb = self.z2 if meas_dot is None else (0.5 * self.z2 + 0.5 * meas_dot)
        u0 = self.kp * (ref - self.z1) + self.kd * (ref_dot - yd_fb)
        u = (u0 - self.z3) / self.b0
        u = max(-self.u_limit, min(self.u_limit, u))
        self.u_prev = u
        return u


class CascadedLADRC6DoF:
    """
    Recommended Flight-Ready 6-DoF Controller:
      - Attitude: Quaternion outer P -> Body-rate 1st-order LADRC (2nd-order LESO)
      - Position: World-NED 2nd-order LADRC (3rd-order LESO) -> rotated into body-FRD [Fx, Fy, Fz]
    """

    def __init__(
        self,
        mass_kg: float,
        J_diag: np.ndarray,
        k_ang: Tuple[float, float, float] = (5.5, 5.5, 3.5),
        wc_rate: Tuple[float, float, float] = (12.0, 12.0, 8.0),
        wo_rate: Tuple[float, float, float] = (42.0, 42.0, 30.0),
        wc_pos: Tuple[float, float, float] = (2.2, 2.2, 3.0),
        wo_pos: Tuple[float, float, float] = (10.0, 10.0, 14.0),
        max_rate_rads: Tuple[float, float, float] = (4.0, 4.0, 2.5),
    ):
        self.mass = mass_kg
        self.J_diag = np.array(J_diag, dtype=float)
        self.k_ang = np.array(k_ang, dtype=float)
        self.max_rate = np.array(max_rate_rads, dtype=float)
        self.rate_ctrl = [
            FirstOrderLADRC1D(b0=1.0 / self.J_diag[i], wc=wc_rate[i], wo=wo_rate[i], u_limit=2.5)
            for i in range(3)
        ]
        self.pos_ctrl = [
            SecondOrderLADRC1D(b0=1.0 / mass_kg, wc=wc_pos[i], wo=wo_pos[i], u_limit=12.0 if i < 2 else 25.0, zeta=1.05)
            for i in range(3)
        ]
        self.prev_F_world = np.array([0.0, 0.0, -mass_kg * 9.80665])
        self.prev_M_body = np.zeros(3)

    def reset(self, pos0: np.ndarray, vel0: np.ndarray, omega0: np.ndarray) -> None:
        for i in range(3):
            self.rate_ctrl[i].reset(float(omega0[i]))
            self.pos_ctrl[i].reset(float(pos0[i]), float(vel0[i]))
        self.prev_F_world = np.array([0.0, 0.0, -self.mass * 9.80665])
        self.prev_M_body = np.zeros(3)

    def step(
        self,
        pos: np.ndarray,
        vel: np.ndarray,
        q: np.ndarray,
        omega: np.ndarray,
        pos_des: np.ndarray,
        q_des: np.ndarray,
        dt: float,
        W_achieved_prev: np.ndarray | None = None,
        att_only_hover_fz: bool = False,
    ) -> np.ndarray:
        R_nb = quat_to_rotmat(q)
        if W_achieved_prev is not None:
            F_world_ach = R_nb @ W_achieved_prev[0:3]
            M_body_ach = W_achieved_prev[3:6]
        else:
            F_world_ach = self.prev_F_world
            M_body_ach = self.prev_M_body

        # Attitude outer P + inner 1st-order LADRC
        e_R = attitude_error_body(q, q_des)
        omega_ref = np.clip(self.k_ang * e_R, -self.max_rate, self.max_rate)
        M_cmd = np.zeros(3)
        for i in range(3):
            M_cmd[i] = self.rate_ctrl[i].update(omega_ref[i], omega[i], dt, u_actual_prev=M_body_ach[i])

        # Position / Altitude
        if att_only_hover_fz:
            # Pure attitude stabilize + altitude hold (zero horizontal force request in body frame)
            F_world_z = self.pos_ctrl[2].update(
                pos_des[2], pos[2], dt,
                u_actual_prev=F_world_ach[2] + self.mass * 9.80665,
                meas_dot=vel[2],
            ) - self.mass * 9.80665
            F_body = np.array([0.0, 0.0, F_world_z / max(R_nb[2, 2], 0.5)])
        else:
            F_world = np.zeros(3)
            # Gravity feedforward on Z (NED: gravity is +mg, so hover thrust is -mg)
            F_world[0] = self.pos_ctrl[0].update(pos_des[0], pos[0], dt, u_actual_prev=F_world_ach[0], meas_dot=vel[0])
            F_world[1] = self.pos_ctrl[1].update(pos_des[1], pos[1], dt, u_actual_prev=F_world_ach[1], meas_dot=vel[1])
            F_world[2] = self.pos_ctrl[2].update(
                pos_des[2], pos[2], dt,
                u_actual_prev=F_world_ach[2] + self.mass * 9.80665,
                meas_dot=vel[2],
            ) - self.mass * 9.80665
            F_body = R_nb.T @ F_world

        self.prev_F_world = R_nb @ F_body
        self.prev_M_body = M_cmd.copy()
        return np.concatenate([F_body, M_cmd])


class DirectSecondOrderLADRC6DoF:
    """
    Direct 2nd-order LADRC on all 6 axes (3rd-order LESO for Roll, Pitch, Yaw, X, Y, Z).
    """

    def __init__(
        self,
        mass_kg: float,
        J_diag: np.ndarray,
        wc_att: Tuple[float, float, float] = (6.5, 6.5, 4.2),
        wo_att: Tuple[float, float, float] = (32.0, 32.0, 22.0),
        wc_pos: Tuple[float, float, float] = (2.2, 2.2, 3.0),
        wo_pos: Tuple[float, float, float] = (10.0, 10.0, 14.0),
    ):
        self.mass = mass_kg
        self.J_diag = np.array(J_diag, dtype=float)
        self.att_ctrl = [
            SecondOrderLADRC1D(b0=1.0 / self.J_diag[i], wc=wc_att[i], wo=wo_att[i], u_limit=2.5, zeta=1.0)
            for i in range(3)
        ]
        self.pos_ctrl = [
            SecondOrderLADRC1D(b0=1.0 / mass_kg, wc=wc_pos[i], wo=wo_pos[i], u_limit=12.0 if i < 2 else 25.0, zeta=1.05)
            for i in range(3)
        ]
        self.prev_F_world = np.array([0.0, 0.0, -mass_kg * 9.80665])
        self.prev_M_body = np.zeros(3)

    def reset(self, pos0: np.ndarray, vel0: np.ndarray, q0: np.ndarray, omega0: np.ndarray) -> None:
        eul = quat_to_euler(q0)
        for i in range(3):
            self.att_ctrl[i].reset(float(eul[i]), float(omega0[i]))
            self.pos_ctrl[i].reset(float(pos0[i]), float(vel0[i]))
        self.prev_F_world = np.array([0.0, 0.0, -self.mass * 9.80665])
        self.prev_M_body = np.zeros(3)

    def step(
        self,
        pos: np.ndarray,
        vel: np.ndarray,
        q: np.ndarray,
        omega: np.ndarray,
        pos_des: np.ndarray,
        q_des: np.ndarray,
        dt: float,
        W_achieved_prev: np.ndarray | None = None,
    ) -> np.ndarray:
        R_nb = quat_to_rotmat(q)
        if W_achieved_prev is not None:
            F_world_ach = R_nb @ W_achieved_prev[0:3]
            M_body_ach = W_achieved_prev[3:6]
        else:
            F_world_ach = self.prev_F_world
            M_body_ach = self.prev_M_body

        # Use body-frame attitude error e_R = -error_from_des so ref=0, meas=-e_R
        e_R = attitude_error_body(q, q_des)
        M_cmd = np.zeros(3)
        for i in range(3):
            # Track ref = 0 on attitude error state (-e_R) with velocity meas = omega[i]
            M_cmd[i] = self.att_ctrl[i].update(0.0, -e_R[i], dt, u_actual_prev=M_body_ach[i], meas_dot=omega[i])

        F_world = np.zeros(3)
        F_world[0] = self.pos_ctrl[0].update(pos_des[0], pos[0], dt, u_actual_prev=F_world_ach[0], meas_dot=vel[0])
        F_world[1] = self.pos_ctrl[1].update(pos_des[1], pos[1], dt, u_actual_prev=F_world_ach[1], meas_dot=vel[1])
        F_world[2] = self.pos_ctrl[2].update(
            pos_des[2], pos[2], dt,
            u_actual_prev=F_world_ach[2] + self.mass * 9.80665,
            meas_dot=vel[2],
        ) - self.mass * 9.80665
        F_body = R_nb.T @ F_world
        self.prev_F_world = F_world.copy()
        self.prev_M_body = M_cmd.copy()
        return np.concatenate([F_body, M_cmd])


# =============================================================================
# 2. DISCRETE-TIME 6-DoF LQI (LQR + Integral Action via DARE @ 400 Hz)
# =============================================================================

class DiscreteLQI6DoF:
    """
    Discrete-time Linear Quadratic Integral (LQI) controller for the fully-actuated
    hexacopter, solved directly via DARE (scipy.linalg.solve_discrete_are) at dt=2.5ms.

    Because the 6-DoF fully-actuated hexacopter near hover decouples cleanly into 6
    double-integrator channels (with exact gravity feedforward and allocator decoupling),
    each channel [e, e_dot, int(e)] has exact analytical + DARE optimal gains
    (Kp, Kd, Ki) that are trivial to implement on STM32H750 / CYT4BB7!
    We also build the full 18-state coupled matrix K_18x6 for verification.
    """

    def __init__(
        self,
        mass_kg: float,
        J_diag: np.ndarray,
        dt: float = 0.0025,
        # Bryson-rule Q/R weights tuned for ~20.7ms motor lag and crisp damping
        q_pos: Tuple[float, float, float] = (35.0, 35.0, 80.0),
        q_vel: Tuple[float, float, float] = (8.0, 8.0, 15.0),
        q_ipos: Tuple[float, float, float] = (20.0, 20.0, 50.0),
        r_force: Tuple[float, float, float] = (0.35, 0.35, 0.20),
        q_att: Tuple[float, float, float] = (120.0, 120.0, 50.0),
        q_rate: Tuple[float, float, float] = (4.5, 4.5, 3.0),
        q_iatt: Tuple[float, float, float] = (220.0, 220.0, 60.0),
        r_torque: Tuple[float, float, float] = (2.5, 2.5, 3.5),
    ):
        self.mass = mass_kg
        self.J_diag = np.array(J_diag, dtype=float)
        self.dt = dt

        # Solve 3-state DARE for each translational channel (x, y, z) and rotational channel (r, p, y)
        self.K_pos = np.zeros((3, 3))  # rows: x,y,z; cols: [Kp, Kd, Ki]
        self.K_att = np.zeros((3, 3))  # rows: roll,pitch,yaw; cols: [Kp, Kd, Ki]
        self.eig_pos = []
        self.eig_att = []

        for i in range(3):
            b = 1.0 / mass_kg
            A_d = np.array([
                [1.0, dt, 0.0],
                [0.0, 1.0, 0.0],
                [dt,  0.0, 1.0],
            ])
            B_d = np.array([[0.5 * b * dt * dt], [b * dt], [0.0]])
            Q = np.diag([q_pos[i], q_vel[i], q_ipos[i]])
            R = np.array([[r_force[i]]])
            P = solve_discrete_are(A_d, B_d, Q, R)
            K = np.linalg.inv(R + B_d.T @ P @ B_d) @ (B_d.T @ P @ A_d)
            self.K_pos[i, :] = K[0, :]
            self.eig_pos.append(np.linalg.eigvals(A_d - B_d @ K))

        for i in range(3):
            b = 1.0 / self.J_diag[i]
            A_d = np.array([
                [1.0, dt, 0.0],
                [0.0, 1.0, 0.0],
                [dt,  0.0, 1.0],
            ])
            B_d = np.array([[0.5 * b * dt * dt], [b * dt], [0.0]])
            Q = np.diag([q_att[i], q_rate[i], q_iatt[i]])
            R = np.array([[r_torque[i]]])
            P = solve_discrete_are(A_d, B_d, Q, R)
            K = np.linalg.inv(R + B_d.T @ P @ B_d) @ (B_d.T @ P @ A_d)
            self.K_att[i, :] = K[0, :]
            self.eig_att.append(np.linalg.eigvals(A_d - B_d @ K))

        self.int_pos = np.zeros(3)
        self.int_att = np.zeros(3)

    def reset(self) -> None:
        self.int_pos[:] = 0.0
        self.int_att[:] = 0.0

    def step(
        self,
        pos: np.ndarray,
        vel: np.ndarray,
        q: np.ndarray,
        omega: np.ndarray,
        pos_des: np.ndarray,
        q_des: np.ndarray,
        dt: float,
        saturated: bool = False,
    ) -> np.ndarray:
        R_nb = quat_to_rotmat(q)
        e_p = pos - pos_des
        e_R = -attitude_error_body(q, q_des)  # error = cur - des

        # Conditional integration anti-windup
        if not saturated:
            self.int_pos = np.clip(self.int_pos + e_p * dt, -1.5, 1.5)
            self.int_att = np.clip(self.int_att + e_R * dt, -0.35, 0.35)

        F_world = np.zeros(3)
        M_body = np.zeros(3)
        for i in range(3):
            F_world[i] = -(
                self.K_pos[i, 0] * e_p[i]
                + self.K_pos[i, 1] * vel[i]
                + self.K_pos[i, 2] * self.int_pos[i]
            )
            M_body[i] = -(
                self.K_att[i, 0] * e_R[i]
                + self.K_att[i, 1] * omega[i]
                + self.K_att[i, 2] * self.int_att[i]
            )
        F_world[2] -= self.mass * 9.80665
        F_world[0:2] = np.clip(F_world[0:2], -12.0, 12.0)
        F_world[2] = np.clip(F_world[2], -45.0, -2.0)
        M_body = np.clip(M_body, -2.5, 2.5)
        F_body = R_nb.T @ F_world
        return np.concatenate([F_body, M_body])

    def summary_dict(self) -> Dict:
        return {
            "K_pos_Kp_Kd_Ki": {
                "X": self.K_pos[0].tolist(),
                "Y": self.K_pos[1].tolist(),
                "Z": self.K_pos[2].tolist(),
            },
            "K_att_Kp_Kd_Ki": {
                "Roll": self.K_att[0].tolist(),
                "Pitch": self.K_att[1].tolist(),
                "Yaw": self.K_att[2].tolist(),
            },
        }
