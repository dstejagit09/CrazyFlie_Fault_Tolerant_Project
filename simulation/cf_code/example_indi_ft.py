#!/usr/bin/env python3
"""
example_indi_ft.py — INDI + Reduced Attitude Fault-Tolerant Controller
=======================================================================
Combines:
1. INDI (Incremental Nonlinear Dynamic Inversion) for inner loop
2. Reduced attitude (tilt) control for outer loop
3. Thrust-preserving 3-motor allocation
4. Yaw is sacrificed (spins freely)

Based on:
- TU Delft INDI-FTC (Sun et al., 2021)
- Reduced attitude control (Mueller & D'Andrea, 2014)
- Professor Garg's cf_code dynamics

State order: [x, y, z, vx, vy, vz, phi, theta, psi, p, q, r]
"""

import numpy as np
import matplotlib.pyplot as plt
from crazyflie_control_affine import (
    DEFAULT_PARAMS,
    f,
    g,
    dynamics,
    hover_input_omega_sq,
)

# ── Physical constants ──
MASS = 0.032        # kg (from DEFAULT_PARAMS)
GRAVITY = 9.81      # m/s^2
HOVER_THRUST = MASS * GRAVITY  # ~0.314 N

# Crazyflie inertia (from DEFAULT_PARAMS)
Ixx = 1.395e-5
Iyy = 1.436e-5
Izz = 2.173e-5

# Motor scaling (from professor's code)
mu_rat = 2725063.33916469 / 36000  # firmware units → omega^2
m_max = 88000.0  # real motor limit in firmware units

# ── Simulation params ──
dt = 0.001       # 1 kHz (matches firmware)
N_STEPS = 5000   # 5 seconds
FAULT_STEP = 1000  # fault at 1.0s
FAILED_MOTOR = 1

# ── INDI Controller Gains ──
# Position PD gains
Kp_pos = np.diag([4.0, 4.0, 8.0])    # position proportional
Kd_pos = np.diag([3.0, 3.0, 5.0])    # position derivative

# Tilt (reduced attitude) gains
Kp_tilt = 12.0    # tilt proportional gain
Kd_tilt = 4.0     # tilt derivative gain (angular rate damping)

# INDI angular acceleration gain
K_indi = np.diag([30.0, 30.0, 0.0])  # roll, pitch, yaw(=0, sacrificed)

# Altitude gains
Kp_z = 8.0
Kd_z = 5.0
Ki_z = 3.0


class INDIFaultTolerantController:
    """
    INDI-based fault-tolerant controller.
    
    Architecture:
    1. Position PD → desired acceleration → desired thrust + tilt direction
    2. Reduced attitude → desired angular rates (yaw-free)
    3. INDI → desired angular acceleration → torque increments
    4. Thrust-preserving 3-motor allocation → motor commands
    """
    
    def __init__(self):
        self.z_integral = 0.0
        self.prev_omega = np.zeros(3)       # previous angular rates
        self.prev_omega_dot = np.zeros(3)   # previous angular acceleration
        self.prev_u = np.array([m_max/2]*4) # previous motor commands (firmware units)
        self.fault_active = False
        self.failed_motor = 0
        
    def reset(self):
        self.z_integral = 0.0
        self.prev_omega = np.zeros(3)
        self.prev_omega_dot = np.zeros(3)
        self.prev_u = np.array([36000.0]*4)
        self.fault_active = False
        
    def rotation_matrix(self, phi, theta, psi):
        """Body to world rotation matrix."""
        cp, sp = np.cos(phi), np.sin(phi)
        ct, st = np.cos(theta), np.sin(theta)
        cy, sy = np.cos(psi), np.sin(psi)
        
        R = np.array([
            [ct*cy, sp*st*cy - cp*sy, cp*st*cy + sp*sy],
            [ct*sy, sp*st*sy + cp*cy, cp*st*sy - sp*cy],
            [-st,   sp*ct,            cp*ct]
        ])
        return R
    
    def compute(self, x, x_des, dt):
        """
        Main control computation.
        
        Parameters:
            x: current state [x,y,z,vx,vy,vz,phi,theta,psi,p,q,r]
            x_des: desired state [x_d, y_d, z_d]
            dt: timestep
            
        Returns:
            motors: 4-element array of motor commands in firmware units
        """
        pos = x[0:3]
        vel = x[3:6]
        phi, theta, psi = x[6], x[7], x[8]
        omega = x[9:12]  # body rates [p, q, r]
        
        # ── Step 1: Position controller → desired acceleration ──
        pos_err = x_des - pos
        
        # Z integral with anti-windup
        self.z_integral += pos_err[2] * dt
        self.z_integral = np.clip(self.z_integral, -0.5, 0.5)
        
        # Desired acceleration in world frame
        a_des = np.array([
            Kp_pos[0,0] * pos_err[0] + Kd_pos[0,0] * (-vel[0]),
            Kp_pos[1,1] * pos_err[1] + Kd_pos[1,1] * (-vel[1]),
            Kp_pos[2,2] * pos_err[2] + Kd_pos[2,2] * (-vel[2]) + Ki_z * self.z_integral
        ])
        
        # Add gravity compensation
        a_des[2] += GRAVITY
        
        # ── Step 2: Desired thrust magnitude ──
        R = self.rotation_matrix(phi, theta, psi)
        body_z = R[:, 2]  # current thrust direction in world frame
        
        # Total thrust = mass * |a_des| projected onto body z
        thrust_mag = MASS * np.dot(a_des, body_z)
        thrust_mag = np.clip(thrust_mag, 0.0, MASS * GRAVITY * 2.5)
        
        # ── Step 3: Reduced attitude controller (tilt-based) ──
        # Desired thrust direction in world frame
        a_des_norm = np.linalg.norm(a_des)
        if a_des_norm > 0.01:
            n_des = a_des / a_des_norm  # desired thrust direction
        else:
            n_des = np.array([0, 0, 1])
        
        # Current thrust direction (body z-axis in world frame)
        n_cur = body_z
        
        # Tilt error: cross product gives rotation axis and sin(angle)
        tilt_err = np.cross(n_cur, n_des)
        
        # The tilt error in body frame
        tilt_err_body = R.T @ tilt_err
        
        # Desired angular rates from tilt error (only roll and pitch)
        omega_des = np.zeros(3)
        omega_des[0] = Kp_tilt * tilt_err_body[0]  # roll rate
        omega_des[1] = Kp_tilt * tilt_err_body[1]  # pitch rate
        omega_des[2] = 0.0  # yaw rate: don't try to control it
        
        # ── Step 4: INDI inner loop ──
        # Angular acceleration estimate (finite difference of gyro)
        omega_dot_meas = (omega - self.prev_omega) / dt
        
        # Low-pass filter on angular acceleration (simple first-order)
        alpha_filt = 0.9  # filter coefficient (0=no filter, 1=full filter)
        omega_dot_filt = alpha_filt * self.prev_omega_dot + (1 - alpha_filt) * omega_dot_meas
        
        # Desired angular acceleration
        omega_err = omega_des - omega
        omega_dot_des = K_indi @ omega_err - Kd_tilt * omega
        
        # INDI increment: only compute the CHANGE needed
        # delta_tau = J * (omega_dot_des - omega_dot_filt)
        J = np.diag([Ixx, Iyy, Izz])
        delta_tau = J @ (omega_dot_des - omega_dot_filt)
        
        # Store for next iteration
        self.prev_omega = omega.copy()
        self.prev_omega_dot = omega_dot_filt.copy()
        
        # ── Step 5: Convert thrust + torques to motor commands ──
        # In firmware units: T = thrust per motor, r = roll/2, p = pitch/2
        # Scale thrust from Newtons to firmware units
        # At hover: HOVER_THRUST (N) = 4 * 36000 * mu_rat * k_t
        # So thrust_fw = thrust_N / (4 * mu_rat * k_t) ≈ thrust_N / HOVER_THRUST * 36000
        T_fw = thrust_mag / HOVER_THRUST * 36000.0
        T_fw = np.clip(T_fw, 0, 68000)
        
        # Scale torques to firmware roll/pitch units
        # These are approximate scaling factors
        # At hover, roll_fw ≈ tau_roll * scale
        torque_scale = 36000.0 / (HOVER_THRUST / 4.0) * 0.1  # ~45800
        r_fw = delta_tau[0] * torque_scale / 2.0
        p_fw = delta_tau[1] * torque_scale / 2.0
        
        # Clip roll/pitch commands
        r_fw = np.clip(r_fw, -32000, 32000)
        p_fw = np.clip(p_fw, -32000, 32000)
        
        # ── Step 6: Motor allocation ──
        if self.fault_active:
            motors = self.alloc_3motor(T_fw, r_fw, p_fw, self.failed_motor)
        else:
            # Normal 4-motor allocation
            m1 = T_fw - r_fw + p_fw
            m2 = T_fw - r_fw - p_fw
            m3 = T_fw + r_fw - p_fw
            m4 = T_fw + r_fw + p_fw
            motors = np.array([m1, m2, m3, m4])
        
        motors = np.clip(motors, 0, m_max)
        self.prev_u = motors.copy()
        
        return motors
    
    def alloc_3motor(self, T, r, p, failed):
        """
        Thrust-preserving 3-motor allocation.
        Compute two motors from original formulas, cap them,
        third motor = 4T - sum of other two.
        """
        motors = np.zeros(4)

        if failed == 1:
            m2_raw = 2.0 * (T - r)
            m4_raw = 2.0 * (T + p)
            m2 = min(m2_raw, m_max)
            m4 = min(m4_raw, m_max)
            m3 = max(4.0 * T - m2 - m4, 0.0)
            m3 = min(m3, m_max)
            motors = np.array([0, m2, m3, m4])
            
        elif failed == 2:
            m1_raw = 2.0 * (T - r)
            m3_raw = 2.0 * (T - p)
            m1 = min(m1_raw, m_max)
            m3 = min(m3_raw, m_max)
            m4 = max(4.0 * T - m1 - m3, 0.0)
            m4 = min(m4, m_max)
            motors = np.array([m1, 0, m3, m4])
            
        elif failed == 3:
            m1_raw = 2.0 * (p - r)
            m2_raw = 2.0 * (T - p)
            m1 = min(m1_raw, m_max)
            m2 = min(m2_raw, m_max)
            m4 = max(4.0 * T - m1 - m2, 0.0)
            m4 = min(m4, m_max)
            motors = np.array([m1, m2, 0, m4])
            
        elif failed == 4:
            m1_raw = 2.0 * (T + p)
            m3_raw = 2.0 * (T + r)
            m1 = min(m1_raw, m_max)
            m3 = min(m3_raw, m_max)
            m2 = max(4.0 * T - m1 - m3, 0.0)
            m2 = min(m2, m_max)
            motors = np.array([m1, m2, m3, 0])
            
        return motors
    
    def inject_fault(self, motor_id):
        self.fault_active = True
        self.failed_motor = motor_id


def main():
    # Initial state: hovering at z = 1.0 m
    x = np.zeros(12)
    x[2] = 1.0
    
    # Desired position
    x_des = np.array([0.0, 0.0, 1.0])
    
    # Controller
    ctrl = INDIFaultTolerantController()
    ctrl.reset()
    
    # Logging
    log_x = []
    log_m = []
    log_t = []
    
    print(f"{'='*70}")
    print(f"  INDI + Reduced Attitude Fault-Tolerant Controller")
    print(f"  Failed motor: {FAILED_MOTOR}")
    print(f"  Fault at: {FAULT_STEP * dt:.1f}s")
    print(f"  m_max: {m_max:.0f}")
    print(f"  Simulation: {N_STEPS * dt:.1f}s at {1/dt:.0f}Hz")
    print(f"{'='*70}")
    
    for tick in range(N_STEPS):
        t = tick * dt
        
        # Inject fault
        if tick == FAULT_STEP:
            ctrl.inject_fault(FAILED_MOTOR)
            print(f"\n  t={t:.2f}s  *** FAULT INJECTED *** motor {FAILED_MOTOR}")
            # After fault, command slow descent
            x_des[2] = x[2]  # hold current altitude initially
        
        # After fault, slowly lower setpoint (0.1 m/s descent)
        if tick > FAULT_STEP:
            x_des[2] -= 0.1 * dt
            x_des[2] = max(x_des[2], 0.0)
        
        # Compute control
        motors = ctrl.compute(x, x_des, dt)
        
        # Convert to omega^2 for dynamics
        u = (motors * mu_rat).reshape(4, 1)
        
        # Forward dynamics
        xdot = dynamics(x, u, DEFAULT_PARAMS)
        x = x + xdot * dt
        
        # State clipping (same as professor's code)
        x[6] = np.clip(x[6], -np.pi/2, np.pi/2)    # roll
        x[7] = np.clip(x[7], -np.pi/4, np.pi/4)    # pitch  
        x[8] = np.clip(x[8], -np.pi, np.pi)         # yaw
        x[9] = np.clip(x[9], -100, 100)             # p
        x[10] = np.clip(x[10], -100, 100)           # q
        x[11] = np.clip(x[11], -100, 100)           # r
        
        # Log
        log_x.append(x.copy())
        log_m.append(motors.copy())
        log_t.append(t)
        
        # Print every 500ms
        if tick % 500 == 0:
            phase = "NORMAL" if not ctrl.fault_active else "FAULT "
            print(f"  t={t:5.2f}s [{phase}] z={x[2]:6.3f} "
                  f"m1={motors[0]:6.0f} m2={motors[1]:6.0f} "
                  f"m3={motors[2]:6.0f} m4={motors[3]:6.0f} "
                  f"phi={np.degrees(x[6]):6.1f} theta={np.degrees(x[7]):6.1f} "
                  f"psi={np.degrees(x[8]):6.1f} "
                  f"p={x[9]:6.1f} q={x[10]:6.1f} r={x[11]:6.1f}")
        
        # Safety stop
        if abs(x[6]) > np.pi/2 or abs(x[7]) > np.pi/2:
            print(f"\n  *** SAFETY STOP at t={t:.3f}s ***")
            print(f"  z={x[2]:.3f}  phi={np.degrees(x[6]):.1f}  "
                  f"theta={np.degrees(x[7]):.1f}")
            break
    
    # Convert to arrays
    log_x = np.array(log_x)
    log_m = np.array(log_m)
    log_t = np.array(log_t)
    
    # Results
    ft_start = min(FAULT_STEP, len(log_x))
    if ft_start < len(log_x):
        ft_data = log_x[ft_start:]
        ft_motors = log_m[ft_start:]
        print(f"\n{'='*60}")
        print(f"  RESULTS (after fault at t={FAULT_STEP*dt:.1f}s)")
        print(f"{'='*60}")
        print(f"  Survived     : {(len(log_x) - ft_start) * dt:.2f}s")
        print(f"  Max |roll|   : {np.max(np.abs(np.degrees(ft_data[:, 6]))):.1f} deg")
        print(f"  Max |pitch|  : {np.max(np.abs(np.degrees(ft_data[:, 7]))):.1f} deg")
        print(f"  Max |yaw rate|: {np.max(np.abs(ft_data[:, 11])):.1f} rad/s")
        print(f"  Final z      : {ft_data[-1, 2]:.3f} m")
        print(f"  Z range      : {np.min(ft_data[:, 2]):.3f} - {np.max(ft_data[:, 2]):.3f} m")
    
    # ── Plots ──
    fig, axes = plt.subplots(5, 1, figsize=(14, 12), sharex=True)
    fig.suptitle(f'INDI + Reduced Attitude FTC — Motor {FAILED_MOTOR} Failed', fontsize=14)
    
    # Z position
    axes[0].plot(log_t, log_x[:, 2], 'b-', linewidth=1.5)
    axes[0].axvline(x=FAULT_STEP * dt, color='r', linestyle='--', label='Fault')
    axes[0].set_ylabel('Z (m)')
    axes[0].legend()
    axes[0].grid(True, alpha=0.3)
    
    # Roll and Pitch
    axes[1].plot(log_t, np.degrees(log_x[:, 6]), 'r-', label='Roll (phi)', linewidth=1)
    axes[1].plot(log_t, np.degrees(log_x[:, 7]), 'g-', label='Pitch (theta)', linewidth=1)
    axes[1].axvline(x=FAULT_STEP * dt, color='r', linestyle='--')
    axes[1].set_ylabel('Angle (deg)')
    axes[1].legend()
    axes[1].grid(True, alpha=0.3)
    
    # Yaw
    axes[2].plot(log_t, np.degrees(log_x[:, 8]), 'purple', linewidth=1)
    axes[2].axvline(x=FAULT_STEP * dt, color='r', linestyle='--')
    axes[2].set_ylabel('Yaw (deg)')
    axes[2].grid(True, alpha=0.3)
    
    # Angular rates
    axes[3].plot(log_t, log_x[:, 9], 'r-', label='p (roll rate)', linewidth=0.8)
    axes[3].plot(log_t, log_x[:, 10], 'g-', label='q (pitch rate)', linewidth=0.8)
    axes[3].plot(log_t, log_x[:, 11], 'b-', label='r (yaw rate)', linewidth=0.8)
    axes[3].axvline(x=FAULT_STEP * dt, color='r', linestyle='--')
    axes[3].set_ylabel('Rate (rad/s)')
    axes[3].legend()
    axes[3].grid(True, alpha=0.3)
    
    # Motor commands
    colors = ['red', 'blue', 'green', 'orange']
    labels = ['M1', 'M2', 'M3', 'M4']
    for i in range(4):
        axes[4].plot(log_t, log_m[:, i], color=colors[i], label=labels[i], linewidth=0.8)
    axes[4].axvline(x=FAULT_STEP * dt, color='r', linestyle='--')
    axes[4].set_ylabel('Motor (FW units)')
    axes[4].set_xlabel('Time (s)')
    axes[4].legend()
    axes[4].grid(True, alpha=0.3)
    
    plt.tight_layout()
    plt.savefig('indi_ft_result.png', dpi=150)
    print(f"\n  Plot saved: indi_ft_result.png")
    plt.show()


if __name__ == "__main__":
    main()
