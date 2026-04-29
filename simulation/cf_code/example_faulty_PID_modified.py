#!/usr/bin/env python3
"""
Modified faulty PID - uses thrust-preserving 3-motor allocation.
Based on professor's example_faulty_PID.py structure.
"""

from crazyflie_pid_controller import (
    Attitude,
    CrazyfliePIDController,
    Mode,
    Setpoint,
    SetpointMode,
    Vec3,
    setpoint_to_rpyt,
    state_and_sensors_from_standard_state_vector,
)

import numpy as np
import matplotlib.pyplot as plt

from crazyflie_control_affine import (
    DEFAULT_PARAMS,
    f,
    g,
    dynamics,
    hover_input_omega_sq,
    allocation_matrix_omega_sq,
    allocation_matrix_thrust,
)

def main():
    # Calibration from real hover data
    # Your hardware: avg hover motor PWM ~ 46554
    # Professor's code uses thrust_base = 36000
    mu_rat = 2725063.33916469 / 36000  # keep professor's scaling for now
    m_max = 65535  # actual UINT16 max # = 54000 motor max in firmware units

    FAILED_MOTOR = 1
    N_STEPS = 10000  # 10 seconds
    FAULT_STEP = 1000  # inject fault at 1 second

    # Initial state: hovering at z = 1.0 m
    x = np.zeros(12)
    x[2] = 1.0

    # Setpoint: hold position at z = 1.0
    setpoint = Setpoint(
        attitude=Attitude(roll=0.0, pitch=0.0, yaw=0.0),
        position=Vec3(0.0, 0.0, 1.0),
        velocity=Vec3(0.0, 0.0, 0.0),
        mode=SetpointMode(
            x=Mode.ABS, y=Mode.ABS, z=Mode.ABS,
            yaw=Mode.ABS, roll=Mode.DISABLE, pitch=Mode.DISABLE,
        ),
    )

    controller = CrazyfliePIDController()

    x_plot = []
    m_plot = []
    T_plot = []

    print(f"{'='*70}")
    print(f"  Thrust-Preserving 3-Motor Simulation")
    print(f"  Failed motor: {FAILED_MOTOR}")
    print(f"  Fault at step: {FAULT_STEP} ({FAULT_STEP*0.001:.1f}s)")
    print(f"  mu_rat: {mu_rat:.2f}")
    print(f"  m_max: {m_max:.0f}")
    print(f"{'='*70}")

    for tick in range(N_STEPS):
        state, sensors = state_and_sensors_from_standard_state_vector(x)

        thrust, roll, pitch, yaw = setpoint_to_rpyt(
            controller, setpoint, state, sensors, tick=tick
        )

        T_plot.append(np.array([thrust, roll, pitch, yaw]))

        t = thrust
        r = roll / 2.0
        p = pitch / 2.0
        y = yaw

        if tick < FAULT_STEP:
            # Normal 4-motor
            m1 = t - r + p + y
            m2 = t - r - p - y
            m3 = t + r - p + y
            m4 = t + r + p - y
        else:
            # Disable yaw after fault - yaw is uncontrollable
            y = 0.0

            # Clamp thrust so 2*T stays under motor max
            maxT = 15000.0
            if t > maxT:
                t = maxT

            # Thrust-preserving 3-motor allocation
            if FAILED_MOTOR == 1:
                m1 = 0.0
                m2_raw = 2.0 * (t - r)
                m4_raw = 2.0 * (t + p)

                m2 = min(m2_raw, m_max)
                m4 = min(m4_raw, m_max)
                m3 = 4.0 * t - m2 - m4
                m3 = max(m3, 0.0)
                m3 = min(m3, m_max)

            elif FAILED_MOTOR == 2:
                m2 = 0.0
                m1_raw = 2.0 * (t - r)
                m3_raw = 2.0 * (t - p)

                m1 = min(m1_raw, m_max)
                m3 = min(m3_raw, m_max)
                m4 = 4.0 * t - m1 - m3
                m4 = max(m4, 0.0)
                m4 = min(m4, m_max)

            elif FAILED_MOTOR == 3:
                m3 = 0.0
                m1_raw = 2.0 * (p - r)
                m2_raw = 2.0 * (t - p)

                m1 = min(m1_raw, m_max)
                m2 = min(m2_raw, m_max)
                m4 = 4.0 * t - m1 - m2
                m4 = max(m4, 0.0)
                m4 = min(m4, m_max)

            elif FAILED_MOTOR == 4:
                m4 = 0.0
                m1_raw = 2.0 * (t + p)
                m3_raw = 2.0 * (t + r)

                m1 = min(m1_raw, m_max)
                m3 = min(m3_raw, m_max)
                m2 = 4.0 * t - m1 - m3
                m2 = max(m2, 0.0)
                m2 = min(m2, m_max)

        motors = np.clip([m1, m2, m3, m4], 0, m_max)
        u = (motors * mu_rat).reshape(4, 1)

        # Forward dynamics
        xdot = dynamics(x, u, DEFAULT_PARAMS)
        x = x + xdot * 0.001

        x[6] = np.clip(x[6], -np.pi/2, np.pi/2)
        x[7] = np.clip(x[7], -np.pi/4, np.pi/4)
        x[8] = np.clip(x[8], -np.pi, np.pi)
        x[9] = np.clip(x[9], -100, 100)
        x[10] = np.clip(x[10], -100, 100)
        x[11] = np.clip(x[11], -100, 100)

        x_plot.append(x.copy())
        m_plot.append(motors.copy())

        if tick % 200 == 0:
            phase = "NORMAL" if tick < FAULT_STEP else "FAULT "
            print(f"  t={tick*0.001:5.2f}s [{phase}] z={x[2]:6.3f} "
                  f"m1={motors[0]:7.0f} m2={motors[1]:7.0f} "
                  f"m3={motors[2]:7.0f} m4={motors[3]:7.0f} "
                  f"phi={np.degrees(x[6]):6.1f} theta={np.degrees(x[7]):6.1f}")

        # Safety stop
        if abs(x[2]) > 10.0 or abs(x[6]) > np.pi/2 or abs(x[7]) > np.pi/2:
            print(f"\n  *** SAFETY STOP at t={tick*0.001:.3f}s ***")
            print(f"  z={x[2]:.3f}  phi={np.degrees(x[6]):.1f}  "
                  f"theta={np.degrees(x[7]):.1f}  psi={np.degrees(x[8]):.1f}")
            break

    x_plot = np.array(x_plot)
    m_plot = np.array(m_plot)
    T_plot = np.array(T_plot)
    t_axis = np.arange(len(x_plot)) * 0.001

    # Results
    ft_start = min(FAULT_STEP, len(x_plot))
    if ft_start < len(x_plot):
        ft_data = x_plot[ft_start:]
        print(f"\n{'='*60}")
        print(f"  RESULTS (after fault at t={FAULT_STEP*0.001:.1f}s)")
        print(f"{'='*60}")
        print(f"  Max |roll|     : {np.max(np.abs(np.degrees(ft_data[:, 6]))):.1f} deg")
        print(f"  Max |pitch|    : {np.max(np.abs(np.degrees(ft_data[:, 7]))):.1f} deg")
        print(f"  Max |yaw rate| : {np.max(np.abs(ft_data[:, 11])):.1f} rad/s")
        print(f"  Final z        : {ft_data[-1, 2]:.3f} m")

    # Plots
    fig, axes = plt.subplots(4, 1, figsize=(12, 10), sharex=True)
    fig.suptitle(f'Thrust-Preserving 3-Motor Landing — Motor {FAILED_MOTOR} Failed', fontsize=14)

    axes[0].plot(t_axis, x_plot[:, 2], 'b-', linewidth=1.5)
    axes[0].axvline(x=FAULT_STEP * 0.001, color='r', linestyle='--', label='Fault')
    axes[0].set_ylabel('Z (m)')
    axes[0].legend()
    axes[0].grid(True, alpha=0.3)

    axes[1].plot(t_axis, np.degrees(x_plot[:, 6]), 'r-', label='Roll')
    axes[1].plot(t_axis, np.degrees(x_plot[:, 7]), 'g-', label='Pitch')
    axes[1].axvline(x=FAULT_STEP * 0.001, color='r', linestyle='--')
    axes[1].set_ylabel('Angle (deg)')
    axes[1].legend()
    axes[1].grid(True, alpha=0.3)

    axes[2].plot(t_axis, np.degrees(x_plot[:, 8]), 'purple', linewidth=1)
    axes[2].axvline(x=FAULT_STEP * 0.001, color='r', linestyle='--')
    axes[2].set_ylabel('Yaw (deg)')
    axes[2].grid(True, alpha=0.3)

    for i, (c, l) in enumerate(zip(['red','blue','green','orange'], ['M1','M2','M3','M4'])):
        axes[3].plot(t_axis, m_plot[:, i], color=c, label=l, linewidth=1)
    axes[3].axvline(x=FAULT_STEP * 0.001, color='r', linestyle='--')
    axes[3].set_ylabel('Motor (FW units)')
    axes[3].set_xlabel('Time (s)')
    axes[3].legend()
    axes[3].grid(True, alpha=0.3)

    plt.tight_layout()
    plt.savefig('ft_thrust_preserving_result.png', dpi=150)
    print(f"\n  Plot saved: ft_thrust_preserving_result.png")

    _, ax2 = plt.subplots(figsize=(12, 4))
    ax2.plot(t_axis, T_plot[:, 0], label='thrust')
    ax2.plot(t_axis, T_plot[:, 1], label='roll')
    ax2.plot(t_axis, T_plot[:, 2], label='pitch')
    ax2.plot(t_axis, T_plot[:, 3], label='yaw')
    ax2.axvline(x=FAULT_STEP * 0.001, color='r', linestyle='--', label='Fault')
    ax2.set_xlabel('Time (s)')
    ax2.set_ylabel('Setpoint')
    ax2.set_title('PID Setpoints over time')
    ax2.legend()
    ax2.grid(True, alpha=0.3)
    plt.tight_layout()
    plt.savefig('ft_setpoints_over_time.png', dpi=150)
    print(f"  Plot saved: ft_setpoints_over_time.png")

    plt.show()

if __name__ == "__main__":
    main()
