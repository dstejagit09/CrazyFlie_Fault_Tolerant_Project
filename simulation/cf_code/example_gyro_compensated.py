#!/usr/bin/env python3
"""
PID + Gyroscopic Compensation for fault-tolerant flight.
Uses professor's working PID structure, adds explicit
compensation for gyroscopic precession from yaw spin.
"""

from crazyflie_pid_controller import (
    Attitude, CrazyfliePIDController, Mode, Setpoint,
    SetpointMode, Vec3, setpoint_to_rpyt,
    state_and_sensors_from_standard_state_vector,
)
import numpy as np
import matplotlib.pyplot as plt
from crazyflie_control_affine import (
    DEFAULT_PARAMS, dynamics, hover_input_omega_sq,
)

# Inertia values
Ixx = 1.395e-5
Iyy = 1.436e-5
Izz = 2.173e-5

mu_rat = 2725063.33916469 / 36000
m_max = 88000.0

FAILED_MOTOR = 1
N_STEPS = 5000
FAULT_STEP = 1000

def main():
    x = np.zeros(12)
    x[2] = 1.0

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
    fault_active = False

    x_plot = []
    m_plot = []

    print(f"{'='*70}")
    print(f"  PID + Gyroscopic Compensation FTC")
    print(f"  Motor {FAILED_MOTOR} fails at t={FAULT_STEP*0.001:.1f}s")
    print(f"  m_max={m_max:.0f}")
    print(f"{'='*70}")

    for tick in range(N_STEPS):
        state, sensors = state_and_sensors_from_standard_state_vector(x)

        thrust, roll, pitch, yaw = setpoint_to_rpyt(
            controller, setpoint, state, sensors, tick=tick
        )

        t_cmd = thrust
        r_cmd = roll / 2.0
        p_cmd = pitch / 2.0
        y_cmd = yaw

        if tick >= FAULT_STEP:
            if not fault_active:
                fault_active = True
                print(f"\n  t={tick*0.001:.2f}s  *** FAULT INJECTED ***")

            # Kill yaw command
            y_cmd = 0.0

            # Gyroscopic compensation
            # The yaw spin (r = x[11]) creates precession:
            #   tau_gyro_roll  = -Izz * r * q
            #   tau_gyro_pitch = +Izz * r * p
            # We add opposing torques to cancel this
            p_rate = x[9]   # roll rate
            q_rate = x[10]  # pitch rate
            r_rate = x[11]  # yaw rate

            # Scale from torque to firmware units
            # tau = r_cmd * 4 * arm * (some factor)
            # Approximate: 1 firmware unit of r ≈ some torque
            gyro_scale = 0.15  # tuning parameter

            gyro_comp_roll = Izz * r_rate * q_rate * gyro_scale * 1e5
            gyro_comp_pitch = -Izz * r_rate * p_rate * gyro_scale * 1e5

            r_cmd += gyro_comp_roll
            p_cmd += gyro_comp_pitch

            # Clip
            r_cmd = np.clip(r_cmd, -32000, 32000)
            p_cmd = np.clip(p_cmd, -32000, 32000)

            # Thrust-preserving 3-motor allocation
            m2_raw = 2.0 * (t_cmd - r_cmd)
            m4_raw = 2.0 * (t_cmd + p_cmd)
            m2 = min(m2_raw, m_max)
            m4 = min(m4_raw, m_max)
            m3 = max(4.0 * t_cmd - m2 - m4, 0.0)
            m3 = min(m3, m_max)
            motors = np.array([0, m2, m3, m4])
        else:
            # Normal 4-motor
            m1 = t_cmd - r_cmd + p_cmd + y_cmd
            m2 = t_cmd - r_cmd - p_cmd - y_cmd
            m3 = t_cmd + r_cmd - p_cmd + y_cmd
            m4 = t_cmd + r_cmd + p_cmd - y_cmd
            motors = np.array([m1, m2, m3, m4])

        motors = np.clip(motors, 0, m_max)
        u = (motors * mu_rat).reshape(4, 1)

        xdot = dynamics(x, u, DEFAULT_PARAMS)
        x = x + xdot * 0.001

        # State clipping (same as professor)
        x[6] = np.clip(x[6], -np.pi/2, np.pi/2)
        x[7] = np.clip(x[7], -np.pi/4, np.pi/4)
        x[8] = np.clip(x[8], -np.pi, np.pi)
        x[9:12] = np.clip(x[9:12], -100, 100)

        x_plot.append(x.copy())
        m_plot.append(motors.copy())

        if tick % 500 == 0:
            phase = "NORMAL" if not fault_active else "FAULT "
            print(f"  t={tick*0.001:5.2f}s [{phase}] z={x[2]:6.3f} "
                  f"m1={motors[0]:6.0f} m2={motors[1]:6.0f} "
                  f"m3={motors[2]:6.0f} m4={motors[3]:6.0f} "
                  f"phi={np.degrees(x[6]):6.1f} theta={np.degrees(x[7]):6.1f} "
                  f"r_rate={x[11]:6.1f}")

        if abs(x[6]) > np.pi/2 or abs(x[7]) > np.pi/2:
            print(f"\n  *** SAFETY STOP at t={tick*0.001:.3f}s ***")
            break

    x_plot = np.array(x_plot)
    m_plot = np.array(m_plot)
    t_axis = np.arange(len(x_plot)) * 0.001

    ft_start = min(FAULT_STEP, len(x_plot))
    if ft_start < len(x_plot):
        ft_data = x_plot[ft_start:]
        print(f"\n{'='*60}")
        print(f"  RESULTS")
        print(f"{'='*60}")
        print(f"  Survived     : {(len(x_plot)-ft_start)*0.001:.2f}s")
        print(f"  Max |roll|   : {np.max(np.abs(np.degrees(ft_data[:,6]))):.1f} deg")
        print(f"  Max |pitch|  : {np.max(np.abs(np.degrees(ft_data[:,7]))):.1f} deg")
        print(f"  Max |yaw rate|: {np.max(np.abs(ft_data[:,11])):.1f} rad/s")
        print(f"  Final z      : {ft_data[-1,2]:.3f} m")
        print(f"  Z range      : {np.min(ft_data[:,2]):.3f} - {np.max(ft_data[:,2]):.3f} m")

    fig, axes = plt.subplots(4, 1, figsize=(12, 10), sharex=True)
    fig.suptitle(f'PID + Gyro Compensation — Motor {FAILED_MOTOR} Failed', fontsize=14)

    axes[0].plot(t_axis, x_plot[:,2], 'b-', linewidth=1.5)
    axes[0].axvline(x=FAULT_STEP*0.001, color='r', linestyle='--', label='Fault')
    axes[0].set_ylabel('Z (m)')
    axes[0].legend()
    axes[0].grid(True, alpha=0.3)

    axes[1].plot(t_axis, np.degrees(x_plot[:,6]), 'r-', label='Roll')
    axes[1].plot(t_axis, np.degrees(x_plot[:,7]), 'g-', label='Pitch')
    axes[1].axvline(x=FAULT_STEP*0.001, color='r', linestyle='--')
    axes[1].set_ylabel('Angle (deg)')
    axes[1].legend()
    axes[1].grid(True, alpha=0.3)

    axes[2].plot(t_axis, np.degrees(x_plot[:,8]), 'purple', linewidth=1)
    axes[2].axvline(x=FAULT_STEP*0.001, color='r', linestyle='--')
    axes[2].set_ylabel('Yaw (deg)')
    axes[2].grid(True, alpha=0.3)

    for i, (c, l) in enumerate(zip(['red','blue','green','orange'], ['M1','M2','M3','M4'])):
        axes[3].plot(t_axis, m_plot[:,i], color=c, label=l, linewidth=0.8)
    axes[3].axvline(x=FAULT_STEP*0.001, color='r', linestyle='--')
    axes[3].set_ylabel('Motor (FW units)')
    axes[3].set_xlabel('Time (s)')
    axes[3].legend()
    axes[3].grid(True, alpha=0.3)

    plt.tight_layout()
    plt.savefig('gyro_comp_result.png', dpi=150)
    print(f"\n  Plot saved: gyro_comp_result.png")
    plt.show()

if __name__ == "__main__":
    main()
