#!/usr/bin/env python3
"""
ft_formula_test.py — Crazyflie Fault-Tolerant Formula Test
==========================================================
Tests the thrust-preserving 3-motor allocation where m3 absorbs
whatever m2 and m4 cannot provide after capping.

Opens MuJoCo viewer with hidden panels, real-time speed,
motor value logging, and CSV output.
"""

from __future__ import annotations

import argparse
import math
import sys
import time
import csv
import os
from enum import Enum, auto
from pathlib import Path

import mujoco
import mujoco.viewer
import numpy as np

_HERE    = Path(__file__).resolve().parent
XML_PATH = _HERE / 'cf2_sim.xml'

MASS           = 0.027
G              = 9.81
HOVER_F        = MASS * G
ARM_LEN        = 0.046
ARM            = ARM_LEN * math.sin(math.radians(45))
THRUST2TORQUE  = 0.005964552
MAX_MOTOR_F    = 0.60 / 4
SPIN           = np.array([1.0, -1.0, 1.0, -1.0])
Ixx            = 2.3951e-5
Izz            = 3.2347e-5
MOTOR_MAX_PWM  = 65535.0

TAKEOFF_RAMP_S  = 3.0
PRE_FAULT_S     = 3.0
FT_HOLD_S       = 2.0
DESCENT_RATE    = 0.10
HOVER_Z         = 1.0
LAND_Z          = 0.06
GROUND_Z        = 0.01
INTER_CASE_S    = 2.0
STARTUP_DELAY_S = 4

CAM_DISTANCE    = 2.0
CAM_ELEVATION   = -20.0
CAM_AZIMUTH     = 135.0
CAM_LERP        = 0.08

RGBA_OK   = np.array([0.20, 0.80, 0.20, 1.0])
RGBA_FAIL = np.array([0.90, 0.10, 0.10, 1.0])


class Phase(Enum):
    TAKEOFF  = auto()
    HOVER    = auto()
    FAULT    = auto()
    FT_HOLD  = auto()
    DESCENT  = auto()
    LANDED   = auto()


def alloc_4motor(T, r, p, yaw):
    return np.clip([T-r+p+yaw, T-r-p-yaw, T+r-p+yaw, T+r+p-yaw], 0.0, MAX_MOTOR_F)


def alloc_ft_thrust_preserving(T, r, p, failed):
    """
    Thrust-preserving 3-motor allocation.
    Compute m_a and m_b from original formulas, cap at motor max,
    then m_c = 4T - m_a - m_b to preserve total thrust exactly.
    """
    m = np.zeros(4)

    if failed == 1:
        m2_raw = 2.0 * (T - r)
        m4_raw = 2.0 * (T + p)
        m2 = min(m2_raw, MAX_MOTOR_F)
        m4 = min(m4_raw, MAX_MOTOR_F)
        m3 = max(4.0 * T - m2 - m4, 0.0)
        m[1] = m2; m[2] = m3; m[3] = m4
        yN = -T + r - p

    elif failed == 2:
        m1_raw = 2.0 * (T - r)
        m4_raw = 2.0 * (r + p)
        m1 = min(m1_raw, MAX_MOTOR_F)
        m4 = min(m4_raw, MAX_MOTOR_F)
        m3 = max(4.0 * T - m1 - m4, 0.0)
        m[0] = m1; m[2] = m3; m[3] = m4
        yN = T - r - p

    elif failed == 3:
        m1_raw = 2.0 * (p - r)
        m2_raw = 2.0 * (T - p)
        m1 = min(m1_raw, MAX_MOTOR_F)
        m2 = min(m2_raw, MAX_MOTOR_F)
        m4 = max(4.0 * T - m1 - m2, 0.0)
        m[0] = m1; m[1] = m2; m[3] = m4
        yN = p - r - T

    elif failed == 4:
        m1_raw = 2.0 * (T + p)
        m3_raw = 2.0 * (T + r)
        m1 = min(m1_raw, MAX_MOTOR_F)
        m3 = min(m3_raw, MAX_MOTOR_F)
        m2 = max(4.0 * T - m1 - m3, 0.0)
        m[0] = m1; m[1] = m2; m[2] = m3
        yN = T + r + p

    else:
        return alloc_4motor(T, r, p, 0), 0.0

    return np.clip(m, 0.0, MAX_MOTOR_F), THRUST2TORQUE * 4 * yN


def motors_to_wrench(f):
    thrust    = float(f.sum())
    tau_roll  = ARM * float((f[2]+f[3]) - (f[0]+f[1]))
    tau_pitch = ARM * float((f[0]+f[3]) - (f[1]+f[2]))
    tau_yaw   = THRUST2TORQUE * float(SPIN @ f)
    return thrust, tau_roll, tau_pitch, tau_yaw


class HoverController:
    def __init__(self, target_z=HOVER_Z):
        self.target_z = target_z
        self.kp_z  = MASS * 25.0
        self.ki_z  = MASS * 4.0
        self.kd_z  = MASS * 10.0
        self.kp_rp = Ixx * 400.0
        self.kd_rp = Ixx * 40.0
        self.kp_yaw= Izz * 25.0
        self.kd_yaw= Izz * 10.0
        self._zi   = 0.0

    def reset(self):
        self._zi = 0.0

    def compute(self, st, dt):
        z   = float(st['pos'][2])
        vz  = float(st['vel'][2])
        roll, pitch, yaw = st['rpy']
        ox, oy, oz = st['gyro']
        ze         = self.target_z - z
        self._zi   = float(np.clip(self._zi + ze * dt, -0.5, 0.5))
        Ft = float(np.clip(
            HOVER_F + self.kp_z*ze + self.ki_z*self._zi - self.kd_z*vz,
            0.0, MAX_MOTOR_F*4))
        tr = -self.kp_rp*roll  - self.kd_rp*ox
        tp = -self.kp_rp*pitch - self.kd_rp*oy
        ty = -self.kp_yaw*yaw  - self.kd_yaw*oz
        return Ft/4, tr/(4*ARM), tp/(4*ARM), ty/(4*THRUST2TORQUE)


def get_state(data):
    quat = data.sensor('body_quat').data.copy()
    gyro = data.sensor('body_gyro').data.copy()
    pos  = data.sensor('body_pos').data.copy()
    vel  = data.sensor('body_linvel').data.copy()
    w,x,y,z = quat
    roll  = math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y))
    pitch = math.asin(float(np.clip(2*(w*y-z*x),-1,1)))
    yaw   = math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))
    return {'pos':pos,'vel':vel,'rpy':np.array([roll,pitch,yaw]),'gyro':gyro}


def apply_wrench(model, data, thrust, tau_roll, tau_pitch, tau_yaw):
    bid  = model.body('cf2').id
    xmat = data.xmat[bid].reshape(3,3)
    data.xfrc_applied[bid,:3] = xmat @ np.array([0,0,thrust])
    data.xfrc_applied[bid,3:] = xmat @ np.array([tau_roll,tau_pitch,tau_yaw])


def reset_prop_colors(model):
    for i in range(1, 5):
        model.geom_rgba[model.geom(f'prop{i}').id] = RGBA_OK.copy()


def _phase_banner(phase_name, motor=None, extra=''):
    print(f'\n{"─"*60}')
    if motor is not None:
        print(f'  [ {phase_name} ]  motor {motor} failed  {extra}')
    else:
        print(f'  [ {phase_name} ]  {extra}')
    print(f'{"─"*60}')


def _startup_countdown(viewer, seconds):
    print()
    print('  ┌─────────────────────────────────────────────────┐')
    print('  │  MuJoCo viewer is open.                          │')
    print('  │    • Fullscreen the viewer window                │')
    print('  │    • Start your screen recorder                  │')
    print('  └─────────────────────────────────────────────────┘')
    for n in range(seconds, 0, -1):
        if not viewer.is_running():
            return False
        print(f'  Starting in  {n}...', end='\r', flush=True)
        time.sleep(1.0)
        viewer.sync()
    print(f'  Starting in  0...  GO!          ')
    return True


def run_case(model, data, viewer, failed_motor, log_data):
    mujoco.mj_resetData(model, data)
    data.qpos[2] = GROUND_Z
    mujoco.mj_forward(model, data)
    reset_prop_colors(model)
    viewer.sync()

    ctrl = HoverController(target_z=HOVER_Z)
    ctrl.reset()
    dt = float(model.opt.timestep)

    phase       = Phase.TAKEOFF
    fault_t     = TAKEOFF_RAMP_S + PRE_FAULT_S
    ft_hold_end = fault_t + FT_HOLD_S
    descent_z   = HOVER_Z
    last_phase  = phase
    step_count  = 0

    viewer.cam.lookat[:] = [0, 0, 0]
    viewer.cam.distance  = CAM_DISTANCE
    viewer.cam.elevation = CAM_ELEVATION
    viewer.cam.azimuth   = CAM_AZIMUTH

    _phase_banner('TAKEOFF', extra=f'0 → {HOVER_Z} m over {TAKEOFF_RAMP_S:.0f} s')

    wall_start = time.perf_counter()

    while viewer.is_running():
        t  = data.time
        st = get_state(data)
        z  = float(st['pos'][2])

        # Phase transitions
        if phase == Phase.TAKEOFF and t >= TAKEOFF_RAMP_S:
            phase = Phase.HOVER
            ctrl.target_z = HOVER_Z
            ctrl.reset()

        if phase == Phase.HOVER and t >= fault_t:
            phase = Phase.FAULT

        if phase == Phase.FAULT:
            model.geom_rgba[model.geom(f'prop{failed_motor}').id] = RGBA_FAIL.copy()
            phase = Phase.FT_HOLD

        if phase == Phase.FT_HOLD and t >= ft_hold_end:
            phase = Phase.DESCENT
            descent_z = HOVER_Z

        if phase == Phase.DESCENT:
            descent_z = max(0.0, descent_z - DESCENT_RATE * dt)
            ctrl.target_z = descent_z
            if z < LAND_Z:
                phase = Phase.LANDED

        if phase == Phase.LANDED:
            data.xfrc_applied[:] = 0.0
            mujoco.mj_step(model, data)
            viewer.cam.lookat[:] += CAM_LERP * (st['pos'] - viewer.cam.lookat[:])
            viewer.sync()
            break

        # Print phase banners
        if phase != last_phase:
            last_phase = phase
            if phase == Phase.HOVER:
                _phase_banner('HOVER', extra=f'{HOVER_Z} m  ({PRE_FAULT_S:.0f} s until fault)')
            elif phase == Phase.FT_HOLD:
                _phase_banner('FAULT INJECTED', motor=failed_motor, extra=f't={t:.2f}s')
            elif phase == Phase.DESCENT:
                _phase_banner('DESCENT', extra=f'at {DESCENT_RATE} m/s')

        if phase == Phase.TAKEOFF:
            ctrl.target_z = HOVER_Z * min(1.0, t / TAKEOFF_RAMP_S)

        # Controller
        T, r, p, yc = ctrl.compute(st, dt)

        # Allocation
        if phase in (Phase.TAKEOFF, Phase.HOVER):
            forces = alloc_4motor(T, r, p, yc)
            thrust, tr, tp, ty = motors_to_wrench(forces)
        else:
            forces, ty = alloc_ft_thrust_preserving(T, r, p, failed_motor)
            thrust, tr, tp, _ = motors_to_wrench(forces)

        apply_wrench(model, data, thrust, tr, tp, ty)

        # Motor PWM values for logging
        pwm_scale = MOTOR_MAX_PWM / MAX_MOTOR_F
        m1 = int(forces[0] * pwm_scale)
        m2 = int(forces[1] * pwm_scale)
        m3 = int(forces[2] * pwm_scale)
        m4 = int(forces[3] * pwm_scale)

        rpy = st['rpy']
        row = {
            't': round(t, 4),
            'm1': m1, 'm2': m2, 'm3': m3, 'm4': m4,
            'roll': round(math.degrees(rpy[0]), 2),
            'pitch': round(math.degrees(rpy[1]), 2),
            'yaw': round(math.degrees(rpy[2]), 2),
            'z': round(z, 4),
            'failed_motor': failed_motor if phase not in (Phase.TAKEOFF, Phase.HOVER) else 0,
        }
        log_data.append(row)

        # Print motor values every 500ms
        if int(t / dt) % 250 == 0:
            ph = "HOVER" if phase in (Phase.TAKEOFF, Phase.HOVER) else "FT"
            print(f"\r  t={t:5.1f}s [{ph:5s}] m1={m1:5d} m2={m2:5d} m3={m3:5d} m4={m4:5d}  "
                  f"roll={math.degrees(rpy[0]):5.1f} pitch={math.degrees(rpy[1]):5.1f} z={z:.3f}",
                  end='', flush=True)

        mujoco.mj_step(model, data)
        step_count += 1

        if step_count % 5 == 0:
            viewer.cam.lookat[:] += CAM_LERP * (st['pos'] - viewer.cam.lookat[:])
            viewer.sync()
            wall_elapsed = time.perf_counter() - wall_start
            slack = data.time - wall_elapsed
            if slack > 0.001:
                time.sleep(slack * 0.95)

    if phase == Phase.LANDED:
        _phase_banner('LANDED', motor=failed_motor, extra=f'final z={z:.3f} m  t={data.time:.2f}s')


def main():
    parser = argparse.ArgumentParser(description='Crazyflie FT formula test')
    parser.add_argument('--motor', type=int, default=1, choices=[1,2,3,4])
    parser.add_argument('--all', dest='run_all', action='store_true')
    parser.add_argument('--pause', type=float, default=INTER_CASE_S)
    parser.add_argument('--xml', type=Path, default=XML_PATH)
    args = parser.parse_args()

    xml = args.xml.expanduser().resolve()
    if not xml.exists():
        print(f'[ERROR] XML not found: {xml}', file=sys.stderr)
        return 1

    cases = [1, 2, 3, 4] if args.run_all else [args.motor]

    print('=' * 60)
    print('  Crazyflie Fault-Tolerant Landing Test')
    print(f'  Cases: motors {cases}')
    print(f'  Allocation: thrust-preserving (m_c = 4T - m_a - m_b)')
    print(f'  Hover: {HOVER_Z}m | Fault at: {TAKEOFF_RAMP_S + PRE_FAULT_S:.0f}s')
    print('=' * 60)

    model = mujoco.MjModel.from_xml_path(str(xml))
    data  = mujoco.MjData(model)
    reset_prop_colors(model)

    all_log_data = []

    with mujoco.viewer.launch_passive(
            model, data,
            show_left_ui=False,
            show_right_ui=False) as viewer:
        viewer.cam.distance  = CAM_DISTANCE
        viewer.cam.elevation = CAM_ELEVATION
        viewer.cam.azimuth   = CAM_AZIMUTH
        viewer.cam.lookat[:] = np.array([0.0, 0.0, 0.0])

        if not _startup_countdown(viewer, STARTUP_DELAY_S):
            return 0

        for idx, motor in enumerate(cases):
            if not viewer.is_running():
                break

            print(f'\n{"="*60}')
            print(f'  CASE {idx+1}/{len(cases)}  — motor {motor} failure')
            print(f'{"="*60}')

            case_data = []
            run_case(model, data, viewer, motor, case_data)
            all_log_data.extend(case_data)

            # Save per-case CSV
            os.makedirs('tools/mujoco_sim/ft_logs', exist_ok=True)
            path = f'tools/mujoco_sim/ft_logs/motor{motor}_ft_test.csv'
            if case_data:
                with open(path, 'w', newline='') as f:
                    w = csv.DictWriter(f, fieldnames=case_data[0].keys())
                    w.writeheader()
                    w.writerows(case_data)

                ft_rows = [r for r in case_data if r['failed_motor'] > 0]
                if ft_rows:
                    max_roll = max(abs(r['roll']) for r in ft_rows)
                    max_pitch = max(abs(r['pitch']) for r in ft_rows)
                    print(f'\n  Max |roll|  : {max_roll:.1f}°')
                    print(f'  Max |pitch| : {max_pitch:.1f}°')
                    print(f'  CSV: {path}')

            if idx < len(cases) - 1 and args.pause > 0:
                print(f'\n  Pausing {args.pause:.0f} s before next case...')
                t0 = time.perf_counter()
                while time.perf_counter() - t0 < args.pause:
                    if not viewer.is_running():
                        break
                    time.sleep(0.05)
                    viewer.sync()

    print('\n[test] Complete.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
