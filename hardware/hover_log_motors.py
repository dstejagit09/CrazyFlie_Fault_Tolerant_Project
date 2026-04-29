import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.crazyflie.log import LogConfig
import time, csv, os, argparse
from datetime import datetime

URI = 'radio://0/80/2M/E7E7E7E7E4'
HOVER_ALT = 0.5
HOVER_TIME = 4.0
SAFETY_ANGLE = 30.0

def run(uri, motor):
    cflib.crtp.init_drivers()
    log_data = []
    killed = False

    with SyncCrazyflie(uri, cf=Crazyflie(rw_cache='./cache')) as scf:
        cf = scf.cf
        cf.param.set_value('powerDist.failedMotor', '0')
        cf.param.set_value('pid_rate.yaw_kp', '120')
        cf.param.set_value('pid_rate.yaw_ki', '16.7')
        cf.param.set_value('pid_rate.yaw_kd', '0')
        cf.param.set_value('pid_rate.roll_kp', '250')
        cf.param.set_value('pid_rate.roll_ki', '500')
        cf.param.set_value('pid_rate.roll_kd', '2.5')
        cf.param.set_value('pid_rate.pitch_kp', '250')
        cf.param.set_value('pid_rate.pitch_ki', '500')
        cf.param.set_value('pid_rate.pitch_kd', '2.5')
        time.sleep(0.3)

        motor_conf = LogConfig(name='Motors', period_in_ms=50)
        for v in ['motor.m1', 'motor.m2', 'motor.m3', 'motor.m4']:
            try: motor_conf.add_variable(v, 'uint32_t')
            except: print(f"  Warning: {v} not in TOC")

        state_conf = LogConfig(name='State', period_in_ms=50)
        for v in ['stabilizer.roll', 'stabilizer.pitch', 'stabilizer.yaw', 'stateEstimate.z']:
            try: state_conf.add_variable(v, 'float')
            except: pass

        latest = {'m1':0, 'm2':0, 'm3':0, 'm4':0, 'roll':0, 'pitch':0, 'yaw':0, 'z':0}

        def motor_cb(ts, data, lc):
            latest['m1'] = data.get('motor.m1', 0)
            latest['m2'] = data.get('motor.m2', 0)
            latest['m3'] = data.get('motor.m3', 0)
            latest['m4'] = data.get('motor.m4', 0)

        def state_cb(ts, data, lc):
            latest['roll'] = data.get('stabilizer.roll', 0)
            latest['pitch'] = data.get('stabilizer.pitch', 0)
            latest['yaw'] = data.get('stabilizer.yaw', 0)
            latest['z'] = data.get('stateEstimate.z', 0)
            log_data.append({'t': time.time() - t0, **latest})
            print(f"\r  m1={latest['m1']:5d} m2={latest['m2']:5d} m3={latest['m3']:5d} m4={latest['m4']:5d}  "
                  f"roll={latest['roll']:5.1f} pitch={latest['pitch']:5.1f} z={latest['z']:.3f}", end='', flush=True)

        def safe():
            return abs(latest['roll']) < SAFETY_ANGLE and abs(latest['pitch']) < SAFETY_ANGLE

        motor_conf.data_received_cb.add_callback(motor_cb)
        state_conf.data_received_cb.add_callback(state_cb)
        cf.log.add_config(motor_conf)
        cf.log.add_config(state_conf)
        motor_conf.start()
        state_conf.start()
        t0 = time.time()

        # Takeoff
        print(f"\n  [TAKEOFF] to {HOVER_ALT}m")
        for i in range(40):
            if not safe(): killed=True; break
            cf.commander.send_hover_setpoint(0, 0, 0, HOVER_ALT * min(i/40.0, 1.0))
            time.sleep(0.05)

        # Hover
        if not killed:
            print(f"\n  [HOVER] {HOVER_TIME}s at {HOVER_ALT}m")
            for i in range(int(HOVER_TIME / 0.05)):
                if not safe(): killed=True; break
                cf.commander.send_hover_setpoint(0, 0, 0, HOVER_ALT)
                time.sleep(0.05)

        # Fault injection (only if motor > 0)
        if not killed and motor > 0:
            print(f"\n  [FAULT] motor {motor} - injecting fault")
            cf.param.set_value('powerDist.failedMotor', str(motor))
            cf.param.set_value('pid_rate.yaw_kp', '0')
            cf.param.set_value('pid_rate.yaw_ki', '0')
            cf.param.set_value('pid_rate.yaw_kd', '0')
            time.sleep(0.1)

            # Leading-target descent
            print(f"\n  [DESCENT] on 3 motors")
            target_z = latest['z'] - 0.05
            for i in range(300):  # 15 seconds max
                if not safe(): killed=True; break
                if latest['z'] < 0.05: break
                target_z -= 0.0025  # 0.05 m/s descent
                target_z = max(target_z, 0.0)
                cf.commander.send_hover_setpoint(0, 0, 0, target_z)
                time.sleep(0.05)

        # Land
        print(f"\n  [LAND]")
        cf.commander.send_stop_setpoint()
        time.sleep(0.3)
        try:
            cf.param.set_value('powerDist.failedMotor', '0')
            cf.param.set_value('pid_rate.yaw_kp', '120')
            cf.param.set_value('pid_rate.yaw_ki', '16.7')
            cf.param.set_value('pid_rate.yaw_kd', '0')
            cf.param.set_value('pid_rate.roll_kp', '250')
            cf.param.set_value('pid_rate.roll_ki', '500')
            cf.param.set_value('pid_rate.roll_kd', '2.5')
            cf.param.set_value('pid_rate.pitch_kp', '250')
            cf.param.set_value('pid_rate.pitch_ki', '500')
            cf.param.set_value('pid_rate.pitch_kd', '2.5')
        except: pass
        motor_conf.stop()
        state_conf.stop()

    # Save CSV
    os.makedirs('tools/real_ft_logs', exist_ok=True)
    tag = f'motor{motor}_fault' if motor > 0 else 'hover_normal'
    path = f'tools/real_ft_logs/{tag}_{datetime.now().strftime("%Y%m%d_%H%M%S")}.csv'
    if log_data:
        with open(path, 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=log_data[0].keys())
            w.writeheader()
            w.writerows(log_data)
    print(f"\n  CSV: {path}")
    print(f"  Samples: {len(log_data)}")
    if log_data:
        hover_data = [r for r in log_data if r['z'] > 0.1 and r['t'] < 7]
        if hover_data:
            avg_m1 = sum(r['m1'] for r in hover_data) / len(hover_data)
            avg_m2 = sum(r['m2'] for r in hover_data) / len(hover_data)
            avg_m3 = sum(r['m3'] for r in hover_data) / len(hover_data)
            avg_m4 = sum(r['m4'] for r in hover_data) / len(hover_data)
            print(f"  Avg hover motors: m1={avg_m1:.0f} m2={avg_m2:.0f} m3={avg_m3:.0f} m4={avg_m4:.0f}")
            print(f"  Avg total thrust: {avg_m1+avg_m2+avg_m3+avg_m4:.0f}")
            print(f"  Max |roll|: {max(abs(r['roll']) for r in log_data):.1f}")
            print(f"  Max |pitch|: {max(abs(r['pitch']) for r in log_data):.1f}")

if __name__ == '__main__':
    p = argparse.ArgumentParser()
    p.add_argument('--motor', type=int, default=0, choices=[0,1,2,3,4],
                   help='0=no fault (just hover), 1-4=inject fault on that motor')
    p.add_argument('--uri', default=URI)
    a = p.parse_args()
    print(f"  Mode: {'NORMAL HOVER' if a.motor == 0 else f'FAULT MOTOR {a.motor}'}")
    run(a.uri, a.motor)
