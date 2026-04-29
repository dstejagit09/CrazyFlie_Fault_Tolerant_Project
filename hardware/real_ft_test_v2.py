import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.crazyflie.log import LogConfig
import time, csv, os, argparse
from datetime import datetime

URI = 'radio://0/80/2M/E7E7E7E7E8'
MAX_ALT = 0.5
SAFETY_ANGLE = 30.0

def run(uri, motor):
    cflib.crtp.init_drivers()
    log_data = []
    killed = False

    with SyncCrazyflie(uri, cf=Crazyflie(rw_cache='./cache')) as scf:
        cf = scf.cf
        cf.param.set_value('powerDist.failedMotor', '0')
        # Restore yaw PID in case a previous run didn't clean up
        cf.param.set_value('pid_rate.yaw_kp', '120')
        cf.param.set_value('pid_rate.yaw_ki', '16.7')
        cf.param.set_value('pid_rate.yaw_kd', '0')
        time.sleep(0.3)

        log_conf = LogConfig(name='FT', period_in_ms=50)
        for v in ['stabilizer.roll','stabilizer.pitch','stabilizer.yaw','stateEstimate.z']:
            try: log_conf.add_variable(v, 'float')
            except: pass

        latest = {'roll':0,'pitch':0,'yaw':0,'z':0}
        def cb(ts, data, lc):
            latest['roll'] = data.get('stabilizer.roll',0)
            latest['pitch'] = data.get('stabilizer.pitch',0)
            latest['yaw'] = data.get('stabilizer.yaw',0)
            latest['z'] = data.get('stateEstimate.z',0)
            log_data.append({'t': time.time()-t0, **latest})
            print(f"\r  roll={latest['roll']:6.1f} pitch={latest['pitch']:6.1f} z={latest['z']:.3f}", end='', flush=True)

        log_conf.data_received_cb.add_callback(cb)
        cf.log.add_config(log_conf)
        log_conf.start()
        t0 = time.time()

        def safe():
            return abs(latest['roll']) < SAFETY_ANGLE and abs(latest['pitch']) < SAFETY_ANGLE

        # Takeoff
        print(f"\n  [TAKEOFF] to {MAX_ALT}m")
        for i in range(40):
            if not safe(): killed=True; break
            cf.commander.send_hover_setpoint(0,0,0, MAX_ALT * min(i/40.0, 1.0))
            time.sleep(0.05)

        # Hover 3s
        if not killed:
            print(f"\n  [HOVER] 3s at {MAX_ALT}m")
            for i in range(60):
                if not safe(): killed=True; break
                cf.commander.send_hover_setpoint(0,0,0, MAX_ALT)
                time.sleep(0.05)

        # Inject fault and descend with leading target
        if not killed:
            print(f"\n  [FAULT] motor {motor}")
            cf.param.set_value('powerDist.failedMotor', str(motor))
            # Disable yaw PID - yaw is uncontrollable on 3 motors
            cf.param.set_value('pid_rate.yaw_kp', '0')
            cf.param.set_value('pid_rate.yaw_ki', '0')
            cf.param.set_value('pid_rate.yaw_kd', '0')

            # Lead the target slightly below current position so the controller
            # descends without fighting to hold altitude (avoids 2*T > 65535 saturation).
            # Decrease target at 0.1 m/s; the drone tracks down under full PID control.
            target_z = latest['z'] - 0.05
            print(f"\n  [DESCENT] leading target from z={latest['z']:.3f}m at 0.1 m/s")
            while not killed:
                if not safe(): killed=True; break
                if latest['z'] < 0.05 or time.time() - t0 > 15: break
                target_z -= 0.005  # 0.005 m per 50 ms = 0.1 m/s
                target_z = max(target_z, 0.0)
                cf.commander.send_hover_setpoint(0, 0, 0, target_z)
                time.sleep(0.05)

        # Land
        print(f"\n  [LAND]")
        cf.commander.send_stop_setpoint()
        time.sleep(0.3)
        try:
            cf.param.set_value('powerDist.failedMotor', '0')
            # Restore yaw PID defaults
            cf.param.set_value('pid_rate.yaw_kp', '120')
            cf.param.set_value('pid_rate.yaw_ki', '16.7')
            cf.param.set_value('pid_rate.yaw_kd', '0')
        except: pass

    # Save CSV
    os.makedirs('tools/real_ft_logs', exist_ok=True)
    path = f'tools/real_ft_logs/motor{motor}_v2_{datetime.now().strftime("%Y%m%d_%H%M%S")}.csv'
    if log_data:
        with open(path,'w',newline='') as f:
            w = csv.DictWriter(f, fieldnames=log_data[0].keys())
            w.writeheader()
            w.writerows(log_data)
    print(f"\n  CSV: {path}")
    print(f"  Samples: {len(log_data)}")
    if log_data:
        print(f"  Max |roll|: {max(abs(r['roll']) for r in log_data):.1f}")
        print(f"  Max |pitch|: {max(abs(r['pitch']) for r in log_data):.1f}")

if __name__=='__main__':
    p = argparse.ArgumentParser()
    p.add_argument('--motor',type=int,required=True,choices=[1,2,3,4])
    p.add_argument('--uri',default=URI)
    a = p.parse_args()
    run(a.uri, a.motor)
