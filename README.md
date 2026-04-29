# Fault-Tolerant 3-Motor Control for Crazyflie 2.1

This project implements fault-tolerant control (FTC) for the Crazyflie 2.1 nano quadrotor, enabling stable flight and controlled landing when a single motor fails. The system uses closed-form 3-motor allocation formulas derived from the quadrotor's allocation matrix, with yaw sacrificed as the uncontrollable degree of freedom.

---

## Table of Contents

- [Project Overview](#project-overview)
- [Repository Structure](#repository-structure)
- [Prerequisites](#prerequisites)
- [Setup Instructions](#setup-instructions)
- [Mathematical Foundation](#mathematical-foundation)
- [Firmware Implementation](#firmware-implementation)
- [MuJoCo Simulation](#mujoco-simulation)
- [New Simulation Engine (cf_code)](#new-simulation-engine-cf_code)
- [Hardware Testing](#hardware-testing)
- [Results Summary](#results-summary)
- [Allocation Methods Comparison](#allocation-methods-comparison)
- [References](#references)

---

## Project Overview

When a quadrotor loses one motor, it has 3 remaining actuators but 4 desired outputs (thrust, roll torque, pitch torque, yaw torque). This project solves the reduced 3x3 system to maintain exact control of thrust, roll, and pitch while letting yaw become a residual. The drone spins in yaw (expected) but maintains level attitude for a controlled emergency landing.

### Architecture

The system has two layers:

- **Firmware (STM32 at 1000 Hz):** The power distribution module intercepts PID controller outputs and routes them to either the normal 4-motor mixer or the fault-tolerant 3-motor allocation based on a runtime parameter `failedMotor`.
- **PC-side (laptop at 50 Hz):** Python scripts connect over radio using cflib to inject faults, disable yaw PID, command descent, and log telemetry.

### Key Design Decision

The fault-tolerant allocation is placed in the **power distribution layer** (`power_distribution_quadrotor.c`), not in any controller file. The PID controller computes desired forces/torques as normal. The power distribution layer handles the mapping to motor commands. This means zero changes to the PID controller code and only one firmware file needs modification.

---

## Repository Structure

```
CrazyFlie_Fault_Tolerant_Project/
├── firmware/
│   └── power_distribution_quadrotor.c    # Modified firmware file with 3-motor allocation
├── simulation/
│   ├── mujoco/
│   │   ├── cf2_sim.xml                   # MuJoCo Crazyflie model (27g, correct inertia)
│   │   ├── simu_demo.py                  # Visual demo with viewer (prop turns red)
│   │   ├── mujoco_ft_test.py             # Headless batch test, all 4 failure cases
│   │   └── ft_formula_test.py            # Thrust-preserving formula test
│   └── cf_code/
│       ├── example_faulty_PID_modified.py # Thrust-preserving allocation in cf_code sim
│       ├── example_indi_ft.py            # INDI + reduced attitude controller test
│       └── example_gyro_compensated.py   # PID + gyroscopic precession compensation
├── hardware/
│   ├── hover_log_motors.py               # Hover + fault injection + motor PWM logging
│   ├── real_ft_test_v2.py                # Full FT test with leading-target descent
│   └── real_ft_logs/                     # CSV logs from all hardware test runs
├── tools/
│   ├── verify_3motor_allocation.py       # Math verification (24 test cases)
│   ├── gamma_cflib_bridge.py             # FDI-to-firmware bridge (50 Hz)
│   └── e2e_ft_test.py                    # End-to-end test (hover-detect-recover-land)
├── results/
│   ├── plots/                            # Simulation and hardware result plots
│   └── csv/                              # Simulation log CSVs
├── docs/
│   └── Crazyflie_FTC_Tutorial_Report.docx
├── requirements.txt
└── README.md
```

---

## Prerequisites

### Hardware
- Crazyflie 2.1 quadrotor
- Crazyradio PA USB dongle
- Lighthouse V2 basestations (or Flow deck V2 for positioning)
- Micro-USB cable (must support data, not charge-only)

### Software
- Ubuntu 22.04 LTS
- Python 3.10
- ARM GCC toolchain (`arm-none-eabi-gcc`)
- MuJoCo (for simulation)

---

## Setup Instructions

### 1. Clone this repository

```bash
cd ~/Desktop
git clone https://github.com/dstejagit09/CrazyFlie_Fault_Tolerant_Project.git
cd CrazyFlie_Fault_Tolerant_Project
```

### 2. Install Python dependencies

```bash
python3 -m venv ~/cf_venv
source ~/cf_venv/bin/activate
pip install -r requirements.txt
```

### 3. Clone and set up the Crazyflie firmware

```bash
cd ~/Desktop
git clone --recursive https://github.com/bitcraze/crazyflie-firmware.git crazyflie-firmware-ft
cd crazyflie-firmware-ft
git checkout -b fault-tolerant-3motor
```

### 4. Copy the modified firmware file

```bash
cp ~/Desktop/CrazyFlie_Fault_Tolerant_Project/firmware/power_distribution_quadrotor.c \
   ~/Desktop/crazyflie-firmware-ft/src/modules/src/power_distribution_quadrotor.c
```

### 5. Build the firmware

```bash
cd ~/Desktop/crazyflie-firmware-ft
make cf2_defconfig
make
```

A successful build outputs `build/cf2.bin` and shows flash/RAM usage.

### 6. Flash the firmware

**Method A: DFU (USB)**

1. Turn the drone off (hold power button 3 seconds)
2. Hold the power button
3. While holding, plug the USB cable into the drone
4. Hold for 5 seconds, then release
5. Verify DFU mode: `lsusb | grep -i stm`
6. Flash:

```bash
sudo dfu-util -d 0483:df11 -a 0 -s 0x08004000:leave -D build/cf2.bin
```

**Method B: cfclient (Radio)**

If DFU does not work:

```bash
cd build && zip cf2.zip cf2.bin && cd ..
source ~/cf_venv/bin/activate
cfclient
```

In cfclient: Connect > Bootloader > Cold boot (recovery) tab > Turn drone off > Click "Initiate bootloader cold boot" > Turn drone on within 10 seconds > Click "From file" > Browse to `build/cf2.zip` > Click "Program".

### 7. Verify the firmware

Connect via cfclient and check:
- **Parameters tab:** Expand `powerDist`. You should see `failedMotor` (uint8_t, RW, value 0).
- **Log TOC tab:** Look for `ftAlloc` group with `active`, `failedMotor`, `residualYaw`.

### 8. Find your drone's radio address

```bash
source ~/cf_venv/bin/activate
python3 -c "
import cflib.crtp
cflib.crtp.init_drivers()
print(cflib.crtp.scan_interfaces())
"
```

This prints the URI (e.g., `radio://0/80/2M/E7E7E7E7E1`). Use this in all test scripts.

---

## Mathematical Foundation

### Normal 4-Motor Allocation

The standard Crazyflie mixer maps controller outputs to motor commands:

```
m1 = T - r + p + y
m2 = T - r - p - y
m3 = T + r - p + y
m4 = T + r + p - y
```

where `T = thrust`, `r = roll/2`, `p = pitch/2`, `y = yaw`.

### 3-Motor Allocation (Original 2.0 Formulas)

When one motor fails, we solve the reduced 3x3 system for thrust, roll, and pitch. Yaw becomes a residual:

**Motor 1 fails (working: 2, 3, 4):**
```
m2 = 2 * (T - r)
m3 = 2 * (r - p)
m4 = 2 * (T + p)
residual_yaw = -T + r - p
```

**Motor 2 fails (working: 1, 3, 4):**
```
m1 = 2 * (T - r)
m3 = 2 * (T - p)
m4 = 2 * (r + p)
residual_yaw = T - r - p
```

**Motor 3 fails (working: 1, 2, 4):**
```
m1 = 2 * (p - r)
m2 = 2 * (T - p)
m4 = 2 * (T + r)
residual_yaw = p - r - T
```

**Motor 4 fails (working: 1, 2, 3):**
```
m1 = 2 * (T + p)
m2 = -2 * (r + p)
m3 = 2 * (T + r)
residual_yaw = T + r + p
```

### Verification

Back-substitution for Motor 1 fails confirms exact decoupling:

```
T_check = (0 + m2 + m3 + m4) / 4 = T    [correct]
r_check = (-0 - m2 + m3 + m4) / 4 = r    [correct]
p_check = (0 - m2 - m3 + m4) / 4 = p     [correct]
```

Run the verification script to test all 24 cases:

```bash
python3 tools/verify_3motor_allocation.py
```

### Motor Saturation Problem

At hover, each motor runs at approximately T = 35,000 to 45,000 (firmware PWM units). The 3-motor formulas compute `2*T` per motor, which gives 70,000 to 90,000. The motor maximum is 65,535 (UINT16_MAX). When a motor value exceeds this limit, the hardware clips it, breaking the allocation ratios and causing attitude loss.

### Thrust-Preserving Formula

To handle saturation, compute two motors from the original formulas, cap them at 65,535, then compute the third motor as the remainder to preserve total thrust:

```
m2_raw = 2 * (T - r)
m4_raw = 2 * (T + p)
m2 = min(m2_raw, 65535)
m4 = min(m4_raw, 65535)
m3 = 4*T - m2 - m4     // absorbs whatever m2 and m4 could not provide
m3 = max(m3, 0)
```

This preserves total thrust exactly. Roll/pitch are not exact when capping occurs because m3 is on the same side as the dead motor for roll.

### MaxT Thrust Clamp

The most effective hardware solution: cap thrust T at 30,000 inside the allocation function so that `2*T = 60,000 < 65,535`. No motor saturates, allocation ratios stay exact, and the drone descends gently because it cannot produce full hover thrust:

```c
float maxT = 30000.0f;
if (T > maxT) {
    T = maxT;
}
```

### 1.33 (4/3) Formula (Tested and Rejected)

An alternative using coefficient 4/3:

```
m2 = (4/3) * (T - 2r)
m3 = (4/3) * (T + 2r - 2p)
m4 = (4/3) * (T + 2p)
```

This distributes thrust evenly but **couples thrust T into roll and pitch**:

```
r_check = (T + 4r) / 3    [should be r, but contains T]
```

At hover with T = 35,000, roll torque becomes 11,667 instead of 0. Hardware test confirmed: 152.8 degrees roll (crashed). **This formula is incorrect and should not be used.**

### Weighted Least Squares (WLS) Analysis

The cf_code simulation uses WLS with weight matrix `W = diag(20, 10, 10, 0.01)`. Computing the closed-form coefficients from `Arinv @ W` produces the exact same values as the original 2.0 formulas. The WLS approach converges to the same solution because the system is exactly determined for 3 motors with 3 priority equations.

---

## Firmware Implementation

### Modified File

Only one file is modified: `src/modules/src/power_distribution_quadrotor.c`

Build impact: +608 bytes flash, +8 bytes RAM. No new dependencies.

### Variables Added

```c
static uint8_t failedMotor = 0;    // 0=normal, 1-4=which motor failed
static float residualYaw = 0.0f;   // yaw torque from 3-motor allocation
static uint8_t ftActive = 0;       // whether FT allocation is active
```

### Routing Logic

The main `powerDistribution()` function checks the `failedMotor` parameter every control loop iteration (1000 Hz):

```c
void powerDistribution(...) {
    if (failedMotor >= 1 && failedMotor <= 4) {
        powerDistributionFaultTolerant(control, motorThrustUncapped);
        return;
    }
    // else: stock 4-motor mixer runs as normal
}
```

### Parameter Declaration

```c
PARAM_GROUP_START(powerDist)
PARAM_ADD_CORE(PARAM_UINT8, failedMotor, &failedMotor)
PARAM_GROUP_STOP(powerDist)
```

### Log Group Declaration

```c
LOG_GROUP_START(ftAlloc)
LOG_ADD(LOG_UINT8, active, &ftActive)
LOG_ADD(LOG_UINT8, failedMotor, &failedMotor)
LOG_ADD(LOG_FLOAT, residualYaw, &residualYaw)
LOG_GROUP_STOP(ftAlloc)
```

### Setting Parameters from Python

```python
# Inject fault (motor 1 fails)
cf.param.set_value('powerDist.failedMotor', '1')

# Disable yaw PID (yaw is uncontrollable on 3 motors)
cf.param.set_value('pid_rate.yaw_kp', '0')
cf.param.set_value('pid_rate.yaw_ki', '0')
cf.param.set_value('pid_rate.yaw_kd', '0')

# Reset to normal
cf.param.set_value('powerDist.failedMotor', '0')
cf.param.set_value('pid_rate.yaw_kp', '120')
cf.param.set_value('pid_rate.yaw_ki', '16.7')
cf.param.set_value('pid_rate.yaw_kd', '0')
```

### Important: Parameter Persistence

If the radio connection drops before the script restores parameters (e.g., yaw PID gains), those values persist until the drone is power-cycled. Always restore all parameters at the start of every script before takeoff.

---

## MuJoCo Simulation

MuJoCo provides rigid-body physics simulation for initial formula validation. It does **not** model aerodynamic coupling from yaw spin, so results are more optimistic than real hardware.

### Run the visual demo

```bash
source ~/cf_venv/bin/activate
cd ~/Desktop/CrazyFlie_Fault_Tolerant_Project

# Single motor failure (default motor 1)
python3 simulation/mujoco/simu_demo.py

# Specific motor
python3 simulation/mujoco/simu_demo.py --motor 2

# All 4 cases
python3 simulation/mujoco/simu_demo.py --all
```

The demo opens a MuJoCo viewer with hidden panels, 4-second countdown, real-time speed, and camera tracking. The failed prop turns red.

### Run the batch test

```bash
python3 simulation/mujoco/mujoco_ft_test.py
```

### MuJoCo Results

| Motor Failed | Max Roll | Max Pitch | Yaw Drift | Status |
|---|---|---|---|---|
| 1 | 0.00 deg | 0.00 deg | -56.1 deg | PASS |
| 2 | 0.00 deg | 0.00 deg | +56.1 deg | PASS |
| 3 | 0.00 deg | 0.00 deg | -56.1 deg | PASS |
| 4 | 0.00 deg | 0.00 deg | +56.1 deg | PASS |

All 4 cases show perfect roll/pitch control with expected yaw drift.

---

## New Simulation Engine (cf_code)

The cf_code simulation includes embedded quadrotor dynamics with gyroscopic coupling, making results more transferable to real hardware than MuJoCo.

**Note:** The cf_code simulation requires `crazyflie_control_affine.py` and `crazyflie_pid_controller.py` from the `kunalgarg42/cf_code` repository (private). Contact the project advisor for access.

### Setup

```bash
cd ~/Desktop
git clone https://github.com/kunalgarg42/cf_code.git
cd cf_code
pip install -r requirements.txt
```

### Copy simulation scripts

```bash
cp ~/Desktop/CrazyFlie_Fault_Tolerant_Project/simulation/cf_code/*.py ~/Desktop/cf_code/
```

### Run the thrust-preserving test

```bash
cd ~/Desktop/cf_code
python3 example_faulty_PID_modified.py
```

### Run the INDI controller test

```bash
python3 example_indi_ft.py
```

### Run the gyroscopic compensation test

```bash
python3 example_gyro_compensated.py
```

### Key Parameters

| Parameter | Value | Description |
|---|---|---|
| mu_rat | 75.70 | Converts firmware PWM to omega squared |
| m_max | 65535 (real) / 88000 (no saturation) | Motor limit |
| thrust_base | 36000 | Firmware hover thrust |
| Mass | 0.032 kg | Quadrotor mass |

### cf_code Results

| Configuration | m_max | Max Roll | Max Pitch | Z Range | Survived |
|---|---|---|---|---|---|
| WLS + thrust-preserving | 88,000 | 25 deg | 25 deg | 0.75 - 1.15 m | 1.5 s |
| Thrust-preserving (no clipping) | 100,000 | 2.0 deg | 3.2 deg | stable at 1.0 m | full |
| Thrust-preserving (no clipping) | 65,535 | 90 deg | 45 deg | tumble | 0.17 s |
| PID + gyro compensation | 88,000 | 90 deg (clipped) | 45 deg (clipped) | 0.55 - 1.26 m | 4.0 s |
| INDI + reduced attitude | 88,000 | 85 deg (clipped) | 45 deg (clipped) | -0.14 - 1.0 m | 4.0 s |

**Key finding:** With no motor saturation (m_max = 100,000), the thrust-preserving formula achieves 2 degrees roll and 3 degrees pitch, proving the math is exactly correct. With realistic motor limits, saturation breaks the allocation ratios.

---

## Hardware Testing

### Prerequisites

- Firmware flashed and verified (see Setup Instructions)
- Lighthouse basestations calibrated (or Flow deck calibrated)
- Crazyradio PA dongle plugged in
- cfclient closed (it locks the radio)
- Clear area (2 m radius minimum)
- Battery above 50%

### Test normal hover first

```bash
source ~/cf_venv/bin/activate
cd ~/Desktop/CrazyFlie_Fault_Tolerant_Project

python3 hardware/hover_log_motors.py --uri radio://0/80/2M/E7E7E7E7E1
```

Replace the URI with your drone's address. The drone should take off, hover at 0.5 m for a few seconds, and land. If this works, the firmware is correct.

### Test with fault injection

```bash
# Motor 1 failure
python3 hardware/hover_log_motors.py --motor 1 --uri radio://0/80/2M/E7E7E7E7E1

# Motor 2 failure
python3 hardware/hover_log_motors.py --motor 2 --uri radio://0/80/2M/E7E7E7E7E1
```

### Test with full FT sequence

```bash
python3 hardware/real_ft_test_v2.py --motor 1 --uri radio://0/80/2M/E7E7E7E7E1
```

This script performs: takeoff, hover 3-4 seconds, inject fault, disable yaw PID, leading-target descent, land, restore all parameters, save CSV.

### Flight Sequence (real_ft_test_v2.py)

1. Connect and restore all PID gains to defaults
2. Takeoff to 0.5 m using `send_hover_setpoint`
3. Hover for 3-4 seconds on all 4 motors
4. Inject fault: set `powerDist.failedMotor` to target motor
5. Disable yaw PID: set yaw kp/ki/kd to 0
6. Leading-target descent: altitude target ramps down at 0.05 m/s
7. Land when altitude drops below 0.05 m
8. Restore `failedMotor` to 0 and yaw PID to defaults
9. Save CSV log

### Critical Hardware Findings

**Yaw PID must be disabled after fault injection.** The yaw controller fights the uncontrollable spin, wasting motor authority that should go to roll/pitch control.

**Motor saturation is the primary challenge.** At hover T of approximately 45,000, the formula computes 2*T = 90,000, exceeding the motor max of 65,535. The maxT = 30,000 clamp prevents this.

**Gyroscopic coupling (sim-to-real gap).** The yaw spin creates gyroscopic precession that couples into roll/pitch. This is not modeled in MuJoCo but is present in the cf_code simulation and on real hardware.

**Parameter persistence.** If radio disconnects before restoring PID gains, the drone flies with broken yaw control on next boot. Always restore gains at script startup.

---

## Results Summary

### Hardware Results

| Method | Thrust | Max Roll | Max Pitch | Outcome |
|---|---|---|---|---|
| Original 2.0, no clamp | ~45,000 | 62.4 deg | 23.8 deg | Crashed (saturation) |
| 1.33 * (T - r) | ~45,000 | 152.8 deg | 59.9 deg | Crashed (T in roll) |
| 1.33 * (T - 2r) | ~45,000 | 41.1 deg | 23.1 deg | Crashed (T in roll) |
| Proportional scaling | ~45,000 | 17.2 deg | 25.8 deg | Poor (high yaw torque) |
| Thrust-preserving, no clamp | ~45,000 | 145.5 deg | 78.8 deg | Crashed (saturation) |
| send_setpoint, thrust=25000 | 25,000 | 3.8 deg | 4.9 deg | Best attitude, drops fast |
| **Original 2.0, maxT=30000** | **30,000** | **7.2 deg** | **5.0 deg** | **BEST RESULT** |
| Original 2.0, maxT=32000 | 32,000 | 16.6 deg | 5.2 deg | Worse than 30000 |

### Best Hardware Configuration

- Original 2.0 allocation formulas (mathematically exact)
- maxT = 30,000 thrust clamp in firmware
- Yaw PID disabled after fault injection
- Leading-target descent (altitude target ramps down at 0.05 to 0.1 m/s)
- `send_hover_setpoint` used throughout (keeps full PID cascade active)

Result: 7.2 degrees max roll, 5.0 degrees max pitch from 0.5 m altitude.

---

## Allocation Methods Comparison

| Method | Thrust Preserved | Roll/Pitch Exact | Saturation Handled | Hardware Result |
|---|---|---|---|---|
| Original 2.0 | Yes (at 4T) | Yes | No (2T > 65535) | 62 deg roll |
| 1.33 (4/3) | Yes (at 4T) | No (T leaks in) | Partially | 152 deg roll |
| Thrust-preserving | Yes (exactly) | No (when capped) | Partially | 145 deg roll |
| Proportional scaling | Reduced | Yes (ratios kept) | Yes | 17 deg roll |
| MaxT = 30,000 + 2.0 | Reduced to 3*30k | Yes | Yes (2T=60k<65k) | **7.2 deg roll** |

---

## References

### Repositories

**Project:**
1. Bitcraze Crazyflie Firmware: https://github.com/bitcraze/crazyflie-firmware
2. This project (forked firmware + tools): https://github.com/dstejagit09/CrazyFlie_Fault_Tolerant_Project
3. Crazyflie Python Library: https://github.com/bitcraze/crazyflie-lib-python

**Simulation:**
4. New simulation engine (cf_code): https://github.com/kunalgarg42/cf_code (private)
5. Crazyflie dynamics reference: https://github.com/lukejrichardson/CrazyflieSimulation
6. CrazySim Gazebo SITL: https://github.com/gtfactslab/CrazySim

### Papers

[1] M. W. Mueller and R. D'Andrea, "Stability and control of a quadrocopter despite the complete loss of one, two, or three propellers," IEEE ICRA, 2014. Foundational paper on yaw sacrifice for fault-tolerant quadrotor control.

[2] S. Sun et al., "Autonomous Quadrotor Flight despite Rotor Failure with Onboard Vision Sensors: Frames vs. Events," IEEE RA-L, 2021. INDI-based fault-tolerant controller explored as alternative inner-loop approach.

[3] F. Nan et al., "Nonlinear MPC for Quadrotor Fault-Tolerant Control," arXiv:2109.12886, 2021. NMPC/QP approach related to the cf_code simulation's control allocation.
