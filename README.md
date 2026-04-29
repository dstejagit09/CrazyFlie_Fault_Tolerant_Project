# CrazyFlie Fault-Tolerant 3-Motor Control

Fault-tolerant control system for the Crazyflie 2.1 nano quadrotor that enables stable flight and controlled landing when a single motor fails.

## Overview

When one motor fails on a quadrotor, the system loses one actuator and must redistribute forces across the remaining three motors. This project implements closed-form 3-motor allocation formulas that prioritize thrust, roll, and pitch control while sacrificing yaw (which becomes uncontrollable). The drone spins in yaw but maintains level attitude and descends safely.

## Repository Structure

```
CrazyFlie_Fault_Tolerant_Project/
├── firmware/
│   └── power_distribution_quadrotor.c    # Modified firmware (3-motor allocation)
├── simulation/
│   ├── mujoco/                           # MuJoCo rigid-body simulation
│   │   ├── cf2_sim.xml                   # Crazyflie model
│   │   ├── simu_demo.py                  # Visual demo with viewer
│   │   ├── mujoco_ft_test.py             # Headless batch test
│   │   └── ft_formula_test.py            # Formula comparison test
│   └── cf_code/                          # Advanced dynamics simulation
│       ├── example_faulty_PID_modified.py # Thrust-preserving formula test
│       ├── example_indi_ft.py            # INDI controller test
│       └── example_gyro_compensated.py   # Gyroscopic compensation test
├── hardware/
│   ├── hover_log_motors.py               # Hover + fault + motor logging
│   ├── real_ft_test_v2.py                # Full FT flight test
│   └── real_ft_logs/                     # CSV logs from hardware tests
├── tools/
│   ├── verify_3motor_allocation.py       # Math verification (24 test cases)
│   ├── gamma_cflib_bridge.py             # FDI to firmware bridge
│   └── e2e_ft_test.py                    # End-to-end pipeline test
├── results/
│   ├── plots/                            # Simulation and hardware plots
│   └── csv/                              # Simulation log data
└── docs/
    └── Crazyflie_FTC_Tutorial_Report.docx
```

## Requirements

### Hardware
- Crazyflie 2.1 quadrotor
- Crazyradio PA USB dongle
- Lighthouse V2 basestations (or Flow deck for positioning)

### Software
- Ubuntu 22.04 LTS
- Python 3.10
- ARM GCC toolchain

### Python Dependencies
```
cflib
cfclient
numpy
matplotlib
mujoco
scipy
```

## Quick Start

### 1. Clone and Setup

```bash
git clone https://github.com/dstejagit09/CrazyFlie_Fault_Tolerant_Project.git
cd CrazyFlie_Fault_Tolerant_Project

# Python environment
python3 -m venv ~/cf_venv
source ~/cf_venv/bin/activate
pip install cflib cfclient numpy matplotlib mujoco scipy
```

### 2. Firmware Setup

Fork and clone the Crazyflie firmware, then replace the power distribution file:

```bash
git clone https://github.com/bitcraze/crazyflie-firmware.git
cd crazyflie-firmware
cp ../CrazyFlie_Fault_Tolerant_Project/firmware/power_distribution_quadrotor.c \
   src/modules/src/power_distribution_quadrotor.c
make cf2_defconfig
make
```

### 3. Flash Firmware

DFU method (hold power button, plug USB while holding, hold 5 seconds, release):
```bash
sudo dfu-util -d 0483:df11 -a 0 -s 0x08004000:leave -D build/cf2.bin
```

Or use cfclient: Connect > Bootloader > Cold boot > From file > build/cf2.zip

### 4. Verify Flash

Open cfclient and check:
- Parameters tab: `powerDist.failedMotor` should be present
- Log TOC tab: `ftAlloc` group with `active`, `failedMotor`, `residualYaw`

### 5. Run MuJoCo Simulation

```bash
# Visual demo (motor 1 failure)
python3 simulation/mujoco/simu_demo.py --motor 1

# All 4 motor cases
python3 simulation/mujoco/simu_demo.py --all
```

### 6. Run Hardware Test

```bash
# Find drone address
python3 -c "import cflib.crtp; cflib.crtp.init_drivers(); print(cflib.crtp.scan_interfaces())"

# Normal hover (no fault)
python3 hardware/hover_log_motors.py --uri radio://0/80/2M/E7E7E7E7E1

# Fault injection on motor 1
python3 hardware/hover_log_motors.py --motor 1 --uri radio://0/80/2M/E7E7E7E7E1
```

## Allocation Methods Tested

| Method | Max Roll | Max Pitch | Notes |
|--------|----------|-----------|-------|
| Original 2.0 + maxT=30000 | 7.2 deg | 5.0 deg | Best hardware result |
| send_setpoint thrust=25000 | 3.8 deg | 4.9 deg | Best attitude but drops fast |
| Thrust-preserving (m3=4T-m2-m4) | 145.5 deg | 78.8 deg | Saturation breaks ratios |
| Proportional scaling | 17.2 deg | 25.8 deg | High yaw torque |
| 1.33 coefficient | 152.8 deg | 59.9 deg | Thrust coupled into roll |

## Key Findings

1. The allocation math is correct: 0 deg roll/pitch in MuJoCo, 2 deg in advanced simulation with no saturation
2. Motor saturation (2*T > 65535) is the primary cause of attitude loss on hardware
3. Yaw PID must be disabled after fault because it fights the uncontrollable spin
4. The maxT=30000 thrust clamp prevents saturation and gives the best hardware result
5. Gyroscopic precession from yaw spin couples into roll/pitch (not modeled in MuJoCo)

## Modified Firmware Details

Only one file is modified: `power_distribution_quadrotor.c`

Changes:
- Added `failedMotor` parameter (0=normal, 1-4=which motor failed)
- Added `powerDistributionFaultTolerant()` function with 4-case switch statement
- Added `ftAlloc` log group for runtime monitoring
- Build impact: +608 bytes flash, +8 bytes RAM

## References

- Bitcraze Crazyflie Firmware: https://github.com/bitcraze/crazyflie-firmware
- Crazyflie Python Library: https://github.com/bitcraze/crazyflie-lib-python
- CrazySim Gazebo SITL: https://github.com/gtfactslab/CrazySim
- Crazyflie Dynamics Reference: https://github.com/lukejrichardson/CrazyflieSimulation
