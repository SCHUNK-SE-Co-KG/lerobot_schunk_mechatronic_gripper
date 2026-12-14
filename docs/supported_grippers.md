# Supported Grippers

Same gripper families as the [SCHUNK Gripper ROS2 driver](https://github.com/SCHUNK-SE-Co-KG/schunk_mechatronic_gripper).
The plugin connects to the gripper over Ethernet. The gripper needs an **Ethernet interface**.

## Gripper Types

| Type | Sizes | Variants | Interfaces | Move Interpolate (BKE3) | Stable cyclic rate |
|------|-------|----------|------------|:-----------------------:|-------------------:|
| [EGK](https://schunk.com/us/en/gripping-systems/parallel-gripper/egk/c/PGR_6557) – gripper for small components | 25, 40, 50 | N, M · B | PN, EI, EC | ✅ | 100 Hz |
| [EGU](https://schunk.com/us/en/gripping-systems/parallel-gripper/egu/c/PGR_6556) – universal gripper | 50, 60, 70, 80 | N, M · B, SD | PN, EI, EC | ✅ | 100 Hz |
| [EZU](https://schunk.com/us/en/gripping-systems/centric-grippers/ezu/c/PGR_7387) – centric gripper | 30, 35, 40 | N, M · B, SD | PN, EI, EC | ✅ | 100 Hz |

- `M` = with grip force and position maintenance (GPE, brake), `N` = without.
- Model, stroke, velocity and force limits are read from the gripper on connect. Map your input range to the
  stroke: [Expert Settings](expert_settings.md).

## Interfaces

| Interface | Supported |
|-----------|:---------:|
| PROFINET (PN) | ✅ |
| EtherNet/IP (EI) | ✅ |
| EtherCAT (EC) | ✅ |
| Modbus RTU (MB) | ❌ (no Ethernet) |

## Electronics and Firmware

| Electronics | Firmware | Move Interpolate | Stable cyclic rate | Standard commands | Requests per cycle |
|-------------|----------|:----------------:|-------------------:|:-----------------:|:------------------:|
| **BKE3** | **≥ 6** | ✅ | **100 Hz** Move Interpolate · 60 Hz Move Absolute | ✅ | 1 |
| BKE2 | ≤ 5 | ❌ | 30 Hz Move Absolute | ✅ | 2 |

Rules:

- Firmware ≥ 6 → BKE3: Move Interpolate and all standard commands.
- Firmware ≤ 5 → BKE2: standard commands only. Position streaming uses Move Absolute.
- The driver detects the electronics on connect (`driver.electronics`, `driver.module_info.firmware_version`).
- Move Interpolate requires the interpolation mode parameter, set with the SCHUNK Control Center
  ([Installation](installation.md)). If it is disabled, the driver streams with Move Absolute instead.

## 1-Hour Tests

EGK 25, PROFINET. BKE3 with firmware 6.2.0, BKE2 with firmware 5.3.2.

| Electronics | Command | Rate | Commands in 1 h | Achieved rate | Gripper errors |
|-------------|---------|-----:|----------------:|--------------:|:--------------:|
| BKE3 | Move Interpolate | 100 Hz | 359,960 | 99.99 Hz | 0 |
| BKE3 | Move Interpolate | 60 Hz | 215,983 | 60.00 Hz | 0 |
| BKE3 | Move Interpolate | 30 Hz | 107,998 | 30.00 Hz | 0 |
| BKE3 | Move Absolute | 60 Hz | 215,984 | 60.00 Hz | 0 |
| BKE2 | Move Absolute | 30 Hz | 107,997 | 30.00 Hz | 0 |

## Setup

Set up the gripper with the SCHUNK Control Center: see [Installation](installation.md).

## Tested Functions

| Function | BKE3 (firmware ≥ 6) | BKE2 (firmware ≤ 5) |
|----------|:---:|:---:|
| Move Interpolate (cyclic) | ✅ 100 Hz | ❌ |
| Move Absolute (cyclic) | ✅ 60 Hz | ✅ 30 Hz |
| Grip, Grip at Position, Release, Open | ✅ | ✅ |
| Move Absolute, Move Relative, Jog | ✅ | ✅ |
| Stop, Fast Stop, Acknowledge | ✅ | ✅ |
| LeRobot robot `schunk_gripper` (modes `auto` and `command`) | ✅ | ✅ |

Tested with LeRobot 0.7.0, Python 3.12 and EGK 25 (PROFINET) with BKE3 firmware 6.2.0 and BKE2 firmware 5.3.2.
