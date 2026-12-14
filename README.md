<p align="center">
  <img src="resources/images/schunk_grippers.png" alt="SCHUNK EGU, EGK and EZU" width="75%">
</p>

<h1 align="center">SCHUNK Gripper for LeRobot</h1>

<p align="center">
  <a href="https://www.gnu.org/licenses/gpl-3.0.html">
    <img src="https://img.shields.io/badge/License-GPLv3-orange.svg" alt="License">
  </a>
  <img src="https://img.shields.io/badge/Python-3.12+-blue" alt="Python 3.12+">
  <img src="https://img.shields.io/badge/LeRobot-0.7.0-yellow" alt="LeRobot 0.7.0">
</p>


The **SCHUNK Gripper LeRobot Plugin** connects SCHUNK mechatronic grippers to
[LeRobot](https://github.com/huggingface/lerobot):

- [EGU](https://schunk.com/us/en/gripping-systems/parallel-gripper/egu/c/PGR_6556) – universal gripper
- [EGK](https://schunk.com/us/en/gripping-systems/parallel-gripper/egk/c/PGR_6557) – gripper for small components
- [EZU](https://schunk.com/us/en/gripping-systems/centric-grippers/ezu/c/PGR_7387) – centric gripper

**Best of both worlds:** cyclic position streaming with **Move Interpolate at 100 Hz** for AI policies, plus the
standard gripper commands (grip, release, move, stop) with control of force, velocity and position.


**Supported interfaces:** PROFINET, EtherNet/IP and EtherCAT (Ethernet). Modbus is not supported.


## Quickstart

>### 🚀 Quickstart
>Move the gripper in four steps: set the IP address, install, run an example, use it in LeRobot.
>[Open documentation →](./docs/quickstart.md)

>### 📦 Installation
>Set up the gripper with the SCHUNK Control Center and install the package.
>[Open documentation →](./docs/installation.md)

>### 🤖 LeRobot
>Record, teleoperate and run policies with the robot type `schunk_gripper`.
>[Open documentation →](./docs/lerobot.md)

>### 💡 Examples
>Runnable examples for Move Interpolate, grip and release.
>[Open documentation →](./docs/examples.md)

>### ⚙️ Expert Settings
>Stroke, input range mapping, velocity, force, cycle rate.
>[Open documentation →](./docs/expert_settings.md)

>### 🦾 Robot Integration
>Attach the gripper to an arm, for example a Trossen WidowX AI.
>[Open documentation →](./docs/robot_integration.md)

>### 🛠️ Commands
>All gripper functions, LeRobot command codes, parameters and the Python driver API.
>[Open documentation →](./docs/commands.md)


## Overview

The plugin provides the LeRobot robot type `schunk_gripper` and a Python driver that talks directly to the
gripper over Ethernet. Model, stroke and limits are detected on connect.

| Electronics | Firmware | Move Interpolate | Stable cyclic rate | Standard commands |
|-------------|----------|:----------------:|-------------------:|:-----------------:|
| BKE3 | ≥ 6 | ✅ | **100 Hz** | ✅ |
| BKE2 | ≤ 5 | ❌ | 30 Hz | ✅ |

Stable rates were verified in 1-hour tests with 0 gripper errors. Tested with LeRobot 0.7.0 and Python 3.12.
All variants and tested functions: [Supported Grippers](./docs/supported_grippers.md).


## Contributing

Contributions are welcome! Please see the full guidelines in our [CONTRIBUTING.md](CONTRIBUTING.md) before opening a pull request.


## License

This project is licensed under the **GPLv3 License**. See the [LICENSE](LICENSE) file for details.
