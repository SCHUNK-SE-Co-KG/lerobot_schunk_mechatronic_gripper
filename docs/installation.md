# Installation

Set up the gripper with the SCHUNK Control Center, then install the package on your host system.

## 1. Set Up the Gripper

The plugin can only access the gripper after its IP address is set with the
[SCHUNK Control Center](https://schunk.com/de/en/services/downloads/software).

1. Connect the gripper to the computer, directly or via a switch.
2. Start the SCHUNK Control Center and search for grippers. The search finds them via network broadcast, also
   outside the computer's subnet.
3. Set the IP address of the gripper.
4. The gripper and the computer must be in the same subnet. Either set the gripper's IP address in the subnet of
   the computer, or add an address in the gripper's subnet to the computer, for example on Linux:
   ```bash
   sudo ip addr add 192.168.1.100/24 dev eth0   # computer address in the gripper's subnet 192.168.1.0/24
   ```
5. BKE3 grippers: set the **interpolation mode** parameter (`0x2240`). Without it, Move Interpolate is not
   available.

## 2. Install the Package

Requires Python 3.12 or newer.

1. Clone this project and create a virtual environment:
```bash
git clone https://github.com/SCHUNK-SE-Co-KG/lerobot_schunk_mechatronic_gripper.git
cd lerobot_schunk_mechatronic_gripper
python3 -m venv .venv
source .venv/bin/activate
```

2. Install the package with LeRobot:
```bash
pip install -e ".[lerobot]"
```

Other install options:

| Option | Command | Installs | Use for |
|--------|---------|----------|---------|
| Driver | `pip install -e .` | Python driver (`httpx`, `netifaces`) | Gripper control from your own Python code |
| LeRobot | `pip install -e ".[lerobot]"` | Driver + LeRobot plugin (`lerobot`) | LeRobot robot `schunk_gripper` in Python |
| Trossen | `pip install -e ".[trossen]"` | LeRobot + Trossen arm SDK (`trossen-arm`) | Gripper on a Trossen WidowX AI ([Robot Integration](robot_integration.md)) |
| Development | `pip install -e ".[dev]"` | Ruff, pre-commit, build | Contributing |
| Full | `pip install -e ".[full]"` | All of the above | Everything |

For the LeRobot command line tools (`lerobot-record`, `lerobot-teleoperate`, `lerobot-rollout`), also install:
```bash
pip install "lerobot[core_scripts]"
```

## 3. Move the Gripper

```bash
python examples/grip_release.py --host 192.168.1.20
```

## 4. Check Move Interpolate (BKE3)

```bash
python scripts/check_move_interpolate.py --host <gripper-ip>
```

The script detects the gripper, reads the interpolation mode and streams a short motion around the current
position. Exit code `0` means Move Interpolate is active.

Next steps: [Expert Settings](expert_settings.md) · [Examples](examples.md) · [LeRobot](lerobot.md)
