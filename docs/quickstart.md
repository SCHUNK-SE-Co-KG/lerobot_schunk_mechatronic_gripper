# Quickstart

Four steps until the gripper moves.

**1. Set the IP address.** Connect the gripper to your computer, directly or via a switch. In the
[SCHUNK Control Center](https://schunk.com/de/en/services/downloads/software), search for the gripper and set an
IP address in the subnet of your computer. BKE3 grippers: also set the interpolation mode parameter.

**2. Install.**
```bash
git clone https://github.com/SCHUNK-SE-Co-KG/lerobot_schunk_mechatronic_gripper.git
cd lerobot_schunk_mechatronic_gripper
pip install -e ".[lerobot]"
```

**3. Move the gripper.** Replace `192.168.1.20` with the IP address of your gripper. Keep the jaws free.
```bash
python examples/grip_release.py --host 192.168.1.20       # open, grip, open
python examples/move_interpolate.py --host 192.168.1.20   # 10 s smooth motion at 100 Hz (BKE3)
```

**4. Use it in LeRobot.**
```python
from lerobot_schunk_mechatronic_gripper import SchunkGripper, SchunkGripperConfig

gripper = SchunkGripper(SchunkGripperConfig(host="192.168.1.20", position_unit="percent"))
gripper.connect()
for _ in range(100):  # 1 s at 100 Hz: one target per cycle
    gripper.send_action({"gripper.pos": 50.0})  # 0 = closed, 100 = open
print(gripper.get_observation())
gripper.disconnect()
```

Next: record data and run policies with the [LeRobot guide](./lerobot.md), or attach the gripper to an arm
with [Robot Integration](./robot_integration.md).
