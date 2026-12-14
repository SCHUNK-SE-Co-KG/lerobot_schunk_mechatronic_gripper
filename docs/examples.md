# Examples

All examples use the Python driver and run without LeRobot. Set `HOST` (or `--host`) to the IP address of your
gripper. The gripper moves: keep the jaws free.

| Example | Description | Electronics |
|---------|-------------|-------------|
| [`examples/move_interpolate.py`](../examples/move_interpolate.py) | Streams a sine trajectory over the stroke at 100 Hz for 10 s | BKE3 |
| [`examples/grip_release.py`](../examples/grip_release.py) | Opens, grips with 80 % force and releases the workpiece | BKE2, BKE3 |
| [`scripts/check_move_interpolate.py`](../scripts/check_move_interpolate.py) | Checks that Move Interpolate is active | BKE3 |


## Example 1: Move Interpolate

```bash
python examples/move_interpolate.py --host 192.168.1.20
```

The script sends one target per cycle at 100 Hz and prints the target and actual position. The trajectory is a
0.2 Hz + 0.8 Hz sine over the stroke and fades in during the first second. Result on an EGK 25 (BKE3):

<p align="center">
  <img src="../resources/images/move_interpolate_100hz.png" alt="Move Interpolate at 100 Hz: target and actual position" width="80%">
</p>


## Example 2: Grip and Release

```bash
python examples/grip_release.py --host 192.168.1.20
```

Output without a workpiece: `grip: NO_WORKPIECE`. With a workpiece: `grip: SUCCESS`, then the gripper releases
the workpiece and opens.


## Example 3: LeRobot

Use the gripper in a LeRobot control loop with Python:

```python
from lerobot_schunk_mechatronic_gripper import SchunkGripper, SchunkGripperConfig

gripper = SchunkGripper(SchunkGripperConfig(host="192.168.1.20", position_unit="mm"))
gripper.connect()
print(gripper.streaming_mode)  # BKE3: move_interpolate, BKE2: move_absolute

for _ in range(300):  # 3 s at 100 Hz
    gripper.send_action({"gripper.pos": 30.0})  # target in mm
    observation = gripper.get_observation()

print(observation)  # {'gripper.pos': 30.0, 'gripper.pos_mm': 30.0, 'gripper.gripped': 0.0, 'gripper.error': 0.0}
gripper.disconnect()
```

More: [LeRobot](lerobot.md) · [Robot Integration](robot_integration.md)
