# LeRobot

The plugin provides the LeRobot robot type `schunk_gripper`. It works with LeRobot's teleoperation, recording and
inference tools.

- BKE3 (firmware ≥ 6) streams positions with Move Interpolate at up to 100 Hz.
- BKE2 (firmware ≤ 5) streams positions with Move Absolute at up to 30 Hz.
- Both support the standard commands. See [Supported Grippers](supported_grippers.md).

Installation: see [Installation](installation.md).


## Quick Start

Move the gripper from LeRobot in three steps. `gripper.pos` is in percent of the stroke: 0 = closed, 100 = open.

```python
from lerobot_schunk_mechatronic_gripper import SchunkGripper, SchunkGripperConfig

# 1. Configure: IP address of the gripper
gripper = SchunkGripper(SchunkGripperConfig(host="192.168.1.20", position_unit="percent"))

# 2. Connect
gripper.connect()

# 3. Send one target per cycle, as the LeRobot control loop does
for _ in range(100):  # 1 s at 100 Hz
    gripper.send_action({"gripper.pos": 50.0})
print(gripper.get_observation())
gripper.disconnect()
```

Record your first episodes with a teleoperator:

```bash
pip install "lerobot[core_scripts]"
lerobot-record \
  --robot.discover_packages_path=lerobot_schunk_mechatronic_gripper \
  --robot.type=schunk_gripper \
  --robot.host=192.168.1.20 \
  --robot.position_unit=percent \
  --teleop.type=<your_teleoperator> \
  --dataset.repo_id=${HF_USER}/schunk_gripper_demo \
  --dataset.single_task="Grip the part" \
  --dataset.num_episodes=10
```

The rest of this page is reference. Stroke, input range and cycle rate: [Expert Settings](expert_settings.md).


## Load the Plugin

The LeRobot CLI loads the plugin with `--robot.discover_packages_path=lerobot_schunk_mechatronic_gripper`.
In Python, `import lerobot_schunk_mechatronic_gripper` registers the robot type.

Record episodes with a teleoperator and a wrist camera:

```bash
lerobot-record \
  --robot.discover_packages_path=lerobot_schunk_mechatronic_gripper \
  --robot.type=schunk_gripper \
  --robot.host=192.168.1.20 \
  --robot.position_unit=mm \
  --robot.cameras="{ wrist: {type: opencv, index_or_path: 0, width: 640, height: 480, fps: 30}}" \
  --teleop.type=<your_teleoperator> \
  --dataset.repo_id=${HF_USER}/schunk_gripper_demo \
  --dataset.single_task="Grip the part" \
  --dataset.num_episodes=10
```

Run a trained policy:

```bash
lerobot-rollout \
  --strategy.type=base \
  --policy.path=${HF_USER}/<your_policy> \
  --robot.discover_packages_path=lerobot_schunk_mechatronic_gripper \
  --robot.type=schunk_gripper \
  --robot.host=192.168.1.20 \
  --robot.position_unit=mm \
  --task="Grip the part" \
  --duration=60
```

- The teleoperator must output the gripper action, e.g. `gripper.pos` in `position_unit`.
- Use the same robot options for recording and rollout (`position_unit`, `mode`, `cameras`).
- Gripper on an arm: see [Robot Integration](robot_integration.md).


## Modes

| `mode` | Action | BKE3 | BKE2 | Use for |
|--------|--------|------|------|---------|
| `"auto"` (default) | `{joint}.pos` every cycle | Move Interpolate | Move Absolute | Teleoperation, imitation learning |
| `"move_interpolate"` | `{joint}.pos` every cycle | Move Interpolate | Move Absolute (warning) | Same as `"auto"` |
| `"move_absolute"` | `{joint}.pos` every cycle | Move Absolute | Move Absolute | Streaming with a velocity limit |
| `"command"` | `{joint}.cmd` + parameters | All commands | All commands | Policies that output gripper commands |

After `connect()`, `gripper.streaming_mode` shows the streaming command in use.

### Position Streaming (`mode="auto"`)

```python
from lerobot_schunk_mechatronic_gripper import SchunkGripper, SchunkGripperConfig

gripper = SchunkGripper(SchunkGripperConfig(host="192.168.1.20", position_unit="mm"))
gripper.connect()

for _ in range(200):  # 2 s at 100 Hz
    gripper.send_action({"gripper.pos": 30.0})  # target in mm, one per cycle
    observation = gripper.get_observation()

print(observation)  # {'gripper.pos': 30.0, 'gripper.pos_mm': 30.0, 'gripper.gripped': 0.0, 'gripper.error': 0.0}
gripper.disconnect()
```

Move Interpolate is a streaming command: send a target every cycle at a nearly constant rate, as LeRobot does in
its control loop (`--dataset.fps`, `--fps`). No velocity is needed.

### Commands (`mode="command"`)

```python
from lerobot_schunk_mechatronic_gripper import GripperCommand, SchunkGripper, SchunkGripperConfig

config = SchunkGripperConfig(
    host="192.168.1.20",
    mode="command",
    position_unit="mm",
    default_force_percent=80,
    blocking_commands=True,  # wait for each result; keep False in a policy loop
)
gripper = SchunkGripper(config)
gripper.connect()

gripper.send_action({"gripper.cmd": GripperCommand.MOVE_ABSOLUTE, "gripper.pos": 30.0})  # move to 30 mm
gripper.send_action({"gripper.cmd": GripperCommand.GRIP, "gripper.pos": 0.0})  # grip
print(gripper.get_observation())  # without workpiece: 'gripper.no_workpiece': 1.0
gripper.send_action({"gripper.cmd": GripperCommand.OPEN, "gripper.pos": 0.0})  # open
print(gripper.get_observation())  # 'gripper.position_reached': 1.0
gripper.disconnect()
```

| Code | Command | Parameters |
|-----:|---------|------------|
| 0 | `GRIP` | force, outward, `grip_velocity_um_s` |
| 1 | `STAY` | — |
| 2 | `OPEN` | vel, `open_position_um` |
| 3 | `RELEASE` | — |
| 4 | `MOVE_ABSOLUTE` | pos, vel |
| 5 | `MOVE_RELATIVE` | pos (signed distance), vel |
| 6 | `GRIP_AT_POSITION` | pos (expected workpiece position), force, outward |
| 7 | `STOP` | — |
| 8 | `ACKNOWLEDGE` | — |
| 9 | `FAST_STOP` | — |
| 10 | `POSITION` | pos: Move Interpolate (BKE3), Move Absolute (BKE2) |

- Codes 0, 1 and 2 follow the LeRobot discrete gripper convention (close, stay, open). Float values are rounded.
- A command is sent when `{joint}.cmd` changes. Send `1` (`STAY`) in between to repeat a command.
- `send_action()` returns after the gripper accepts the command. The result appears in the observation.
  With `blocking_commands=True`, it waits for the result.

Details: [Commands](commands.md).


## Observations

| Key | Description |
|-----|-------------|
| `{joint}.pos` | Position in `position_unit` |
| `{joint}.pos_mm` | Position in mm |
| `{joint}.gripped` | 1.0 if a workpiece is gripped |
| `{joint}.error` | 1.0 in the error state |
| `{joint}.no_workpiece` | `mode="command"` only: grip ended without a workpiece |
| `{joint}.position_reached` | `mode="command"` only: target position reached |

## Actions

| Mode | Keys |
|------|------|
| Position modes | `{joint}.pos` |
| `"command"` | `{joint}.cmd`, `{joint}.pos`; with `command_params_in_action=True` also `{joint}.vel`, `{joint}.force`, `{joint}.outward` |


## Configuration

| Parameter | Default | Description |
|-----------|---------|-------------|
| `host` | — | IP address of the gripper, set with the SCHUNK Control Center (required) |
| `port` | `80` | HTTP port |
| `mode` | `"auto"` | `"auto"`, `"move_interpolate"`, `"move_absolute"` or `"command"` |
| `position_unit` | `"um"` | `"um"`, `"mm"` or `"percent"` (0 = closed, 100 = open; velocity in percent of the maximum) |
| `joint_name` | `"gripper"` | Prefix of the observation and action keys |
| `default_force_percent` | `100` | Force in percent of the maximum gripping force (grip: 50–100) |
| `default_velocity_um_s` | `0` | Velocity of move commands in µm/s (0 = maximum) |
| `grip_direction` | `"inward"` | `"inward"` or `"outward"` |
| `grip_velocity_um_s` | `0` | 0 = BasicGrip, > 0 = SoftGrip (EGK only) |
| `use_gpe` | `False` | Grip force and position maintenance ("M" modules) |
| `open_position_um` | `None` | Target of `OPEN` (`None` = fully open) |
| `command_params_in_action` | `False` | Add velocity, force and direction to the actions |
| `blocking_commands` | `False` | Wait for the command result in `send_action()` |
| `max_relative_target_um` | `None` | Maximum step per action in µm (`None` = no limit) |
| `cameras` | `{}` | LeRobot cameras recorded with the gripper state, e.g. a wrist camera |
| `electronics` | `"auto"` | Detected on connect. Set `"BKE2"` or `"BKE3"` only to force a platform |

Use `position_unit="percent"` to transfer policies between gripper sizes. Further options: [`config.py`](../src/lerobot_schunk_mechatronic_gripper/config.py).


## Multiple Grippers

Use a different `joint_name` per gripper:

```python
left = SchunkGripper(SchunkGripperConfig(host="192.168.1.20", joint_name="left_gripper"))
right = SchunkGripper(SchunkGripperConfig(host="192.168.1.21", joint_name="right_gripper"))
```

`gripper.driver` gives direct access to the [Python driver](driver_api.md), for example for jogging between
episodes.
