# Robot Integration

<p align="center">
  <img src="../resources/images/trossen_schunk_egk.jpg" alt="SCHUNK EGK on a Trossen WidowX AI" width="60%">
</p>

Attach a SCHUNK gripper to an existing arm, for example a SCHUNK EGK on a Trossen WidowX AI. This is an expert
topic: first get the gripper moving with the [Quickstart](quickstart.md). Two ways:

| Way | Use when |
|-----|----------|
| [A. LeRobot Composite Robot](#a-lerobot-composite-robot) | You record, train and run policies with the LeRobot CLI |
| [B. Arm SDK Control Loop](#b-arm-sdk-control-loop-trossen-widowx-ai) | You have your own control loop around the arm SDK |

In both cases the gripper is one more joint: the arm sends a target opening every cycle, the gripper follows with
**Move Interpolate** and reports its position back. The leader's gripper range is mapped to the stroke of the
SCHUNK gripper (scale or mirror). Settings to define first: [Expert Settings](expert_settings.md).

## A. LeRobot Composite Robot

LeRobot combines devices by wrapping them in one `Robot` (like the bimanual robots in LeRobot). The composite
merges the features and splits the action by key prefix:

```python
from dataclasses import dataclass, field

from lerobot.robots import Robot, RobotConfig, make_robot_from_config
from my_arm import MyArmConfig  # LeRobot config of your arm, configured without its own gripper

from lerobot_schunk_mechatronic_gripper import SchunkGripper, SchunkGripperConfig


@RobotConfig.register_subclass("arm_with_schunk_gripper")
@dataclass
class ArmWithSchunkGripperConfig(RobotConfig):
    arm: MyArmConfig
    gripper: SchunkGripperConfig = field(default_factory=SchunkGripperConfig)
    # Range of the gripper value from the teleoperator or policy (e.g. Trossen leader joint_6, one carriage, in m),
    # mapped to 0-100 % of the SCHUNK stroke. mirror=True: input closed -> gripper open
    gripper_input_min: float = 0.0
    gripper_input_max: float = 0.044
    gripper_mirror: bool = False


class ArmWithSchunkGripper(Robot):
    config_class = ArmWithSchunkGripperConfig
    name = "arm_with_schunk_gripper"

    def __init__(self, config: ArmWithSchunkGripperConfig):
        super().__init__(config)
        self.config = config
        config.gripper.position_unit = "percent"  # the input range is mapped to 0-100 % of the stroke
        self.arm = make_robot_from_config(config.arm)
        self.gripper = SchunkGripper(config.gripper)
        self.cameras = {**getattr(self.arm, "cameras", {}), **self.gripper.cameras}  # used by lerobot-record
        self._gripper_prefix = f"{config.gripper.joint_name}."

    @property
    def observation_features(self) -> dict:
        return {**self.arm.observation_features, **self.gripper.observation_features}

    @property
    def action_features(self) -> dict:
        return {**self.arm.action_features, **self.gripper.action_features}

    @property
    def is_connected(self) -> bool:
        return self.arm.is_connected and self.gripper.is_connected

    @property
    def is_calibrated(self) -> bool:
        return self.arm.is_calibrated

    def connect(self, calibrate: bool = True) -> None:
        self.arm.connect(calibrate)
        self.gripper.connect()

    def calibrate(self) -> None:
        self.arm.calibrate()

    def configure(self) -> None:
        self.arm.configure()
        self.gripper.configure()

    def get_observation(self) -> dict:
        observation = {**self.arm.get_observation(), **self.gripper.get_observation()}
        pos_key = f"{self._gripper_prefix}pos"
        observation[pos_key] = self._from_stroke_percent(observation[pos_key])  # same unit as the action
        return observation

    def send_action(self, action: dict) -> dict:
        gripper_action = {k: v for k, v in action.items() if k.startswith(self._gripper_prefix)}
        arm_action = {k: v for k, v in action.items() if k not in gripper_action}
        pos_key = f"{self._gripper_prefix}pos"
        if pos_key in gripper_action:
            gripper_action[pos_key] = self._to_stroke_percent(gripper_action[pos_key])
        return {**self.arm.send_action(arm_action), **self.gripper.send_action(gripper_action)}

    def disconnect(self) -> None:
        self.gripper.disconnect()
        self.arm.disconnect()

    def _to_stroke_percent(self, value: float) -> float:
        c = self.config
        x = min(max((value - c.gripper_input_min) / (c.gripper_input_max - c.gripper_input_min), 0.0), 1.0)
        return 100.0 * (1.0 - x if c.gripper_mirror else x)

    def _from_stroke_percent(self, percent: float) -> float:
        c = self.config
        x = 1.0 - percent / 100.0 if c.gripper_mirror else percent / 100.0
        return c.gripper_input_min + x * (c.gripper_input_max - c.gripper_input_min)
```

Put the two classes in your own package (e.g. `my_robot/robot.py`) and select it from the CLI:

```bash
lerobot-record \
  --robot.discover_packages_path=my_robot \
  --robot.type=arm_with_schunk_gripper \
  --robot.arm.ip_address=192.168.1.2 \
  --robot.gripper.host=192.168.1.20 \
  --robot.gripper_input_min=0.0 \
  --robot.gripper_input_max=0.044 \
  --teleop.type=<your_teleoperator> \
  --dataset.repo_id=${HF_USER}/arm_with_schunk_gripper \
  --dataset.single_task="Grip the part"
```

- The dataset stores the teleoperator's value (e.g. leader `joint_6` in m); the robot maps it to the stroke. A policy
  trained on it outputs the same unit, so the mapping also applies during `lerobot-rollout`.
- The observation `gripper.pos` is mapped back to the input unit, so state and action use the same unit.
  `gripper.pos_mm` stays the total opening in mm.
- Name the gripper joint like the arm's gripper joint with `joint_name` (e.g. `"gripper"`).
- Run the LeRobot loop at 30–100 Hz (BKE3). Every `send_action` sends one Move Interpolate target.

## B. Arm SDK Control Loop (Trossen WidowX AI)

Configure the arm **without** gripper, connect the SCHUNK gripper separately and replace the arm's gripper joint
(`joint_6`, metres) with the SCHUNK gripper. This is how the gripper runs on a Trossen WidowX AI follower.

```python
import trossen_arm

from lerobot_schunk_mechatronic_gripper import SchunkGripperDriver

arm = trossen_arm.TrossenArmDriver()
arm.configure(trossen_arm.Model.wxai_v0, trossen_arm.StandardEndEffector.no_gripper, "192.168.1.2", False)
arm.set_all_modes(trossen_arm.Mode.position)  # accept position targets

gripper = SchunkGripperDriver(host="192.168.1.20")
gripper.connect()
gripper.acknowledge()


LEADER_MIN_M, LEADER_MAX_M = 0.0, 0.044  # leader joint_6 (one carriage) closed / open, measure on your leader
MIRROR = False  # True: leader closed -> gripper open


def to_stroke_um(leader_m: float) -> int:
    """Scale the leader opening to the full stroke of the SCHUNK gripper."""
    x = min(max((leader_m - LEADER_MIN_M) / (LEADER_MAX_M - LEADER_MIN_M), 0.0), 1.0)
    if MIRROR:
        x = 1.0 - x
    lo, hi = gripper.limits.min_position_um, gripper.limits.max_position_um
    return int(lo + x * (hi - lo))


def send(joints: list[float], goal_time_s: float) -> None:
    """joints: 6 arm joints [rad] + leader gripper opening [m]. Call once per cycle at a constant rate."""
    arm.set_all_positions(trossen_arm.VectorDouble(joints), goal_time_s, False)  # SDK expects all 7 values
    gripper.move_interpolate(position_um=to_stroke_um(joints[6]))  # no velocity: the firmware plans it


def to_leader_m(position_um: int) -> float:
    """Map the SCHUNK position back to the leader range (inverse of to_stroke_um)."""
    lo, hi = gripper.limits.min_position_um, gripper.limits.max_position_um
    x = (position_um - lo) / (hi - lo)
    if MIRROR:
        x = 1.0 - x
    return LEADER_MIN_M + x * (LEADER_MAX_M - LEADER_MIN_M)


def observe() -> list[float]:
    """6 arm joints [rad] + gripper in the leader unit [m], same unit as the action."""
    return list(arm.get_all_positions())[:6] + [to_leader_m(gripper.state.position_um)]


def shutdown() -> None:
    gripper.stop()  # end the Move Interpolate stream
    gripper.disconnect()
    arm.set_all_modes(trossen_arm.Mode.idle)
    arm.cleanup()
```

- Call `send()` once per cycle (30–100 Hz). The gripper target is the leader's or the policy's `joint_6`.
- `gripper.state` is updated by every `move_interpolate` call (BKE3). Use `gripper.read_state()` to read it
  without sending a command.
- `to_stroke_um()` scales the leader range to the full SCHUNK stroke. `joint_6` is one carriage, the SCHUNK
  position is the total opening: for the same opening in mm (1:1), use `int(2 * leader_m * 1_000_000)`.
- `observe()` maps the gripper back to the leader unit, so state and action of a dataset use the same unit.
- `Mode.idle` releases the arm motors: move the arm to a safe rest pose before `shutdown()`.

Tested on a Trossen WidowX AI (controller firmware 1.9.2) with an EGK 25 (BKE3), including leader `joint_6` →
SCHUNK gripper.

Install the Trossen SDK with `pip install -e ".[trossen]"`. LeRobot plugin for the Trossen arms:
[lerobot_trossen](https://github.com/TrossenRobotics/lerobot_trossen).
