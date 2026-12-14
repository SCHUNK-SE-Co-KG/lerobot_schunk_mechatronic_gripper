# Expert Settings

The [Quickstart](quickstart.md) runs with the defaults. Adjust these settings for your application:
they depend on the gripper, the command and the device that provides the targets (leader arm, policy, your code).

| Setting | Where | Details |
|---------|-------|---------|
| IP address, interpolation mode (BKE3) | SCHUNK Control Center | [Installation](installation.md) |
| Stroke of the gripper | Read from the gripper on connect | [1. Stroke](#1-stroke) |
| Mapping of the leader or policy range to the stroke | Your code or composite robot | [2. Map the Input Range](#2-map-the-input-range) |
| Velocity, force, direction per command | Command parameters or `SchunkGripperConfig` | [3. Settings per Command](#3-settings-per-command) |
| Cycle rate and interpolation time factor | Your control loop, SCHUNK Control Center | [4. Cycle Rate](#4-cycle-rate-move-interpolate) |


## 1. Stroke

Every gripper size has its own stroke. The driver reads it on connect; targets outside are limited to it.

```python
from lerobot_schunk_mechatronic_gripper import SchunkGripperDriver

driver = SchunkGripperDriver(host="192.168.1.20")
driver.connect()
limits = driver.limits
print(driver.module_info.module_type, limits.min_position_um, limits.max_position_um)  # e.g. EGK_25_N_B 0 53000
driver.disconnect()
```

In LeRobot, `position_unit` sets the unit of `gripper.pos`:

| `position_unit` | `gripper.pos` | Use when |
|-----------------|---------------|----------|
| `"um"` (default) | µm | Your code works in µm |
| `"mm"` | mm | Leader and gripper have the same opening range |
| `"percent"` | 0 = closed (`min_pos`) … 100 = open (`max_pos`) | Different ranges or gripper sizes: the same policy works on every size |


## 2. Map the Input Range

A leader arm or a policy rarely has the same range as the gripper. Check what the value means:

- SCHUNK `position_um` is the **total opening** (distance between the jaws): EGK 25 0 to 53 mm.
- Trossen WidowX AI `joint_6` (`left_carriage_joint`) is the position of **one carriage**: about 0 to 0.044 m,
  total opening about 0.088 m.

Map the input range to the stroke:

| Mapping | Result |
|---------|--------|
| 1:1 | Same total opening: SCHUNK µm = 2 × `joint_6` × 1,000,000 for the Trossen leader; the gripper is fully open at 26.5 mm per carriage |
| Scale | Input range → full stroke (enlarge or reduce) |
| Mirror | Input closed → gripper open, e.g. for outward gripping |

```python
def map_to_stroke(value: float, input_min: float, input_max: float, min_um: int, max_um: int,
                  mirror: bool = False) -> int:
    """Scale value from [input_min, input_max] to the stroke [min_um, max_um] in µm."""
    x = min(max((value - input_min) / (input_max - input_min), 0.0), 1.0)
    if mirror:
        x = 1.0 - x
    return int(min_um + x * (max_um - min_um))


# Trossen leader joint_6 (one carriage, 0 ... 0.044 m) to the full stroke of the connected gripper
target_um = map_to_stroke(0.022, 0.0, 0.044, driver.limits.min_position_um, driver.limits.max_position_um)
```

Measure `input_min` and `input_max` on your leader: read its gripper joint fully closed and fully open.
Record the gripper observation in the same unit as the action (map it back), so a policy learns one unit.
Composite robot with this mapping: [Robot Integration](robot_integration.md).


## 3. Settings per Command

| Setting | Move Interpolate | Move Absolute | Grip |
|---------|------------------|---------------|------|
| Position | `position_um`: new target every cycle | `position_um`: one target | `position_um`: optional expected workpiece position |
| Velocity | **Not used**: the firmware plans the motion | `velocity_um_s` (default: maximum) | `velocity_um_s`: `None` = BasicGrip; EGK: SoftGrip velocity |
| Force | `force_percent`: force limit while moving (default 100) | — | `force_percent`: 50–100 % (EGU/EZU "M": up to 200 %) |
| Direction | — | — | `direction_outward`: `False` = inward, `True` = outward |
| Rate | Constant, 30–100 Hz (BKE3) | Any | — |

LeRobot defaults for these settings: `default_velocity_um_s` (0 = maximum), `default_force_percent` (100),
`grip_direction` (`"inward"`), `grip_velocity_um_s` (0 = BasicGrip). See [LeRobot](lerobot.md#configuration).


## 4. Cycle Rate (Move Interpolate)

Move Interpolate needs a nearly constant cycle rate. The firmware moves to each target within
**time factor × cycle time**. The time factor is the parameter `0x2248` (default **1.5**), set with the SCHUNK
Control Center; the driver reads it as `driver.interpolation_time_factor`.

With the default 1.5, a cycle may take up to 1.5 × the nominal period before the gripper reaches the last target
and stops until the next one arrives:

| Rate | Nominal period | Longest cycle without stop (factor 1.5) | Measured delay target → motion end |
|-----:|---------------:|----------------------------------------:|-----------------------------------:|
| 30 Hz | 33.3 ms | 50 ms | 70–95 ms |
| 60 Hz | 16.7 ms | 25 ms | 45–65 ms |
| 100 Hz | 10.0 ms | 15 ms | 50–60 ms |

- Larger time factor: tolerates more jitter, adds delay. Smaller: less delay, stops sooner when a cycle is late.
- Schedule the loop on absolute time (as in [`examples/move_interpolate.py`](../examples/move_interpolate.py)),
  not with a fixed `sleep(period)`: otherwise the computation time adds up.
- In LeRobot, the loop rate is `--dataset.fps` (`lerobot-record`) or `--fps` (`lerobot-rollout`).
- Change the targets smoothly. End the stream with `stop()` before other commands; the driver does this
  automatically.

Measured on EGK 25, BKE3 firmware 6.2.0, time factor 1.5, ramp at 40 mm/s.
