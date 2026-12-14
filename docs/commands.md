# Commands

All gripper functions per electronics and how to use them in LeRobot.
BKE3 (firmware ≥ 6) adds Move Interpolate to the standard commands of BKE2 (firmware ≤ 5).

Related: [Expert Settings](expert_settings.md) · [LeRobot](lerobot.md) · [Driver API](driver_api.md) ·
[Supported Grippers](supported_grippers.md)


## Functions

The LeRobot column refers to `mode="command"` and the action key `{joint}.cmd` (float values are rounded, see
[`GripperCommand`](../src/lerobot_schunk_mechatronic_gripper/commands.py)). Codes 0, 1 and 2 follow the LeRobot
discrete gripper convention (close, stay, open).

| Function | BKE3 (FW ≥ 6) | BKE2 (FW ≤ 5) | LeRobot (`{joint}.cmd`) | Driver method | Description |
|----------|:---:|:---:|---|---|---|
| **Move Interpolate** | ✅ ¹ | ❌ | `mode="auto"`, `10` `POSITION` | `move_interpolate()` | Stream one target per cycle; the firmware plans the motion |
| Grip | ✅ | ✅ | `0` `GRIP` | `grip()` | Grip with force and direction; BasicGrip or EGK SoftGrip |
| Stay | ✅ | ✅ | `1` `STAY` | — | No new command |
| Open | ✅ | ✅ | `2` `OPEN` | `open()` | Release a held workpiece, then move to the open position |
| Release | ✅ | ✅ | `3` `RELEASE` | `release()` | Release travel; only while a workpiece is held |
| Move Absolute | ✅ | ✅ | `4` `MOVE_ABSOLUTE` | `move_absolute()`, `move_absolute_blocking()` | Move to a position with a velocity |
| Move Relative | ✅ | ✅ | `5` `MOVE_RELATIVE` | `move_relative()` | Move by a signed distance |
| Grip at Position | ✅ | ✅ | `6` `GRIP_AT_POSITION` | `grip(position_um=...)` | Grip at the expected position; detects a wrong workpiece |
| Stop | ✅ | ✅ | `7` `STOP` | `stop()` | Decelerate to standstill |
| Acknowledge | ✅ | ✅ | `8` `ACKNOWLEDGE` | `acknowledge()` | Clear errors |
| Fast Stop | ✅ | ✅ | `9` `FAST_STOP` | `fast_stop()` | Immediate stop (error `0xD9`), acknowledge afterwards |
| Position streaming | ✅ Move Interpolate | ✅ Move Absolute | `mode="auto"`, `10` `POSITION` | `move_interpolate()` | One target per cycle |
| Jog | ✅ | ✅ | — | `start_jogging()`, `stop_jogging()` | Constant velocity until stopped |
| Release for Manual Movement | ✅ | ✅ | — | `release_for_manual_movement()` | Move the jaws by hand (error state only) |
| Brake Test | ✅ | ✅ | — | `brake_test()` | "M" modules only |
| Prepare for Shutdown | ✅ | ✅ | — | `prepare_for_shutdown()` | Afterwards only `soft_reset()` or power cycle |
| Soft Reset | ✅ | ✅ | — | `soft_reset()` | Firmware restart |
| Model and limits | ✅ | ✅ | automatic | `module_info`, `limits` | Read on connect: stroke, velocities, force |

¹ Requires the interpolation mode parameter, set with the SCHUNK Control Center ([Installation](installation.md)). While
it is disabled, the driver streams the targets with Move Absolute; the API stays the same.
`driver.interpolate_supported` shows which command is active.

Tested on EGK 25 (PROFINET) with BKE3 (firmware 6.2.0) and BKE2 (firmware 5.3.2). Release for Manual Movement and
Brake Test require an "M" module and were not tested.


## Command Parameters

Parameters are flat `float` entries `{joint}.<name>` in the action, with defaults in `SchunkGripperConfig`.
Values in the action override the defaults. `command_params_in_action=True` adds them to the action features,
so they are recorded and predicted.

| Parameter | Action key | Config default | Unit | Used by |
|-----------|-----------|----------------|------|---------|
| Target position / distance | `{joint}.pos` | — | `position_unit` (µm, mm or % of stroke) | `MOVE_ABSOLUTE`, `MOVE_RELATIVE` (signed), `GRIP_AT_POSITION`, `POSITION` |
| Velocity | `{joint}.vel` | `default_velocity_um_s` (0 = device max) | µm/s · mm/s · % of `max_vel` | move commands, `OPEN`; not used by Move Interpolate |
| Gripping force | `{joint}.force` | `default_force_percent` (100) | % of `max_grp_force` | `GRIP`, `GRIP_AT_POSITION` |
| Grip direction (inside / outside gripping) | `{joint}.outward` (0 = inward, 1 = outward) | `grip_direction` (`"inward"`) | — | `GRIP`, `GRIP_AT_POSITION` |
| Gripping velocity (SoftGrip) | — | `grip_velocity_um_s` (0 = BasicGrip) | µm/s | `GRIP`, `GRIP_AT_POSITION` (EGK only) |
| Grip force & position maintenance (GPE) | — | `use_gpe` (False) | — | grip / move / release / stop ("M" modules) |
| Open position | — | `open_position_um` (None = `max_pos`) | µm | `OPEN` |
| Stroke (position range) | — | read from the device (`min_pos` / `max_pos`) | µm | clamping, `position_unit="percent"` |
| Acceleration | — | — | — | — |

Acceleration is not a command parameter: the ramps are fixed in the firmware.

## Firmware Rules

The driver applies these rules before sending a command:

| Rule | Behavior |
|------|----------|
| Gripping force 50–100 % (EGK, EGU/EZU "N") | Clamped to `[limits.min_grip_force_percent, limits.max_grip_force_percent]` |
| StrongGrip 101–200 % (EGU 70: 150 %) | Only EGU/EZU "M" (GPE) modules — `limits.max_grip_force_percent` is set accordingly |
| BasicGrip: gripping velocity = 0 | `grip_velocity_um_s=0` (default) — the firmware derives the speed from the force |
| SoftGrip (EGK only): `min_vel ≤ v ≤ force% × max_grp_vel` | Velocity clamped to that window; EGU/EZU always grip with BasicGrip |
| Positions within `[min_pos, max_pos]` | Clamped (stroke read from the device) |
| GPE bit 31 only on "M" modules | Ignored on "N" modules (otherwise *not feasible* `0x28`) |
| *Release* only while a workpiece is held | `release()` returns `False` immediately (`0x0E`); `OPEN` handles both cases |

Rejected commands return immediately: `GripResult.NOT_FEASIBLE`, or `False` for move and release. The reason is in
`driver.state.additional_code`, e.g. `0x11` (position already inside the workpiece), `0x13` (velocity out of
range), `0x29` (force out of range).


## Use in LeRobot

Examples: [LeRobot](lerobot.md#commands-modecommand). Rules for a policy that outputs one action per frame:

- A command is sent when `{joint}.cmd` changes (`GRIP`, `GRIP`, `GRIP` → one grip). Output `1` (`STAY`) in
  between to repeat the same command.
- `MOVE_ABSOLUTE` is sent again when `{joint}.pos` changes by more than `command_position_tolerance_um`.
- `POSITION` is streamed every frame.
- `send_action()` returns after the gripper accepts the command. The result appears in the observation
  (`{joint}.gripped`, `{joint}.no_workpiece`, `{joint}.position_reached`, `{joint}.error`).
  With `blocking_commands=True`, it waits for the result.
