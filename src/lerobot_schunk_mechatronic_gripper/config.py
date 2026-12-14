# Copyright 2024-2026 SCHUNK SE & Co. KG
#
# This program is free software: you can redistribute it and/or modify it
# under the terms of the GNU General Public License as published by the Free
# Software Foundation, either version 3 of the License, or (at your option)
# any later version.
#
# This program is distributed in the hope that it will be useful, but WITHOUT
# ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
# FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for
# more details.
#
# You should have received a copy of the GNU General Public License along with
# this program. If not, see <https://www.gnu.org/licenses/>.
# --------------------------------------------------------------------------------

"""LeRobot configuration for Schunk mechatronic grippers (EGK, EGU, EZU)."""

from __future__ import annotations

from dataclasses import dataclass, field

from lerobot.cameras import CameraConfig
from lerobot.robots.config import RobotConfig


@RobotConfig.register_subclass("schunk_gripper")
@dataclass
class SchunkGripperConfig(RobotConfig):
    """
    Configuration for any Schunk mechatronic gripper as a LeRobot robot.

    The gripper model (EGK/EGU/EZU) and the electronics platform are auto-detected on connect.
    Only the IP address is needed — no model-specific configuration required.

    Optimized for BKE3 electronics (firmware >= 6, ``move_interpolate``). BKE2 electronics
    (firmware <= 5) are supported with the standard command set (move absolute/relative,
    grip, release, stop, ...); position streaming then uses ``move_absolute``.
    """

    # IP address of the gripper, set with the SCHUNK Control Center (required)
    host: str = ""
    port: int = 80

    # Electronics platform: "auto" detects BKE2/BKE3 from the firmware on connect.
    # Set "BKE2" or "BKE3" only to force a platform.
    electronics: str = "auto"

    # Timing
    command_timeout_s: float = 5.0  # Max wait for command acknowledge

    # Action interface:
    #   "auto"             — stream {joint}.pos with the best mode of the gripper:
    #                        move_interpolate on BKE3 (FW >= 6), move_absolute on BKE2 (FW <= 5).
    #   "move_interpolate" — BKE3 only (bit 15, FW trajectory interpolation). BKE2 falls back
    #                        to move_absolute streaming with a warning.
    #   "move_absolute"    — MOVE_ABSOLUTE + repeat toggle (bit 6), BKE2 and BKE3.
    #   "command"          — discrete standard commands via {joint}.cmd (GripperCommand:
    #                        0 grip, 1 stay, 2 open, 3 release, 4 move absolute, 5 move relative,
    #                        6 grip at position, 7 stop, 8 acknowledge, 9 fast stop, 10 position stream).
    mode: str = "auto"

    # Unit of {joint}.pos (action + observation) and {joint}.vel (action):
    #   "um" (µm, µm/s — default), "mm" (mm, mm/s),
    #   "percent" (0 = min_pos/closed ... 100 = max_pos/open, velocity in percent of max_vel — LeRobot RANGE_0_100).
    position_unit: str = "um"

    # Motion defaults — set to hardware maximum for fastest response.
    # Actual limits are read from the device on connect and used as clamp.
    default_velocity_um_s: int = 0  # 0 = device maximum. move_absolute / move_relative / open.
    default_force_percent: int = 100  # percent of max_grp_force. Grip: 50-100 (EGU/EZU GPE: up to 200)

    # Grip parameters (mode="command"; can be overridden per action with {joint}.force / .outward)
    grip_direction: str = "inward"  # "inward" = closing grip, "outward" = opening grip (inside gripping)
    grip_velocity_um_s: int = 0  # 0 = BasicGrip (FW derives speed from force); EGK > 0 = SoftGrip
    use_gpe: bool = False  # grip force and position maintenance (only "M" modules)
    open_position_um: int | None = None  # target of command OPEN; None = max_pos (fully open)

    # mode="command": also expose {joint}.vel, {joint}.force, {joint}.outward as action features
    # (recorded in the dataset and predicted by the policy). Otherwise the config defaults are used.
    command_params_in_action: bool = False
    # mode="command": wait for each command result (blocks the control loop, e.g. ~1-5 s per grip).
    # False sends the command and only waits for the acknowledge (one control cycle).
    blocking_commands: bool = False
    # mode="command": MOVE_ABSOLUTE is re-sent when the target changes by more than this
    command_position_tolerance_um: int = 100

    # Advisory: tested sustained rate for the full loop (get_observation + send_action).
    # BKE3: one sendrecv request per cycle. BKE2: POST + GET per cycle.
    loop_rate: int = 30  # Hz — matches LeRobot recording default

    # Joint name — how position appears in obs/action dicts
    # Change this if you have multiple grippers
    joint_name: str = "gripper"

    # Cameras recorded with the gripper state (e.g. a wrist camera), as in other LeRobot robots
    cameras: dict[str, CameraConfig] = field(default_factory=dict)

    # Safety: max position change per action step (micrometers), position streaming only
    # None = unlimited (full speed, no step clamping)
    max_relative_target_um: int | None = None

    # Background status read after this many seconds without a request (firmware communication watchdog,
    # ERR_COMM_LOST after ~3 s idle on BKE2 / FW 5). None disables it.
    keepalive_s: float | None = 1.0

    # BKE3 only: every command response carries the gripper status. get_observation()
    # reuses it if it is younger than this (no extra GET). Ignored on BKE2.
    state_max_age_s: float = 0.1
