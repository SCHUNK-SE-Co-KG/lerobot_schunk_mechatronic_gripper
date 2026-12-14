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

"""
Standard gripper commands as LeRobot actions — framework-independent part of the plugin.

LeRobot policies output fixed float vectors. In ``mode="command"`` the gripper action
is a discrete command code (``{joint}.cmd``) plus optional parameters
(``{joint}.pos``, ``{joint}.vel``, ``{joint}.force``, ``{joint}.outward``).

Codes 0/1/2 follow the LeRobot discrete gripper convention (keyboard teleop, HIL-SERL):
0 = close (grip), 1 = stay, 2 = open. Codes >= 3 expose the remaining standard
commands of the Schunk firmware (manual chapter 3) and the BKE3 position stream.

Availability per platform (see docs/commands.md):
  - BKE2 (HMS Anybus, firmware <= 5): all codes; POSITION streams via move_absolute.
  - BKE3 (netX90, firmware >= 6): all codes; POSITION streams via move_interpolate.
"""

from __future__ import annotations

import logging
from dataclasses import dataclass
from enum import IntEnum
from typing import Any

from .driver import ELECTRONICS_BKE3, GripResult, SchunkGripperDriver

logger = logging.getLogger(__name__)


class GripperCommand(IntEnum):
    """Discrete gripper command codes for ``{joint}.cmd`` (float actions are rounded)."""

    GRIP = 0  # grip workpiece (close), force/velocity/direction from action or config
    STAY = 1  # no new command — the gripper keeps doing what it does
    OPEN = 2  # release a held workpiece (if any), then move to the open position
    RELEASE = 3  # release workpiece only (firmware release travel, wp_release_delta)
    MOVE_ABSOLUTE = 4  # move to {joint}.pos with {joint}.vel
    MOVE_RELATIVE = 5  # move by {joint}.pos (signed distance) with {joint}.vel
    GRIP_AT_POSITION = 6  # grip at expected workpiece position {joint}.pos
    STOP = 7  # controlled stop
    ACKNOWLEDGE = 8  # acknowledge errors
    FAST_STOP = 9  # immediate stop (requires ACKNOWLEDGE afterwards)
    POSITION = 10  # stream {joint}.pos: move_interpolate (BKE3) / move_absolute (BKE2)


POSITION_UNITS = ("um", "mm", "percent")
STREAMING_MODES = ("auto", "move_interpolate", "move_absolute")
MODES = (*STREAMING_MODES, "command")
GRIP_DIRECTIONS = ("inward", "outward")


def resolve_streaming_mode(mode: str, driver: SchunkGripperDriver) -> str:
    """Map a configured mode to the position streaming command actually used on this gripper.

    "auto" and "move_interpolate" use move_interpolate on BKE3 (firmware >= 6) and
    move_absolute streaming on BKE2 (firmware <= 5), which has no move_interpolate.
    """
    if mode in ("auto", "move_interpolate", "command"):
        if driver.electronics == ELECTRONICS_BKE3 and driver.supports_move_interpolate:
            return "move_interpolate"
        if mode == "move_interpolate":
            if driver.electronics == ELECTRONICS_BKE3:
                reason = (
                    f"interpolation mode 0x2240 = {driver.interpolation_mode} — set it with the SCHUNK Control Center"
                )
            else:
                reason = f"{driver.electronics or 'unknown electronics'} has no move_interpolate (BKE3, FW >= 6)"
            logger.warning("mode='move_interpolate' not available: %s — using move_absolute streaming", reason)
        return "move_absolute"
    if mode == "move_absolute":
        return "move_absolute"
    raise ValueError(f"mode must be one of {MODES}, got {mode!r}")


@dataclass
class UnitConverter:
    """Converts LeRobot action/observation values to driver units (µm, µm/s).

    "um": µm / µm/s (default, backward compatible)
    "mm": mm / mm/s
    "percent": 0 = min_pos (closed) ... 100 = max_pos (open); velocity in % of max_vel
               (LeRobot RANGE_0_100 gripper convention, independent of the gripper size)
    """

    unit: str
    min_position_um: int
    max_position_um: int
    max_velocity_um_s: int

    def __post_init__(self) -> None:
        if self.unit not in POSITION_UNITS:
            raise ValueError(f"position_unit must be one of {POSITION_UNITS}, got {self.unit!r}")

    def position_to_um(self, value: float) -> int:
        if self.unit == "mm":
            return int(round(value * 1000))
        if self.unit == "percent":
            span = self.max_position_um - self.min_position_um
            return int(round(self.min_position_um + span * value / 100.0))
        return int(round(value))

    def distance_to_um(self, value: float) -> int:
        if self.unit == "mm":
            return int(round(value * 1000))
        if self.unit == "percent":
            return int(round((self.max_position_um - self.min_position_um) * value / 100.0))
        return int(round(value))

    def position_from_um(self, value_um: int) -> float:
        if self.unit == "mm":
            return value_um / 1000.0
        if self.unit == "percent":
            span = self.max_position_um - self.min_position_um
            return 100.0 * (value_um - self.min_position_um) / span if span else 0.0
        return float(value_um)

    def velocity_to_um_s(self, value: float) -> int:
        if self.unit == "mm":
            return int(round(value * 1000))
        if self.unit == "percent":
            return int(round(self.max_velocity_um_s * value / 100.0))
        return int(round(value))


@dataclass
class CommandSettings:
    """Defaults for command parameters that are not part of the action."""

    velocity_um_s: int = 0  # 0 = device max (move commands)
    force_percent: int = 100  # grip force in % of max_grp_force (50-100, StrongGrip up to 200)
    grip_direction: str = "inward"  # "inward" (closing) or "outward" (opening grip)
    grip_velocity_um_s: int = 0  # 0 = BasicGrip; EGK > 0 = SoftGrip
    use_gpe: bool = False  # grip force and position maintenance (GPE modules)
    open_position_um: int | None = None  # None = max_pos
    blocking: bool = False  # True: wait for each command result (blocks the control loop)
    position_tolerance_um: int = 100  # MOVE_ABSOLUTE re-triggers when the target moves further


class CommandDispatcher:
    """Edge-triggered execution of ``{joint}.cmd`` actions on a SchunkGripperDriver.

    A policy repeats the same code every frame (e.g. GRIP while the gripper closes).
    Commands are therefore only sent when the code changes. MOVE_ABSOLUTE also
    re-triggers when the target moves by more than ``position_tolerance_um``.
    POSITION streams every frame.
    """

    def __init__(
        self,
        driver: SchunkGripperDriver,
        joint_name: str,
        settings: CommandSettings,
        units: UnitConverter,
        streaming_mode: str,
    ):
        if settings.grip_direction not in GRIP_DIRECTIONS:
            raise ValueError(f"grip_direction must be one of {GRIP_DIRECTIONS}, got {settings.grip_direction!r}")
        self._driver = driver
        self._jn = joint_name
        self._settings = settings
        self._units = units
        self._streaming_mode = streaming_mode
        self._last_code: GripperCommand | None = None
        self._last_target_um: int | None = None
        self.last_result: GripResult | bool | None = None

    def reset(self) -> None:
        """Forget the last command so that the next action is executed again."""
        self._last_code = None
        self._last_target_um = None

    def apply(self, action: dict[str, Any]) -> dict[str, Any]:
        jn = self._jn
        cmd_key, pos_key = f"{jn}.cmd", f"{jn}.pos"
        if cmd_key not in action:
            return {}
        code = self._parse_code(action[cmd_key])

        target_um: int | None = None
        if pos_key in action and action[pos_key] is not None:
            if code == GripperCommand.MOVE_RELATIVE:
                target_um = self._units.distance_to_um(float(action[pos_key]))
            else:
                target_um = self._driver._clamp_position(self._units.position_to_um(float(action[pos_key])))
        velocity_um_s = self._velocity(action)
        force_percent = int(round(float(action.get(f"{jn}.force", self._settings.force_percent))))
        outward = self._outward(action)

        sent: dict[str, Any] = {cmd_key: float(code)}
        if target_um is not None:
            if code == GripperCommand.MOVE_RELATIVE:
                sent[pos_key] = float(action[pos_key])
            else:
                sent[pos_key] = self._units.position_from_um(target_um)

        if not self._should_execute(code, target_um):
            return sent
        self._last_code = code
        self._last_target_um = target_um
        self.last_result = self._execute(code, target_um, velocity_um_s, force_percent, outward)
        return sent

    def _parse_code(self, value: Any) -> GripperCommand:
        try:
            return GripperCommand(int(round(float(value))))
        except (ValueError, TypeError):
            logger.warning("Unknown gripper command %r — treated as STAY", value)
            return GripperCommand.STAY

    def _velocity(self, action: dict[str, Any]) -> int:
        key = f"{self._jn}.vel"
        if key in action and action[key]:
            return self._units.velocity_to_um_s(float(action[key]))
        return self._settings.velocity_um_s

    def _outward(self, action: dict[str, Any]) -> bool:
        key = f"{self._jn}.outward"
        if key in action:
            return float(action[key]) >= 0.5
        return self._settings.grip_direction == "outward"

    def _should_execute(self, code: GripperCommand, target_um: int | None) -> bool:
        if code == GripperCommand.POSITION:
            return target_um is not None
        if code != self._last_code:
            return True
        if code == GripperCommand.MOVE_ABSOLUTE and target_um is not None and self._last_target_um is not None:
            return abs(target_um - self._last_target_um) > self._settings.position_tolerance_um
        return False

    def _execute(
        self,
        code: GripperCommand,
        target_um: int | None,
        velocity_um_s: int,
        force_percent: int,
        outward: bool,
    ) -> GripResult | bool | None:
        d = self._driver
        s = self._settings
        blocking = s.blocking

        if code == GripperCommand.STAY:
            return None
        if code == GripperCommand.POSITION:
            assert target_um is not None
            if self._streaming_mode == "move_interpolate":
                return d.move_interpolate(target_um, force_percent=force_percent)
            return d.move_absolute(target_um, velocity_um_s or None, blocking=False)
        if code in (GripperCommand.GRIP, GripperCommand.GRIP_AT_POSITION):
            position = target_um if code == GripperCommand.GRIP_AT_POSITION else None
            if code == GripperCommand.GRIP_AT_POSITION and position is None:
                logger.warning("GRIP_AT_POSITION needs %s.pos — ignored", self._jn)
                return False
            result = d.grip(
                force_percent=force_percent,
                direction_outward=outward,
                velocity_um_s=s.grip_velocity_um_s,
                position_um=position,
                use_gpe=s.use_gpe,
                wait=blocking,
            )
            if result in (GripResult.NOT_FEASIBLE, GripResult.ERROR, GripResult.TIMEOUT):
                logger.warning("Grip command failed: %s", result.name)
            return result
        if code == GripperCommand.OPEN:
            return d.open(s.open_position_um, velocity_um_s or None, wait_until_reached=blocking)
        if code == GripperCommand.RELEASE:
            return d.release(use_gpe=s.use_gpe, wait=blocking)
        if code == GripperCommand.MOVE_ABSOLUTE:
            if target_um is None:
                logger.warning("MOVE_ABSOLUTE needs %s.pos — ignored", self._jn)
                return False
            if blocking:
                return d.move_absolute_blocking(target_um, velocity_um_s or None, use_gpe=s.use_gpe)
            return d.move_absolute(target_um, velocity_um_s or None, use_gpe=s.use_gpe)
        if code == GripperCommand.MOVE_RELATIVE:
            if target_um is None:
                logger.warning("MOVE_RELATIVE needs %s.pos — ignored", self._jn)
                return False
            return d.move_relative(target_um, velocity_um_s or None, wait_until_reached=blocking, use_gpe=s.use_gpe)
        if code == GripperCommand.STOP:
            return d.stop(use_gpe=s.use_gpe)
        if code == GripperCommand.ACKNOWLEDGE:
            return d.acknowledge()
        if code == GripperCommand.FAST_STOP:
            return d.fast_stop()
        return None
