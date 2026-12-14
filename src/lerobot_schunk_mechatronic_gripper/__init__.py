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
LeRobot plugin for Schunk mechatronic grippers (EGK, EGU, EZU).

LeRobot CLI: load the plugin with ``--robot.discover_packages_path=lerobot_schunk_mechatronic_gripper``
and select ``--robot.type=schunk_gripper``.
Model and electronics platform (BKE2/BKE3) are auto-detected from the gripper hardware on connect.

Optimized for BKE3 electronics with firmware >= 6 (move_interpolate streaming, sendrecv).
BKE2 electronics (firmware <= 5) are supported with the standard command set.

Provides:
- SchunkGripper: gripper as a LeRobot Robot (position streaming or standard commands)
- SchunkGripperDriver: low-level HTTP protocol driver (usable standalone)
- GripperCommand: discrete command codes for LeRobot actions (mode="command")
"""

from .commands import CommandDispatcher, GripperCommand, UnitConverter  # noqa: F401
from .driver import (  # noqa: F401
    ELECTRONICS_BKE2,
    ELECTRONICS_BKE3,
    AdiResponseError,
    GripperLimits,
    GripperState,
    GripResult,
    ModuleInfo,
    SchunkGripperDriver,
    electronics_from_firmware,
    scan_network,
)

# LeRobot integration is optional — only imported when lerobot is available.
try:
    from .config import SchunkGripperConfig  # noqa: F401 - triggers @register_subclass
    from .schunk_gripper import SchunkGripper  # noqa: F401
except ImportError:
    pass

__all__ = [
    "SchunkGripperDriver",
    "GripperState",
    "GripperLimits",
    "GripResult",
    "GripperCommand",
    "CommandDispatcher",
    "UnitConverter",
    "ModuleInfo",
    "scan_network",
    "electronics_from_firmware",
    "ELECTRONICS_BKE2",
    "ELECTRONICS_BKE3",
    "AdiResponseError",
]
