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
LeRobot Robot implementation for Schunk mechatronic grippers.

Model-neutral: supports EGK, EGU, EZU — model and electronics are auto-detected on connect.
Optimized for BKE3 electronics (firmware >= 6): position streaming via move_interpolate
in a single sendrecv request per cycle. BKE2 electronics (firmware <= 5) offer the
standard command set; position streaming then uses move_absolute.
"""

from __future__ import annotations

import logging
from typing import Any

from lerobot.cameras import make_cameras_from_configs
from lerobot.robots.robot import Robot

from .commands import (
    MODES,
    CommandDispatcher,
    CommandSettings,
    UnitConverter,
    resolve_streaming_mode,
)
from .config import SchunkGripperConfig
from .driver import SchunkGripperDriver

logger = logging.getLogger(__name__)


class SchunkGripper(Robot):
    """
    LeRobot-compatible interface for Schunk mechatronic grippers.

    The gripper is discovered by IP. Model variant (EGK/EGU/EZU) and electronics
    (BKE2/BKE3) are auto-detected from the device. No model-specific configuration needed.

    Observations:
        - {joint_name}.pos: position in ``position_unit`` (default µm)
        - {joint_name}.pos_mm: position in millimeters
        - {joint_name}.gripped: workpiece gripped flag (0.0 or 1.0)
        - {joint_name}.error: error flag (0.0 or 1.0)
        - mode="command" additionally: {joint_name}.no_workpiece, {joint_name}.position_reached

    Actions:
        - position modes ("auto", "move_interpolate", "move_absolute"):
          {joint_name}.pos: target position in ``position_unit``
        - mode="command": {joint_name}.cmd (GripperCommand code) + {joint_name}.pos
          (+ {joint_name}.vel, .force, .outward with ``command_params_in_action``)
    """

    config_class = SchunkGripperConfig
    name = "schunk_gripper"

    def __init__(self, config: SchunkGripperConfig):
        super().__init__(config)
        if not config.host:
            raise ValueError("host is required: the IP address of the gripper, set with the SCHUNK Control Center")
        if config.mode not in MODES:
            raise ValueError(f"mode must be one of {MODES}, got {config.mode!r}")
        self.config: SchunkGripperConfig = config
        self._driver: SchunkGripperDriver | None = None
        self._units: UnitConverter | None = None
        self._dispatcher: CommandDispatcher | None = None
        self.streaming_mode: str | None = None  # resolved on connect: "move_interpolate" or "move_absolute"
        self.cameras = make_cameras_from_configs(config.cameras)

    @property
    def driver(self) -> SchunkGripperDriver | None:
        """The underlying driver (for direct standard commands outside the action loop)."""
        return self._driver

    @property
    def observation_features(self) -> dict:
        jn = self.config.joint_name
        features = {
            f"{jn}.pos": float,
            f"{jn}.pos_mm": float,
            f"{jn}.gripped": float,
            f"{jn}.error": float,
        }
        if self.config.mode == "command":
            features[f"{jn}.no_workpiece"] = float
            features[f"{jn}.position_reached"] = float
        for cam_key, cam in self.cameras.items():
            features[cam_key] = (cam.height, cam.width, 3)
        return features

    @property
    def action_features(self) -> dict:
        jn = self.config.joint_name
        if self.config.mode != "command":
            return {f"{jn}.pos": float}
        features = {f"{jn}.cmd": float, f"{jn}.pos": float}
        if self.config.command_params_in_action:
            features.update({f"{jn}.vel": float, f"{jn}.force": float, f"{jn}.outward": float})
        return features

    @property
    def is_connected(self) -> bool:
        return (
            self._driver is not None
            and self._driver.connected
            and all(cam.is_connected for cam in self.cameras.values())
        )

    @property
    def is_calibrated(self) -> bool:
        return True  # Factory-calibrated

    def calibrate(self) -> None:
        pass  # No user calibration needed

    def connect(self, calibrate: bool = True) -> None:
        if self.is_connected:
            return

        logger.info("Connecting to Schunk gripper at %s:%d", self.config.host, self.config.port)

        self._driver = SchunkGripperDriver(
            host=self.config.host,
            port=self.config.port,
            command_timeout_s=self.config.command_timeout_s,
            electronics=self.config.electronics,
            keepalive_s=self.config.keepalive_s,
        )
        self._driver.connect()

        info = self._driver.module_info
        limits = self._driver.limits
        logger.info(
            "Connected: %s (%s, %s, FW: %s, SN: %s) | Range: [%d, %d] µm | Max vel: %d µm/s",
            info.module_type,
            info.fieldbus_type,
            info.electronics,
            info.firmware_version,
            info.serial_number,
            limits.min_position_um,
            limits.max_position_um,
            limits.max_velocity_um_s,
        )

        self._units = UnitConverter(
            unit=self.config.position_unit,
            min_position_um=limits.min_position_um,
            max_position_um=limits.max_position_um,
            max_velocity_um_s=limits.max_velocity_um_s,
        )

        for cam in self.cameras.values():
            cam.connect()

        # Activate: acknowledge any pending errors
        self.configure()

        self.streaming_mode = resolve_streaming_mode(self.config.mode, self._driver)
        if self.config.mode == "command":
            self._dispatcher = CommandDispatcher(
                driver=self._driver,
                joint_name=self.config.joint_name,
                settings=CommandSettings(
                    velocity_um_s=self.config.default_velocity_um_s,
                    force_percent=self.config.default_force_percent,
                    grip_direction=self.config.grip_direction,
                    grip_velocity_um_s=self.config.grip_velocity_um_s,
                    use_gpe=self.config.use_gpe,
                    open_position_um=self.config.open_position_um,
                    blocking=self.config.blocking_commands,
                    position_tolerance_um=self.config.command_position_tolerance_um,
                ),
                units=self._units,
                streaming_mode=self.streaming_mode,
            )
        logger.info(
            "Action mode: %s (position streaming: %s)",
            self.config.mode,
            self.streaming_mode,
        )

    def configure(self) -> None:
        """Acknowledge errors and bring gripper to ready state."""
        if self._driver is None:
            raise RuntimeError("Not connected")

        state = self._driver.state
        if state.error_code == 0xD9:  # fast stop, set by the previous disconnect
            logger.info("Fast stop active, acknowledging")
        elif state.error:
            logger.warning("Gripper error (code=0x%02X), acknowledging...", state.error_code)

        if not self._driver.acknowledge():
            raise RuntimeError(f"Failed to activate gripper (error code=0x{self._driver.state.error_code:02X})")
        if self._dispatcher is not None:
            self._dispatcher.reset()
        logger.info("Gripper ready for operation")

    def get_observation(self) -> dict[str, Any]:
        """Read current gripper state from PLC input buffer.

        BKE2: GET per call. BKE3: reuses the status from the last command
        response if it is younger than ``state_max_age_s``, otherwise GET.
        """
        if self._driver is None or self._units is None:
            raise RuntimeError("Not connected")

        if self._driver.status_in_command_response:
            state = self._driver.read_state(max_age_s=self.config.state_max_age_s)
        else:
            state = self._driver.read_state()

        jn = self.config.joint_name
        obs = {
            f"{jn}.pos": self._units.position_from_um(state.position_um),
            f"{jn}.pos_mm": state.position_mm,
            f"{jn}.gripped": float(state.workpiece_gripped),
            f"{jn}.error": float(state.error),
        }
        if self.config.mode == "command":
            obs[f"{jn}.no_workpiece"] = float(state.no_workpiece)
            obs[f"{jn}.position_reached"] = float(state.position_reached)
        for cam_key, cam in self.cameras.items():
            # LeRobot >= 0.7: read_latest(), older versions: async_read()
            obs[cam_key] = cam.read_latest() if hasattr(cam, "read_latest") else cam.async_read()
        return obs

    def send_action(self, action: dict[str, Any]) -> dict[str, Any]:
        """
        Position modes: stream {joint}.pos (non-blocking, returns immediately).
          BKE3: move_interpolate — one sendrecv request whose response contains the state.
          BKE2: move_absolute + repeat toggle — POST, then GET for the state (POST + GET per cycle).
        mode="command": execute the standard command in {joint}.cmd (edge-triggered).

        Returns the action actually sent (positions after clamping, in ``position_unit``).
        """
        if self._driver is None or self._units is None:
            raise RuntimeError("Not connected")

        if self._dispatcher is not None:
            return self._dispatcher.apply(action)

        jn = self.config.joint_name
        pos_key = f"{jn}.pos"

        if pos_key not in action:
            return {}

        target_um = self._driver._clamp_position(self._units.position_to_um(float(action[pos_key])))

        # Safety clamp: limit step size per cycle
        if self.config.max_relative_target_um is not None:
            current_um = self._driver.get_position_um()
            delta = target_um - current_um
            max_delta = self.config.max_relative_target_um
            if abs(delta) > max_delta:
                target_um = current_um + (max_delta if delta > 0 else -max_delta)

        if self.streaming_mode == "move_interpolate":
            self._driver.move_interpolate(
                position_um=target_um,
                force_percent=self.config.default_force_percent,
            )
        else:
            self._driver.move_absolute(
                position_um=target_um,
                velocity_um_s=self.config.default_velocity_um_s or None,
                blocking=False,
            )

        # BKE2: GET current state (completes the POST+GET cycle).
        # BKE3: the command response already updated the state.
        if not self._driver.status_in_command_response:
            self._driver.read_state()

        return {pos_key: self._units.position_from_um(target_um)}

    def disconnect(self) -> None:
        if self._driver is not None:
            logger.info("Disconnecting Schunk gripper")
            self._driver.disconnect()
            self._driver = None
            self._dispatcher = None
        for cam in self.cameras.values():
            if cam.is_connected:
                cam.disconnect()
