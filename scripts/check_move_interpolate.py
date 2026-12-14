#!/usr/bin/env python3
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
Check that move_interpolate (control bit 15, firmware trajectory interpolation) is active on a gripper.

Run this after enabling the interpolation mode with the SCHUNK Control Center.
The script never writes the gripper configuration; it streams a short motion around the current position.

Checks:
  1. Electronics BKE3 (firmware >= 6)
  2. Interpolation mode parameter 0x2240 != 0 (and time factor 0x2248)
  3. Stream start (bit 0 + bit 15, current position, max velocity, force) is accepted — no "not feasible"
  4. A short streamed motion (sine around the current position) is executed by the interpolation stream,
     the stream stays active and the gripper reports no error

Usage:
    python scripts/check_move_interpolate.py --host 192.168.1.20
    python scripts/check_move_interpolate.py --host 192.168.1.20 --amplitude-mm 3 --duration 3 --rate 50

Exit code 0 = move_interpolate active, 1 = not active (reason printed).
"""

from __future__ import annotations

import argparse
import math
import sys
import time

from lerobot_schunk_mechatronic_gripper import ELECTRONICS_BKE3, SchunkGripperDriver


def _fail(msg: str) -> int:
    print(f"FAIL  {msg}")
    return 1


def main() -> int:
    parser = argparse.ArgumentParser(description="Check that move_interpolate is enabled and active (BKE3).")
    parser.add_argument("--host", required=True, help="IP address of the gripper")
    parser.add_argument("--port", type=int, default=80)
    parser.add_argument("--amplitude-mm", type=float, default=3.0, help="Sine amplitude of the test motion")
    parser.add_argument("--duration", type=float, default=3.0, help="Test motion duration in seconds")
    parser.add_argument("--rate", type=float, default=50.0, help="Stream rate in Hz")
    args = parser.parse_args()

    driver = SchunkGripperDriver(host=args.host, port=args.port)
    driver.connect()
    try:
        info = driver.module_info
        print(f"Gripper      {info.module_type} | {info.fieldbus_type} | SN {info.serial_number}")
        print(f"Electronics  {driver.electronics} | FW {info.firmware_version}")
        print(
            f"Parameters   interpolation mode 0x2240 = {driver.interpolation_mode} | "
            f"time factor 0x2248 = {driver.interpolation_time_factor}"
        )

        if driver.electronics != ELECTRONICS_BKE3:
            return _fail("move_interpolate requires BKE3 electronics (firmware >= 6).")
        if driver.interpolation_mode is None:
            return _fail("Interpolation mode parameter 0x2240 is not readable on this firmware.")
        if driver.interpolation_mode == 0:
            return _fail(
                "Interpolation mode is disabled (0x2240 = 0). Enable it with SCHUNK Control Center "
                "and run this check again."
            )

        if not driver.acknowledge():
            return _fail(f"Acknowledge failed (error 0x{driver.state.error_code:02X}).")
        if not driver.probe_move_interpolate():
            s = driver.state
            return _fail(
                f"Stream start rejected: not feasible={s.command_not_feasible}, "
                f"warning 0x{s.warning_code:02X}, additional code 0x{s.additional_code:02X}."
            )
        print("OK    stream start accepted (bit 15)")

        limits = driver.limits
        center = driver.get_position_um()
        amplitude = int(args.amplitude_mm * 1000)
        center = max(limits.min_position_um + amplitude, min(center, limits.max_position_um - amplitude))
        period = 1.0 / args.rate
        travel = 0
        last = driver.get_position_um()
        t0 = time.monotonic()
        k = 0
        while (elapsed := time.monotonic() - t0) < args.duration:
            target = center + int(amplitude * math.sin(2 * math.pi * elapsed / args.duration))
            if not driver.move_interpolate(target):
                return _fail("move_interpolate returned False during the stream.")
            if driver.interpolate_supported is not True:
                return _fail("The driver left the interpolation stream (fallback to MOVE_ABSOLUTE).")
            state = driver.state
            if state.error:
                return _fail(f"Gripper error 0x{state.error_code:02X} during the stream.")
            travel += abs(state.position_um - last)
            last = state.position_um
            k += 1
            time.sleep(max(0.0, t0 + k * period - time.monotonic()))
        driver.release_command()

        if travel < amplitude:
            return _fail(f"The jaws hardly moved during the stream (travel {travel} µm).")
        print(
            f"OK    {k} interpolation frames at {k / args.duration:.1f} Hz, travel {travel / 1000:.1f} mm, "
            f"no error, no fallback"
        )
        print("PASS  move_interpolate is active")
        return 0
    finally:
        driver.disconnect()


if __name__ == "__main__":
    sys.exit(main())
