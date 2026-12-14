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

"""Move Interpolate: stream a sine trajectory at 100 Hz (BKE3, firmware >= 6)."""

import argparse
import math
import time

from lerobot_schunk_mechatronic_gripper import SchunkGripperDriver

RATE_HZ = 100  # nearly constant rate, 30-100 Hz on BKE3; no velocity needed
DURATION_S = 10

parser = argparse.ArgumentParser()
parser.add_argument("--host", required=True, help="IP address of the gripper")
args = parser.parse_args()

driver = SchunkGripperDriver(host=args.host)
driver.connect()
driver.acknowledge()

lo, hi = driver.limits.min_position_um + 2000, driver.limits.max_position_um - 2000  # stroke of this gripper
mid, amp = (lo + hi) / 2, (hi - lo) / 2
driver.move_absolute_blocking(position_um=int(mid))  # start in the middle of the stroke

start = time.perf_counter()
for cycle in range(RATE_HZ * DURATION_S):
    t = cycle / RATE_HZ
    fade_in = min(t, 1.0)  # start smoothly from standstill
    # 0.2 Hz + 0.8 Hz sine over the stroke; the firmware plans the motion between the targets
    target = int(mid + fade_in * amp * (0.7 * math.sin(2 * math.pi * 0.2 * t) + 0.3 * math.sin(2 * math.pi * 0.8 * t)))
    driver.move_interpolate(position_um=target, force_percent=100)
    print(f"target {target:6d} um | actual {driver.state.position_um:6d} um", end="\r")
    time.sleep(max(0.0, start + (cycle + 1) / RATE_HZ - time.perf_counter()))  # schedule on absolute time

driver.stop()  # end the stream
driver.disconnect()
