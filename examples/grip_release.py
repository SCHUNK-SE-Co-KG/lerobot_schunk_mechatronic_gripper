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

"""Standard commands: open, grip, release (BKE2 and BKE3)."""

import argparse

from lerobot_schunk_mechatronic_gripper import GripResult, SchunkGripperDriver

parser = argparse.ArgumentParser()
parser.add_argument("--host", required=True, help="IP address of the gripper")
args = parser.parse_args()

driver = SchunkGripperDriver(host=args.host)
driver.connect()
driver.acknowledge()

# Open to the end position at 50 % of the maximum velocity.
driver.open(velocity_um_s=driver.limits.max_velocity_um_s // 2, wait_until_reached=True)

# Grip inward with 80 % force. velocity_um_s=None -> BasicGrip (the firmware derives the speed from the force).
result = driver.grip(force_percent=80, direction_outward=False, velocity_um_s=None)
print("grip:", result.name, "| position", driver.state.position_um, "um")

if result == GripResult.SUCCESS:
    driver.release()  # only feasible while a workpiece is held
driver.open(wait_until_reached=True)
driver.disconnect()
