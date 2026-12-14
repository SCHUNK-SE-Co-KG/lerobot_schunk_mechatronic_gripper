# Driver API

Use the gripper from Python without LeRobot. The driver only needs `httpx` and `netifaces` (`pip install -e .`).

- All standard commands work on BKE2 (firmware ≤ 5) and BKE3 (firmware ≥ 6).
- Move Interpolate requires BKE3. See [Commands](commands.md).

---

## Network Discovery

Find BKE2 grippers on the local network via UDP broadcast (port 3250). BKE3 grippers do not answer this
broadcast: use the IP address set in the SCHUNK Control Center.

```python
from lerobot_schunk_mechatronic_gripper import scan_network

print(scan_network())  # [{'host': '192.168.1.20', 'port': 80}]
```

## Connect

```python
from lerobot_schunk_mechatronic_gripper import SchunkGripperDriver

driver = SchunkGripperDriver(
    host="192.168.1.20",
    port=80,
    command_timeout_s=5.0,    # max wait for command acknowledge
    # electronics="auto",     # default: BKE2/BKE3 detected on connect; "BKE2"/"BKE3" to force
)
driver.connect()
driver.acknowledge()          # required before the first motion command
print(driver.electronics, driver.supports_move_interpolate)   # "BKE3" True
```

On connect, the driver:
1. Detects the electronics platform: probes `/adi/` (BKE2) and `/webif/adi/` (BKE3) with the
   firmware version parameter — FW `≤ 5` → BKE2, `≥ 6` → BKE3 (the answering endpoint wins)
2. Reads module info (type, fieldbus, serial number, firmware version)
3. Reads the limits from the device (stroke, velocities, force, release travel)

Every call is a synchronous HTTP request in the caller's thread.

**Communication watchdog:** the firmware raises `ERR_COMM_LOST` (`0xEF`) after ~3 s without a request — also at
standstill (measured on BKE2, FW 5.3.2.121729). The driver therefore reads the status in a background keepalive
thread whenever no request was answered for `keepalive_s` (default 1 s). Streaming loops are not affected: the
thread only acts while the caller is idle. `keepalive_s=None` disables it.

## Read State

```python
state = driver.read_state()   # GET; BKE3 streaming commands update driver.state themselves

print(f"Position: {state.position_um} µm ({state.position_mm:.2f} mm)")
print(f"Gripped: {state.workpiece_gripped}, no workpiece: {state.no_workpiece}")
print(f"Ready: {state.ready}, error: {state.error} (code 0x{state.error_code:02X})")
print(f"Not feasible: {state.command_not_feasible} (reason 0x{state.additional_code:02X})")
```

## Standard Commands (BKE2 and BKE3)

```python
import time

from lerobot_schunk_mechatronic_gripper import GripResult

# Move (velocity in µm/s, default: maximum)
driver.move_absolute_blocking(position_um=40000, velocity_um_s=50000)  # waits until reached
driver.move_relative(distance_um=-5000, wait_until_reached=True)  # signed distance

# Grip (force in percent of the maximum gripping force: 50-100 %)
result = driver.grip(force_percent=80)  # inward, BasicGrip
print("grip:", result.name)  # SUCCESS, NO_WORKPIECE, ...
if result == GripResult.SUCCESS:
    driver.release()  # only while a workpiece is held
driver.open(wait_until_reached=True)  # releases a held workpiece, then opens fully

result = driver.grip(force_percent=80, velocity_um_s=20000)  # EGK SoftGrip at 20 mm/s
driver.open(wait_until_reached=True)

result = driver.grip(force_percent=80, position_um=20000)  # grip at the expected position
driver.open(wait_until_reached=True)

driver.move_absolute_blocking(position_um=10000)
result = driver.grip(force_percent=80, direction_outward=True)  # grip outward (from inside)
driver.open(wait_until_reached=True)

# Non-blocking grip: returns PENDING once the gripper accepts the command
driver.grip(force_percent=80, wait=False)
result = driver.wait_grip_result(timeout_s=10)
driver.open(wait_until_reached=True)

# Stop and errors
driver.move_absolute(position_um=10000)  # start a move ...
driver.stop()  # ... and stop it
driver.fast_stop()  # immediate stop, error 0xD9
driver.acknowledge()  # clear the error

# Jog
driver.start_jogging(-20000)  # close at 20 mm/s ...
time.sleep(0.5)
driver.stop_jogging()  # ... until stopped
```

Further: `release_for_manual_movement()`, `brake_test()` (GPE modules), `prepare_for_shutdown()`
(afterwards only `soft_reset()` / power cycle), `soft_reset()`. GPE (bit 31) is used with
`use_gpe=True` on "M" modules and ignored on "N" modules.

Rejected commands return immediately (`False` or `GripResult.NOT_FEASIBLE`) with the reason in
`state.additional_code` — see the table in [Commands](commands.md#firmware-rules).

## Position Streaming

```python
import math
import time

trajectory_um = [int(25000 + 10000 * math.sin(2 * math.pi * k / 100)) for k in range(300)]  # 3 s at 100 Hz

for target in trajectory_um:
    driver.move_interpolate(position_um=target, force_percent=100)  # BKE3: Move Interpolate
    state = driver.state if driver.status_in_command_response else driver.read_state()  # BKE2: extra GET
    time.sleep(0.01)
print(state.position_um)
driver.stop()  # end the stream

# Streaming with a velocity limit (BKE2 and BKE3)
for target in trajectory_um:
    driver.move_absolute(position_um=target, velocity_um_s=60000, blocking=False)
    time.sleep(0.01)
driver.release_command()  # end the stream
```

- Move Interpolate is a streaming command: send a target every cycle at a nearly constant rate. No velocity is
  needed; Move Absolute needs `velocity_um_s`. See [Expert Settings](expert_settings.md).
- BKE2 has no Move Interpolate: `move_interpolate()` streams with Move Absolute there (warning logged once).
  On BKE2, read the status with `driver.read_state()`.
- Other motion commands end an active stream automatically.
- `driver.interpolate_supported` shows whether Move Interpolate is active.

## Module Info

```python
info = driver.module_info
print(info.module_type, info.fieldbus_type, info.firmware_version, info.electronics)

limits = driver.limits
print(f"Stroke: [{limits.min_position_um}, {limits.max_position_um}] µm")
print(f"Max velocity: {limits.max_velocity_um_s} µm/s, max grip velocity: {limits.max_grip_velocity_um_s} µm/s")
print(f"Grip force: {limits.min_grip_force_percent}-{limits.max_grip_force_percent} % of {limits.max_grip_force_n} N")
```

## Disconnect

```python
driver.disconnect()   # fast stop + close connection
```

---

## Complete Example: Pick and Place

```python
from lerobot_schunk_mechatronic_gripper import GripResult, SchunkGripperDriver

driver = SchunkGripperDriver(host="192.168.1.20")
driver.connect()
driver.acknowledge()

driver.open(wait_until_reached=True)
result = driver.grip(force_percent=50)
if result == GripResult.SUCCESS:
    # ... robot moves the workpiece ...
    driver.release()
    driver.open(wait_until_reached=True)
else:
    print(f"Grip result: {result.name}")

driver.disconnect()
```

---

## Thread Safety

Commands and streaming run in the caller's thread; the keepalive thread only reads the status while the caller
is idle. The `state` property returns a snapshot of the last PLC input — safe to read from any
thread. The PLC buffers are protected by an internal lock; send commands from one control thread.

## Units Reference

| Quantity | Unit |
|----------|------|
| Position | Micrometers (µm), int32 |
| Velocity | µm/s, int32 |
| Force | Percent of `max_grp_force` |
