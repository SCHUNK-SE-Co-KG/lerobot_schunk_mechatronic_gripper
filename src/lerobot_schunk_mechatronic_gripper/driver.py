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
Schunk Mechatronic Gripper - Low-level protocol driver.

Supports all Schunk mechatronic grippers (EGK, EGU, EZU) via direct
HTTP communication with the gripper's ADI webserver.
Model and electronics platform are auto-detected on connect. No ROS, no middleware.

Electronics platforms:
  - BKE3 (Hilscher netX90, firmware >= 6) — primary target:
    /webif/adi/data.json, /webif/adi/update.json and /webif/adi/sendrecv.json
    (write PLC output + read PLC input in one request). Supports the full standard
    command set plus ``move_interpolate`` (control bit 15, firmware trajectory streaming).
  - BKE2 (HMS Anybus, firmware <= 5): /adi/data.json, /adi/update.json.
    Standard command set only (move absolute/relative, grip, release, stop, jog, ...).
    ``move_interpolate`` is not available; position streaming uses MOVE_ABSOLUTE +
    repeat-command toggle instead.

Protocol: 16-byte PLC I/O buffers over HTTP GET/POST
Position unit: micrometers (int32, signed)
Velocity unit: micrometers/second (int32, signed)
Force unit: percent of max_grp_force (int32)
"""

from __future__ import annotations

import json
import logging
import struct
import threading
import time
from dataclasses import dataclass
from enum import IntEnum
from pathlib import Path

import httpx

logger = logging.getLogger(__name__)

# --- Module type registry ---

_MODULE_TYPES_PATH = Path(__file__).parent / "module_types.json"
_MODULE_TYPES: dict[str, str] = json.loads(_MODULE_TYPES_PATH.read_text())

_FIELDBUS_TYPES: dict[str, str] = {
    "1": "PN",  # PROFINET
    "2": "EI",  # EtherNet/IP
    "3": "EC",  # EtherCAT
    "7": "MB",  # Modbus
}


class AdiResponseError(ConnectionError):
    """The ADI webserver answered, but with an error object instead of data (e.g. {"error": 5}).

    Transient on BKE3 under load — the connection itself is still fine.
    """

    def __init__(self, message: str, code: int | None = None):
        super().__init__(message)
        self.code = code


# --- Electronics platforms ---

ELECTRONICS_BKE2 = "BKE2"
ELECTRONICS_BKE3 = "BKE3"
_ELECTRONICS_CHOICES = ("auto", ELECTRONICS_BKE2, ELECTRONICS_BKE3)

# (data path, update path) per platform
_ADI_PATHS: dict[str, tuple[str, str]] = {
    ELECTRONICS_BKE2: ("/adi/data.json", "/adi/update.json"),
    ELECTRONICS_BKE3: ("/webif/adi/data.json", "/webif/adi/update.json"),
}
_BKE3_SENDRECV_PATH = "/webif/adi/sendrecv.json"
_BKE3_MIN_FIRMWARE_MAJOR = 6
# Single ADI error responses are tolerated; this many in a row means the gripper stopped serving data
_MAX_CONSECUTIVE_ADI_ERRORS = 10


def electronics_from_firmware(version: str) -> str:
    """Classify the electronics platform from the firmware version text (e.g. "6.2.0.138215" -> "BKE3").

    Raises:
        ValueError: If the major version cannot be parsed.
    """
    major = int(version.strip().split(".")[0])
    return ELECTRONICS_BKE3 if major >= _BKE3_MIN_FIRMWARE_MAJOR else ELECTRONICS_BKE2


# --- Enums ---


class ControlBit(IntEnum):
    """Control word bits (PLC Output, Bytes 0-3)."""

    FAST_STOP = 0  # Inverted! 0=stop, 1=released
    STOP = 1
    ACKNOWLEDGE = 2
    PREPARE_SHUTDOWN = 3
    SOFT_RESET = 4
    RELEASE_MANUAL = 5
    REPEAT_COMMAND_TOGGLE = 6  # Toggle re-executes current command (no rising edge needed)
    GRIP_DIRECTION_OUTWARD = 7
    JOG_NEG = 8
    JOG_POS = 9
    RELEASE_WORKPIECE = 11
    GRIP = 12
    MOVE_ABSOLUTE = 13
    MOVE_RELATIVE = 14
    MOVE_INTERPOLATE = 15  # FW-internal trajectory interpolation mode (bit 15)
    GRIP_AT_POSITION = 16
    BRAKE_TEST = 30
    USE_GPE = 31


# Commands that do not need a STOP before them while the firmware is in the interpolation state
_COMMANDS_ALLOWED_DURING_INTERPOLATION = frozenset(
    {ControlBit.STOP, ControlBit.ACKNOWLEDGE, ControlBit.MOVE_INTERPOLATE, ControlBit.FAST_STOP}
)


class StatusBit(IntEnum):
    """Status word bits (PLC Input, Bytes 0-3)."""

    READY = 0
    CONTROL_AUTHORITY = 1
    READY_FOR_SHUTDOWN = 2
    COMMAND_NOT_FEASIBLE = 3
    COMMAND_PROCESSED = 4
    COMMAND_TOGGLE = 5
    WARNING = 6
    ERROR = 7
    RELEASED_MANUAL = 8
    SOFTLIMIT_REACHED = 9
    NO_WORKPIECE = 11
    WORKPIECE_GRIPPED = 12
    POSITION_REACHED = 13
    PRE_GRIP_STARTED = 14
    WORKPIECE_LOST = 16
    WRONG_WORKPIECE = 17
    GPE_RESULT = 31


class GripResult(IntEnum):
    SUCCESS = 0
    NO_WORKPIECE = 1
    WRONG_WORKPIECE = 2
    WORKPIECE_LOST = 3
    ERROR = 4
    TIMEOUT = 5
    NOT_FEASIBLE = 6  # rejected by the firmware (status bit 3), see GripperState.additional_code
    PENDING = 7  # wait=False: command accepted, result not awaited


# Gripping force window (percent of max_grp_force) per firmware manual 1.2.3 / 3.3.1
MIN_GRIP_FORCE_PERCENT = 50
_MAX_GRIP_FORCE_PERCENT_DEFAULT = 100
_MAX_GRIP_FORCE_PERCENT_STRONG = 200  # StrongGrip: EGU/EZU "M" (GPE) modules only
_MAX_GRIP_FORCE_PERCENT_STRONG_EGU70 = 150
# Extra wait on top of the estimated motion duration (brake release, firmware latency)
_MOTION_TIMEOUT_MARGIN_S = 2.0


# --- Data types ---


@dataclass(slots=True)
class ModuleInfo:
    """Auto-detected module identification."""

    module_type_id: int = 0
    module_type: str = "unknown"  # e.g. "EGK_40_N_B"
    variant: str = "unknown"  # e.g. "EGK", "EGU", "EZU"
    fieldbus_type: str = "unknown"  # e.g. "EI", "PN", "EC", "MB"
    serial_number: str = ""
    firmware_version: str = ""
    electronics: str = "unknown"  # "BKE2" or "BKE3"


@dataclass(slots=True)
class GripperState:
    """Current gripper state snapshot."""

    position_um: int = 0
    error_code: int = 0
    warning_code: int = 0
    status_word: int = 0
    connected: bool = False
    ready: bool = False
    moving: bool = False
    error: bool = False
    workpiece_gripped: bool = False
    position_reached: bool = False
    additional_code: int = 0  # reason for WRN_NOT_FEASIBLE (0x94)
    warning: bool = False
    command_not_feasible: bool = False
    command_processed: bool = False
    no_workpiece: bool = False
    workpiece_lost: bool = False
    wrong_workpiece: bool = False
    released_for_manual_movement: bool = False
    gpe_active: bool = False

    @property
    def position_mm(self) -> float:
        return self.position_um / 1000.0


@dataclass(slots=True)
class GripperLimits:
    """Gripper physical limits (auto-read from device)."""

    min_position_um: int = 0
    max_position_um: int = 50000  # 50mm default
    min_velocity_um_s: int = 0
    max_velocity_um_s: int = 150000  # 150mm/s default
    max_grip_velocity_um_s: int = 50000
    min_grip_force_percent: int = MIN_GRIP_FORCE_PERCENT
    max_grip_force_percent: int = 100  # 200 (EGU 70: 150) for EGU/EZU GPE modules (StrongGrip)
    max_grip_force_n: float = 0.0  # 100 % reference in Newton (0x0660)
    workpiece_release_delta_um: int = 5000  # release travel (0x0540)
    max_physical_stroke_um: int = 0  # 0x0588


# --- PLC buffer constants ---

_PLC_INPUT_ADDR = "0x0040"
_PLC_OUTPUT_ADDR = "0x0048"
_BUFFER_SIZE = 16

# Module parameter addresses
_ADDR_MODULE_TYPE = "0x0500"
_ADDR_FIELDBUS_TYPE = "0x1130"
_ADDR_SERIAL_NO = "0x1000"
_ADDR_FW_VERSION = "0x1118"
_ADDR_MIN_POS = "0x0600"
_ADDR_MAX_POS = "0x0608"
_ADDR_MIN_VEL = "0x0628"
_ADDR_MAX_VEL = "0x0630"
_ADDR_MAX_GRP_VEL = "0x0650"
_ADDR_MAX_GRP_FORCE = "0x0660"
_ADDR_WP_RELEASE_DELTA = "0x0540"
_ADDR_MAX_PHYS_STROKE = "0x0588"
_ADDR_GRP_PREHOLD_TIME = "0x0380"
# Firmware 6 (BKE3): move_interpolate configuration. 0x2240 = 0 (default) disables the interpolation
# mode: the bit-15 stream start is answered "not feasible" (additional code 0x21). The parameter is set
# with the SCHUNK Control Center; the web interface rejects writes (update.json result 21).
_ADDR_INTERPOLATION_MODE = "0x2240"
# WRN_NOT_FEASIBLE additional codes relevant for the move_interpolate stream
_ADD_NOT_ALLOWED_DURING_MOVE = 0x15  # an interpolation stream is still active -> end it with STOP first
_ADD_INTERPOLATION_DISABLED = 0x21  # interpolation mode 0x2240 disabled
_ADDR_INTERPOLATION_TIME_FACTOR = "0x2248"


# --- Bit helpers ---


def _get_bit(data: bytearray, bit: int) -> int:
    byte_idx, bit_idx = divmod(bit, 8)
    return 1 if data[byte_idx] & (1 << bit_idx) else 0


def _set_bit(data: bytearray, bit: int, value: bool) -> None:
    byte_idx, bit_idx = divmod(bit, 8)
    if value:
        data[byte_idx] |= 1 << bit_idx
    else:
        data[byte_idx] &= ~(1 << bit_idx)


def _decode_enum(raw: bytes, table: dict[str, str]) -> int:
    """Decode an enum parameter; for multi-byte values prefer the byte order that yields a known id."""
    big = int.from_bytes(raw, byteorder="big")
    if len(raw) > 1 and str(big) not in table:
        little = int.from_bytes(raw, byteorder="little")
        if str(little) in table:
            return little
    return big


def _max_grip_force_percent(module_type: str) -> int:
    """StrongGrip (> 100 %) is only available on EGU/EZU modules with GPE ("M")."""
    parts = module_type.split("_")
    if len(parts) >= 3 and parts[0] in ("EGU", "EZU") and parts[2] == "M":
        if parts[0] == "EGU" and parts[1] == "70":
            return _MAX_GRIP_FORCE_PERCENT_STRONG_EGU70
        return _MAX_GRIP_FORCE_PERCENT_STRONG
    return _MAX_GRIP_FORCE_PERCENT_DEFAULT


# --- Discovery ---


def scan_network(timeout_s: float = 1.0) -> list[dict[str, str | int]]:
    """
    Discover Schunk grippers on the network via UDP broadcast.

    Uses HMS-standard discovery protocol on port 3250.
    Returns list of {"host": "ip", "port": 80} for each found gripper.

    Requires netifaces package.
    """
    import socket

    import netifaces

    discovery_port = 3250
    results: list[dict[str, str | int]] = []

    # Get all network interfaces with IPv4
    # netifaces2 groups the address families in InterfaceType, classic netifaces exposes them directly
    families = getattr(netifaces, "InterfaceType", netifaces)
    AF_INET = families.AF_INET
    AF_PACKET = getattr(families, "AF_PACKET", None) or netifaces.AF_LINK

    interfaces: list[tuple[str, str, str]] = []  # (iface, ip, mac)
    for iface in netifaces.interfaces():
        addr = netifaces.ifaddresses(iface)
        if AF_INET not in addr or AF_PACKET not in addr:
            continue
        ip = addr[AF_INET][0]["addr"]
        mac = addr[AF_PACKET][0]["addr"].replace(":", "")
        interfaces.append((iface, ip, mac))

    if not interfaces:
        return results

    # Receiver socket
    recv_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    recv_sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    recv_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    recv_sock.settimeout(timeout_s)
    recv_sock.bind(("", discovery_port))

    # Build discovery messages per interface
    discovery_msgs: set[bytes] = set()
    sender_socks: list[socket.socket] = []

    try:
        for iface, ip, mac in interfaces:
            msg = bytes.fromhex("c1ab") + bytes.fromhex("ff" * 6) + bytes.fromhex(mac) + bytes.fromhex("00" * 4)
            discovery_msgs.add(msg)

            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
            sock.bind((ip, 0))
            sender_socks.append(sock)

            # Get broadcast address for interface
            broadcast = netifaces.ifaddresses(iface)[AF_INET][0].get("broadcast", "255.255.255.255")
            sock.sendto(msg, (broadcast, discovery_port))

        # Collect responses
        seen_hosts: set[str] = set()
        while True:
            try:
                data, addr = recv_sock.recvfrom(1024)
                if data in discovery_msgs:
                    continue  # Our own message
                host = addr[0]
                if host not in seen_hosts:
                    seen_hosts.add(host)
                    results.append({"host": host, "port": 80})
            except socket.timeout:
                break

    finally:
        recv_sock.close()
        for s in sender_socks:
            s.close()

    return results


# --- Driver ---


class SchunkGripperDriver:
    """
    Production-grade driver for Schunk mechatronic grippers via HTTP/Ethernet.

    Supports EGK, EGU, EZU series. Model and electronics platform (BKE2/BKE3)
    are auto-detected on connect.

    BKE3 (firmware >= 6, primary target): each streaming command is a single
    sendrecv request whose response already contains the gripper status.
    ``move_interpolate`` uses the firmware trajectory interpolation (bit 15).
    BKE2 (firmware <= 5): standard command set only; each streaming cycle is
    POST (command) + GET (state); ``move_interpolate`` falls back to
    MOVE_ABSOLUTE + repeat toggle.

    Standard commands (both platforms, see firmware manual chapter 3):
    acknowledge, move_absolute, move_relative, grip, grip at position, release,
    stop, fast_stop, jog, release_for_manual_movement, brake_test,
    prepare_for_shutdown, soft_reset.

    Usage:
        driver = SchunkGripperDriver(host="192.168.1.20")
        driver.connect()       # connects, auto-detects model + electronics, reads limits
        driver.acknowledge()   # clears errors, activates
        driver.move_absolute(position_um=25000, velocity_um_s=50000)
        result = driver.grip(force_percent=80)
        driver.release()
        state = driver.state
        driver.disconnect()
    """

    def __init__(
        self,
        host: str,
        port: int = 80,
        command_timeout_s: float = 5.0,
        http_timeout_s: float = 2.0,
        electronics: str = "auto",
        keepalive_s: float | None = 1.0,
    ):
        """
        Args:
            electronics: "auto" (default) detects BKE2/BKE3 from the responding ADI
                endpoint and firmware version. "BKE2" or "BKE3" forces a platform.
            keepalive_s: Read the status if no request was answered for this long (background
                thread). The firmware watchdog raises ERR_COMM_LOST (0xEF) after ~3 s without
                communication (measured on BKE2 / FW 5.3.2, also at standstill). Active streaming
                loops are never interrupted — the thread only acts while the caller is idle.
                None disables it.
        """
        if keepalive_s is not None and keepalive_s <= 0:
            raise ValueError("keepalive_s must be > 0 or None")
        self._keepalive_s = keepalive_s
        self._keepalive_thread: threading.Thread | None = None
        self._keepalive_stop = threading.Event()
        self._last_response_t = 0.0
        normalized = electronics if electronics == "auto" else electronics.upper()
        if normalized not in _ELECTRONICS_CHOICES:
            raise ValueError(f"electronics must be one of {_ELECTRONICS_CHOICES}, got {electronics!r}")
        self._electronics_option = normalized
        self._electronics = ""  # resolved on connect
        self._output_written = False  # BKE3: status reads use sendrecv once a control word was written

        self._host = host
        self._port = port
        self._command_timeout_s = command_timeout_s
        self._http_timeout_s = http_timeout_s
        self._base_url = f"http://{host}:{port}"

        # HTTP client
        self._client: httpx.Client | None = None

        # PLC buffers
        self._lock = threading.Lock()
        self._plc_input = bytearray(_BUFFER_SIZE)
        self._plc_output = bytearray(_BUFFER_SIZE)
        self._last_input_t = 0.0  # time.monotonic() of last successful PLC input update
        self.adi_error_count = 0  # transient ADI error responses (see AdiResponseError)
        self.last_adi_error_code: int | None = None
        self._consecutive_adi_errors = 0

        # TCP connection diagnostics (updated by a response hook, no extra requests)
        self.tcp_local_port: int | None = None
        self.tcp_connections = 0  # number of distinct TCP connections used so far
        self.requests_on_connection = 0  # requests answered on the current TCP connection
        self.requests_on_previous_connection = 0

        # State
        self._connected = False

        # Module info (auto-detected)
        self.module_info = ModuleInfo()
        self.limits = GripperLimits()

        # PLC buffer byte order (set during _detect_module based on fieldbus)
        self._byte_order = "<"  # default LE; PN uses BE
        # Byte order of float module parameters (PN: BE, others: LE; verified on connect)
        self._param_byte_order = ">"
        self._grip_prehold_time_s = 0.0
        # BKE3 / FW >= 6: interpolation mode parameter 0x2240 (None = not available, e.g. BKE2)
        self.interpolation_mode: int | None = None
        self.interpolation_time_factor: float | None = None

        # Repeat-toggle state for streaming mode (bit 6)
        self._repeat_toggle_state = False

        # BKE3 move_interpolate stream (initialized lazily on first move_interpolate)
        self._interpolate_active = False
        # The firmware stays in the interpolation state until STOP (or another motion command) — a zero
        # frame or acknowledge does not end it, and a new stream start is then rejected (0x15)
        self._interpolation_engaged = False
        self._interpolate_force: int | None = None
        self._interpolate_warned = False
        # None = unknown, False = not available (BKE2 or firmware rejects bit 15) -> move_absolute streaming
        self._interpolate_supported: bool | None = None
        self._jogging = False

    @property
    def host(self) -> str:
        return self._host

    @property
    def port(self) -> int:
        return self._port

    @property
    def connected(self) -> bool:
        return self._connected

    @property
    def electronics(self) -> str:
        """Detected electronics platform: "BKE2", "BKE3" or "" before connect."""
        return self._electronics

    @property
    def status_in_command_response(self) -> bool:
        """True if streaming commands return the gripper status (BKE3) — no separate GET needed."""
        return self._electronics == ELECTRONICS_BKE3

    @property
    def interpolate_supported(self) -> bool | None:
        """Whether ``move_interpolate`` uses the firmware interpolation stream (bit 15).

        False on BKE2 (standard commands only) and on BKE3 firmware that rejects bit 15
        (``move_interpolate`` then streams via MOVE_ABSOLUTE). None on BKE3 until the
        first ``move_interpolate`` call.
        """
        if self._electronics == ELECTRONICS_BKE2:
            return False
        return self._interpolate_supported

    @property
    def supports_move_interpolate(self) -> bool:
        """True if the platform offers ``move_interpolate`` (BKE3 / firmware >= 6) and it was not rejected."""
        return self._electronics == ELECTRONICS_BKE3 and self._interpolate_supported is not False

    def probe_move_interpolate(self) -> bool:
        """Check that ``move_interpolate`` really runs the firmware interpolation stream (no fallback).

        BKE3 only: acknowledges if needed, starts the stream at the current position and ends it
        again with a zero frame (the jaws do not move). Returns ``interpolate_supported``.
        """
        if self._electronics != ELECTRONICS_BKE3 or self._interpolate_supported is False:
            return False
        state = self.read_state()
        if (state.error or not state.ready) and not self.acknowledge():
            return False
        self._start_interpolate_stream(force_percent=100)
        self.release_command()
        return self._interpolate_supported is True

    @property
    def gpe_available(self) -> bool:
        """True for "M" modules with grip force and position maintenance (GPE, control bit 31)."""
        parts = self.module_info.module_type.split("_")
        return len(parts) >= 3 and parts[2] == "M"

    @property
    def state_age_s(self) -> float:
        """Seconds since the PLC input buffer was last updated from the gripper."""
        return time.monotonic() - self._last_input_t

    @property
    def state(self) -> GripperState:
        """Thread-safe snapshot of current gripper state."""
        with self._lock:
            inp = self._plc_input[:]
        bo = self._byte_order
        status_word = struct.unpack_from(f"{bo}I", inp, 0)[0]
        position_um = struct.unpack_from(f"{bo}i", inp, 4)[0]
        error_word = struct.unpack_from(f"{bo}I", inp, 12)[0]
        return GripperState(
            position_um=position_um,
            error_code=error_word & 0xFF,
            warning_code=(error_word >> 16) & 0xFF,
            additional_code=(error_word >> 24) & 0xFF,
            status_word=status_word,
            connected=self._connected,
            ready=bool(_get_bit(inp, StatusBit.READY)),
            moving=not bool(_get_bit(inp, StatusBit.POSITION_REACHED)),
            error=bool(_get_bit(inp, StatusBit.ERROR)),
            workpiece_gripped=bool(_get_bit(inp, StatusBit.WORKPIECE_GRIPPED)),
            position_reached=bool(_get_bit(inp, StatusBit.POSITION_REACHED)),
            warning=bool(_get_bit(inp, StatusBit.WARNING)),
            command_not_feasible=bool(_get_bit(inp, StatusBit.COMMAND_NOT_FEASIBLE)),
            command_processed=bool(_get_bit(inp, StatusBit.COMMAND_PROCESSED)),
            no_workpiece=bool(_get_bit(inp, StatusBit.NO_WORKPIECE)),
            workpiece_lost=bool(_get_bit(inp, StatusBit.WORKPIECE_LOST)),
            wrong_workpiece=bool(_get_bit(inp, StatusBit.WRONG_WORKPIECE)),
            released_for_manual_movement=bool(_get_bit(inp, StatusBit.RELEASED_MANUAL)),
            gpe_active=bool(_get_bit(inp, StatusBit.GPE_RESULT)),
        )

    def connect(self) -> None:
        """
        Connect to gripper, auto-detect electronics + model, read limits.

        Workflow:
        1. Detect electronics platform (BKE2/BKE3) via ADI endpoint + firmware version
        2. Read PLC input
        3. Read module type (auto-detect EGK/EGU/EZU variant)
        4. Read physical limits (position, velocity, force)
        """
        if self._connected:
            return

        self._client = httpx.Client(
            base_url=self._base_url,
            timeout=httpx.Timeout(self._http_timeout_s, connect=3.0),
            limits=httpx.Limits(max_connections=1, max_keepalive_connections=1),
            event_hooks={"response": [self._track_connection]},
        )

        # Retry: HMS Anybus (BKE2) may return an HTML auth redirect on the first request
        max_attempts = 3
        last_error: Exception | None = None
        for attempt in range(1, max_attempts + 1):
            try:
                self._detect_electronics()
                last_error = None
                break
            except httpx.HTTPError as e:
                last_error = ConnectionError(f"Cannot reach gripper at {self._base_url}: {e}")
                last_error.__cause__ = e
            except ConnectionError as e:
                last_error = e
            if attempt < max_attempts:
                time.sleep(0.5)

        if last_error is not None:
            self._client.close()
            self._client = None
            raise last_error

        self._connected = True
        self._consecutive_fails = 0
        self._interpolate_supported = None
        self._output_written = False

        # Parse initial state + detect module + read limits
        try:
            self._read_input()
            self._detect_module()
            self._read_limits()
        except (ConnectionError, Exception) as e:
            self._connected = False
            self._client.close()
            self._client = None
            raise ConnectionError(f"Gripper at {self._base_url} reachable but initialization failed: {e}") from e

        if self._keepalive_s is not None:
            self._keepalive_stop.clear()
            self._keepalive_thread = threading.Thread(target=self._keepalive_loop, name="schunk-keepalive", daemon=True)
            self._keepalive_thread.start()

    def _keepalive_loop(self) -> None:
        """Read the status while the caller is idle so the firmware communication watchdog never fires."""
        assert self._keepalive_s is not None
        interval = self._keepalive_s
        while not self._keepalive_stop.wait(interval / 2):
            if not self._connected:
                return
            if time.monotonic() - self._last_response_t < interval:
                continue
            try:
                self._read_input()
            except Exception as e:  # the next caller request reports the problem
                logger.warning("Keepalive status read failed: %s", e)

    def disconnect(self) -> None:
        """Clean shutdown: fast-stop, close HTTP.

        Always closes the underlying HTTP client, even if ``_connected`` is
        already False (e.g. after a transient timeout flipped the flag). This
        prevents leaking the keep-alive TCP socket, which can otherwise linger
        on the HMS Anybus webserver and contribute to reconnect-storm hangs.
        """
        self._keepalive_stop.set()
        if self._keepalive_thread is not None and self._keepalive_thread is not threading.current_thread():
            self._keepalive_thread.join(timeout=2.0)
        self._keepalive_thread = None

        # Send fast stop only while still nominally connected (best effort).
        if self._connected:
            try:
                self._fast_stop()
            except Exception:
                pass

        # Always tear down the HTTP client / TCP socket.
        self._connected = False
        self._interpolate_active = False
        if self._client:
            try:
                self._client.close()
            except Exception:
                pass
            self._client = None

    def acknowledge(self) -> bool:
        """
        Acknowledge errors and bring gripper to ready state.

        This is REQUIRED after connect before any motion commands.
        Returns True if gripper becomes ready.
        """
        expected_toggle = self._send_command({ControlBit.ACKNOWLEDGE: True})
        return self._wait_for_status(
            {StatusBit.READY: 1, StatusBit.COMMAND_TOGGLE: expected_toggle},
            timeout_s=self._command_timeout_s,
        )

    def move_absolute(
        self,
        position_um: int,
        velocity_um_s: int | None = None,
        blocking: bool = True,
        use_gpe: bool = False,
    ) -> bool:
        """
        Move to absolute position (control bit 13). Available on BKE2 and BKE3.

        Args:
            position_um: Target position in micrometers (clamped to [min_pos, max_pos]).
            velocity_um_s: Target velocity in µm/s. Uses max if None or 0.
            blocking: If True (default), waits for the command acknowledge (toggle).
                      Use move_absolute_blocking() to wait until the position is reached.
                      If False, streaming mode — single request via repeat-command-toggle
                      (bit 6). BKE3: one sendrecv (state included). BKE2: one POST.
                      Use blocking=False for high-frequency streaming (teleop).
            use_gpe: Activate grip force and position maintenance (GPE modules only).

        Returns:
            True if the command was accepted (blocking=True) or sent (blocking=False).
        """
        position_um = self._clamp_position(position_um)
        velocity_um_s = self._clamp_velocity(velocity_um_s)
        bits = {ControlBit.MOVE_ABSOLUTE: True, **self._gpe_bits(use_gpe)}

        if not blocking:
            self._send_output_streaming(bits, position_um=position_um, velocity_um_s=velocity_um_s)
            return True

        return self._issue(bits, position_um=position_um, velocity_um_s=velocity_um_s)

    def move_absolute_blocking(
        self,
        position_um: int,
        velocity_um_s: int | None = None,
        timeout_s: float | None = None,
        use_gpe: bool = False,
    ) -> bool:
        """Move to position and wait until reached. False on rejection, error or timeout."""
        position_um = self._clamp_position(position_um)
        if not self.move_absolute(position_um, velocity_um_s, use_gpe=use_gpe):
            return False
        if timeout_s is None:
            timeout_s = self.estimate_move_duration_s(position_um, velocity_um_s) + _MOTION_TIMEOUT_MARGIN_S
        return self._wait_motion_done(timeout_s)

    def move_relative(
        self,
        distance_um: int,
        velocity_um_s: int | None = None,
        wait_until_reached: bool = False,
        timeout_s: float | None = None,
        use_gpe: bool = False,
    ) -> bool:
        """
        Move by a relative distance (control bit 14). Available on BKE2 and BKE3.

        Positive distance opens (away from the zero point), negative closes.
        The distance is limited so that the target stays within [min_pos, max_pos].

        Returns:
            True if the command was accepted (and, with wait_until_reached, the position reached).
        """
        current_um = self.get_position_um()
        distance_um = self._clamp_position(current_um + distance_um) - current_um
        velocity_um_s = self._clamp_velocity(velocity_um_s)
        bits = {ControlBit.MOVE_RELATIVE: True, **self._gpe_bits(use_gpe)}
        if not self._issue(bits, position_um=distance_um, velocity_um_s=velocity_um_s):
            return False
        if not wait_until_reached:
            return True
        if timeout_s is None:
            timeout_s = abs(distance_um) / max(velocity_um_s, 1) + _MOTION_TIMEOUT_MARGIN_S
        return self._wait_motion_done(timeout_s)

    def move_interpolate(
        self,
        position_um: int,
        force_percent: int | None = None,
    ) -> bool:
        """
        Stream a target position — BKE3 / firmware >= 6: firmware trajectory interpolation (bit 15).

        BKE3: sets bit 15 (MOVE_INTERPOLATE) and lets the gripper firmware plan the
        trajectory between successive targets — no velocity parameter needed.
        The stream is initialized transparently on the first call (and after any
        other command). Each call is a single sendrecv request whose response
        updates the gripper state — no separate GET needed. If the firmware
        rejects bit 15 (status bit 3 "not feasible"), the target is streamed via
        MOVE_ABSOLUTE + repeat toggle at max velocity instead.

        BKE2 / firmware <= 5: move_interpolate is not part of the command set. The
        target is streamed via the standard MOVE_ABSOLUTE + repeat toggle at max
        velocity (one POST; read the state with read_state()). Check
        ``supports_move_interpolate`` to know which path is used.

        Args:
            position_um: Target position in micrometers.
            force_percent: Force limit (percent). Uses 100 if None.

        Returns:
            True if the target was sent. False only on BKE3 if the gripper
            rejected the stream start (e.g. error state — acknowledge() first).
        """
        position_um = self._clamp_position(position_um)
        if force_percent is None:
            force_percent = 100
        force_percent = max(1, min(force_percent, self.limits.max_grip_force_percent))

        if self._electronics == ELECTRONICS_BKE3 and self._interpolate_supported is not False:
            if not self._interpolate_active or force_percent != self._interpolate_force:
                if not self._start_interpolate_stream(force_percent) and self._interpolate_supported is not False:
                    return False
            if self._interpolate_active:
                self._send_interpolate_frame_bke3(position_um)
                return True
        elif self._electronics == ELECTRONICS_BKE2 and not self._interpolate_warned:
            logger.warning(
                "move_interpolate requires BKE3 electronics (firmware >= 6) — "
                "BKE2 streams the targets via move_absolute instead"
            )
            self._interpolate_warned = True

        self._send_output_streaming(
            {ControlBit.MOVE_ABSOLUTE: True},
            position_um=position_um,
            velocity_um_s=self.limits.max_velocity_um_s,
        )
        return True

    # Backward-compatible alias
    move_position_streaming = move_interpolate

    def grip(
        self,
        force_percent: int = 80,
        direction_outward: bool = False,
        velocity_um_s: int | None = None,
        position_um: int | None = None,
        use_gpe: bool = False,
        wait: bool = True,
        timeout_s: float | None = None,
    ) -> GripResult:
        """
        Grip a workpiece (control bit 12) or grip at an expected position (bit 16).

        Available on BKE2 and BKE3 (firmware manual 3.3.1 / 3.3.2).

        Args:
            force_percent: Gripping force in % of max_grp_force. 50-100 % (BasicGrip/SoftGrip);
                EGU/EZU GPE modules accept up to 200 % (StrongGrip, EGU 70: 150 %).
            direction_outward: False = inside-out closing grip (default, towards 0),
                True = outward grip (opening, e.g. for gripping a ring from inside).
            velocity_um_s: None/0 = BasicGrip (firmware derives velocity from force).
                EGK only: > 0 selects SoftGrip, clamped to [min_vel, force% * max_grp_vel].
            position_um: Expected workpiece position → "grip at expected position"
                (pre-positioning + workpiece position window → WRONG_WORKPIECE detection).
            use_gpe: Activate grip force and position maintenance (GPE modules only).
            wait: True (default) blocks until the grip result. False returns PENDING
                right after the command acknowledge (or NOT_FEASIBLE / TIMEOUT).
            timeout_s: Result timeout. Default: estimated travel time + prehold time + 2 s.
        """
        force_percent = max(
            self.limits.min_grip_force_percent, min(int(force_percent), self.limits.max_grip_force_percent)
        )
        velocity = self._grip_velocity(force_percent, velocity_um_s)

        bits: dict[ControlBit, bool] = {
            ControlBit.GRIP_AT_POSITION if position_um is not None else ControlBit.GRIP: True,
            **self._gpe_bits(use_gpe),
        }
        if direction_outward:
            bits[ControlBit.GRIP_DIRECTION_OUTWARD] = True
        target = self._clamp_position(position_um) if position_um is not None else None

        expected_toggle = self._send_command(
            bits, position_um=target, velocity_um_s=velocity, force_percent=force_percent
        )
        if not self._wait_for_toggle(expected_toggle):
            return GripResult.TIMEOUT
        if self.state.command_not_feasible:
            self._log_not_feasible("grip")
            return GripResult.NOT_FEASIBLE
        if not wait:
            return GripResult.PENDING

        if timeout_s is None:
            timeout_s = (
                self.estimate_grip_duration_s(force_percent, velocity, target, direction_outward)
                + self._grip_prehold_time_s
                + _MOTION_TIMEOUT_MARGIN_S
            )
        return self.wait_grip_result(timeout_s)

    def wait_grip_result(self, timeout_s: float | None = None) -> GripResult:
        """Poll the status until the running grip command reports a result."""
        deadline = time.monotonic() + (timeout_s if timeout_s is not None else self._command_timeout_s)
        while time.monotonic() < deadline:
            self._read_input()
            state = self.state
            if state.error:
                return GripResult.ERROR
            if state.command_not_feasible:
                return GripResult.NOT_FEASIBLE
            if state.workpiece_gripped and state.command_processed:
                return GripResult.SUCCESS
            if state.no_workpiece:
                return GripResult.NO_WORKPIECE
            if state.wrong_workpiece:
                return GripResult.WRONG_WORKPIECE
            if state.workpiece_lost:
                return GripResult.WORKPIECE_LOST
        return GripResult.TIMEOUT

    def release(self, use_gpe: bool = False, wait: bool = True, timeout_s: float | None = None) -> bool:
        """Release a gripped workpiece (control bit 11). Available on BKE2 and BKE3.

        The jaws move back by ``wp_release_delta`` (limits.workpiece_release_delta_um).
        Only feasible while a workpiece is held — otherwise the firmware answers
        "not feasible" (additional code 0x0E) and False is returned. Use open() to
        move the jaws to an open position regardless of the grip state.
        """
        if not self._issue({ControlBit.RELEASE_WORKPIECE: True, **self._gpe_bits(use_gpe)}):
            self._log_not_feasible("release")
            return False
        if not wait:
            return True
        if timeout_s is None:
            timeout_s = (
                self.limits.workpiece_release_delta_um / max(self.limits.max_velocity_um_s, 1)
                + _MOTION_TIMEOUT_MARGIN_S
            )
        return self._wait_motion_done(timeout_s)

    def open(
        self,
        position_um: int | None = None,
        velocity_um_s: int | None = None,
        wait_until_reached: bool = False,
    ) -> bool:
        """Open the jaws: release a held workpiece first (if any), then move_absolute to ``position_um``.

        Convenience for "open gripper" actions (LeRobot command 2). ``position_um``
        defaults to max_pos (fully open).
        """
        self._read_input()
        if self.state.workpiece_gripped and not self.release(wait=True):
            return False
        target = self.limits.max_position_um if position_um is None else position_um
        if wait_until_reached:
            return self.move_absolute_blocking(target, velocity_um_s)
        return self.move_absolute(target, velocity_um_s)

    def stop(self, use_gpe: bool = False) -> bool:
        """Controlled stop (control bit 1): decelerate to standstill. Available on BKE2 and BKE3.

        Also ends a move_interpolate stream.
        """
        expected_toggle = self._send_command({ControlBit.STOP: True, **self._gpe_bits(use_gpe)})
        stopped = self._wait_for_status(
            {StatusBit.COMMAND_TOGGLE: expected_toggle, StatusBit.COMMAND_PROCESSED: 1},
            timeout_s=self._command_timeout_s,
        )
        if stopped:
            self._interpolation_engaged = False
        return stopped

    def fast_stop(self) -> bool:
        """Fast stop (control bit 0 low): immediate stop, gripper enters ERR_FAST_STOP (0xD9).

        acknowledge() is required afterwards. Returns True once the error state is reported.
        """
        self._check_connected()
        self._fast_stop()
        return self._wait_for_status({StatusBit.ERROR: 1}, timeout_s=self._command_timeout_s)

    def start_jogging(self, velocity_um_s: int, use_gpe: bool = False) -> bool:
        """Jog with constant velocity until stop_jogging() (bits 8/9). Available on BKE2 and BKE3.

        Positive velocity opens (jog +, away from 0), negative closes (jog -).
        """
        if velocity_um_s == 0:
            raise ValueError("velocity_um_s must not be 0 (sign selects the direction)")
        bit = ControlBit.JOG_POS if velocity_um_s > 0 else ControlBit.JOG_NEG
        speed = self._clamp_velocity(abs(velocity_um_s))
        started = self._issue({bit: True, **self._gpe_bits(use_gpe)}, velocity_um_s=speed)
        self._jogging = started
        return started

    def stop_jogging(self) -> bool:
        """End jogging: clear the jog bits (the firmware acknowledges with a toggle)."""
        self._check_connected()
        self._read_input()
        with self._lock:
            expected_toggle = _get_bit(self._plc_input, StatusBit.COMMAND_TOGGLE) ^ 1
            _set_bit(self._plc_output, ControlBit.JOG_NEG, False)
            _set_bit(self._plc_output, ControlBit.JOG_POS, False)
            self._write_output_locked()
        stopped = self._wait_for_toggle(expected_toggle)
        if stopped:
            self._jogging = False
        return stopped

    @property
    def jogging(self) -> bool:
        return self._jogging

    def release_for_manual_movement(self) -> bool:
        """Release the drive/brake so the jaws can be moved by hand (bit 5).

        Per firmware manual only feasible in the error state (e.g. after fast_stop()).
        """
        expected_toggle = self._send_command({ControlBit.RELEASE_MANUAL: True})
        return self._wait_for_status(
            {StatusBit.COMMAND_TOGGLE: expected_toggle, StatusBit.RELEASED_MANUAL: 1},
            timeout_s=self._command_timeout_s,
        )

    def brake_test(self, timeout_s: float = 6.0) -> bool:
        """Run the brake test (bit 30, GPE modules). True if successfully processed."""
        if not self._issue({ControlBit.BRAKE_TEST: True}):
            self._log_not_feasible("brake_test")
            return False
        return self._wait_for_status({StatusBit.COMMAND_PROCESSED: 1}, timeout_s=timeout_s)

    def prepare_for_shutdown(self) -> bool:
        """Persist data and prepare power-off (bit 3). True once "ready for shutdown" is reported."""
        expected_toggle = self._send_command({ControlBit.PREPARE_SHUTDOWN: True})
        return self._wait_for_status(
            {StatusBit.COMMAND_TOGGLE: expected_toggle, StatusBit.READY_FOR_SHUTDOWN: 1},
            timeout_s=self._command_timeout_s,
        )

    def release_command(self) -> None:
        """End a streaming mode without a fast stop.

        A move_interpolate stream is ended with STOP (the firmware stays in the interpolation
        state otherwise — same as the ROS driver). Other streams end with a zero frame
        (FAST_STOP released, no command bits); the gripper holds its current target and the
        next command is a clean rising edge.
        """
        self._check_connected()
        if self._interpolation_engaged:
            self._jogging = False
            self.stop()
            return
        self._interpolate_active = False
        self._jogging = False
        with self._lock:
            self._plc_output = bytearray(_BUFFER_SIZE)
            _set_bit(self._plc_output, ControlBit.FAST_STOP, True)
            self._write_output_locked(read_back=True)

    def soft_reset(self) -> None:
        """Trigger a firmware soft reset (bit 4). The gripper reboots (~8 s); reconnect afterwards."""
        self._check_connected()
        self._interpolate_active = False
        self._jogging = False
        with self._lock:
            self._plc_output = bytearray(_BUFFER_SIZE)
            _set_bit(self._plc_output, ControlBit.FAST_STOP, True)
            _set_bit(self._plc_output, ControlBit.SOFT_RESET, True)
            self._write_output_locked()

    def estimate_move_duration_s(self, position_um: int, velocity_um_s: int | None = None) -> float:
        """Travel time estimate for a move_absolute from the current position."""
        velocity = self._clamp_velocity(velocity_um_s)
        return abs(self._clamp_position(position_um) - self.get_position_um()) / max(velocity, 1)

    def estimate_grip_duration_s(
        self,
        force_percent: int,
        velocity_um_s: int = 0,
        position_um: int | None = None,
        direction_outward: bool = False,
    ) -> float:
        """Travel time estimate for a grip (gold standard: schunk_gripper_library Driver.estimate_duration)."""
        if position_um is not None:
            # Grip at position: pre-positioning at max velocity, then the grip movement
            distance = abs(position_um - self.get_position_um())
        elif direction_outward:
            distance = abs(self.limits.max_position_um - self.get_position_um())
        else:
            distance = abs(self.get_position_um() - self.limits.min_position_um)
        if velocity_um_s and velocity_um_s > 0:
            speed = velocity_um_s
        else:
            speed = min(1.0, force_percent / 100) * self.limits.max_grip_velocity_um_s
        return distance / max(speed, 1)

    def get_position_um(self) -> int:
        """Current position in micrometers."""
        with self._lock:
            return struct.unpack_from(f"{self._byte_order}i", self._plc_input, 4)[0]

    def get_position_mm(self) -> float:
        """Current position in millimeters."""
        return self.get_position_um() / 1000.0

    # --- Internal: command helpers ---

    def _issue(
        self,
        control_bits: dict[ControlBit, bool],
        position_um: int | None = None,
        velocity_um_s: int | None = None,
        force_percent: int | None = None,
    ) -> bool:
        """Send a command and wait for the acknowledge. False on timeout or "not feasible"."""
        expected_toggle = self._send_command(control_bits, position_um, velocity_um_s, force_percent)
        if not self._wait_for_toggle(expected_toggle):
            return False
        return not self.state.command_not_feasible

    def _wait_motion_done(self, timeout_s: float) -> bool:
        """Wait for "command successfully processed" + "position reached"; False on error/not feasible/timeout."""
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            self._read_input()
            state = self.state
            if state.error or state.command_not_feasible:
                return False
            if state.command_processed and state.position_reached:
                return True
        return False

    def _clamp_velocity(self, velocity_um_s: int | None) -> int:
        """None/0 → device max; otherwise clamped to [min_vel, max_vel]."""
        if not velocity_um_s:
            return self.limits.max_velocity_um_s
        lower = max(1, self.limits.min_velocity_um_s)
        return max(lower, min(int(velocity_um_s), self.limits.max_velocity_um_s))

    def _grip_velocity(self, force_percent: int, velocity_um_s: int | None) -> int:
        """BasicGrip → 0. SoftGrip (EGK only) → [min_vel, force% * max_grp_vel] per firmware manual 1.2.3."""
        if not velocity_um_s or velocity_um_s <= 0:
            return 0
        if self.module_info.variant not in ("EGK", "unknown"):
            logger.info("SoftGrip velocity is EGK only — %s grips with BasicGrip", self.module_info.variant)
            return 0
        upper = int(min(1.0, force_percent / 100) * self.limits.max_grip_velocity_um_s)
        lower = self.limits.min_velocity_um_s
        return max(lower, min(int(velocity_um_s), upper)) if upper >= lower else upper

    def _gpe_bits(self, use_gpe: bool) -> dict[ControlBit, bool]:
        """Control bit 31 only for GPE ("M") modules — setting it on "N" modules is rejected."""
        return {ControlBit.USE_GPE: True} if use_gpe and self.gpe_available else {}

    def _log_not_feasible(self, command: str) -> None:
        state = self.state
        logger.warning(
            "%s not feasible (warning=0x%02X, additional code=0x%02X)",
            command,
            state.warning_code,
            state.additional_code,
        )

    # --- Internal: Module detection ---

    def _track_connection(self, response: httpx.Response) -> None:
        """Count requests per TCP connection (detects server-side keep-alive closes)."""
        stream = response.extensions.get("network_stream")
        addr = stream.get_extra_info("client_addr") if stream is not None else None
        port = addr[1] if addr else None
        if port != self.tcp_local_port:
            self.tcp_connections += 1
            self.requests_on_previous_connection = self.requests_on_connection
            self.requests_on_connection = 0
            self.tcp_local_port = port
        self.requests_on_connection += 1
        self._last_response_t = time.monotonic()

    def _detect_electronics(self) -> None:
        """Detect the electronics platform (BKE2/BKE3) and read the firmware version.

        Probes the ADI data path of each candidate platform with the firmware
        version parameter (0x1118). The endpoint that answers with JSON defines
        the platform. The firmware major version (<6 BKE2, >=6 BKE3) is the
        cross-check; if both disagree (e.g. a BKE2 test unit flashed with
        FW 6.x), the responding endpoint wins.

        Raises:
            ConnectionError: If no candidate endpoint answers with JSON.
            httpx.HTTPError: On transport errors (host unreachable).
        """
        assert self._client is not None
        if self._electronics_option == "auto":
            candidates = [ELECTRONICS_BKE2, ELECTRONICS_BKE3]
        else:
            candidates = [self._electronics_option]

        failures: list[str] = []
        for style in candidates:
            data_path, _ = _ADI_PATHS[style]
            resp = self._client.get(data_path, params={"inst": self._inst(_ADDR_FW_VERSION, style), "count": "1"})
            content_type = resp.headers.get("content-type", "")
            # The wrong path answers with a redirect or an HTML page instead of failing
            if not resp.is_success or "json" not in content_type:
                failures.append(f"{data_path}: HTTP {resp.status_code} {content_type!r}")
                continue
            try:
                version = bytes.fromhex(resp.json()[0]).rstrip(b"\x00").decode("ascii", errors="ignore")
            except (ValueError, IndexError, TypeError) as e:
                failures.append(f"{data_path}: unexpected body {resp.content[:80]!r} ({e})")
                continue

            self._electronics = style
            self.module_info.electronics = style
            self.module_info.firmware_version = version
            try:
                by_version = electronics_from_firmware(version)
            except ValueError:
                by_version = style
            if by_version != style:
                logger.info(
                    "Firmware %s suggests %s but gripper answers on the %s endpoint — using %s",
                    version,
                    by_version,
                    style,
                    style,
                )
            logger.info("Detected %s electronics (FW %s) at %s", style, version, self._base_url)
            return

        raise ConnectionError(
            f"Gripper at {self._base_url} did not answer on any ADI endpoint ({'; '.join(failures)}). "
            "Gripper web server may require authentication."
        )

    def _inst(self, addr: str, electronics: str | None = None) -> str:
        """BKE2 expects the ADI instance as hex string ("0x0040"), BKE3 as decimal ("64")."""
        if (electronics or self._electronics) == ELECTRONICS_BKE3:
            return str(int(addr, 16))
        return addr

    @property
    def _data_path(self) -> str:
        return _ADI_PATHS.get(self._electronics, _ADI_PATHS[ELECTRONICS_BKE2])[0]

    @property
    def _update_path(self) -> str:
        return _ADI_PATHS.get(self._electronics, _ADI_PATHS[ELECTRONICS_BKE2])[1]

    def _detect_module(self) -> None:
        """Auto-detect gripper model from device registers."""
        # Read fieldbus type (enum; 1 byte on current firmware, byte order checked for wider values)
        fb_raw = self._read_raw_param(_ADDR_FIELDBUS_TYPE)
        if fb_raw:
            fb_id = _decode_enum(fb_raw, _FIELDBUS_TYPES)
            self.module_info.fieldbus_type = _FIELDBUS_TYPES.get(str(fb_id), "unknown")

        # Set PLC buffer byte order based on fieldbus protocol
        # PROFINET uses big-endian (network byte order) for process data
        # EtherNet/IP, EtherCAT use little-endian
        if self.module_info.fieldbus_type == "PN":
            self._byte_order = ">"
        else:
            self._byte_order = "<"
        self._param_byte_order = self._byte_order

        # Read module type
        mt_raw = self._read_raw_param(_ADDR_MODULE_TYPE)
        if mt_raw:
            mt_id = _decode_enum(mt_raw, _MODULE_TYPES)
            self.module_info.module_type_id = mt_id
            self.module_info.module_type = _MODULE_TYPES.get(str(mt_id), "unknown")
            # Extract variant (first part before underscore)
            parts = self.module_info.module_type.split("_")
            if parts:
                self.module_info.variant = parts[0]  # "EGK", "EGU", "EZU"

        # Read serial number (string param at 0x1000, 16 chars)
        sn_raw = self._read_raw_param(_ADDR_SERIAL_NO)
        if sn_raw:
            self.module_info.serial_number = sn_raw.rstrip(b"\x00").decode("ascii", errors="ignore")

        # Read firmware version (string param at 0x1118, 22 chars)
        fw_raw = self._read_raw_param(_ADDR_FW_VERSION)
        if fw_raw:
            self.module_info.firmware_version = fw_raw.rstrip(b"\x00").decode("ascii", errors="ignore")

    def _read_limits(self) -> None:
        """Read physical limits from gripper."""
        # Float parameters follow the fieldbus byte order (PN: BE, EI/EC/MB: LE). max_pos is
        # always a plausible stroke (0 < x < 1 m), so it verifies the order before the rest is read.
        max_pos_raw = self._read_raw_param(_ADDR_MAX_POS)
        if max_pos_raw and len(max_pos_raw) >= 4:
            for order in (self._param_byte_order, "<" if self._param_byte_order == ">" else ">"):
                value = struct.unpack_from(f"{order}f", max_pos_raw, 0)[0]
                if 0.0 < value < 1000.0:
                    self._param_byte_order = order
                    break

        min_pos = self._read_float_param(_ADDR_MIN_POS)
        max_pos = self._read_float_param(_ADDR_MAX_POS)
        min_vel = self._read_float_param(_ADDR_MIN_VEL)
        max_vel = self._read_float_param(_ADDR_MAX_VEL)
        max_grp_vel = self._read_float_param(_ADDR_MAX_GRP_VEL)
        max_grp_force = self._read_float_param(_ADDR_MAX_GRP_FORCE)
        release_delta = self._read_float_param(_ADDR_WP_RELEASE_DELTA)
        max_stroke = self._read_float_param(_ADDR_MAX_PHYS_STROKE)

        if min_pos is not None:
            self.limits.min_position_um = int(min_pos * 1000)
        if max_pos is not None:
            self.limits.max_position_um = int(max_pos * 1000)
        if min_vel is not None:
            self.limits.min_velocity_um_s = int(min_vel * 1000)
        if max_vel is not None:
            self.limits.max_velocity_um_s = int(max_vel * 1000)
        if max_grp_vel is not None:
            self.limits.max_grip_velocity_um_s = int(max_grp_vel * 1000)
        if max_grp_force is not None:
            self.limits.max_grip_force_n = float(max_grp_force)
        if release_delta is not None:
            self.limits.workpiece_release_delta_um = int(release_delta * 1000)
        if max_stroke is not None:
            self.limits.max_physical_stroke_um = int(max_stroke * 1000)
        self.limits.max_grip_force_percent = _max_grip_force_percent(self.module_info.module_type)

        self.interpolation_mode = None
        self.interpolation_time_factor = None
        if self._electronics == ELECTRONICS_BKE3:
            mode_raw = self._read_raw_param(_ADDR_INTERPOLATION_MODE)
            if mode_raw:
                self.interpolation_mode = int.from_bytes(mode_raw, byteorder="big")
                self.interpolation_time_factor = self._read_float_param(_ADDR_INTERPOLATION_TIME_FACTOR)
                if self.interpolation_mode == 0:
                    # Disabled: skip the stream start (it would only be rejected) and stream via MOVE_ABSOLUTE
                    self._interpolate_supported = False
                    logger.warning(
                        "move_interpolate is disabled on this gripper (interpolation mode 0x2240 = 0) — "
                        "set it with the SCHUNK Control Center. Streaming via move_absolute."
                    )

        prehold_raw = self._read_raw_param(_ADDR_GRP_PREHOLD_TIME)
        if prehold_raw and len(prehold_raw) >= 2:
            self._grip_prehold_time_s = struct.unpack_from(f"{self._param_byte_order}H", prehold_raw, 0)[0] / 1000.0

    # --- Internal: PLC communication ---

    def _clamp_position(self, pos_um: int) -> int:
        mn = self.limits.min_position_um
        mx = self.limits.max_position_um
        if pos_um < mn:
            return mn
        if pos_um > mx:
            return mx
        return pos_um

    def _send_command(
        self,
        control_bits: dict[ControlBit, bool],
        position_um: int | None = None,
        velocity_um_s: int | None = None,
        force_percent: int | None = None,
    ) -> int:
        """
        Send command via PLC output buffer. Returns expected toggle value.

        Protocol:
        1. Clear output (keep FAST_STOP released)
        2. Send zero frame
        3. Read current status, note command toggle
        4. Set control bits + parameters
        5. Send command
        6. Return expected toggle (current ^ 1)
        """
        self._check_connected()
        # The firmware rejects other commands (e.g. grip: 0x15) while it is in the interpolation state:
        # end an engaged move_interpolate stream with STOP first, as the ROS driver does
        if self._interpolation_engaged and not control_bits.keys() & _COMMANDS_ALLOWED_DURING_INTERPOLATION:
            self._interpolation_engaged = False
            self.stop()
        # Any regular command replaces an active move_interpolate stream or jog
        self._interpolate_active = False
        self._jogging = False

        with self._lock:
            self._plc_output = bytearray(_BUFFER_SIZE)
            _set_bit(self._plc_output, ControlBit.FAST_STOP, True)
            self._write_output_locked()

        # Read current toggle
        self._read_input()
        with self._lock:
            cmd_toggle_before = _get_bit(self._plc_input, StatusBit.COMMAND_TOGGLE)

        with self._lock:
            _set_bit(self._plc_output, ControlBit.FAST_STOP, True)
            for bit, value in control_bits.items():
                _set_bit(self._plc_output, bit, value)

            bo = self._byte_order
            if position_um is not None:
                struct.pack_into(f"{bo}i", self._plc_output, 4, position_um)
            if velocity_um_s is not None:
                struct.pack_into(f"{bo}i", self._plc_output, 8, velocity_um_s)
            if force_percent is not None:
                struct.pack_into(f"{bo}i", self._plc_output, 12, force_percent)

            self._write_output_locked()

        return cmd_toggle_before ^ 1

    def _send_output_direct(
        self,
        control_bits: dict[ControlBit, bool],
        position_um: int | None = None,
        velocity_um_s: int | None = None,
        force_percent: int | None = None,
    ) -> None:
        """
        Fire-and-forget: send zero-frame then command in two POSTs.

        The gripper requires a rising edge (0→1) on command bits to accept
        a new command. We first clear command bits, then set them. ~22ms total.
        Superseded by _send_output_streaming (single request via repeat toggle).
        """
        self._check_connected()
        with self._lock:
            # 1) Zero-frame: clear command bits (only FAST_STOP released)
            self._plc_output = bytearray(_BUFFER_SIZE)
            _set_bit(self._plc_output, ControlBit.FAST_STOP, True)
            self._write_output_locked()

            # 2) Command frame: set command bits + parameters
            for bit, value in control_bits.items():
                _set_bit(self._plc_output, bit, value)

            bo = self._byte_order
            if position_um is not None:
                struct.pack_into(f"{bo}i", self._plc_output, 4, position_um)
            if velocity_um_s is not None:
                struct.pack_into(f"{bo}i", self._plc_output, 8, velocity_um_s)
            if force_percent is not None:
                struct.pack_into(f"{bo}i", self._plc_output, 12, force_percent)

            self._write_output_locked()

    def _send_output_streaming(
        self,
        control_bits: dict[ControlBit, bool],
        position_um: int | None = None,
        velocity_um_s: int | None = None,
        force_percent: int | None = None,
    ) -> None:
        """
        Streaming mode: single POST using repeat-command-toggle (bit 6).

        Per EGK protocol (FW 5.3.x), toggling bit 6 re-triggers the currently
        active command without requiring a rising edge on the command bit itself.
        One request instead of zero frame + command frame.

        BKE2: POST; read the state with read_state().
        BKE3: sent via sendrecv — the response updates the state, no GET needed.
        """
        self._check_connected()
        self._interpolate_active = False
        with self._lock:
            self._plc_output = bytearray(_BUFFER_SIZE)
            _set_bit(self._plc_output, ControlBit.FAST_STOP, True)

            for bit, value in control_bits.items():
                _set_bit(self._plc_output, bit, value)

            # Toggle bit 6 each cycle to re-trigger the command
            self._repeat_toggle_state = not self._repeat_toggle_state
            _set_bit(self._plc_output, ControlBit.REPEAT_COMMAND_TOGGLE, self._repeat_toggle_state)

            bo = self._byte_order
            if position_um is not None:
                struct.pack_into(f"{bo}i", self._plc_output, 4, position_um)
            if velocity_um_s is not None:
                struct.pack_into(f"{bo}i", self._plc_output, 8, velocity_um_s)
            if force_percent is not None:
                struct.pack_into(f"{bo}i", self._plc_output, 12, force_percent)

            self._write_output_locked(read_back=True)

    def _start_interpolate_stream(self, force_percent: int) -> bool:
        """BKE3: initialize the move_interpolate stream (as ``enable_stream()`` in the ROS driver).

        Sends MOVE_INTERPOLATE as a regular command (zero frame + rising edge)
        with the current position, max velocity and the force limit, then waits
        for the command toggle. Subsequent targets are sent as stream frames.

        "Not feasible" with additional code 0x15 means a previous interpolation stream is still
        active in the firmware: it is ended with STOP and the start is repeated once. Only 0x21
        (interpolation mode disabled) marks move_interpolate as unsupported.
        """
        for attempt in range(2):
            self._read_input()
            current_um = self.get_position_um()
            expected_toggle = self._send_command(
                {ControlBit.MOVE_INTERPOLATE: True},
                position_um=self._clamp_position(current_um),
                velocity_um_s=self.limits.max_velocity_um_s,
                force_percent=force_percent,
            )
            if not self._wait_for_toggle(expected_toggle):
                self._warn_interpolate_start("no command acknowledge")
                return False
            state = self.state
            if state.error:
                self._warn_interpolate_start(f"gripper in error state (error=0x{state.error_code:02X})")
                return False
            if not state.command_not_feasible:
                break
            code = state.additional_code
            if code == _ADD_NOT_ALLOWED_DURING_MOVE and attempt == 0:
                logger.info("Previous interpolation stream still active (0x15) — stopping it before the new start")
                self.stop()
                continue
            if code == _ADD_INTERPOLATION_DISABLED:
                self._interpolate_supported = False
                logger.warning(
                    "Firmware %s rejected move_interpolate (additional code 0x21, interpolation mode 0x2240 = %s) — "
                    "streaming via MOVE_ABSOLUTE + repeat toggle instead",
                    self.module_info.firmware_version,
                    self.interpolation_mode,
                )
            else:
                self._warn_interpolate_start(f"not feasible, additional code 0x{code:02X}")
            # Zero frame so the next command is a rising edge
            self.release_command()
            return False

        # The init frame was sent with bit 6 cleared, so the first target must set it
        self._repeat_toggle_state = False
        self._interpolate_force = force_percent
        self._interpolate_active = True
        self._interpolation_engaged = True
        self._interpolate_supported = True
        self._interpolate_warned = False
        return True

    def _warn_interpolate_start(self, reason: str) -> None:
        if not self._interpolate_warned:
            logger.warning("move_interpolate stream could not be started: %s — acknowledge() required?", reason)
            self._interpolate_warned = True

    def _send_interpolate_frame_bke3(self, position_um: int) -> None:
        """BKE3: send one move_interpolate target and read the state from the response.

        Frame: FAST_STOP released, bit 15, bit 6 toggled, target position.
        Velocity and force were set by the stream init frame.
        """
        self._check_connected()
        with self._lock:
            self._plc_output = bytearray(_BUFFER_SIZE)
            _set_bit(self._plc_output, ControlBit.FAST_STOP, True)
            _set_bit(self._plc_output, ControlBit.MOVE_INTERPOLATE, True)
            self._repeat_toggle_state = not self._repeat_toggle_state
            _set_bit(self._plc_output, ControlBit.REPEAT_COMMAND_TOGGLE, self._repeat_toggle_state)
            struct.pack_into(f"{self._byte_order}i", self._plc_output, 4, position_um)
            self._write_output_locked(read_back=True)
        if _get_bit(self._plc_input, StatusBit.ERROR):
            # The stream has to be re-initialized once the error is acknowledged
            self._interpolate_active = False

    def _fast_stop(self) -> None:
        """Trigger fast stop (bit 0 = 0 means active stop)."""
        self._interpolate_active = False
        with self._lock:
            self._plc_output = bytearray(_BUFFER_SIZE)
            self._write_output_locked()

    def _write_output_locked(self, read_back: bool = False) -> None:
        """Write PLC output. Must hold lock.

        Args:
            read_back: On BKE3, use sendrecv so the response updates the PLC
                input buffer in the same request. Ignored on BKE2.
        """
        if not self._client:
            return
        hex_data = self._plc_output.hex().upper()
        try:
            if read_back and self._electronics == ELECTRONICS_BKE3:
                resp = self._client.get(_BKE3_SENDRECV_PATH, params={"value": hex_data})
                resp.raise_for_status()
                try:
                    raw = self._decode_input_response(resp)
                except AdiResponseError as e:
                    # Keep the last state (state_age_s grows); the next frame carries a newer target
                    self._on_adi_error(e, "sendrecv")
                    return
                self._consecutive_adi_errors = 0
                if raw is not None:
                    self._store_input_locked(raw)
                self._output_written = True
                return
            payload = {"inst": self._inst(_PLC_OUTPUT_ADDR), "value": hex_data}
            if self._electronics == ELECTRONICS_BKE3:
                resp = self._client.post(self._update_path, params=payload)
            else:
                resp = self._client.post(self._update_path, data=payload)
            resp.raise_for_status()
            self._output_written = True
        except httpx.HTTPError:
            self._connected = False
            raise ConnectionError("Lost connection to gripper during write")

    def _read_input(self) -> None:
        """Read PLC input buffer.

        BKE3: once a control word was written, the status is read with sendrecv and the unchanged
        control word, like a PLC cycle. Plain reads do not reset the firmware communication watchdog
        on BKE3 (ERR_COMM_LOST 0xEF after ~4 s). An unchanged control word starts no new command.
        """
        if not self._client:
            return
        if self._electronics == ELECTRONICS_BKE3 and self._output_written:
            with self._lock:
                self._write_output_locked(read_back=True)
            return
        try:
            resp = self._client.get(self._data_path, params={"inst": self._inst(_PLC_INPUT_ADDR), "count": "1"})
            resp.raise_for_status()
            # Skip non-JSON responses (HMS Anybus auth redirect)
            content_type = resp.headers.get("content-type", "")
            if "json" not in content_type:
                logger.warning("Gripper returned non-JSON response (%s), skipping", content_type)
                return
            self._parse_input_response(resp)
            self._consecutive_adi_errors = 0
        except AdiResponseError as e:
            self._on_adi_error(e, "PLC input read")
        except httpx.HTTPError:
            self._connected = False
            raise ConnectionError("Lost connection to gripper during read")
        except ConnectionError:
            self._connected = False
            raise

    def _on_adi_error(self, error: AdiResponseError, operation: str) -> None:
        """Tolerate single ADI error responses, escalate if the gripper keeps rejecting."""
        self.adi_error_count += 1
        self._consecutive_adi_errors += 1
        self.last_adi_error_code = error.code
        logger.warning("%s rejected (#%d): %s", operation, self.adi_error_count, error)
        if self._consecutive_adi_errors >= _MAX_CONSECUTIVE_ADI_ERRORS:
            raise AdiResponseError(
                f"Gripper rejected {self._consecutive_adi_errors} requests in a row "
                f"(last: error {error.code}) — no valid status for {self.state_age_s:.2f} s",
                code=error.code,
            ) from error

    def read_state(self, max_age_s: float | None = None) -> GripperState:
        """Synchronous state read: GET + parse + return state snapshot.

        Performs a blocking HTTP GET to read the current PLC input buffer.

        Args:
            max_age_s: If given and the cached state is younger (e.g. updated by
                a BKE3 sendrecv command response), return it without a GET.

        """
        if max_age_s is not None and self.state_age_s <= max_age_s:
            return self.state
        self._read_input()
        return self.state

    def _decode_input_response(self, resp: httpx.Response) -> bytes | None:
        """Decode a JSON hex response (["<hex>"]) into raw PLC input bytes."""
        body = resp.content
        if not body or not body.strip():
            raise ConnectionError(
                f"Gripper returned empty response (HTTP {resp.status_code}). "
                "Device may be initializing or firmware may not support ADI."
            )
        try:
            data = resp.json()
        except ValueError as e:
            raise ConnectionError(
                f"Gripper returned invalid JSON (HTTP {resp.status_code}, body={body[:120]!r}): {e}"
            ) from e
        if isinstance(data, dict):
            code = data.get("error")
            raise AdiResponseError(
                f"Gripper ADI error response (HTTP {resp.status_code}): {data!r}",
                code=code if isinstance(code, int) else None,
            )
        if not data:
            return None
        try:
            return bytes.fromhex(data[0])
        except (ValueError, IndexError, TypeError) as e:
            raise ConnectionError(f"Gripper returned unexpected data format: {data!r}") from e

    def _store_input_locked(self, raw: bytes) -> None:
        """Store raw PLC input bytes. Must hold lock."""
        self._plc_input[: len(raw)] = raw[:_BUFFER_SIZE]
        self._last_input_t = time.monotonic()

    def _parse_input_response(self, resp: httpx.Response) -> None:
        """Parse JSON hex response into PLC input buffer."""
        raw = self._decode_input_response(resp)
        if raw is None:
            return
        with self._lock:
            self._store_input_locked(raw)

    def _wait_for_toggle(self, expected: int, timeout_s: float | None = None) -> bool:
        """Wait for command toggle to flip (command accepted)."""
        return self._wait_for_status(
            {StatusBit.COMMAND_TOGGLE: expected},
            timeout_s=timeout_s or self._command_timeout_s,
        )

    def _wait_for_status(self, bits: dict[StatusBit | int, int], timeout_s: float = 5.0) -> bool:
        """Wait until all specified status bits match expected values (active polling via GET)."""
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            self._read_input()
            with self._lock:
                inp = self._plc_input[:]
            if all(_get_bit(inp, bit) == value for bit, value in bits.items()):
                return True
        return False

    def _read_raw_param(self, addr: str) -> bytes | None:
        """Read raw bytes from a parameter address."""
        if not self._client:
            return None
        try:
            resp = self._client.get(self._data_path, params={"inst": self._inst(addr), "count": "1"})
            resp.raise_for_status()
            data = resp.json()
            if data:
                return bytes.fromhex(data[0])
        except Exception:
            pass
        return None

    def _read_float_param(self, addr: str) -> float | None:
        """Read a float32 parameter (byte order of the fieldbus, verified in _read_limits)."""
        raw = self._read_raw_param(addr)
        if raw and len(raw) >= 4:
            return struct.unpack_from(f"{self._param_byte_order}f", raw, 0)[0]
        return None

    def _check_connected(self) -> None:
        if not self._connected:
            raise ConnectionError("Gripper not connected")
