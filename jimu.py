"""
jimu.py — Ultimate Single-File Python BLE Library for UBTECH JIMU Robots.

Two clean layers in one standalone file (`pip install bleak`):

1. **Kid-Friendly Sync API (`JimuRobot`)** — Zero `async`/`await`, plain English methods:
       from jimu import JimuRobot

       with JimuRobot() as bot:
           bot.eyes_color("cyan")
           bot.forward(speed=80, seconds=1.5)
           bot.turn_right(speed=70, seconds=0.6)
           bot.servo(1, angle=45, speed="slow")
           print("Distance:", bot.distance_cm(), "cm")
           bot.stop()

2. **Pro Async Robotics API (`JimuClient`, `MotorController`, `ServoController`, `PIDController`)**:
   - Per-motor & per-servo calibration (`MotorConfig`, `ServoConfig`: min/max limits,
     zero-point `trim_deg`, inversion, wheel speed scaling)
   - Smooth acceleration/deceleration velocity ramping (`ramp_to`)
   - Continuous DC motor drive (auto-refreshes before the 6s hardware timeout!)
   - Arcade drive (`throttle`, `steering`) & Tank drive (`left`, `right`)
   - Smooth easing trajectories (`linear`, `ease_in_out`, `smoothstep`) & Teach-and-Playback
   - Real-time `0x05 Self_Check` fault decoding (`FaultReport`: stall, overcurrent, overheat)
   - Built-in `PIDController` for distance-holding, line-following, or OpenCV tracking

Reverse-engineered directly from `JIMU_3.9.6.75_.apk` (`classes2.dex` + Unity IL2CPP v24
`global-metadata.dat`) and verified on real hardware (`S1JIMU` / `Jimu_b0.26`).
"""

from __future__ import annotations

import argparse
import asyncio
import math
import struct
import threading
import time
from dataclasses import dataclass, field
from enum import IntEnum
from typing import Any, Callable, Dict, Iterable, List, Optional, Sequence, Tuple, Union

from bleak import BleakClient, BleakScanner
from bleak.backends.device import BLEDevice

__version__ = "1.0.0"

# ---------------------------------------------------------------------------
# BLE GATT UUIDs (from com.ubtrobot.jimu.bluetooth.ble.BleClientHandler)
# ---------------------------------------------------------------------------
ISSC_SERVICE_UUID = "49535343-fe7d-4ae5-8fa9-9fafd205e455"
ISSC_WRITE_UUID = "49535343-8841-43f4-a8d4-ecbe34729bb3"
ISSC_WRITE_ALT_UUID = "49535343-aca3-481c-91ecd85e28a60318"
ISSC_NOTIFY_UUID = "49535343-1e4d-4bd9-ba61-23c647249616"

# Fallback UART UUIDs seen on some firmware revisions
HM10_SERVICE_UUID = "0000ffe0-0000-1000-8000-00805f9b34fb"
HM10_CHAR_UUID = "0000ffe1-0000-1000-8000-00805f9b34fb"

# Classic Bluetooth SPP UUID (legacy controllers)
SPP_UUID = "00001101-0000-1000-8000-00805F9B34FB"

# Kid-friendly named colors -> (R, G, B)
COLORS: Dict[str, Tuple[int, int, int]] = {
    "off": (0, 0, 0),
    "black": (0, 0, 0),
    "white": (255, 255, 255),
    "red": (255, 0, 0),
    "green": (0, 255, 0),
    "blue": (0, 0, 255),
    "cyan": (0, 220, 255),
    "yellow": (255, 220, 0),
    "orange": (255, 110, 0),
    "purple": (180, 0, 255),
    "pink": (255, 40, 150),
}

# Kid-friendly servo speed presets -> duration_ms
SERVO_SPEED_PRESETS: Dict[str, int] = {
    "very_slow": 1200,
    "slow": 700,
    "normal": 400,
    "fast": 200,
    "instant": 100,
}

# Musical notes -> servo wheel speeds for fun motor melodies
NOTE_SPEEDS: Dict[str, int] = {
    "REST": 0,
    "C4": 210,
    "D4": 240,
    "Eb4": 260,
    "E4": 280,
    "F4": 300,
    "F#4": 330,
    "G4": 360,
    "A4": 410,
    "Bb4": 450,
    "B4": 485,
    "C5": 520,
    "D5": 600,
    "Eb5": 660,
    "E5": 710,
    "F5": 760,
    "G5": 860,
    "A5": 960,
}


# ---------------------------------------------------------------------------
# Protocol Enums (extracted from Unity global-metadata.dat & classes2.dex)
# ---------------------------------------------------------------------------
class CMDCode(IntEnum):
    """Complete 55-opcode JIMU protocol command table."""

    HAND_SHAKE = 0x01
    CHANGE_NAME = 0x02
    KEEPALIVE = 0x03
    SELF_CHECK = 0x05
    SERVO_TURN = 0x07
    READ_MOTHERBOARD = 0x08
    SERVO_POSITION = 0x09
    SERVO_READ_BACK = 0x0B
    SERVO_CHANGE_ID = 0x0C
    FLASH_START = 0x10
    FLASH_WRITE = 0x11
    FLASH_STOP = 0x12
    FLASH_END = 0x13
    PLAY_FLASH = 0x14
    PAUSE_ACTION = 0x15
    CONTINUE_ACTION = 0x16
    STOP_ACTION = 0x17
    ROBOT_UPDATE_START = 0x1A
    ROBOT_UPDATE_FINISH = 0x1B
    ROBOT_UPDATE_WRITE = 0x1C
    ROBOT_UPDATE_STOP = 0x1D
    ROBOT_RESTART_UPDATE_START_ACK = 0x1E
    ROBOT_RESTART_UPDATE_FINISH_ACK = 0x1F
    READ_SYSTEM_VERSION = 0x22
    SERVO_UPDATE_START = 0x23
    SERVO_UPDATE_WRITE = 0x24
    SERVO_UPDATE_STOP = 0x25
    SERVO_UPDATE_FINISH = 0x26
    READ_POWER = 0x27
    READ_ALL_FLASH = 0x28
    WHILE_ALL_ACTION = 0x29
    WRITE_IC_FLASH = 0x2A
    READ_IC_FLASH = 0x2B
    READ_MCU_ID = 0x2C
    FLUSH_IC_FLASH = 0x2D
    READ_DEVICE_TYPE = 0x36
    CTRL_SERVOS_MOVE = 0x37
    WEAK_LATCHES = 0x38
    SET_BLE_OUTTIME = 0x3A
    REPAIR_SERVO_EXCEPTION = 0x3B
    SET_SENSOR_IO_STATE = 0x71
    READ_SENSOR_DATA = 0x72
    CHANGE_SENSOR_ID = 0x74
    READ_SENSOR_ID = 0x75
    SEND_SENSOR_DATA = 0x78
    SEND_LIGHT_DATA = 0x79
    SEND_RGB_LIGHT_DATA = 0x7C
    READ_SENSOR_DATA_OTHER = 0x7E
    CTRL_SENSOR_LED = 0x7F
    SENSOR_UPDATE_START = 0x80
    SENSOR_UPDATE_WRITE = 0x81
    SENSOR_UPDATE_STOP = 0x82
    SENSOR_UPDATE_FINISH = 0x83
    CTRL_MOTOR = 0x90
    STOP_MOTOR = 0x91
    REPAIR_MOTOR_EXCEPTION = 0x92


class PeripheralType(IntEnum):
    """Peripheral IDs from com.ubtrobot.jimu.robotapi.PeripheralType."""

    INFRARED = 1
    TOUCH = 2
    GYRO = 3
    LED = 4
    GRAVITY = 5
    ULTRASOUND = 6
    DIGITAL_TUBE = 7
    SPEAKER = 8
    COLOR = 9
    MOTOR = 10
    TEMP = 11
    EN_LIGHT_SENSOR = 12
    RGB_LED = 14
    COMPASS = 96
    ATMOSPHERIC_PRESSURE = 97
    FIREBOT_HEAD_LED = 101
    OLD_MAIN_BOARD = 112
    NEW_MAIN_BOARD = 113
    SERVO = 128


_BOARD_INFO_SENSOR_ORDER: List[PeripheralType] = [
    PeripheralType.INFRARED,
    PeripheralType.GYRO,
    PeripheralType.TOUCH,
    PeripheralType.LED,
    PeripheralType.GRAVITY,
    PeripheralType.ULTRASOUND,
    PeripheralType.DIGITAL_TUBE,
    PeripheralType.SPEAKER,
    PeripheralType.EN_LIGHT_SENSOR,
    PeripheralType.ATMOSPHERIC_PRESSURE,
    PeripheralType.COMPASS,
    PeripheralType.TEMP,
    PeripheralType.COLOR,
    PeripheralType.MOTOR,
    PeripheralType.RGB_LED,
]


# ---------------------------------------------------------------------------
# Data Models & Hardware Configs
# ---------------------------------------------------------------------------
@dataclass
class BatteryInfo:
    voltage: float
    percentage: float
    is_charger_plugged: bool
    is_charging_completed: bool


@dataclass
class ServoAngleInfo:
    servo_id: int
    success: bool
    target_raw: int
    actual_raw: int

    @property
    def target_deg(self) -> float:
        return self.target_raw - 120.0

    @property
    def actual_deg(self) -> float:
        return self.actual_raw - 120.0


@dataclass
class ColorReading:
    r: int
    g: int
    b: int
    adc: Tuple[int, int, int, int] = (0, 0, 0, 0)


@dataclass
class FaultReport:
    """Decoded 0x05 Self_Check unsolicited fault report (GlobalExceptionUtil)."""

    code: int
    category: str  # "battery" | "servo_protect" | "servo_version" | "motor_protect" | "motor_version" | "unknown"
    protections: Dict[str, List[int]] = field(default_factory=dict)
    raw_detail: int = 0


@dataclass
class BoardInfo:
    firmware_version: str = ""
    is_charging: bool = False
    battery_voltage: float = 0.0
    servos: List[int] = field(default_factory=list)
    error_servos: List[int] = field(default_factory=list)
    servo_firmware: str = ""
    peripherals: Dict[PeripheralType, List[int]] = field(default_factory=dict)

    @property
    def motors(self) -> List[int]:
        return self.peripherals.get(PeripheralType.MOTOR, [])

    @property
    def ultrasonic_sensors(self) -> List[int]:
        return self.peripherals.get(PeripheralType.ULTRASOUND, [])

    @property
    def ir_sensors(self) -> List[int]:
        return self.peripherals.get(PeripheralType.INFRARED, [])

    @property
    def color_sensors(self) -> List[int]:
        return self.peripherals.get(PeripheralType.COLOR, [])

    @property
    def eye_leds(self) -> List[int]:
        return self.peripherals.get(PeripheralType.LED, [])


@dataclass
class MotorConfig:
    """Calibration & safety configuration for a DC motor."""

    motor_id: int
    inverted: bool = False
    scale: float = 1.0  # e.g. 0.95 to compensate wheel drift
    max_speed: int = 150
    deadband: int = 10
    name: str = ""

    def apply(self, speed: float) -> int:
        if abs(speed) < self.deadband:
            return 0
        s = speed * self.scale * (-1.0 if self.inverted else 1.0)
        return int(round(max(-self.max_speed, min(self.max_speed, s))))


@dataclass
class ServoConfig:
    """Calibration & safety limits for a servo motor (prevents wire tangling & mechanical hits)."""

    servo_id: int
    min_deg: float = -120.0
    max_deg: float = 120.0
    trim_deg: float = 0.0  # Software zero-point offset
    inverted: bool = False
    name: str = ""

    def to_hardware_deg(self, logical_deg: float) -> float:
        clamped = max(self.min_deg, min(self.max_deg, float(logical_deg)))
        hw = (-clamped if self.inverted else clamped) + self.trim_deg
        return max(-120.0, min(120.0, hw))

    def from_hardware_deg(self, hw_deg: float) -> float:
        val = hw_deg - self.trim_deg
        return -val if self.inverted else val


# ---------------------------------------------------------------------------
# Framing & Codecs
# ---------------------------------------------------------------------------
def resolve_color(color: Union[str, Tuple[int, int, int]]) -> Tuple[int, int, int]:
    """Convert a color name ('cyan', 'red', ...) or (R, G, B) tuple to clamped (R, G, B)."""
    if isinstance(color, str):
        key = color.strip().lower()
        if key not in COLORS:
            valid = ", ".join(sorted(COLORS.keys()))
            raise ValueError(f"Unknown color {color!r}. Choose from: {valid}")
        return COLORS[key]
    r, g, b = color
    return (max(0, min(255, int(r))), max(0, min(255, int(g))), max(0, min(255, int(b))))


def resolve_servo_duration(speed: Union[str, int, float]) -> int:
    """Convert a speed name ('slow', 'normal', 'fast') or duration_ms into milliseconds."""
    if isinstance(speed, str):
        key = speed.strip().lower()
        if key not in SERVO_SPEED_PRESETS:
            valid = ", ".join(SERVO_SPEED_PRESETS.keys())
            raise ValueError(f"Unknown speed preset {speed!r}. Choose from: {valid}")
        return SERVO_SPEED_PRESETS[key]
    return max(20, min(5000, int(speed)))


def build_packet(cmd: int, params: bytes = b"") -> bytes:
    """Build a JIMU wire frame: [0xFB, 0xBF, LEN, CMD, ...PARAMS, CHECKSUM, 0xED]."""
    if not params:
        params = b"\x00"
    length = len(params) + 5
    body = bytes([length & 0xFF, cmd & 0xFF]) + params
    checksum = sum(body) & 0xFF
    return b"\xFB\xBF" + body + bytes([checksum, 0xED])


class PacketParser:
    """Incremental byte-stream parser matching ProtocolPacket.b(B)."""

    def __init__(self) -> None:
        self._state = 0
        self._buf = bytearray()
        self._length = 0
        self._cmd = 0
        self._remaining = 0

    def feed(self, data: bytes) -> List[Tuple[int, bytes]]:
        packets: List[Tuple[int, bytes]] = []
        for b in data:
            pkt = self._feed_byte(b)
            if pkt is not None:
                packets.append(pkt)
        return packets

    def _feed_byte(self, b: int) -> Optional[Tuple[int, bytes]]:
        if self._state == 0:
            if b == 0xFB:
                self._buf = bytearray([b])
                self._state = 1
        elif self._state == 1:
            if b == 0xBF:
                self._buf.append(b)
                self._state = 2
            else:
                self._state = 0
                if b == 0xFB:
                    return self._feed_byte(b)
        elif self._state == 2:
            self._length = b
            self._buf.append(b)
            self._state = 3
        elif self._state == 3:
            self._cmd = b
            self._buf.append(b)
            self._remaining = max(0, self._length - 5)
            self._state = 4 if self._remaining > 0 else 5
        elif self._state == 4:
            self._buf.append(b)
            self._remaining -= 1
            if self._remaining == 0:
                self._state = 5
        elif self._state == 5:
            expected = sum(self._buf[2:]) & 0xFF
            if b == expected:
                self._buf.append(b)
                self._state = 6
            else:
                self._state = 0
                if b == 0xFB:
                    return self._feed_byte(b)
        elif self._state == 6:
            self._state = 0
            if b == 0xED:
                payload = bytes(self._buf[4 : 4 + max(0, self._length - 5)])
                return (self._cmd, payload)
            if b == 0xFB:
                return self._feed_byte(b)
        return None


def _decode_bitmask_8(byte_val: int) -> List[int]:
    return [i + 1 for i in range(8) if (byte_val >> i) & 1]


def _decode_bitmask_32(raw4: bytes) -> List[int]:
    val = struct.unpack(">I", raw4)[0]
    return [i + 1 for i in range(32) if (val >> i) & 1]


def parse_board_info(payload: bytes) -> BoardInfo:
    """Parse 0x08 Read_Motherboard_Data response payload."""
    if len(payload) < 10:
        raise ValueError(f"BoardInfo payload too short ({len(payload)}B): {payload.hex()}")

    info = BoardInfo()
    info.firmware_version = payload[0:10].decode("utf-8", errors="replace").rstrip("\x00")
    if len(payload) < 11:
        return info

    batt = payload[10]
    info.is_charging = bool((batt >> 7) & 1)
    info.battery_voltage = (batt & 0x7F) / 10.0
    if len(payload) < 27:
        return info

    info.servos = _decode_bitmask_32(payload[11:15])
    info.error_servos = _decode_bitmask_32(payload[15:19])
    info.servo_firmware = payload[19:23].hex()
    if len(payload) < 28:
        return info

    offset = 28
    block_idx = 0
    while offset + 7 <= len(payload) and block_idx < len(_BOARD_INFO_SENSOR_ORDER):
        ptype = _BOARD_INFO_SENSOR_ORDER[block_idx]
        connected = _decode_bitmask_8(payload[offset])
        if connected:
            info.peripherals[ptype] = connected
        offset += 7
        block_idx += 1
    return info


def parse_battery_info(payload: bytes) -> BatteryInfo:
    """Parse 0x27 Read_System_Power response payload."""
    if len(payload) < 4:
        raise ValueError(f"BatteryInfo payload too short: {payload.hex()}")
    return BatteryInfo(
        is_charger_plugged=payload[0] != 0,
        is_charging_completed=payload[1] == 1,
        voltage=float(payload[2]),
        percentage=min(100.0, float(payload[3])),
    )


def parse_servo_angle(payload: bytes) -> ServoAngleInfo:
    """Parse 0x0B Read_Back response payload (6 bytes)."""
    if len(payload) < 6:
        raise ValueError(f"ServoAngle payload too short ({len(payload)}B): {payload.hex()}")
    return ServoAngleInfo(
        servo_id=payload[0],
        success=payload[1] == 0xAA,
        target_raw=(payload[2] << 8) | payload[3],
        actual_raw=(payload[4] << 8) | payload[5],
    )


def parse_fault_report(payload: bytes) -> Optional[FaultReport]:
    """Parse unsolicited 0x05 Self_Check fault report (GlobalExceptionUtil)."""
    if not payload:
        return None
    code = payload[0]
    if code == 0:
        return None
    if code == 1:
        return FaultReport(code=code, category="battery", raw_detail=payload[1] if len(payload) > 1 else 0)
    if code == 3:
        return FaultReport(code=code, category="servo_version", raw_detail=payload[1] if len(payload) > 1 else 0)
    if code == 5:
        return FaultReport(code=code, category="motor_version", raw_detail=payload[1] if len(payload) > 1 else 0)
    if code in (2, 4):
        names = [
            "stall_protect",
            "electric_protect",
            "overcurrent_protect",
            "overheat_protect",
            "low_voltage_protect",
            "other_protect",
            "encrypt_protect",
        ]
        prots: Dict[str, List[int]] = {}
        for idx, pname in enumerate(names):
            off = 1 + idx * 4
            if off + 4 <= len(payload):
                ids = _decode_bitmask_32(payload[off : off + 4])
                if ids:
                    prots[pname] = ids
        return FaultReport(
            code=code,
            category="servo_protect" if code == 2 else "motor_protect",
            protections=prots,
        )
    return FaultReport(code=code, category="unknown")


def encode_motor_id_mask(ids: Sequence[int]) -> bytes:
    """Encode DC motor IDs (1..64) into [group_mask, ...non_zero_groups_msb_first]."""
    groups = bytearray(8)
    group_mask = 0
    for mid in ids:
        if not (1 <= mid <= 64):
            raise ValueError(f"DC motor ID must be in 1..64, got {mid}")
        g = (mid - 1) // 8
        group_mask |= 1 << g
        groups[g] |= 1 << ((mid - 1) % 8)
    out = bytearray([group_mask])
    for g in range(7, -1, -1):
        if groups[g]:
            out.append(groups[g])
    return bytes(out)


def encode_dc_motors(motor_speeds: Dict[int, int], duration_ms: int = 1000) -> bytes:
    """Encode 0x90 Ctrl_Motor payload ({motor_id: speed -150..+150}, duration_ms)."""
    if not motor_speeds:
        raise ValueError("motor_speeds must not be empty")
    sorted_ids = sorted(motor_speeds.keys())
    mask_bytes = encode_motor_id_mask(sorted_ids)
    ticks = max(0, min(0xFFFF, int(duration_ms) // 100))
    payload = bytearray(mask_bytes)
    for mid in reversed(sorted_ids):
        speed = max(-32768, min(32767, int(motor_speeds[mid])))
        payload += struct.pack(">hH", speed, ticks)
    return bytes(payload)


def encode_servo_bitmask(ids: Sequence[int]) -> bytes:
    """Encode servo IDs (1..32) into a 4-byte big-endian bitmask."""
    mask = 0
    for sid in ids:
        if not (1 <= sid <= 32):
            raise ValueError(f"Servo ID must be in 1..32, got {sid}")
        mask |= 1 << (sid - 1)
    return struct.pack(">I", mask)


def encode_servo_positions(
    servo_angles_deg: Dict[int, float],
    duration_ms: int = 400,
    end_time_ms: int = 0,
) -> bytes:
    """Encode 0x09 Ctrl_Action payload ({servo_id: deg -120..+120}, duration_ms)."""
    if not servo_angles_deg:
        raise ValueError("servo_angles_deg must not be empty")
    sorted_ids = sorted(servo_angles_deg.keys())
    payload = bytearray(encode_servo_bitmask(sorted_ids))
    for sid in sorted_ids:
        raw = max(0, min(240, int(round(servo_angles_deg[sid] + 120))))
        payload.append(raw)
    sport_byte = max(1, min(255, max(20, int(duration_ms)) // 20))
    total_ms = max(0, min(0xFFFF, int(duration_ms) + int(end_time_ms)))
    payload.append(sport_byte)
    payload += struct.pack(">H", total_ms)
    return bytes(payload)


def encode_servo_rotate(ids: Sequence[int], speed: int) -> bytes:
    """Encode 0x07 DuoJi_Turn payload (continuous wheel mode, speed -1000..+1000)."""
    if not ids:
        raise ValueError("ids must not be empty")
    direction = 1 if speed > 0 else (2 if speed < 0 else 0)
    abs_speed = min(0xFFFF, abs(int(speed)))
    return bytes([len(ids), *ids, direction, (abs_speed >> 8) & 0xFF, abs_speed & 0xFF])


def is_jimu_device_name(name: Optional[str]) -> bool:
    """Matches JimuBluetoothManager.b(String) filter from JIMU 3.9.6.75."""
    if not name:
        return False
    low = name.lower()
    if low.startswith("my_jimu_"):
        return True
    if low.startswith("jimu") and not low.startswith("jimuspk"):
        return True
    return False


# ---------------------------------------------------------------------------
# Easing Curves & PID Controller (Pro Robotics Utilities)
# ---------------------------------------------------------------------------
def ease_value(t: float, easing: str = "ease_in_out") -> float:
    """Normalized easing curve for t in [0.0, 1.0]."""
    t = max(0.0, min(1.0, t))
    if easing == "linear":
        return t
    if easing == "smoothstep":
        return t * t * (3.0 - 2.0 * t)
    if easing == "ease_in_out":
        return 0.5 - 0.5 * math.cos(math.pi * t)
    raise ValueError(f"Unknown easing {easing!r}. Use 'linear', 'smoothstep', or 'ease_in_out'.")


class PIDController:
    """
    Lightweight PID controller for closed-loop robotics (e.g., distance keeping,
    line following, or OpenCV visual servoing).
    """

    def __init__(
        self,
        kp: float,
        ki: float = 0.0,
        kd: float = 0.0,
        setpoint: float = 0.0,
        output_limits: Tuple[float, float] = (-150.0, 150.0),
        integral_limits: Tuple[float, float] = (-100.0, 100.0),
    ) -> None:
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.setpoint = setpoint
        self.output_limits = output_limits
        self.integral_limits = integral_limits
        self._integral = 0.0
        self._prev_error: Optional[float] = None
        self._prev_time: Optional[float] = None

    def reset(self) -> None:
        self._integral = 0.0
        self._prev_error = None
        self._prev_time = None

    def update(self, measurement: float, dt: Optional[float] = None) -> float:
        now = time.monotonic()
        if dt is None:
            dt = (now - self._prev_time) if self._prev_time is not None else 0.05
        dt = max(1e-4, dt)
        error = self.setpoint - measurement

        self._integral += error * dt
        self._integral = max(self.integral_limits[0], min(self.integral_limits[1], self._integral))

        derivative = 0.0 if self._prev_error is None else (error - self._prev_error) / dt
        out = self.kp * error + self.ki * self._integral + self.kd * derivative
        out = max(self.output_limits[0], min(self.output_limits[1], out))

        self._prev_error = error
        self._prev_time = now
        return out


# ---------------------------------------------------------------------------
# Layer 2 (Pro): Async Low-Level BLE Client
# ---------------------------------------------------------------------------
class JimuClient:
    """Async BLE client for UBTECH JIMU robots with keepalive, pacing & fault hooks."""

    def __init__(
        self,
        address: Optional[str] = None,
        min_write_interval: float = 0.035,
        keepalive_interval: float = 1.0,
        debug: bool = False,
        on_fault: Optional[Callable[[FaultReport], Any]] = None,
        on_battery: Optional[Callable[[BatteryInfo], Any]] = None,
        on_packet: Optional[Callable[[int, bytes], Any]] = None,
    ) -> None:
        self.address = address
        self.min_write_interval = min_write_interval
        self.keepalive_interval = keepalive_interval
        self.debug = debug
        self.on_fault = on_fault
        self.on_battery = on_battery
        self.on_packet = on_packet

        self._client: Optional[BleakClient] = None
        self._write_uuid: Optional[str] = None
        self._notify_uuid: Optional[str] = None
        self._write_with_response: bool = False

        self._parser = PacketParser()
        self._cmd_lock = asyncio.Lock()
        self._last_write_ts = 0.0
        self._pending: Dict[int, asyncio.Future[bytes]] = {}
        self._keepalive_task: Optional[asyncio.Task] = None

    @property
    def is_connected(self) -> bool:
        return bool(self._client and self._client.is_connected)

    @staticmethod
    async def scan(timeout: float = 5.0, include_all: bool = False) -> List[BLEDevice]:
        """Scan for nearby JIMU BLE controllers."""
        devices = await BleakScanner.discover(timeout=timeout)
        if include_all:
            return list(devices)
        return [d for d in devices if is_jimu_device_name(d.name)]

    async def connect(self, scan_timeout: float = 6.0) -> str:
        """Connect by BLE address, or auto-discover the first JIMU controller."""
        target = self.address
        if not target:
            found = await self.scan(timeout=scan_timeout)
            if not found:
                raise RuntimeError(
                    "Could not find any JIMU robot nearby! Check that:\n"
                    "  1. The JIMU control box is powered ON (LED blinking).\n"
                    "  2. It is NOT currently connected to a phone/tablet.\n"
                    "  3. Bluetooth is turned ON on your computer."
                )
            target = found[0].address
            self.address = target
            if self.debug:
                print(f"[JIMU] Auto-selected {found[0].name} ({target})")

        self._client = BleakClient(target)
        await self._client.connect()
        self._resolve_characteristics()
        await self._client.start_notify(self._notify_uuid, self._on_notify)
        self._keepalive_task = asyncio.create_task(self._keepalive_loop())
        return target

    async def disconnect(self) -> None:
        if self._keepalive_task:
            self._keepalive_task.cancel()
            try:
                await self._keepalive_task
            except asyncio.CancelledError:
                pass
            self._keepalive_task = None

        if self._client and self._client.is_connected:
            if self._notify_uuid:
                try:
                    await self._client.stop_notify(self._notify_uuid)
                except Exception:
                    pass
            await self._client.disconnect()
        self._client = None

    async def __aenter__(self) -> "JimuClient":
        await self.connect()
        return self

    async def __aexit__(self, exc_type, exc, tb) -> None:
        await self.disconnect()

    def _resolve_characteristics(self) -> None:
        assert self._client is not None
        services = self._client.services

        issc = services.get_service(ISSC_SERVICE_UUID)
        if issc is not None:
            write_char = (
                issc.get_characteristic(ISSC_WRITE_UUID)
                or issc.get_characteristic(ISSC_WRITE_ALT_UUID)
            )
            notify_char = issc.get_characteristic(ISSC_NOTIFY_UUID)
            if notify_char is None:
                for ch in issc.characteristics:
                    if "notify" in ch.properties:
                        notify_char = ch
                        break
            if write_char and notify_char:
                self._write_uuid = write_char.uuid
                self._notify_uuid = notify_char.uuid
                self._write_with_response = "write-without-response" not in write_char.properties
                return

        hm10 = services.get_service(HM10_SERVICE_UUID)
        if hm10 is not None:
            ch = hm10.get_characteristic(HM10_CHAR_UUID)
            if ch is not None:
                self._write_uuid = ch.uuid
                self._notify_uuid = ch.uuid
                self._write_with_response = "write-without-response" not in ch.properties
                return

        avail = [s.uuid for s in services]
        raise RuntimeError(f"JIMU UART GATT service not found. Available: {avail}")

    def _on_notify(self, _sender, data: bytearray) -> None:
        if self.debug:
            print(f"[JIMU RX] {bytes(data).hex(' ')}")
        for cmd, payload in self._parser.feed(bytes(data)):
            if self.on_packet:
                try:
                    self.on_packet(cmd, payload)
                except Exception:
                    pass

            fut = self._pending.pop(cmd, None)
            if fut and not fut.done():
                fut.set_result(payload)
                continue

            # Unsolicited async packets (GlobalManager: 0x05 faults, 0x27 battery)
            if cmd == CMDCode.SELF_CHECK and self.on_fault:
                fault = parse_fault_report(payload)
                if fault:
                    try:
                        self.on_fault(fault)
                    except Exception:
                        pass
            elif cmd == CMDCode.READ_POWER and self.on_battery and len(payload) >= 4:
                try:
                    self.on_battery(parse_battery_info(payload))
                except Exception:
                    pass

    async def _write_raw(self, frame: bytes) -> None:
        assert self._client is not None and self._write_uuid is not None
        now = time.monotonic()
        wait = self.min_write_interval - (now - self._last_write_ts)
        if wait > 0:
            await asyncio.sleep(wait)
        if self.debug:
            print(f"[JIMU TX] {frame.hex(' ')}")
        await self._client.write_gatt_char(
            self._write_uuid, frame, response=self._write_with_response
        )
        self._last_write_ts = time.monotonic()

    async def send_command(
        self,
        cmd: int,
        params: bytes = b"",
        timeout: float = 2.0,
        expect_reply: bool = True,
    ) -> bytes:
        """Send a framed command and optionally await its matching reply."""
        frame = build_packet(cmd, params)
        async with self._cmd_lock:
            if not expect_reply:
                await self._write_raw(frame)
                return b""
            loop = asyncio.get_running_loop()
            fut: asyncio.Future[bytes] = loop.create_future()
            self._pending[cmd & 0xFF] = fut
            try:
                await self._write_raw(frame)
                return await asyncio.wait_for(fut, timeout=timeout)
            finally:
                self._pending.pop(cmd & 0xFF, None)

    async def _keepalive_loop(self) -> None:
        while True:
            await asyncio.sleep(self.keepalive_interval)
            if not self.is_connected:
                break
            if time.monotonic() - self._last_write_ts >= self.keepalive_interval:
                try:
                    await self.send_command(CMDCode.KEEPALIVE, b"", expect_reply=False)
                except Exception:
                    pass

    # --- Board & Device Info ---

    async def get_device_type(self) -> str:
        resp = await self.send_command(CMDCode.READ_DEVICE_TYPE)
        if len(resp) > 1 and resp[0] == 0:
            return resp[1:].decode("utf-8", errors="replace").rstrip("\x00")
        return ""

    async def handshake(self) -> bytes:
        return await self.send_command(CMDCode.HAND_SHAKE)

    async def get_board_info(self, retries: int = 5, retry_delay: float = 0.8) -> BoardInfo:
        for _ in range(retries):
            resp = await self.send_command(CMDCode.READ_MOTHERBOARD)
            if len(resp) == 1 and resp[0] == 0xEE:
                await asyncio.sleep(retry_delay)
                continue
            return parse_board_info(resp)
        raise TimeoutError("Board remained in 0xEE (initializing) state")

    async def get_battery(self) -> BatteryInfo:
        resp = await self.send_command(CMDCode.READ_POWER)
        return parse_battery_info(resp)

    async def enable_self_check(self, enabled: bool = True) -> None:
        """Enable or disable async 0x05 protection reports (DeviceManager.a(Z))."""
        await self.send_command(CMDCode.SELF_CHECK, bytes([0x00 if enabled else 0x01]))

    # --- DC Motors (0x90 / 0x91 / 0x92) ---

    async def set_motors(self, motor_speeds: Dict[int, int], duration_ms: int = 1000) -> None:
        payload = encode_dc_motors(motor_speeds, duration_ms=duration_ms)
        resp = await self.send_command(CMDCode.CTRL_MOTOR, payload)
        if resp and resp[0] != 0:
            raise RuntimeError(f"Ctrl_Motor (0x90) error {resp[0]} ({resp.hex()})")

    async def stop_motors(self, ids: Optional[Sequence[int]] = None) -> None:
        if ids:
            try:
                await self.send_command(CMDCode.STOP_MOTOR, encode_motor_id_mask(ids))
            except Exception:
                await self.set_motors({mid: 0 for mid in ids}, duration_ms=100)
        else:
            await self.send_command(CMDCode.STOP_MOTOR, b"\x00")

    async def repair_motors(self) -> None:
        await self.send_command(CMDCode.REPAIR_MOTOR_EXCEPTION)

    # --- Servos (0x09 / 0x07 / 0x0B / 0x3B) ---

    async def set_servos(
        self,
        servo_angles_deg: Dict[int, float],
        duration_ms: int = 400,
        end_time_ms: int = 0,
    ) -> None:
        payload = encode_servo_positions(servo_angles_deg, duration_ms, end_time_ms)
        resp = await self.send_command(CMDCode.SERVO_POSITION, payload)
        if resp and resp[0] != 0:
            raise RuntimeError(f"Servo_Position (0x09) error {resp[0]}")

    async def rotate_servos(self, ids: Sequence[int], speed: int) -> None:
        payload = encode_servo_rotate(ids, speed)
        resp = await self.send_command(CMDCode.SERVO_TURN, payload)
        if resp and resp[0] != 0:
            raise RuntimeError(f"Servo_Turn (0x07) error {resp[0]}")

    async def read_servo_angle(self, servo_id: int, power_down: bool = True) -> ServoAngleInfo:
        if not (1 <= servo_id <= 32):
            raise ValueError(f"Servo ID must be in 1..32, got {servo_id}")
        resp = await self.send_command(
            CMDCode.SERVO_READ_BACK, bytes([servo_id, 1 if power_down else 0])
        )
        return parse_servo_angle(resp)

    async def read_servos_angles(
        self, servo_ids: Sequence[int], power_down: bool = True
    ) -> List[ServoAngleInfo]:
        return [await self.read_servo_angle(sid, power_down=power_down) for sid in servo_ids]

    async def stop_servos(self) -> None:
        await self.send_command(CMDCode.SERVO_READ_BACK, b"\x00\x00", expect_reply=False)

    async def repair_servos(self) -> None:
        await self.send_command(CMDCode.REPAIR_SERVO_EXCEPTION)

    # --- Peripherals, Sensors & LEDs (0x71 / 0x7E / 0x79 / 0x78) ---

    async def set_peripheral_enabled(
        self, peripheral_type: int, ids: Sequence[int], enabled: bool = True
    ) -> int:
        mask = 0
        for pid in ids:
            mask |= 1 << (pid - 1)
        state_byte = 0x00 if enabled else 0x01
        resp = await self.send_command(
            CMDCode.SET_SENSOR_IO_STATE, bytes([peripheral_type & 0xFF, mask & 0xFF, state_byte])
        )
        return resp[2] if len(resp) >= 3 else -1

    async def read_ultrasonic_cm(self, sensor_id: int = 1) -> Optional[float]:
        resp = await self.send_command(
            CMDCode.READ_SENSOR_DATA_OTHER, bytes([0x01, PeripheralType.ULTRASOUND, sensor_id])
        )
        if len(resp) >= 8 and resp[3] == PeripheralType.ULTRASOUND:
            raw = (resp[6] << 8) | resp[7]
            return None if raw == 0 else raw / 10.0
        return None

    async def read_ir_raw(self, sensor_id: int = 1) -> Optional[int]:
        resp = await self.send_command(
            CMDCode.READ_SENSOR_DATA_OTHER, bytes([0x01, PeripheralType.INFRARED, sensor_id])
        )
        if len(resp) >= 8 and resp[3] == PeripheralType.INFRARED:
            return (resp[6] << 8) | resp[7]
        return None

    async def read_color_sensor(self, sensor_id: int = 1) -> Optional[ColorReading]:
        resp = await self.send_command(
            CMDCode.READ_SENSOR_DATA_OTHER, bytes([0x01, PeripheralType.COLOR, sensor_id])
        )
        # Header [totalFrame, nowFrame, count, type(0x09), 0x00, id] + 11 bytes ColorSensorAckData
        if len(resp) >= 17 and resp[3] == PeripheralType.COLOR:
            d = resp[6:17]
            adc = (
                (d[3] << 8) | d[4],
                (d[5] << 8) | d[6],
                (d[7] << 8) | d[8],
                (d[9] << 8) | d[10],
            )
            return ColorReading(r=d[0], g=d[1], b=d[2], adc=adc)
        return None

    async def set_ultrasonic_led(
        self, sensor_id: int, color: Union[str, Tuple[int, int, int]], brightness: int = 1
    ) -> None:
        r, g, b = resolve_color(color)
        params = bytes([
            PeripheralType.ULTRASOUND,
            sensor_id & 0xFF,
            r,
            g,
            b,
            brightness & 0xFF,
            0x00,
            0xFF,
            0xFF,
        ])
        await self.send_command(CMDCode.SEND_LIGHT_DATA, params, expect_reply=False)

    async def set_eye_led(
        self,
        ids: Sequence[int],
        color: Union[str, Tuple[int, int, int]],
        duration: int = 0xFF,
    ) -> None:
        r, g, b = resolve_color(color)
        mask = 0
        for eid in ids:
            mask |= 1 << (eid - 1)
        params = bytes([PeripheralType.LED, mask & 0xFF, duration & 0xFF, 0x01, 0xFF, r, g, b])
        await self.send_command(CMDCode.SEND_LIGHT_DATA, params, expect_reply=False)

    async def play_eye_animation(
        self,
        ids: Sequence[int],
        anim_id: int,
        color: Union[str, Tuple[int, int, int]] = "cyan",
        repetitions: int = 1,
    ) -> None:
        r, g, b = resolve_color(color)
        mask = 0
        for eid in ids:
            mask |= 1 << (eid - 1)
        params = bytes([
            PeripheralType.LED,
            mask & 0xFF,
            anim_id & 0xFF,
            0x00,
            max(1, min(255, int(repetitions))),
            r,
            g,
            b,
        ])
        await self.send_command(CMDCode.SEND_SENSOR_DATA, params, expect_reply=False)


# ---------------------------------------------------------------------------
# Layer 2 (Pro): Advanced Motor & Servo Controllers
# ---------------------------------------------------------------------------
class MotorController:
    """
    Advanced DC motor controller with:
      - Calibration (`MotorConfig`: inversion, drift scaling, speed caps, deadband)
      - Continuous background refresh (eliminates the 6-second hardware timeout!)
      - Smooth acceleration/deceleration velocity ramping (`ramp_to`)
      - Tank drive & Arcade drive (`throttle`, `steering`)
    """

    def __init__(
        self,
        client: JimuClient,
        configs: Optional[Dict[int, MotorConfig]] = None,
        left_id: int = 1,
        right_id: int = 2,
    ) -> None:
        self.client = client
        self.left_id = left_id
        self.right_id = right_id
        self.configs: Dict[int, MotorConfig] = dict(configs or {})
        self.current_speeds: Dict[int, int] = {}
        self._refresh_task: Optional[asyncio.Task] = None

    def configure(self, cfg: MotorConfig) -> None:
        self.configs[cfg.motor_id] = cfg

    def _apply_cfg(self, mid: int, speed: float) -> int:
        cfg = self.configs.get(mid)
        if cfg:
            return cfg.apply(speed)
        return int(round(max(-150, min(150, speed))))

    async def set_speeds(
        self,
        speeds: Dict[int, float],
        duration_ms: int = 3000,
        continuous: bool = False,
    ) -> None:
        """Set speeds for multiple DC motors; if continuous=True, auto-refreshes before 6s timeout."""
        calibrated = {mid: self._apply_cfg(mid, spd) for mid, spd in speeds.items()}
        self.current_speeds.update(calibrated)

        if all(v == 0 for v in calibrated.values()):
            await self.stop(list(calibrated.keys()))
            return

        await self.client.set_motors(calibrated, duration_ms=duration_ms)
        if continuous:
            self._ensure_refresh_loop()
        else:
            self._cancel_refresh_loop()

    async def tank_drive(
        self, left: float, right: float, duration_ms: int = 3000, continuous: bool = False
    ) -> None:
        """Tank drive with independent left/right speeds (-150..+150)."""
        await self.set_speeds(
            {self.left_id: left, self.right_id: right},
            duration_ms=duration_ms,
            continuous=continuous,
        )

    async def arcade_drive(
        self,
        throttle: float,
        steering: float,
        max_speed: float = 150.0,
        duration_ms: int = 3000,
        continuous: bool = False,
    ) -> None:
        """
        Arcade drive from normalized inputs:
          throttle: -1.0 (full reverse) .. +1.0 (full forward)
          steering: -1.0 (full left)    .. +1.0 (full right)
        """
        left = throttle + steering
        right = throttle - steering
        peak = max(1.0, abs(left), abs(right))
        await self.tank_drive(
            (left / peak) * max_speed,
            (right / peak) * max_speed,
            duration_ms=duration_ms,
            continuous=continuous,
        )

    async def ramp_to(
        self,
        target_speeds: Dict[int, float],
        ramp_sec: float = 0.6,
        steps: int = 8,
        easing: str = "ease_in_out",
        hold_duration_ms: int = 3000,
        continuous: bool = False,
    ) -> None:
        """Smoothly accelerate/decelerate DC motors from current speeds to target_speeds."""
        self._cancel_refresh_loop()
        start = {mid: float(self.current_speeds.get(mid, 0)) for mid in target_speeds}
        steps = max(1, int(steps))
        step_dt = max(0.045, ramp_sec / steps)

        for i in range(1, steps + 1):
            alpha = ease_value(i / steps, easing)
            interp = {
                mid: start[mid] + (float(target_speeds[mid]) - start[mid]) * alpha
                for mid in target_speeds
            }
            is_last = i == steps
            dur = hold_duration_ms if is_last else max(500, int(step_dt * 1000 * 3))
            await self.set_speeds(interp, duration_ms=dur, continuous=(continuous and is_last))
            if not is_last:
                await asyncio.sleep(step_dt)

    async def stop(self, ids: Optional[Sequence[int]] = None, brake_ramp_sec: float = 0.0) -> None:
        """Stop DC motors immediately (or with optional soft braking ramp)."""
        self._cancel_refresh_loop()
        target_ids = list(ids) if ids else (list(self.current_speeds.keys()) or [self.left_id, self.right_id])
        if brake_ramp_sec > 0 and any(self.current_speeds.get(mid, 0) != 0 for mid in target_ids):
            await self.ramp_to({mid: 0 for mid in target_ids}, ramp_sec=brake_ramp_sec, steps=5)
        for mid in target_ids:
            self.current_speeds[mid] = 0
        await self.client.stop_motors(target_ids)

    def _ensure_refresh_loop(self) -> None:
        if self._refresh_task and not self._refresh_task.done():
            return
        self._refresh_task = asyncio.create_task(self._refresh_loop())

    def _cancel_refresh_loop(self) -> None:
        if self._refresh_task and not self._refresh_task.done():
            self._refresh_task.cancel()
        self._refresh_task = None

    async def _refresh_loop(self) -> None:
        try:
            while self.client.is_connected:
                await asyncio.sleep(2.5)
                active = {mid: spd for mid, spd in self.current_speeds.items() if spd != 0}
                if not active:
                    break
                await self.client.set_motors(active, duration_ms=4000)
        except asyncio.CancelledError:
            pass


class ServoController:
    """
    Advanced Servo controller with:
      - Software angle limits, zero-point trim, and inversion (`ServoConfig`)
      - Interpolated multi-keyframe trajectories (`play_trajectory`) with easing
      - Lead-through Teach & Playback (`record_pose`, `replay_poses`)
    """

    def __init__(
        self,
        client: JimuClient,
        configs: Optional[Dict[int, ServoConfig]] = None,
    ) -> None:
        self.client = client
        self.configs: Dict[int, ServoConfig] = dict(configs or {})
        self.last_angles: Dict[int, float] = {}
        self.recorded_poses: List[Dict[int, float]] = []

    def configure(self, cfg: ServoConfig) -> None:
        self.configs[cfg.servo_id] = cfg

    def _to_hw(self, sid: int, deg: float) -> float:
        cfg = self.configs.get(sid)
        return cfg.to_hardware_deg(deg) if cfg else max(-120.0, min(120.0, float(deg)))

    def _from_hw(self, sid: int, hw_deg: float) -> float:
        cfg = self.configs.get(sid)
        return cfg.from_hardware_deg(hw_deg) if cfg else float(hw_deg)

    async def move(
        self,
        angles_deg: Dict[int, float],
        duration_ms: int = 400,
        wait: bool = False,
    ) -> None:
        """Move one or more servos with safety limits & trim applied."""
        hw = {sid: self._to_hw(sid, deg) for sid, deg in angles_deg.items()}
        await self.client.set_servos(hw, duration_ms=duration_ms)
        self.last_angles.update(angles_deg)
        if wait:
            await asyncio.sleep(duration_ms / 1000.0 + 0.05)

    async def move_smooth(
        self,
        target_angles: Dict[int, float],
        duration_sec: float = 1.0,
        steps: int = 12,
        easing: str = "ease_in_out",
    ) -> None:
        """Interpolate servos smoothly from current angles to target_angles using an easing curve."""
        start: Dict[int, float] = {}
        for sid in target_angles:
            if sid in self.last_angles:
                start[sid] = self.last_angles[sid]
            else:
                info = await self.client.read_servo_angle(sid, power_down=False)
                start[sid] = self._from_hw(sid, info.actual_deg) if info.success else 0.0

        steps = max(1, int(steps))
        step_dt = max(0.06, duration_sec / steps)
        step_ms = max(80, int(step_dt * 1000))

        for i in range(1, steps + 1):
            alpha = ease_value(i / steps, easing)
            frame = {
                sid: start[sid] + (target_angles[sid] - start[sid]) * alpha
                for sid in target_angles
            }
            await self.move(frame, duration_ms=step_ms, wait=False)
            await asyncio.sleep(step_dt)

    async def play_trajectory(
        self,
        keyframes: Sequence[Tuple[Dict[int, float], float]],
        easing: str = "ease_in_out",
        smooth_steps: int = 8,
    ) -> None:
        """Execute a sequence of `(angles_dict, duration_sec)` keyframes smoothly."""
        for angles, dur_sec in keyframes:
            if smooth_steps > 1 and dur_sec >= 0.4:
                await self.move_smooth(angles, duration_sec=dur_sec, steps=smooth_steps, easing=easing)
            else:
                await self.move(angles, duration_ms=int(dur_sec * 1000), wait=True)

    async def read_angles(self, servo_ids: Sequence[int], power_down: bool = True) -> Dict[int, float]:
        """Read logical angles (trim & inversion compensated) for the given servos."""
        infos = await self.client.read_servos_angles(servo_ids, power_down=power_down)
        out: Dict[int, float] = {}
        for info in infos:
            if info.success:
                deg = self._from_hw(info.servo_id, info.actual_deg)
                out[info.servo_id] = deg
                self.last_angles[info.servo_id] = deg
        return out

    async def record_pose(self, servo_ids: Sequence[int]) -> Dict[int, float]:
        """Read current hand-positioned servo angles and append to `recorded_poses`."""
        pose = await self.read_angles(servo_ids, power_down=True)
        self.recorded_poses.append(pose)
        return pose

    async def replay_poses(self, step_duration_sec: float = 0.6, easing: str = "ease_in_out") -> None:
        """Replay all poses recorded with `record_pose()`."""
        await self.play_trajectory(
            [(pose, step_duration_sec) for pose in self.recorded_poses],
            easing=easing,
        )

    async def stop_all(self) -> None:
        await self.client.stop_servos()


# ---------------------------------------------------------------------------
# Layer 1 (Kid-Friendly): Synchronous All-In-One `JimuRobot`
# ---------------------------------------------------------------------------
class JimuRobot:
    """
    Kid-friendly synchronous interface for UBTECH JIMU Robots (no `async`/`await` needed!).

    Example:
        with JimuRobot() as bot:
            bot.eyes_color("cyan")
            bot.forward(80, seconds=1.5)
            bot.turn_right(70, seconds=0.6)
            bot.servo(1, angle=45, speed="slow")
            bot.stop()
    """

    def __init__(
        self,
        address: Optional[str] = None,
        left_motor: int = 1,
        right_motor: int = 2,
        invert_right: bool = False,
        drive_mode: str = "auto",  # "auto" | "dc" | "servo"
        debug: bool = False,
    ) -> None:
        self._address = address
        self._left_id = left_motor
        self._right_id = right_motor
        self._invert_right = invert_right
        self._drive_mode_pref = drive_mode
        self._debug = debug

        self._loop = asyncio.new_event_loop()
        self._thread = threading.Thread(target=self._loop.run_forever, daemon=True)
        self._thread.start()

        self.client = JimuClient(address=address, debug=debug)
        self.motors = MotorController(self.client, left_id=left_motor, right_id=right_motor)
        if invert_right:
            self.motors.configure(MotorConfig(motor_id=right_motor, inverted=True))
        self.servos_ctrl = ServoController(self.client)

        self.board_info: Optional[BoardInfo] = None
        self.device_type: str = ""
        self._effective_drive_mode: str = "dc"
        self._enabled_peripherals: set[int] = set()

    def _run(self, coro: Any) -> Any:
        fut = asyncio.run_coroutine_threadsafe(coro, self._loop)
        return fut.result()

    def connect(self) -> "JimuRobot":
        """Find and connect to the JIMU robot over Bluetooth."""
        async def _connect() -> None:
            await self.client.connect()
            try:
                self.device_type = await self.client.get_device_type()
            except Exception:
                self.device_type = ""
            try:
                await self.client.handshake()
                await asyncio.sleep(0.4)
            except Exception:
                pass
            try:
                self.board_info = await self.client.get_board_info()
            except Exception:
                self.board_info = BoardInfo()

            if self._drive_mode_pref == "auto":
                if self.board_info.motors:
                    self._effective_drive_mode = "dc"
                    if len(self.board_info.motors) >= 2:
                        self.motors.left_id = self.board_info.motors[0]
                        self.motors.right_id = self.board_info.motors[1]
                else:
                    self._effective_drive_mode = "servo"
            else:
                self._effective_drive_mode = self._drive_mode_pref

        self._run(_connect())
        return self

    def disconnect(self) -> None:
        """Safely stop all motors and disconnect."""
        try:
            if self.client.is_connected:
                self.stop()
                self._run(self.client.disconnect())
        finally:
            if self._loop.is_running():
                self._loop.call_soon_threadsafe(self._loop.stop)
            self._thread.join(timeout=1.5)

    def __enter__(self) -> "JimuRobot":
        return self.connect()

    def __exit__(self, exc_type, exc, tb) -> None:
        self.disconnect()

    # --- Friendly Driving ---

    def drive(self, left: float, right: float, seconds: Optional[float] = None) -> None:
        """
        Drive left & right wheels (`-100..+100` percentage-like scale!).
        Automatically uses DC motors if connected, or Servo wheel mode otherwise.
        If `seconds` is given, drives for that long and then stops automatically.
        """
        left = max(-100.0, min(100.0, float(left)))
        right = max(-100.0, min(100.0, float(right)))

        if self._effective_drive_mode == "dc":
            spd_l = (left / 100.0) * 150.0
            spd_r = (right / 100.0) * 150.0
            dur_ms = int(seconds * 1000) if seconds is not None else 4000
            self._run(
                self.motors.tank_drive(
                    spd_l, spd_r, duration_ms=min(6000, max(200, dur_ms)), continuous=(seconds is None)
                )
            )
            if seconds is not None:
                time.sleep(seconds)
                self.stop()
        else:
            s_l = int(round((left / 100.0) * 800))
            s_r = int(round((right / 100.0) * 800)) * (-1 if self._invert_right else 1)
            if s_l == s_r:
                self._run(self.client.rotate_servos([self._left_id, self._right_id], s_l))
            else:
                self._run(self.client.rotate_servos([self._left_id], s_l))
                self._run(self.client.rotate_servos([self._right_id], s_r))
            if seconds is not None:
                time.sleep(seconds)
                self.stop()

    def forward(self, speed: float = 70, seconds: Optional[float] = None) -> None:
        """Drive forward (speed 0..100)."""
        self.drive(abs(speed), abs(speed), seconds=seconds)

    def backward(self, speed: float = 70, seconds: Optional[float] = None) -> None:
        """Drive backward (speed 0..100)."""
        self.drive(-abs(speed), -abs(speed), seconds=seconds)

    def turn_left(self, speed: float = 65, seconds: Optional[float] = None) -> None:
        """Spin left in place (speed 0..100)."""
        self.drive(-abs(speed), abs(speed), seconds=seconds)

    def turn_right(self, speed: float = 65, seconds: Optional[float] = None) -> None:
        """Spin right in place (speed 0..100)."""
        self.drive(abs(speed), -abs(speed), seconds=seconds)

    def stop(self) -> None:
        """Immediately stop all DC motors and servos."""
        async def _stop() -> None:
            try:
                await self.motors.stop()
            except Exception:
                pass
            if self.board_info and self.board_info.servos:
                try:
                    await self.client.rotate_servos(self.board_info.servos, 0)
                except Exception:
                    pass
            try:
                await self.client.stop_servos()
            except Exception:
                pass

        self._run(_stop())

    # --- Friendly Servos ---

    def set_servo_limits(
        self, servo_id: int, min_deg: float = -90, max_deg: float = 90, trim_deg: float = 0, inverted: bool = False
    ) -> None:
        """Set safe angle limits for a servo so wires/arms never hit the frame."""
        self.servos_ctrl.configure(
            ServoConfig(servo_id=servo_id, min_deg=min_deg, max_deg=max_deg, trim_deg=trim_deg, inverted=inverted)
        )

    def servo(
        self, servo_id: int, angle: float, speed: Union[str, int] = "normal", wait: bool = True
    ) -> None:
        """Move one servo to `angle` (-120..+120 deg). `speed` can be 'slow', 'normal', 'fast', or ms."""
        dur = resolve_servo_duration(speed)
        self._run(self.servos_ctrl.move({servo_id: angle}, duration_ms=dur, wait=wait))

    def servos(
        self, angles: Dict[int, float], speed: Union[str, int] = "normal", wait: bool = True
    ) -> None:
        """Move multiple servos simultaneously: `bot.servos({1: 45, 2: -45}, speed='fast')`."""
        dur = resolve_servo_duration(speed)
        self._run(self.servos_ctrl.move(angles, duration_ms=dur, wait=wait))

    def center_servos(self, speed: Union[str, int] = "normal") -> None:
        """Move all connected servos smoothly to 0°."""
        ids = (self.board_info.servos if self.board_info and self.board_info.servos else [1, 2])
        self.servos({sid: 0.0 for sid in ids}, speed=speed, wait=True)

    def servo_spin(self, servo_id: int, speed: int = 400, seconds: Optional[float] = None) -> None:
        """Spin a single servo continuously (-1000..+1000)."""
        self._run(self.client.rotate_servos([servo_id], speed))
        if seconds is not None:
            time.sleep(seconds)
            self._run(self.client.rotate_servos([servo_id], 0))

    def servo_angle(self, servo_id: int, release: bool = True) -> float:
        """Read a servo's current angle in degrees (`release=True` lets you turn it by hand)."""
        res = self._run(self.servos_ctrl.read_angles([servo_id], power_down=release))
        return res.get(servo_id, 0.0)

    # --- Friendly LEDs, Sensors & Fun ---

    def eyes_color(self, color: Union[str, Tuple[int, int, int]], sensor_id: int = 1) -> None:
        """Set Ultrasonic ring or Eye LED color (e.g. 'cyan', 'red', 'green', 'off', or (R, G, B))."""
        async def _led() -> None:
            if self.board_info and self.board_info.eye_leds:
                if PeripheralType.LED not in self._enabled_peripherals:
                    await self.client.set_peripheral_enabled(PeripheralType.LED, self.board_info.eye_leds, True)
                    self._enabled_peripherals.add(PeripheralType.LED)
                await self.client.set_eye_led(self.board_info.eye_leds, color)
            else:
                if PeripheralType.ULTRASOUND not in self._enabled_peripherals:
                    await self.client.set_peripheral_enabled(PeripheralType.ULTRASOUND, [sensor_id], True)
                    self._enabled_peripherals.add(PeripheralType.ULTRASOUND)
                await self.client.set_ultrasonic_led(sensor_id, color)

        self._run(_led())

    def distance_cm(self, sensor_id: int = 1) -> Optional[float]:
        """Read distance in centimeters from the Ultrasonic sensor (None if out of range)."""
        async def _read() -> Optional[float]:
            if PeripheralType.ULTRASOUND not in self._enabled_peripherals:
                await self.client.set_peripheral_enabled(PeripheralType.ULTRASOUND, [sensor_id], True)
                self._enabled_peripherals.add(PeripheralType.ULTRASOUND)
            return await self.client.read_ultrasonic_cm(sensor_id)

        return self._run(_read())

    def battery_voltage(self) -> float:
        """Return mainboard battery voltage (V)."""
        info = self._run(self.client.get_board_info())
        self.board_info = info
        return info.battery_voltage

    def play_notes(
        self,
        notes: Sequence[Tuple[str, float]],
        servo_ids: Optional[Sequence[int]] = None,
    ) -> None:
        """Play a list of `(note_name, seconds)` tuples using servo motor whine!"""
        ids = list(servo_ids) if servo_ids else (
            self.board_info.servos if self.board_info and self.board_info.servos else [1, 2]
        )
        for note, dur in notes:
            spd = NOTE_SPEEDS.get(note, 0)
            if spd == 0:
                self._run(self.client.rotate_servos(ids, 0))
                time.sleep(dur)
            else:
                self._run(self.client.rotate_servos(ids, spd))
                time.sleep(max(0.05, dur - 0.05))
                self._run(self.client.rotate_servos(ids, 0))
                time.sleep(0.05)
        self._run(self.client.stop_servos())

    @staticmethod
    def wait(seconds: float) -> None:
        """Pause for `seconds` (kid-friendly alias for `time.sleep`)."""
        time.sleep(seconds)


# ---------------------------------------------------------------------------
# Built-in CLI Diagnostics
# ---------------------------------------------------------------------------
async def _cli() -> None:
    parser = argparse.ArgumentParser(description="UBTECH JIMU BLE Library CLI")
    parser.add_argument("--scan", action="store_true", help="Scan for nearby JIMU robots")
    parser.add_argument("--info", action="store_true", help="Connect and print BoardInfo & servo angles")
    parser.add_argument("--address", help="BLE address (auto-scans if omitted)")
    parser.add_argument("--debug", action="store_true", help="Print raw TX/RX hex frames")
    args = parser.parse_args()

    if args.scan:
        print("Scanning for JIMU BLE devices (5s)...")
        found = await JimuClient.scan(timeout=5.0)
        for d in found:
            print(f"  {d.name!r} -> {d.address}")
        if not found:
            print("  (none found)")
        return

    if args.info:
        async with JimuClient(address=args.address, debug=args.debug) as bot:
            print(f"Connected: {bot.address}")
            print(f"Device   : {await bot.get_device_type()!r}")
            try:
                await bot.handshake()
                await asyncio.sleep(0.4)
            except Exception:
                pass
            info = await bot.get_board_info()
            print(f"Firmware : {info.firmware_version}")
            print(f"Battery  : {info.battery_voltage:.1f}V (charging={info.is_charging})")
            print(f"Servos   : {info.servos}")
            print(f"DC Motors: {info.motors}")
            print(f"Other    : { {k.name: v for k, v in info.peripherals.items()} }")
            if info.servos:
                angles = await bot.read_servos_angles(info.servos, power_down=False)
                for a in angles:
                    print(f"  Servo #{a.servo_id}: {a.actual_deg:+.1f} deg (raw={a.actual_raw}, ok={a.success})")
        return

    parser.print_help()


if __name__ == "__main__":
    asyncio.run(_cli())
