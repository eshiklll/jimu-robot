"""
Low-level UBTECH JIMU wire protocol codecs (original modular architecture).

Exposes direct byte-level encoding/decoding with zero hidden clamping or abstraction,
matching the exact Dalvik bytecode of `com.ubtrobot.jimu.*` (`JIMU_3.9.6.75_.apk`).
"""

from __future__ import annotations

import struct
from dataclasses import dataclass, field
from enum import IntEnum
from typing import Dict, List, Optional, Sequence, Tuple

ISSC_SERVICE_UUID = "49535343-fe7d-4ae5-8fa9-9fafd205e455"
ISSC_WRITE_UUID = "49535343-8841-43f4-a8d4-ecbe34729bb3"
ISSC_WRITE_ALT_UUID = "49535343-aca3-481c-91ecd85e28a60318"
ISSC_NOTIFY_UUID = "49535343-1e4d-4bd9-ba61-23c647249616"

HM10_SERVICE_UUID = "0000ffe0-0000-1000-8000-00805f9b34fb"
HM10_CHAR_UUID = "0000ffe1-0000-1000-8000-00805f9b34fb"


class CMDCode(IntEnum):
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
    READ_SYSTEM_VERSION = 0x22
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
    CTRL_MOTOR = 0x90
    STOP_MOTOR = 0x91
    REPAIR_MOTOR_EXCEPTION = 0x92


class PeripheralType(IntEnum):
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


@dataclass
class BatteryInfo:
    voltage: float
    percentage: float
    is_charger_plugged: bool
    is_charging_completed: bool
    raw_payload: bytes = b""


@dataclass
class ServoAngleInfo:
    servo_id: int
    success: bool
    target_raw: int
    actual_raw: int
    raw_payload: bytes = b""

    @property
    def target_deg(self) -> float:
        return self.target_raw - 120.0

    @property
    def actual_deg(self) -> float:
        return self.actual_raw - 120.0


@dataclass
class BoardInfo:
    firmware_version: str = ""
    is_charging: bool = False
    battery_voltage: float = 0.0
    servos: List[int] = field(default_factory=list)
    error_servos: List[int] = field(default_factory=list)
    servo_firmware: str = ""
    version_error_servos: List[int] = field(default_factory=list)
    flash_size: int = 0
    peripherals: Dict[PeripheralType, List[int]] = field(default_factory=dict)
    raw_payload: bytes = b""

    @property
    def motors(self) -> List[int]:
        return self.peripherals.get(PeripheralType.MOTOR, [])


def build_packet(cmd: int, params: bytes = b"", pad_empty: bool = True) -> bytes:
    """
    Build a raw JIMU wire frame:
        [0xFB, 0xBF, LEN, CMD, ...PARAMS, CHECKSUM, 0xED]
    Set `pad_empty=False` only when testing non-standard 6-byte empty frames.
    """
    if not params and pad_empty:
        params = b"\x00"
    length = len(params) + 5
    body = bytes([length & 0xFF, cmd & 0xFF]) + params
    checksum = sum(body) & 0xFF
    return b"\xFB\xBF" + body + bytes([checksum, 0xED])


class PacketParser:
    """Exact byte-stream state-machine parser matching ProtocolPacket.b(B)."""

    def __init__(self) -> None:
        self._state = 0
        self._buf = bytearray()
        self._length = 0
        self._cmd = 0
        self._remaining = 0

    def reset(self) -> None:
        self._state = 0
        self._buf.clear()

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
    if len(payload) < 10:
        raise ValueError(f"BoardInfo payload too short ({len(payload)}B): {payload.hex()}")
    info = BoardInfo(raw_payload=payload)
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
    info.version_error_servos = _decode_bitmask_32(payload[23:27])
    if len(payload) < 28:
        return info
    info.flash_size = payload[27]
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
    if len(payload) < 4:
        raise ValueError(f"BatteryInfo payload too short: {payload.hex()}")
    return BatteryInfo(
        is_charger_plugged=payload[0] != 0,
        is_charging_completed=payload[1] == 1,
        voltage=float(payload[2]),
        percentage=min(100.0, float(payload[3])),
        raw_payload=payload,
    )


def parse_servo_angle(payload: bytes) -> ServoAngleInfo:
    if len(payload) < 6:
        raise ValueError(f"ServoAngle payload too short ({len(payload)}B): {payload.hex()}")
    return ServoAngleInfo(
        servo_id=payload[0],
        success=payload[1] == 0xAA,
        target_raw=(payload[2] << 8) | payload[3],
        actual_raw=(payload[4] << 8) | payload[5],
        raw_payload=payload,
    )


def encode_motor_id_mask(ids: Sequence[int]) -> bytes:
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


def encode_dc_motors_raw(motor_params: Dict[int, Tuple[int, int]]) -> bytes:
    """
    Fine-grained 0x90 Ctrl_Motor encoder with per-motor `(speed_int16, duration_ticks_100ms)`.
    Example: `{1: (100, 20), 2: (-80, 15)}` -> motor 1 @ +100 for 2.0s, motor 2 @ -80 for 1.5s.
    """
    if not motor_params:
        raise ValueError("motor_params must not be empty")
    sorted_ids = sorted(motor_params.keys())
    payload = bytearray(encode_motor_id_mask(sorted_ids))
    for mid in reversed(sorted_ids):
        speed, ticks = motor_params[mid]
        payload += struct.pack(">hH", int(speed), int(ticks) & 0xFFFF)
    return bytes(payload)


def encode_servo_bitmask(ids: Sequence[int]) -> bytes:
    mask = 0
    for sid in ids:
        if not (1 <= sid <= 32):
            raise ValueError(f"Servo ID must be in 1..32, got {sid}")
        mask |= 1 << (sid - 1)
    return struct.pack(">I", mask)


def encode_servo_positions_raw(
    raw_positions: Dict[int, int],
    sport_time_byte: int = 20,
    tail_ms: int = 400,
) -> bytes:
    """
    Fine-grained 0x09 Ctrl_Action encoder using raw servo bytes directly:
      - `raw_positions`: `{servo_id: raw_pos (0..240, center=120)}`
      - `sport_time_byte`: raw speed byte (typically `duration_ms // 20`)
      - `tail_ms`: 16-bit big-endian tail value (`sportTime + endTime`)
    """
    if not raw_positions:
        raise ValueError("raw_positions must not be empty")
    sorted_ids = sorted(raw_positions.keys())
    payload = bytearray(encode_servo_bitmask(sorted_ids))
    for sid in sorted_ids:
        payload.append(int(raw_positions[sid]) & 0xFF)
    payload.append(int(sport_time_byte) & 0xFF)
    payload += struct.pack(">H", int(tail_ms) & 0xFFFF)
    return bytes(payload)


def encode_servo_rotate(ids: Sequence[int], speed: int) -> bytes:
    if not ids:
        raise ValueError("ids must not be empty")
    direction = 1 if speed > 0 else (2 if speed < 0 else 0)
    abs_speed = min(0xFFFF, abs(int(speed)))
    return bytes([len(ids), *ids, direction, (abs_speed >> 8) & 0xFF, abs_speed & 0xFF])
