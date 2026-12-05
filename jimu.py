"""
jimu.py — Standalone Single-File Python BLE Library for UBTECH JIMU Robots.

Reverse-engineered directly from the official Android APK (`JIMU_3.9.6.75_.apk`:
Dalvik bytecode in `classes2.dex` -> `com.ubtrobot.jimu.*` and Unity IL2CPP v24
`global-metadata.dat`) and verified on real hardware (BuilderBots Overdrive /
`S1JIMU` / firmware `Jimu_b0.26`, DC Motors + Servos).

Dependency:
    pip install bleak

Quick start:
    import asyncio
    from jimu import JimuClient

    async def main():
        async with JimuClient() as bot:
            await bot.handshake()
            info = await bot.get_board_info()
            print(info)
            await bot.set_servos({1: 45, 2: -45}, duration_ms=400)
            await bot.set_motors({1: 100, 2: 100}, duration_ms=1000)

    asyncio.run(main())

CLI usage:
    python jimu.py --scan
    python jimu.py --info
"""

from __future__ import annotations

import argparse
import asyncio
import struct
import time
from dataclasses import dataclass, field
from enum import IntEnum
from typing import Dict, List, Optional, Tuple

from bleak import BleakClient, BleakScanner
from bleak.backends.device import BLEDevice

__version__ = "0.1.0"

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

# Classic Bluetooth SPP UUID (older controllers)
SPP_UUID = "00001101-0000-1000-8000-00805F9B34FB"


# ---------------------------------------------------------------------------
# Protocol Enums (extracted from Unity global-metadata.dat & classes2.dex)
# ---------------------------------------------------------------------------
class CMDCode(IntEnum):
    """Complete 55-opcode JIMU protocol command table (CMDCode enum)."""

    HAND_SHAKE = 0x01
    CHANGE_NAME = 0x02
    KEEPALIVE = 0x03  # Sent periodically by BleManager.run()
    SELF_CHECK = 0x05
    SERVO_TURN = 0x07  # DuoJi_Turn (continuous wheel rotation)
    READ_MOTHERBOARD = 0x08  # Read_Motherboard_Data (BoardInfo)
    SERVO_POSITION = 0x09  # Ctrl_Action (angle positioning)
    SERVO_READ_BACK = 0x0B  # Read_Back (read angle / release torque)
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
    READ_POWER = 0x27  # Read_System_Power (BatteryInfo)
    READ_ALL_FLASH = 0x28
    WHILE_ALL_ACTION = 0x29
    WRITE_IC_FLASH = 0x2A
    READ_IC_FLASH = 0x2B  # Serial number (param=0x07)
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
    SEND_SENSOR_DATA = 0x78  # Eye LED animations
    SEND_LIGHT_DATA = 0x79  # Eye LED & Ultrasonic RGB LED color
    SEND_RGB_LIGHT_DATA = 0x7C
    READ_SENSOR_DATA_OTHER = 0x7E  # Ultrasonic / IR / Color / Gyro / Touch
    CTRL_SENSOR_LED = 0x7F
    SENSOR_UPDATE_START = 0x80
    SENSOR_UPDATE_WRITE = 0x81
    SENSOR_UPDATE_STOP = 0x82
    SENSOR_UPDATE_FINISH = 0x83
    CTRL_MOTOR = 0x90  # DC Motor speed + duration
    STOP_MOTOR = 0x91  # DC Motor stop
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


# 1-based 7-byte peripheral block order inside 0x08 BoardInfo payload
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
# Data Models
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
    def color_sensors(self) -> List[int]:
        return self.peripherals.get(PeripheralType.COLOR, [])


# ---------------------------------------------------------------------------
# Framing & Codecs (matching ProtocolPacket, BoardInfo, MotorManager, ServoManager)
# ---------------------------------------------------------------------------
def build_packet(cmd: int, params: bytes = b"") -> bytes:
    """
    Build a JIMU wire frame:
        [0xFB, 0xBF, LEN, CMD, ...PARAMS, CHECKSUM, 0xED]
    When params is empty, ProtocolPacket.b() inserts a single 0x00 byte (LEN = 0x06).
    """
    if not params:
        params = b"\x00"
    length = len(params) + 5  # total_frame_len - 1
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


def encode_motor_id_mask(ids: List[int]) -> bytes:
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
    ticks = max(0, min(0xFFFF, duration_ms // 100))
    payload = bytearray(mask_bytes)
    for mid in reversed(sorted_ids):
        speed = max(-32768, min(32767, int(motor_speeds[mid])))
        payload += struct.pack(">hH", speed, ticks)
    return bytes(payload)


def encode_servo_bitmask(ids: List[int]) -> bytes:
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
    sport_byte = max(1, min(255, duration_ms // 20))
    total_ms = max(0, min(0xFFFF, duration_ms + end_time_ms))
    payload.append(sport_byte)
    payload += struct.pack(">H", total_ms)
    return bytes(payload)


def encode_servo_rotate(ids: List[int], speed: int) -> bytes:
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
# Async BLE Client
# ---------------------------------------------------------------------------
class JimuClient:
    """High-level async BLE client for UBTECH JIMU robots."""

    def __init__(
        self,
        address: Optional[str] = None,
        min_write_interval: float = 0.035,
        keepalive_interval: float = 1.0,
        debug: bool = False,
    ) -> None:
        self.address = address
        self.min_write_interval = min_write_interval
        self.keepalive_interval = keepalive_interval
        self.debug = debug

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
                    "No JIMU robot found via BLE scan. Ensure the controller is powered on "
                    "and disconnected from any phone."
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
        raise RuntimeError(f"JIMU UART service not found. Available services: {avail}")

    def _on_notify(self, _sender, data: bytearray) -> None:
        if self.debug:
            print(f"[JIMU RX] {bytes(data).hex(' ')}")
        for cmd, payload in self._parser.feed(bytes(data)):
            fut = self._pending.pop(cmd, None)
            if fut and not fut.done():
                fut.set_result(payload)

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
        """Initiate Jimu2 bus scan (0x01)."""
        return await self.send_command(CMDCode.HAND_SHAKE)

    async def get_board_info(self, retries: int = 5, retry_delay: float = 0.8) -> BoardInfo:
        """Read 0x08 BoardInfo (retries automatically if board replies 0xEE initing)."""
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

    # --- DC Motors (0x90 / 0x91 / 0x92) ---

    async def set_motors(self, motor_speeds: Dict[int, int], duration_ms: int = 1000) -> None:
        """Drive one or more DC motors simultaneously (speed: -150..+150, duration_ms: <=6000)."""
        payload = encode_dc_motors(motor_speeds, duration_ms=duration_ms)
        resp = await self.send_command(CMDCode.CTRL_MOTOR, payload)
        if resp and resp[0] != 0:
            raise RuntimeError(f"Ctrl_Motor (0x90) error {resp[0]} ({resp.hex()})")

    async def stop_motors(self, ids: Optional[List[int]] = None) -> None:
        """Stop DC motors via 0x91 Stop_Motor (with 0x90 speed=0 fallback)."""
        if ids:
            try:
                await self.send_command(CMDCode.STOP_MOTOR, encode_motor_id_mask(ids))
            except Exception:
                await self.set_motors({mid: 0 for mid in ids}, duration_ms=100)
        else:
            await self.send_command(CMDCode.STOP_MOTOR, b"\x00")

    async def repair_motors(self) -> None:
        """Clear DC motor protection fault (0x92)."""
        await self.send_command(CMDCode.REPAIR_MOTOR_EXCEPTION)

    # --- Servos (0x09 / 0x07 / 0x0B / 0x3B) ---

    async def set_servos(
        self,
        servo_angles_deg: Dict[int, float],
        duration_ms: int = 400,
        end_time_ms: int = 0,
    ) -> None:
        """Move servos to angles in degrees (-120..+120, 0 = center) via 0x09."""
        payload = encode_servo_positions(servo_angles_deg, duration_ms, end_time_ms)
        resp = await self.send_command(CMDCode.SERVO_POSITION, payload)
        if resp and resp[0] != 0:
            raise RuntimeError(f"Servo_Position (0x09) error {resp[0]}")

    async def rotate_servos(self, ids: List[int], speed: int) -> None:
        """Continuous wheel-mode rotation for servos via 0x07 (speed: -1000..+1000, 0=stop)."""
        payload = encode_servo_rotate(ids, speed)
        resp = await self.send_command(CMDCode.SERVO_TURN, payload)
        if resp and resp[0] != 0:
            raise RuntimeError(f"Servo_Turn (0x07) error {resp[0]}")

    async def read_servo_angle(self, servo_id: int, power_down: bool = True) -> ServoAngleInfo:
        """Read a single servo's current angle via 0x0B Read_Back."""
        if not (1 <= servo_id <= 32):
            raise ValueError(f"Servo ID must be in 1..32, got {servo_id}")
        resp = await self.send_command(
            CMDCode.SERVO_READ_BACK, bytes([servo_id, 1 if power_down else 0])
        )
        return parse_servo_angle(resp)

    async def read_servos_angles(
        self, servo_ids: List[int], power_down: bool = True
    ) -> List[ServoAngleInfo]:
        """Read angles for multiple servos sequentially."""
        return [await self.read_servo_angle(sid, power_down=power_down) for sid in servo_ids]

    async def stop_servos(self) -> None:
        """Release holding torque on all servos (0x0B 00 00)."""
        await self.send_command(CMDCode.SERVO_READ_BACK, b"\x00\x00", expect_reply=False)

    async def repair_servos(self) -> None:
        """Clear servo protection fault (0x3B)."""
        await self.send_command(CMDCode.REPAIR_SERVO_EXCEPTION)

    # --- Peripherals, Sensors & LEDs (0x71 / 0x7E / 0x79) ---

    async def set_peripheral_enabled(
        self, peripheral_type: int, ids: List[int], enabled: bool = True
    ) -> int:
        """
        Enable or disable a peripheral group via 0x71 Set_Sensor_IO_State.
        Note: protocol flag is inverted (0x00 = enable, 0x01 = disable).
        """
        mask = 0
        for pid in ids:
            mask |= 1 << (pid - 1)
        state_byte = 0x00 if enabled else 0x01
        resp = await self.send_command(
            CMDCode.SET_SENSOR_IO_STATE, bytes([peripheral_type & 0xFF, mask & 0xFF, state_byte])
        )
        return resp[2] if len(resp) >= 3 else -1

    async def read_ultrasonic_cm(self, sensor_id: int = 1) -> Optional[float]:
        """Read distance in cm from an Ultrasonic sensor via 0x7E (None if out of range)."""
        resp = await self.send_command(
            CMDCode.READ_SENSOR_DATA_OTHER, bytes([0x01, PeripheralType.ULTRASOUND, sensor_id])
        )
        # Expected: [totalFrame, nowFrame, count, type(0x06), 0x00, id, val_hi, val_lo]
        if len(resp) >= 8 and resp[3] == PeripheralType.ULTRASOUND:
            raw = (resp[6] << 8) | resp[7]
            return None if raw == 0 else raw / 10.0
        return None

    async def set_ultrasonic_led(
        self, sensor_id: int, r: int, g: int, b: int, brightness: int = 1
    ) -> None:
        """Set Ultrasonic sensor RGB ring color via 0x79 Send_Light_Data."""
        params = bytes([
            PeripheralType.ULTRASOUND,
            sensor_id & 0xFF,
            r & 0xFF,
            g & 0xFF,
            b & 0xFF,
            brightness & 0xFF,
            0x00,
            0xFF,
            0xFF,
        ])
        await self.send_command(CMDCode.SEND_LIGHT_DATA, params, expect_reply=False)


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
