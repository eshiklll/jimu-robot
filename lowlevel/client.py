"""
Original minimal low-level BLE client (`JimuRawClient`) with full transport fine-tuning.

Lets you override GATT UUIDs, write mode (`response=True/False`), write pacing interval,
keepalive interval (or disable keepalive), send raw arbitrary frames, and inspect raw RX bytes.
"""

from __future__ import annotations

import asyncio
import time
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple

from bleak import BleakClient, BleakScanner
from bleak.backends.device import BLEDevice

from .protocol import (
    HM10_CHAR_UUID,
    HM10_SERVICE_UUID,
    ISSC_NOTIFY_UUID,
    ISSC_SERVICE_UUID,
    ISSC_WRITE_ALT_UUID,
    ISSC_WRITE_UUID,
    BatteryInfo,
    BoardInfo,
    CMDCode,
    PacketParser,
    ServoAngleInfo,
    build_packet,
    encode_dc_motors_raw,
    encode_motor_id_mask,
    encode_servo_positions_raw,
    encode_servo_rotate,
    parse_battery_info,
    parse_board_info,
    parse_servo_angle,
)


def is_jimu_device_name(name: Optional[str]) -> bool:
    if not name:
        return False
    low = name.lower()
    return low.startswith("my_jimu_") or (low.startswith("jimu") and not low.startswith("jimuspk"))


class JimuRawClient:
    """Bare-metal async BLE client for fine-tuning every protocol and timing parameter."""

    def __init__(
        self,
        address: Optional[str] = None,
        *,
        service_uuid: Optional[str] = None,
        write_uuid: Optional[str] = None,
        notify_uuid: Optional[str] = None,
        write_with_response: Optional[bool] = None,
        min_write_interval: float = 0.035,
        keepalive_interval: Optional[float] = 1.0,
        debug: bool = False,
        on_raw_rx: Optional[Callable[[bytes], Any]] = None,
        on_packet: Optional[Callable[[int, bytes], Any]] = None,
    ) -> None:
        self.address = address
        self._custom_service_uuid = service_uuid
        self._custom_write_uuid = write_uuid
        self._custom_notify_uuid = notify_uuid
        self._custom_write_resp = write_with_response
        self.min_write_interval = min_write_interval
        self.keepalive_interval = keepalive_interval
        self.debug = debug
        self.on_raw_rx = on_raw_rx
        self.on_packet = on_packet

        self._client: Optional[BleakClient] = None
        self.write_uuid: Optional[str] = None
        self.notify_uuid: Optional[str] = None
        self.write_with_response: bool = False

        self.parser = PacketParser()
        self._cmd_lock = asyncio.Lock()
        self._last_write_ts = 0.0
        self._pending: Dict[int, asyncio.Future[bytes]] = {}
        self._keepalive_task: Optional[asyncio.Task] = None

    @property
    def is_connected(self) -> bool:
        return bool(self._client and self._client.is_connected)

    @staticmethod
    async def scan(timeout: float = 5.0, include_all: bool = False) -> List[BLEDevice]:
        devices = await BleakScanner.discover(timeout=timeout)
        if include_all:
            return list(devices)
        return [d for d in devices if is_jimu_device_name(d.name)]

    async def connect(self, scan_timeout: float = 6.0) -> str:
        target = self.address
        if not target:
            found = await self.scan(timeout=scan_timeout)
            if not found:
                raise RuntimeError("No JIMU robot found via BLE scan.")
            target = found[0].address
            self.address = target

        self._client = BleakClient(target)
        await self._client.connect()
        self._resolve_characteristics()
        await self._client.start_notify(self.notify_uuid, self._on_notify)
        if self.keepalive_interval and self.keepalive_interval > 0:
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
            if self.notify_uuid:
                try:
                    await self._client.stop_notify(self.notify_uuid)
                except Exception:
                    pass
            await self._client.disconnect()
        self._client = None

    async def __aenter__(self) -> "JimuRawClient":
        await self.connect()
        return self

    async def __aexit__(self, exc_type, exc, tb) -> None:
        await self.disconnect()

    def _resolve_characteristics(self) -> None:
        assert self._client is not None
        if self._custom_write_uuid and self._custom_notify_uuid:
            self.write_uuid = self._custom_write_uuid
            self.notify_uuid = self._custom_notify_uuid
            self.write_with_response = bool(self._custom_write_resp)
            return

        services = self._client.services
        svc_uuid = self._custom_service_uuid or ISSC_SERVICE_UUID
        svc = services.get_service(svc_uuid)
        if svc is not None:
            w = svc.get_characteristic(ISSC_WRITE_UUID) or svc.get_characteristic(ISSC_WRITE_ALT_UUID)
            n = svc.get_characteristic(ISSC_NOTIFY_UUID)
            if n is None:
                n = next((c for c in svc.characteristics if "notify" in c.properties), None)
            if w and n:
                self.write_uuid = w.uuid
                self.notify_uuid = n.uuid
                self.write_with_response = (
                    self._custom_write_resp
                    if self._custom_write_resp is not None
                    else ("write-without-response" not in w.properties)
                )
                return

        hm10 = services.get_service(HM10_SERVICE_UUID)
        if hm10 is not None:
            ch = hm10.get_characteristic(HM10_CHAR_UUID)
            if ch is not None:
                self.write_uuid = ch.uuid
                self.notify_uuid = ch.uuid
                self.write_with_response = (
                    self._custom_write_resp
                    if self._custom_write_resp is not None
                    else ("write-without-response" not in ch.properties)
                )
                return

        raise RuntimeError(f"UART service not found. Available: {[s.uuid for s in services]}")

    def _on_notify(self, _sender, data: bytearray) -> None:
        raw = bytes(data)
        if self.debug:
            print(f"[RAW RX] {raw.hex(' ')}")
        if self.on_raw_rx:
            self.on_raw_rx(raw)
        for cmd, payload in self.parser.feed(raw):
            if self.on_packet:
                self.on_packet(cmd, payload)
            fut = self._pending.pop(cmd, None)
            if fut and not fut.done():
                fut.set_result(payload)

    async def write_raw_frame(self, frame: bytes) -> None:
        """Write an exact raw byte frame to the BLE characteristic (respecting min_write_interval)."""
        assert self._client is not None and self.write_uuid is not None
        now = time.monotonic()
        wait = self.min_write_interval - (now - self._last_write_ts)
        if wait > 0:
            await asyncio.sleep(wait)
        if self.debug:
            print(f"[RAW TX] {frame.hex(' ')}")
        await self._client.write_gatt_char(self.write_uuid, frame, response=self.write_with_response)
        self._last_write_ts = time.monotonic()

    async def send_command(
        self,
        cmd: int,
        params: bytes = b"",
        *,
        timeout: float = 2.0,
        expect_reply: bool = True,
        pad_empty: bool = True,
    ) -> bytes:
        """Encode and send any JIMU command opcode + arbitrary payload bytes."""
        frame = build_packet(cmd, params, pad_empty=pad_empty)
        async with self._cmd_lock:
            if not expect_reply:
                await self.write_raw_frame(frame)
                return b""
            loop = asyncio.get_running_loop()
            fut: asyncio.Future[bytes] = loop.create_future()
            self._pending[cmd & 0xFF] = fut
            try:
                await self.write_raw_frame(frame)
                return await asyncio.wait_for(fut, timeout=timeout)
            finally:
                self._pending.pop(cmd & 0xFF, None)

    async def _keepalive_loop(self) -> None:
        assert self.keepalive_interval is not None
        while True:
            await asyncio.sleep(self.keepalive_interval)
            if not self.is_connected:
                break
            if time.monotonic() - self._last_write_ts >= self.keepalive_interval:
                try:
                    await self.send_command(CMDCode.KEEPALIVE, b"", expect_reply=False)
                except Exception:
                    pass

    # --- Direct Low-Level Command Wrappers ---

    async def read_device_type(self) -> str:
        resp = await self.send_command(CMDCode.READ_DEVICE_TYPE)
        return resp[1:].decode("utf-8", errors="replace").rstrip("\x00") if len(resp) > 1 and resp[0] == 0 else ""

    async def handshake(self) -> bytes:
        return await self.send_command(CMDCode.HAND_SHAKE)

    async def read_board_info(self, retries: int = 5, retry_delay: float = 0.8) -> BoardInfo:
        for _ in range(retries):
            resp = await self.send_command(CMDCode.READ_MOTHERBOARD)
            if len(resp) == 1 and resp[0] == 0xEE:
                await asyncio.sleep(retry_delay)
                continue
            return parse_board_info(resp)
        raise TimeoutError("Board remained in 0xEE state")

    async def read_battery(self) -> BatteryInfo:
        return parse_battery_info(await self.send_command(CMDCode.READ_POWER))

    async def send_dc_motors_raw(self, motor_params: Dict[int, Tuple[int, int]]) -> bytes:
        """Send 0x90 with explicit per-motor `(speed_int16, duration_ticks_100ms)`."""
        return await self.send_command(CMDCode.CTRL_MOTOR, encode_dc_motors_raw(motor_params))

    async def stop_motors(self, ids: Optional[Sequence[int]] = None) -> bytes:
        payload = encode_motor_id_mask(ids) if ids else b"\x00"
        return await self.send_command(CMDCode.STOP_MOTOR, payload)

    async def send_servos_raw(
        self, raw_positions: Dict[int, int], sport_time_byte: int = 20, tail_ms: int = 400
    ) -> bytes:
        """Send 0x09 with exact raw positions (0..240), speed byte, and tail_ms."""
        payload = encode_servo_positions_raw(raw_positions, sport_time_byte, tail_ms)
        return await self.send_command(CMDCode.SERVO_POSITION, payload)

    async def rotate_servos(self, ids: Sequence[int], speed: int) -> bytes:
        return await self.send_command(CMDCode.SERVO_TURN, encode_servo_rotate(ids, speed))

    async def read_servo_angle(self, servo_id: int, power_down: bool = True) -> ServoAngleInfo:
        resp = await self.send_command(CMDCode.SERVO_READ_BACK, bytes([servo_id, 1 if power_down else 0]))
        return parse_servo_angle(resp)
