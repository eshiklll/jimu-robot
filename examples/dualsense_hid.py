"""Lightweight DualSense (PS5) HID driver with USB & Bluetooth adaptive triggers."""

from __future__ import annotations

import struct
import zlib
from dataclasses import dataclass
from typing import Optional

import hid

SONY_VID = 0x054C
DUALSENSE_PIDS = (0x0CE6, 0x0DF2)  # DualSense & DualSense Edge


@dataclass
class DualSenseState:
    lx: float = 0.0  # -1.0 .. +1.0 (right is +)
    ly: float = 0.0  # -1.0 .. +1.0 (up is +)
    rx: float = 0.0  # -1.0 .. +1.0 (right is +)
    ry: float = 0.0  # -1.0 .. +1.0 (up is +)
    l2: float = 0.0  # 0.0 .. 1.0
    r2: float = 0.0  # 0.0 .. 1.0
    l1: bool = False
    r1: bool = False
    cross: bool = False
    circle: bool = False
    square: bool = False
    triangle: bool = False
    options: bool = False
    ps: bool = False


def _norm_axis(val: int, deadzone: float = 0.08) -> float:
    f = (val - 128) / 127.0
    f = max(-1.0, min(1.0, f))
    return 0.0 if abs(f) < deadzone else f


class DualSenseHID:
    """Direct HID interface for PS5 DualSense supporting adaptive trigger resistance."""

    def __init__(self, deadzone: float = 0.08) -> None:
        self.deadzone = deadzone
        self._dev: Optional[hid.device] = None
        self.is_bluetooth: bool = False
        self.product_name: str = ""

    @staticmethod
    def find_device() -> Optional[dict]:
        for info in hid.enumerate(SONY_VID, 0):
            if info["product_id"] in DUALSENSE_PIDS:
                return info
        return None

    def open(self) -> None:
        info = self.find_device()
        if not info:
            raise RuntimeError(
                "DualSense controller not found! Connect it via USB-C or Bluetooth and try again."
            )
        self.product_name = info.get("product_string") or "DualSense"
        # On Windows, USB DualSense has interface_number >= 0 (usually 3); BT has -1.
        self.is_bluetooth = info.get("interface_number", -1) == -1
        dev = hid.device()
        dev.open_path(info["path"])
        dev.set_nonblocking(True)
        self._dev = dev

        # Over Bluetooth, reading feature report 0x05 switches DualSense into full 0x31 report mode
        # which enables adaptive triggers and LEDs.
        if self.is_bluetooth:
            try:
                dev.get_feature_report(0x05, 41)
            except Exception:
                pass

    def close(self) -> None:
        if self._dev is not None:
            try:
                self.set_trigger_resistance(left_force=0, right_force=0)
            except Exception:
                pass
            try:
                self._dev.close()
            except Exception:
                pass
            self._dev = None

    def read_state(self) -> Optional[DualSenseState]:
        """Drain queued HID reports and return the latest parsed DualSenseState."""
        assert self._dev is not None
        latest = None
        while True:
            data = self._dev.read(128)
            if not data:
                break
            latest = data

        if not latest:
            return None

        rid = latest[0]
        if rid == 0x01 and len(latest) >= 11:
            if len(latest) >= 64:
                # Full USB input report
                lx, ly, rx, ry = latest[1], latest[2], latest[3], latest[4]
                l2, r2 = latest[5], latest[6]
                b1, b2, b3 = latest[8], latest[9], latest[10]
            else:
                # Short Bluetooth input report (fallback)
                lx, ly, rx, ry = latest[1], latest[2], latest[3], latest[4]
                b1, b2, b3 = latest[5], latest[6], latest[7]
                l2, r2 = latest[8], latest[9]
        elif rid == 0x31 and len(latest) >= 12:
            # Full Bluetooth input report (offset +1 vs USB)
            self.is_bluetooth = True
            lx, ly, rx, ry = latest[2], latest[3], latest[4], latest[5]
            l2, r2 = latest[6], latest[7]
            b1, b2, b3 = latest[9], latest[10], latest[11]
        else:
            return None

        return DualSenseState(
            lx=_norm_axis(lx, self.deadzone),
            ly=-_norm_axis(ly, self.deadzone),  # up = positive
            rx=_norm_axis(rx, self.deadzone),
            ry=-_norm_axis(ry, self.deadzone),  # up = positive
            l2=l2 / 255.0,
            r2=r2 / 255.0,
            l1=bool(b2 & 0x01),
            r1=bool(b2 & 0x02),
            square=bool(b1 & 0x10),
            cross=bool(b1 & 0x20),
            circle=bool(b1 & 0x40),
            triangle=bool(b1 & 0x80),
            options=bool(b2 & 0x20),
            ps=bool(b3 & 0x01),
        )

    def set_trigger_resistance(
        self,
        left_start: int = 0x10,
        left_force: int = 0xB0,
        right_start: int = 0x10,
        right_force: int = 0xB0,
        lightbar_rgb: tuple[int, int, int] = (0, 180, 255),
    ) -> None:
        """
        Configure DualSense L2/R2 adaptive trigger continuous resistance (mode 0x01).
        Pass force=0 to disable resistance (mode 0x05 off).
        """
        assert self._dev is not None
        payload = bytearray(47)
        # valid_flag0: bit 2 = right trigger, bit 3 = left trigger
        payload[0] = 0x0C
        # valid_flag1: bit 2 = lightbar LED
        payload[1] = 0x04

        # Right trigger effect block (offset 10..20)
        if right_force > 0:
            payload[10] = 0x01  # Continuous resistance
            payload[11] = max(0, min(255, right_start))
            payload[12] = max(0, min(255, right_force))
        else:
            payload[10] = 0x05  # Off / reset

        # Left trigger effect block (offset 21..31)
        if left_force > 0:
            payload[21] = 0x01  # Continuous resistance
            payload[22] = max(0, min(255, left_start))
            payload[23] = max(0, min(255, left_force))
        else:
            payload[21] = 0x05  # Off / reset

        # Lightbar RGB (offset 44..46)
        payload[44] = max(0, min(255, lightbar_rgb[0]))
        payload[45] = max(0, min(255, lightbar_rgb[1]))
        payload[46] = max(0, min(255, lightbar_rgb[2]))

        if self.is_bluetooth:
            pkt = bytearray(78)
            pkt[0] = 0x31
            pkt[1] = 0x02
            pkt[2 : 2 + 47] = payload
            crc = zlib.crc32(b"\xA2" + bytes(pkt[:74])) & 0xFFFFFFFF
            struct.pack_into("<I", pkt, 74, crc)
            self._dev.write(bytes(pkt))
        else:
            pkt = bytes([0x02]) + bytes(payload)
            self._dev.write(pkt)
