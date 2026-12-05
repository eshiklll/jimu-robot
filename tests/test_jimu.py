"""Comprehensive unit tests for jimu.py (protocol, calibration, ramping, PID, faults)."""

import asyncio
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import jimu
from jimu import (
    CMDCode,
    MotorConfig,
    MotorController,
    PIDController,
    PacketParser,
    PeripheralType,
    ServoAngleInfo,
    ServoConfig,
    ServoController,
    build_packet,
    ease_value,
    encode_dc_motors,
    encode_servo_positions,
    encode_servo_rotate,
    parse_battery_info,
    parse_board_info,
    parse_fault_report,
    parse_servo_angle,
    resolve_color,
    resolve_servo_duration,
)


class MockJimuClient:
    """In-memory mock of JimuClient for testing MotorController & ServoController."""

    def __init__(self) -> None:
        self.is_connected = True
        self.motor_calls = []
        self.stop_motor_calls = []
        self.servo_calls = []
        self.mock_servo_raw = {1: 120, 2: 150}

    async def set_motors(self, speeds, duration_ms=1000):
        self.motor_calls.append((dict(speeds), duration_ms))

    async def stop_motors(self, ids=None):
        self.stop_motor_calls.append(list(ids) if ids else None)

    async def set_servos(self, angles, duration_ms=400, end_time_ms=0):
        self.servo_calls.append((dict(angles), duration_ms))

    async def read_servos_angles(self, ids, power_down=True):
        return [
            ServoAngleInfo(sid, True, self.mock_servo_raw.get(sid, 120), self.mock_servo_raw.get(sid, 120))
            for sid in ids
        ]

    async def stop_servos(self):
        pass


class TestProtocol(unittest.TestCase):
    def test_build_and_parse_packets(self):
        ka = build_packet(CMDCode.KEEPALIVE)
        self.assertEqual(ka, bytes.fromhex("fb bf 06 03 00 09 ed"))

        rb = build_packet(CMDCode.SERVO_READ_BACK, b"\x00\x00")
        self.assertEqual(rb, bytes.fromhex("fb bf 07 0b 00 00 12 ed"))

        # Test noisy prefix + fragmented + concatenated stream
        parser = PacketParser()
        noise = b"\x00\xFF\xFB\x01"  # bad header recovery
        stream = noise + ka + rb
        out = parser.feed(stream[:6]) + parser.feed(stream[6:12]) + parser.feed(stream[12:])
        self.assertEqual(out, [(0x03, b"\x00"), (0x0B, b"\x00\x00")])

    def test_real_hardware_board_info_capture(self):
        # Exact 0x08 payload captured live from S1JIMU / Jimu_b0.26
        raw_frame = bytes.fromhex(
            "fb bf 8a 08 4a 69 6d 75 5f 62 30 2e 32 36 49 00 00 00 03 00 "
            "00 00 00 41 16 51 01 00 00 00 00 04 " + "00 " * 105 + "a7 ed"
        )
        parser = PacketParser()
        pkts = parser.feed(raw_frame)
        self.assertEqual(len(pkts), 1)
        cmd, payload = pkts[0]
        self.assertEqual(cmd, CMDCode.READ_MOTHERBOARD)
        info = parse_board_info(payload)
        self.assertEqual(info.firmware_version, "Jimu_b0.26")
        self.assertAlmostEqual(info.battery_voltage, 7.3, places=1)
        self.assertFalse(info.is_charging)
        self.assertEqual(info.servos, [1, 2])

    def test_dc_motor_encoding(self):
        p1 = encode_dc_motors({1: 100}, duration_ms=2000)
        self.assertEqual(p1, bytes.fromhex("01 01 00 64 00 14"))
        p2 = encode_dc_motors({1: 100, 2: -100}, duration_ms=1500)
        self.assertEqual(p2, bytes.fromhex("01 03 ff 9c 00 0f 00 64 00 0f"))

    def test_servo_encoding_and_readback(self):
        pos = encode_servo_positions({1: 60, 2: 60}, duration_ms=400)
        self.assertEqual(pos, bytes.fromhex("00 00 00 03 b4 b4 14 01 90"))

        rot = encode_servo_rotate([1, 2], speed=400)
        self.assertEqual(rot, bytes.fromhex("02 01 02 01 01 90"))

        ang = parse_servo_angle(bytes([1, 0xAA, 0x00, 120, 0x00, 165]))
        self.assertTrue(ang.success)
        self.assertEqual(ang.target_deg, 0.0)
        self.assertEqual(ang.actual_deg, 45.0)

    def test_battery_and_fault_report(self):
        b = parse_battery_info(bytes([1, 0, 74, 85]))
        self.assertTrue(b.is_charger_plugged)
        self.assertFalse(b.is_charging_completed)
        self.assertEqual(b.percentage, 85.0)

        # Simulate 0x05 motor stall on ID 2 + overcurrent on ID 1
        payload = bytearray(29)
        payload[0] = 4  # motor_protect
        payload[4] = 0b00000010  # stall_protect: motor #2
        payload[12] = 0b00000001  # overcurrent_protect: motor #1
        fault = parse_fault_report(bytes(payload))
        self.assertIsNotNone(fault)
        self.assertEqual(fault.category, "motor_protect")
        self.assertEqual(fault.protections["stall_protect"], [2])
        self.assertEqual(fault.protections["overcurrent_protect"], [1])


class TestKidAndProAPIs(unittest.TestCase):
    def test_kid_friendly_helpers(self):
        self.assertEqual(resolve_color("cyan"), (0, 220, 255))
        self.assertEqual(resolve_color((300, -5, 128)), (255, 0, 128))
        self.assertEqual(resolve_servo_duration("slow"), 700)
        self.assertEqual(resolve_servo_duration(250), 250)
        with self.assertRaises(ValueError):
            resolve_color("ultraviolet_nonexistent")

    def test_motor_and_servo_configs(self):
        mc = MotorConfig(motor_id=2, inverted=True, scale=0.9, max_speed=120, deadband=10)
        self.assertEqual(mc.apply(5), 0)
        self.assertEqual(mc.apply(100), -90)
        self.assertEqual(mc.apply(200), -120)

        sc = ServoConfig(servo_id=1, min_deg=-60, max_deg=60, trim_deg=10, inverted=True)
        # Logical +40 -> inverted -40 + trim +10 = -30 hardware deg
        self.assertEqual(sc.to_hardware_deg(40), -30.0)
        # Clamped at max_deg=+60 -> -60 + 10 = -50
        self.assertEqual(sc.to_hardware_deg(100), -50.0)
        # Round-trip back to logical
        self.assertEqual(sc.from_hardware_deg(-30.0), 40.0)

    def test_pid_controller(self):
        pid = PIDController(kp=2.0, ki=0.5, kd=0.1, setpoint=30.0, output_limits=(-150, 150))
        out1 = pid.update(measurement=20.0, dt=0.1)  # error = +10 -> positive output
        self.assertGreater(out1, 20.0)
        out2 = pid.update(measurement=30.0, dt=0.1)  # reached target -> drops sharply
        self.assertLess(abs(out2), abs(out1))

    def test_pro_motor_and_servo_controllers(self):
        async def _run():
            mock = MockJimuClient()
            mc = MotorController(mock, left_id=1, right_id=2)
            mc.configure(MotorConfig(motor_id=2, inverted=True))

            await mc.arcade_drive(throttle=1.0, steering=0.0, max_speed=100)
            self.assertEqual(mock.motor_calls[-1][0], {1: 100, 2: -100})

            await mc.ramp_to({1: 0, 2: 0}, ramp_sec=0.05, steps=3, easing="smoothstep")
            self.assertEqual(mc.current_speeds[1], 0)
            self.assertEqual(mc.current_speeds[2], 0)

            sc = ServoController(mock)
            sc.configure(ServoConfig(servo_id=1, min_deg=-45, max_deg=45))
            await sc.move({1: 90, 2: -30}, duration_ms=200)
            # Servo 1 clamped to 45!
            self.assertEqual(mock.servo_calls[-1][0], {1: 45.0, 2: -30.0})

            pose = await sc.record_pose([1, 2])
            self.assertEqual(pose, {1: 0.0, 2: 30.0})
            self.assertEqual(len(sc.recorded_poses), 1)

        asyncio.run(_run())

    def test_easing_bounds(self):
        for kind in ("linear", "smoothstep", "ease_in_out"):
            self.assertAlmostEqual(ease_value(0.0, kind), 0.0)
            self.assertAlmostEqual(ease_value(0.5, kind), 0.5)
            self.assertAlmostEqual(ease_value(1.0, kind), 1.0)


class TestLowLevelSubmodule(unittest.TestCase):
    def test_lowlevel_raw_codecs(self):
        from lowlevel import (
            CMDCode as RawCMD,
            JimuRawClient,
            build_packet as raw_build,
            encode_dc_motors_raw,
            encode_servo_positions_raw,
        )

        self.assertIsNotNone(JimuRawClient)
        # Per-motor independent ticks: motor 1 (+120, 20 ticks), motor 2 (-90, 10 ticks)
        dc = encode_dc_motors_raw({1: (120, 20), 2: (-90, 10)})
        # Reversed ID order: motor 2 (-90=FFA6, 10=000A), motor 1 (+120=0078, 20=0014)
        self.assertEqual(dc, bytes.fromhex("01 03 ff a6 00 0a 00 78 00 14"))

        sv = encode_servo_positions_raw({1: 150, 2: 90}, sport_time_byte=10, tail_ms=200)
        self.assertEqual(sv, bytes.fromhex("00 00 00 03 96 5a 0a 00 c8"))

        # Test pad_empty=False for raw frame experimentation
        unpadded = raw_build(RawCMD.KEEPALIVE, b"", pad_empty=False)
        self.assertEqual(unpadded, bytes.fromhex("fb bf 05 03 08 ed"))


if __name__ == "__main__":
    unittest.main()
