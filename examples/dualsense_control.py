"""Control UBTECH JIMU Robot with a PS5 DualSense controller (with adaptive triggers!).

Controls:
  L2 (analog)   : Left DC motor forward (with adaptive trigger resistance)
  L1            : Left DC motor backward
  R2 (analog)   : Right DC motor forward (with adaptive trigger resistance)
  R1            : Right DC motor backward
  Left Stick Y  : Servo 1 (Angle mode -120..+120 deg, or Wheel mode)
  Right Stick Y : Servo 2 (Angle mode -120..+120 deg, or Wheel mode)
  Triangle      : Toggle sticks between Servo Angle (0x09) and Wheel (0x07) mode
  Cross (X)     : Emergency STOP all motors & servos
  Options       : Disconnect and exit
"""

from __future__ import annotations

import argparse
import asyncio
import time

import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from jimu import JimuClient
from dualsense_hid import DualSenseHID


async def main() -> None:
    parser = argparse.ArgumentParser(description="Drive JIMU Robot with PS5 DualSense")
    parser.add_argument("--address", help="BLE address of JIMU controller (auto-scans if omitted)")
    parser.add_argument("--left-motor", type=int, default=1, help="Left DC motor ID (default: 1)")
    parser.add_argument("--right-motor", type=int, default=2, help="Right DC motor ID (default: 2)")
    parser.add_argument("--invert-left", action="store_true", help="Invert left DC motor direction")
    parser.add_argument("--invert-right", action="store_true", help="Invert right DC motor direction")
    parser.add_argument("--max-dc-speed", type=int, default=140, help="Max DC motor speed (default: 140)")
    parser.add_argument("--reverse-speed", type=int, default=110, help="L1/R1 reverse speed (default: 110)")
    parser.add_argument("--trigger-force", type=int, default=180, help="Adaptive trigger force 0..255 (default: 180)")
    parser.add_argument("--stick-mode", choices=("angle", "wheel"), default="angle", help="Initial stick mode for servos")
    args = parser.parse_args()

    ds = DualSenseHID(deadzone=0.10)
    ds.open()
    conn_kind = "Bluetooth" if ds.is_bluetooth else "USB"
    print(f"[DualSense] Connected: {ds.product_name} ({conn_kind})")

    # Enable adaptive trigger resistance on both L2 and R2 (gas-pedal feel)
    ds.set_trigger_resistance(
        left_start=0x15,
        left_force=args.trigger_force,
        right_start=0x15,
        right_force=args.trigger_force,
        lightbar_rgb=(0, 200, 255),
    )
    print(f"[DualSense] Adaptive trigger resistance ENABLED (force={args.trigger_force}/255)")

    try:
        async with JimuClient(address=args.address) as bot:
            print(f"[JIMU] Connected to {bot.address}")
            try:
                await bot.handshake()
                await asyncio.sleep(0.4)
            except Exception:
                pass

            info = await bot.get_board_info()
            print(
                f"[JIMU] FW={info.firmware_version} Battery={info.battery_voltage:.1f}V "
                f"Servos={info.servos} DC_Motors={info.motors}"
            )

            left_id = info.motors[0] if len(info.motors) >= 1 else args.left_motor
            right_id = info.motors[1] if len(info.motors) >= 2 else args.right_motor
            servo1_id = info.servos[0] if len(info.servos) >= 1 else 1
            servo2_id = info.servos[1] if len(info.servos) >= 2 else 2

            print(
                f"\nReady! DC Left=#{left_id} (L2 fwd / L1 rev), DC Right=#{right_id} (R2 fwd / R1 rev)\n"
                f"Servos: Left Stick -> #{servo1_id}, Right Stick -> #{servo2_id} (mode={args.stick_mode})\n"
                f"Press Triangle to toggle stick mode, Cross to STOP, Options (or Ctrl+C) to exit.\n"
            )

            stick_mode = args.stick_mode
            prev_triangle = False
            prev_cross = False

            last_dc = (0, 0)
            last_dc_ts = 0.0
            last_servo = (0, 0)
            last_servo_ts = 0.0

            inv_l = -1 if args.invert_left else 1
            inv_r = -1 if args.invert_right else 1

            while True:
                st = ds.read_state()
                if st is None:
                    await asyncio.sleep(0.02)
                    continue

                if st.options:
                    print("[DualSense] Options pressed — exiting.")
                    break

                # Toggle stick mode on Triangle press
                if st.triangle and not prev_triangle:
                    stick_mode = "wheel" if stick_mode == "angle" else "angle"
                    rgb = (255, 140, 0) if stick_mode == "wheel" else (0, 200, 255)
                    ds.set_trigger_resistance(
                        left_start=0x15,
                        left_force=args.trigger_force,
                        right_start=0x15,
                        right_force=args.trigger_force,
                        lightbar_rgb=rgb,
                    )
                    print(f"[Mode] Servos stick mode -> {stick_mode.upper()}")
                prev_triangle = st.triangle

                # Emergency STOP on Cross
                if st.cross and not prev_cross:
                    print("[STOP] Emergency stop!")
                    await bot.stop_motors([left_id, right_id])
                    await bot.stop_servos()
                    last_dc = (0, 0)
                    last_servo = (0, 0)
                    await asyncio.sleep(0.1)
                prev_cross = st.cross

                now = time.monotonic()

                # --- 1. DC Motors: L1/L2 (left), R1/R2 (right) ---
                if st.l1:
                    spd_l = -args.reverse_speed
                elif st.l2 > 0.06:
                    spd_l = int(round(st.l2 * args.max_dc_speed))
                else:
                    spd_l = 0

                if st.r1:
                    spd_r = -args.reverse_speed
                elif st.r2 > 0.06:
                    spd_r = int(round(st.r2 * args.max_dc_speed))
                else:
                    spd_r = 0

                # Quantize slightly to avoid spamming BLE on tiny analog jitter
                spd_l = (spd_l // 10) * 10 * inv_l
                spd_r = (spd_r // 10) * 10 * inv_r
                cur_dc = (spd_l, spd_r)

                # Refresh every 2.0s while moving (DC motor timeout is max 6s)
                if cur_dc != last_dc or (cur_dc != (0, 0) and now - last_dc_ts > 2.0):
                    if cur_dc == (0, 0):
                        await bot.stop_motors([left_id, right_id])
                    else:
                        await bot.set_motors(
                            {left_id: spd_l, right_id: spd_r},
                            duration_ms=3000,
                        )
                    last_dc = cur_dc
                    last_dc_ts = now

                # --- 2. Servos: Left Stick Y -> Servo 1, Right Stick Y -> Servo 2 ---
                if stick_mode == "angle":
                    # Map -1..+1 -> -120..+120 deg (quantized to 5 deg steps)
                    ang1 = int(round((st.ly * 120) / 5.0)) * 5
                    ang2 = int(round((st.ry * 120) / 5.0)) * 5
                    cur_servo = (ang1, ang2)
                    if cur_servo != last_servo and now - last_servo_ts >= 0.12:
                        await bot.set_servos(
                            {servo1_id: ang1, servo2_id: ang2},
                            duration_ms=200,
                        )
                        last_servo = cur_servo
                        last_servo_ts = now
                else:
                    # Wheel mode: -1..+1 -> -800..+800
                    w1 = int(round((st.ly * 800) / 50.0)) * 50
                    w2 = int(round((st.ry * 800) / 50.0)) * 50
                    cur_servo = (w1, w2)
                    if cur_servo != last_servo and now - last_servo_ts >= 0.08:
                        if w1 == w2:
                            await bot.rotate_servos([servo1_id, servo2_id], w1)
                        else:
                            await bot.rotate_servos([servo1_id], w1)
                            await bot.rotate_servos([servo2_id], w2)
                        last_servo = cur_servo
                        last_servo_ts = now

                await asyncio.sleep(0.03)

            await bot.stop_motors([left_id, right_id])
            await bot.stop_servos()
    finally:
        ds.close()
        print("[DualSense] Triggers reset & closed.")


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        pass
