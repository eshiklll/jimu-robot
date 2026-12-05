# `lowlevel/` — Bare-Metal Modular JIMU BLE API

This submodule preserves the **original minimal two-file architecture** (`protocol.py` + `client.py`) with zero high-level abstraction, designed for protocol research and maximum fine-tuning.

## What You Can Fine-Tune Here

- **BLE transport overrides:** custom `service_uuid`, `write_uuid`, `notify_uuid`, `write_with_response=True/False`, exact `min_write_interval`, and `keepalive_interval=None` (disable heartbeat completely).
- **Raw wire frames:** `write_raw_frame(b"\xFB\xBF...")`, `send_command(cmd, params, pad_empty=...)`, and `on_raw_rx` callback for sniffing raw BLE notifications.
- **Per-motor independent durations (`0x90`):** pass `{motor_id: (speed_int16, ticks_100ms)}` directly to `send_dc_motors_raw()` — e.g. run motor `#1` for `2.0s` while motor `#2` runs for `0.8s` in a single packet!
- **Raw servo bytes (`0x09`):** pass raw `0..240` positions, raw `sport_time_byte` (`duration // 20`), and raw 16-bit `tail_ms` directly to `send_servos_raw()` with zero clamping.
- **Full raw payloads preserved:** `BoardInfo.raw_payload`, `BatteryInfo.raw_payload`, and `ServoAngleInfo.raw_payload` retain the exact unparsed bytes from the controller.

## Example

```python
import asyncio
from lowlevel import JimuRawClient, CMDCode

async def main():
    async with JimuRawClient(
        min_write_interval=0.025,
        keepalive_interval=0.5,
        debug=True,
        on_raw_rx=lambda raw: print("RX bytes:", raw.hex(" ")),
    ) as bot:
        info = await bot.read_board_info()
        print("Raw 0x08 payload length:", len(info.raw_payload))

        # Per-motor independent speed & 100ms ticks in ONE 0x90 frame:
        # Motor 1: +120 for 2.0s (20 ticks), Motor 2: -90 for 1.0s (10 ticks)
        await bot.send_dc_motors_raw({1: (120, 20), 2: (-90, 10)})

        # Raw 0x09 servo positions (120 = center 0 deg), sport_byte=10 (200ms), tail=200ms
        await bot.send_servos_raw({1: 150, 2: 90}, sport_time_byte=10, tail_ms=200)

        # Send any arbitrary opcode directly (e.g. 0x2C Read_MCU_ID)
        mcu = await bot.send_command(CMDCode.READ_MCU_ID)
        print("MCU ID raw:", mcu.hex())

asyncio.run(main())
```
