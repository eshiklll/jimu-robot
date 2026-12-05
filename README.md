# jimu-robot

Ultimate **single-file Python BLE library** ([`jimu.py`](jimu.py)) and complete Bluetooth Low Energy protocol reverse-engineering documentation for **UBTECH JIMU Robots** (verified on **BuilderBots Overdrive / `S1JIMU` / firmware `Jimu_b0.26`** with DC motors and servos).

Designed with **three clean tiers** (`pip install bleak`):

- **Tier 1 — Kid-Friendly Sync API (`jimu.JimuRobot`)** — Zero `async`/`await`, plain English commands (`forward`, `turn_right`, `servo`, `eyes_color("cyan")`, `distance_cm`, `play_notes`), auto-detects DC vs Servo drive, safe auto-stop on exit.
- **Tier 2 — Pro Async Robotics API (`jimu.JimuClient`, `MotorController`, `ServoController`, `PIDController`)** — Per-motor/per-servo calibration & safety limits (`MotorConfig`, `ServoConfig`), smooth S-curve velocity ramping (`ramp_to`), continuous DC motor keepalive (no 6-second hardware timeout!), Arcade & Tank drive, eased multi-keyframe trajectories, Teach & Playback (`0x0B`), real-time `0x05` fault reports (`FaultReport`), and built-in `PIDController`.
- **Tier 3 — Bare-Metal Low-Level Submodule ([`lowlevel/`](lowlevel/README.md))** — Preserves the original minimal two-file architecture (`lowlevel/protocol.py` + `lowlevel/client.py`) with maximum wire-level fine-tuning: custom GATT UUIDs, write mode, pacing/keepalive overrides, per-motor independent ticks (`0x90`), raw `0..240` servo bytes (`0x09`), raw frame sending, and raw RX notification sniffing.

---

## 1. Kid-Friendly Quick Start (Zero `async`/`await`)

```bash
pip install bleak
python jimu.py --scan
python jimu.py --info
```

```python
from jimu import JimuRobot

with JimuRobot() as bot:
    bot.eyes_color("cyan")               # Named colors: red, green, blue, cyan, yellow, purple...
    bot.forward(speed=75, seconds=1.5)   # Auto-uses DC motors or servo wheels!
    bot.turn_right(speed=65, seconds=0.6)
    bot.servo(1, angle=45, speed="slow") # Speed presets: very_slow, slow, normal, fast, instant
    print("Servo #1 angle:", bot.servo_angle(1), "°")
    print("Distance:", bot.distance_cm(), "cm")
    bot.stop()
```

---

## 2. Pro Motor & Servo Control API (`async`)

```python
import asyncio
from jimu import JimuClient, MotorConfig, MotorController, ServoConfig, ServoController, PIDController

async def main():
    async with JimuClient(on_fault=lambda f: print("FAULT:", f)) as client:
        await client.handshake()
        info = await client.get_board_info()

        # Calibrated DC motors: invert right wheel, fix 5% drift, smooth S-curve ramp & soft brake
        motors = MotorController(client, left_id=1, right_id=2)
        motors.configure(MotorConfig(motor_id=2, inverted=True, scale=0.95, max_speed=140))
        await motors.ramp_to({1: 110, 2: 110}, ramp_sec=0.8, easing="ease_in_out", continuous=True)
        await asyncio.sleep(2.0)
        await motors.stop(brake_ramp_sec=0.5)

        # Wire-safe servo limits + zero-point trim + smooth eased trajectory
        servos = ServoController(client)
        servos.configure(ServoConfig(servo_id=1, min_deg=-75, max_deg=75, trim_deg=0))
        servos.configure(ServoConfig(servo_id=2, min_deg=-45, max_deg=45, trim_deg=0))
        await servos.play_trajectory([({1: 60, 2: 25}, 1.0), ({1: 0, 2: 0}, 0.8)], easing="smoothstep")

asyncio.run(main())
```

---

## Included Submodules, Examples & Tests

| Path | Description |
| --- | --- |
| [`jimu.py`](jimu.py) | Standalone single-file library (Tier 1 Kid-Friendly + Tier 2 Pro API + CLI) |
| [`lowlevel/`](lowlevel/README.md) | Tier 3 original modular low-level library (`protocol.py` + `client.py`) for bare-metal fine-tuning |
| [`examples/kids_quickstart.py`](examples/kids_quickstart.py) | 10-line kid-friendly synchronous quickstart (`JimuRobot`) |
| [`examples/pro_motor_control.py`](examples/pro_motor_control.py) | Calibrated ramping, continuous DC drive, safe servo trajectories & PID |
| [`examples/web_controller.py`](examples/web_controller.py) | Local Web UI: live `0x0B` SVG angle gauges + Teach & Playback + 2D Camera Pan/Tilt pad + WASD/DC drive |
| [`examples/dualsense_control.py`](examples/dualsense_control.py) | PS5 DualSense tank drive with **adaptive trigger resistance** (L2/R2) + stick servo control |
| [`examples/play_melody.py`](examples/play_melody.py) | Play the Imperial March melody using JIMU servo motor whine |
| [`tests/test_jimu.py`](tests/test_jimu.py) | Unit tests (`python -m unittest discover -s tests -v`) including real hardware frame captures |

---

## How the Protocol Was Reverse-Engineered (`JIMU_3.9.6.75_.apk`)

Everything in `jimu.py` was reverse-engineered directly from the official Android app **`JIMU_3.9.6.75_.apk`** using pure Python (no Java/JADX/Ghidra required!).

### Step 1: Unpacking & Architecture Discovery

Inspecting the APK archive (`zipfile`) revealed two completely complementary layers:

1. **Android Java/Dalvik layer (`classes.dex` — 8.5 MB, `classes2.dex` — 3.3 MB):**
   - `classes2.dex` contains the **unobfuscated** UBTECH Bluetooth & Robot SDK under `com.ubtrobot.jimu.*` (63 classes):
     - `bluetooth.ble.BleClientHandler` & `BleManager` — GATT UUIDs, `writeWithoutResponse`, keepalive timer
     - `bluetooth.JimuBluetoothManager` — BLE device name filter
     - `bluetooth.base.ProtocolPacket` — exact wire framing, checksum algorithm, and byte-by-byte state machine
     - `robotapi.DeviceManager` & `BoardInfo` — `0x01`, `0x08`, `0x27`, `0x2B`, `0x2C`, `0x36`
     - `robotapi.MotorManager` & `ServoManager` — `0x90`, `0x92`, `0x09`, `0x07`, `0x0B`, `0x0C`, `0x3B`, `0x74`
     - `robotapi.SensorManager`, `PeripheralType`, `GlobalExceptionUtil` — `0x71`, `0x72`, `0x05`
2. **Unity IL2CPP layer (`libil2cpp.so` + `assets/bin/Data/Managed/Metadata/global-metadata.dat` — 5.0 MB):**
   - Blockly, sensors (`0x7E`), LEDs (`0x78`/`0x79`/`0x7C`/`0x7F`), and `Stop_Motor` (`0x91`) live in the Unity C# bridge.
   - `global-metadata.dat` is **unencrypted IL2CPP v24** (`magic = 0xFAB11BAF`, `version = 24`, `TypeDef size = 100`, 4,593 types).

### Step 2: Disassembling Dalvik Bytecode & Parsing IL2CPP Metadata in Python

1. **Custom Python Dalvik disassembler:** Parsed the DEX header, string/type/proto/field/method tables, `class_data_item`, and Dalvik opcodes directly from `classes2.dex`. This recovered exact byte-level encoding for `ProtocolPacket.b()`, `BoardInfo.a([B)`, `MotorManager.b([I,[I,[I)`, `ServoManager.a(...)`, `ServoManager.b(I,Z)`, and `BleClientHandler`.
2. **IL2CPP v24 metadata parser:** Parsed `typeDefinitions`, `fields`, and `fieldDefaultValues` from `global-metadata.dat` to extract:
   - The complete **`CMDCode` enum (all 55 opcodes)** with their exact names and numeric byte values;
   - `TopologyPartType`, `RgbLightControlType`, and all `*Msg` / `*Ack` packet structures (`ColorSensorAckData`, `SelfCheckDjErrorAck`, `SendRgbLightDataMsg`, `ReadSensorDataOtherMsgAck`, `StopMotorMsg`, etc.).

### Step 3: Live Hardware Verification

Tested live over Windows BLE (`bleak 3.1.0`) against a real JIMU controller (`My_Jimu_FFFF`, `S1JIMU`, firmware `Jimu_b0.26`):

```text
Found JIMU: name='My_Jimu_FFFF' addr=FF:FF:FF:FF:FF:FF uuids=['49535343-fe7d-4ae5-8fa9-9fafd205e455']
[JIMU TX] fb bf 06 36 00 3c ed                       # 0x36 Read_Device_Type
[JIMU RX] fb bf 0c 36 00 53 31 4a 49 4d 55 fb ed     # -> 'S1JIMU'
[JIMU TX] fb bf 06 01 00 07 ed                       # 0x01 Hand_Shake
[JIMU RX] fb bf 0a 01 4a 49 4d 55 32 72 ed           # -> 'JIMU2'
[JIMU TX] fb bf 06 08 00 0e ed                       # 0x08 Read_Motherboard_Data (138 bytes across 7 notifications)
-> Firmware: 'Jimu_b0.26' | Battery: 7.3V | Servos: [1, 2] | DC Motors: [1, 2]
[JIMU TX] fb bf 0e 09 00 00 00 03 b4 b4 14 01 90 27 ed  # 0x09 Move servos [1, 2] to +60 deg
[JIMU RX] fb bf 06 09 00 0f ed                          # ACK 0x00
[JIMU TX] fb bf 0b 07 02 01 02 01 01 90 a9 ed           # 0x07 Rotate servos [1, 2] CW @ 400
[JIMU RX] fb bf 06 07 00 0d ed                          # ACK 0x00
```

---

## Complete BLE Protocol Reference

### 1. BLE GATT UUIDs & Scanning

| Role | UUID | Notes |
| --- | --- | --- |
| **ISSC Transparent UART Service** | `49535343-fe7d-4ae5-8fa9-9fafd205e455` | Confirmed in `BleClientHandler` |
| **Write Characteristic** | `49535343-8841-43f4-a8d4-ecbe34729bb3` | Uses `writeWithoutResponse` |
| **Notify Characteristic** | `49535343-1e4d-4bd9-ba61-23c647249616` | Subscribe before sending commands |
| **Classic SPP (legacy)** | `00001101-0000-1000-8000-00805F9B34FB` | Older Android/Classic bricks |

- **Device name filter (`JimuBluetoothManager.b`):** matches `my_jimu_*`, or `jimu*` excluding `jimuspk*`.
- **Keepalive (`BleManager.run`):** periodically sends `CMD=0x03` empty payload (`FB BF 06 03 00 09 ED`).
- **Pacing:** maintain ~25–50 ms between BLE writes and reassemble multi-notification responses via a streaming parser.

### 2. Packet Framing (`ProtocolPacket`)

```text
+------+------+-----+-----+----------------+----------+------+
| 0xFB | 0xBF | LEN | CMD |    PARAMS      | CHECKSUM | 0xED |
+------+------+-----+-----+----------------+----------+------+
  [0]    [1]    [2]   [3]   [4 .. 4+N-1]     [4+N]     [5+N]
```

- If `PARAMS` is empty, `0x00` is automatically inserted (`LEN = 0x06`, total length 7 bytes).
- `LEN = len(PARAMS) + 5` (equals `total_frame_length - 1`).
- `CHECKSUM = sum(frame[2 : 4 + N]) & 0xFF` (8-bit sum of `LEN`, `CMD`, and all `PARAMS` bytes).

### 3. Complete `CMDCode` Opcode Table (55 Commands)

| Hex | Name | Purpose |
| --- | --- | --- |
| `0x01` | `Hand_Shake` | Initiate Jimu2 bus device scan |
| `0x02` | `Change_Name` | Rename robot Bluetooth name |
| `0x03` | *(Keepalive)* | Heartbeat ping (`FB BF 06 03 00 09 ED`) |
| `0x05` | `Self_Check` | Enable/receive async protection & fault reports |
| `0x07` | `DuoJi_Turn` | Continuous servo rotation (wheel mode) |
| `0x08` | `Read_Motherboard_Data` | Read `BoardInfo` (firmware, battery, all connected modules) |
| `0x09` | `Ctrl_Action` | Move servos to target angles (`0..240`, center `120` = `0°`) |
| `0x0B` | `Read_Back` | Read servo actual/target angles and/or release torque |
| `0x0C` | `Change_ID` | Change servo ID |
| `0x10`–`0x17` | `Flash_*` / `*_Action` | On-board flash action upload & playback |
| `0x1A`–`0x1F` | `Robot_Update_*` | Mainboard firmware OTA |
| `0x22` | `Read_System_Version` | Read system version |
| `0x23`–`0x26` | `Servo_Update_*` | Servo firmware OTA |
| `0x27` | `Read_System_Power` | Read `BatteryInfo` |
| `0x28`–`0x2D` | `*_Flash` / `Read_MCU_ID` | Flash actions, serial number (`0x2B`), MCU ID (`0x2C`) |
| `0x36` | `Read_Device_Type` | Product type string (`S1JIMU`, `Jimu2`, etc.) |
| `0x37` | `Ctrl_Servos_Move` | Synchronized servo group move |
| `0x38` | `Weak_Latches` | Weak servo holding torque |
| `0x3A` | `Set_BLE_OutTime` | BLE idle timeout |
| `0x3B` | `Repair_Servo_Exception` | Reset servo protection fault |
| `0x71` | `Set_Sensor_IO_State` | Enable/disable peripheral (`0x00`=ON, `0x01`=OFF) |
| `0x72` | `Read_Sensor_Data` | Read peripheral info (e.g., BT speaker MAC/name for type `0x08`) |
| `0x74` | `Change_Sensor_ID` | Change sensor or DC motor ID |
| `0x75` | `Read_sensor_ID` | Query sensor ID |
| `0x78` | `Send_Sensor_Data` | Eye LED animations (`SendEmojiDataMsg`) |
| `0x79` | `Send_Light_Data` | Eye LED / Ultrasonic RGB LED color |
| `0x7C` | `Send_RgbLight_Data` | RGB LED module (`Show_Color`, `Change_Color`, `Show_Emoji`) |
| `0x7E` | `Read_Sensor_Data_Other` | Read Ultrasonic, IR, Color, Gyro, Touch sensor values |
| `0x7F` | `Ctrl_Sensor_LED` | Sensor LED control |
| `0x80`–`0x83` | `Sensor_Update_*` | Sensor firmware OTA |
| `0x90` | `Ctrl_Motor` | Drive DC motors (signed 16-bit speed + 100ms duration ticks) |
| `0x91` | `Stop_Motor` | Stop DC motors |
| `0x92` | `Repair_Motor_Exception` | Reset DC motor protection fault |

### 4. Key Payload Formats

- **`0x08` `BoardInfo` response:**
  - `0..9`: UTF-8 board firmware (10B, e.g. `Jimu_b0.26`)
  - `10`: battery (`bit 7` = charging, `bits 0..6` = `voltage * 10`)
  - `11..14`: 32-bit big-endian connected servo bitmask (IDs `1..32`)
  - `15..18`: error servos bitmask; `19..22`: servo FW hex; `23..26`: version-mismatch bitmask; `27`: flash size
  - `28+`: 7-byte peripheral blocks `[connected_mask, err_mask, version(4B), ver_err_mask]` in order:
    `1:INFRARED`, `2:GYRO`, `3:TOUCH`, `4:LED`, `5:GRAVITY`, `6:ULTRASOUND` (offset 63), `7:DIGITAL_TUBE`, `8:SPEAKER`, `9:EN_LIGHT`, `10:ATMOSPHERE`, `11:COMPASS`, `12:TEMP`, `13:COLOR` (offset 112), `14:MOTOR` (offset 119), `15:RGB_LED`.
- **`0x90` `Ctrl_Motor` (DC Motors):**
  - `[group_mask, ...non_zero_group_bitmasks_msb_first, ...per_motor(int16_be speed, uint16_be dur_100ms_ticks)]`
  - Per-motor `(speed, ticks)` entries are ordered **descending by motor ID** (matching `MotorManager.b`).
- **`0x09` `Ctrl_Action` (Servo Position):**
  - `[4B big-endian servo_mask, ...uint8(deg + 120), uint8(duration_ms // 20), uint16_be(duration_ms + end_time_ms)]`
- **`0x07` `DuoJi_Turn` (Servo Continuous Rotation):**
  - `[count, id1..idN, dir(0=stop,1=CW,2=CCW), uint16_be(abs(speed))]`
- **`0x0B` `Read_Back` (Read Servo Angle):**
  - Request: `[servo_id, power_down(0|1)]` (`[0, 0]` = global stop/release torque)
  - Response (6B): `[id, status(0xAA=OK), uint16_be(target_raw), uint16_be(actual_raw)]` (`deg = raw - 120`)

---

## License

MIT License — see [LICENSE](LICENSE).
