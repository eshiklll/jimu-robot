# jimu-robot

Single-file Python BLE library (`jimu.py`) and complete Bluetooth Low Energy protocol reverse-engineering documentation for **UBTECH JIMU Robots** (tested on **BuilderBots Overdrive / `S1JIMU` / firmware `Jimu_b0.26`** with DC motors and servos).

---

## Features

- **Zero-clutter single-file library** — drop [`jimu.py`](jimu.py) into any Python project (`pip install bleak`).
- **Verified on real hardware:**
  - Auto-discovery (`My_Jimu_*` / `Jimu*`, excluding `Jimuspk*` Bluetooth speakers)
  - ISSC Transparent UART (`49535343-...`) with automatic HM-10 (`0xFFE0`) fallback
  - Background keepalive (`0x03`), single-flight pacing, and incremental frame reassembly
  - **Board discovery (`0x01`, `0x08`, `0x36`)** & **Battery (`0x27`)**
  - **DC Motors (`0x90`, `0x91`, `0x92`)** — simultaneous multi-motor speed & duration control
  - **Servos (`0x09` angle, `0x07` wheel mode, `0x0B` live angle read-back & torque release, `0x3B` fault reset)**
  - **Peripherals & Sensors (`0x71`, `0x7E`, `0x79`)**
- **Included examples (`examples/`):**
  - Live **Web Controller** (SVG servo angle gauges + Teach & Playback + 2D Pan/Tilt Camera pad + WASD/DC drive)
  - **PS5 DualSense** tank drive with **adaptive trigger resistance** on L2/R2 + stick servo control
  - **Servo Melody Player** (Imperial March using servo motor pitch)

---

## Quick Start

```bash
pip install bleak
python jimu.py --scan
python jimu.py --info
```

```python
import asyncio
from jimu import JimuClient

async def main():
    async with JimuClient() as bot:
        await bot.handshake()
        info = await bot.get_board_info()
        print(f"FW={info.firmware_version}, Batt={info.battery_voltage}V")
        print(f"Servos={info.servos}, DC Motors={info.motors}")

        # Move servos to angles (-120..+120 deg)
        await bot.set_servos({1: 45, 2: -45}, duration_ms=400)
        await asyncio.sleep(0.6)

        # Read live servo angle (power_down=True releases torque so you can turn by hand)
        ang = await bot.read_servo_angle(1, power_down=True)
        print(f"Servo #1 actual angle: {ang.actual_deg:+.1f}° (raw={ang.actual_raw})")

        # Spin DC motors (-150..+150) for 1.5s
        await bot.set_motors({1: 100, 2: 100}, duration_ms=1500)
        await asyncio.sleep(1.6)
        await bot.stop_motors([1, 2])

asyncio.run(main())
```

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
