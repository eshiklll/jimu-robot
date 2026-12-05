"""Local web control utility for UBTECH JIMU Robot motors & servos."""

from __future__ import annotations

import asyncio
from pathlib import Path
from typing import Dict, List, Optional

from aiohttp import web

import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from jimu import BoardInfo, JimuClient
from play_melody import MELODY, NOTE_SPEED

WEB_DIR = Path(__file__).parent / "web"


class RobotState:
    def __init__(self) -> None:
        self.client: Optional[JimuClient] = None
        self.device_type: str = ""
        self.board_info: Optional[BoardInfo] = None
        self.melody_task: Optional[asyncio.Task] = None
        self.connect_lock = asyncio.Lock()

    @property
    def connected(self) -> bool:
        return bool(
            self.client
            and self.client._client
            and self.client._client.is_connected
        )

    def to_dict(self) -> dict:
        info = self.board_info
        return {
            "connected": self.connected,
            "address": self.client.address if self.client else None,
            "device_type": self.device_type,
            "firmware": info.firmware_version if info else "",
            "battery_voltage": round(info.battery_voltage, 2) if info else 0.0,
            "is_charging": info.is_charging if info else False,
            "servos": info.servos if info else [1, 2],
            "motors": info.motors if info else [],
            "peripherals": (
                {k.name: v for k, v in info.peripherals.items()} if info else {}
            ),
            "playing_melody": bool(self.melody_task and not self.melody_task.done()),
        }

    def cancel_melody(self) -> None:
        if self.melody_task and not self.melody_task.done():
            self.melody_task.cancel()
            self.melody_task = None


state = RobotState()


def _require_connected() -> JimuClient:
    if not state.connected or state.client is None:
        raise web.HTTPBadRequest(text="Robot is not connected")
    return state.client


async def handle_index(_request: web.Request) -> web.FileResponse:
    return web.FileResponse(WEB_DIR / "index.html")


async def handle_status(_request: web.Request) -> web.Response:
    return web.json_response(state.to_dict())


async def handle_connect(request: web.Request) -> web.Response:
    body = {}
    if request.can_read_body:
        try:
            body = await request.json()
        except Exception:
            body = {}
    address = body.get("address") or None

    async with state.connect_lock:
        if state.connected:
            return web.json_response(state.to_dict())

        client = JimuClient(address=address, debug=False)
        try:
            await client.connect(scan_timeout=6.0)
            state.client = client
            try:
                state.device_type = await client.get_device_type()
            except Exception:
                state.device_type = ""
            try:
                await client.handshake()
                await asyncio.sleep(0.4)
            except Exception:
                pass
            try:
                state.board_info = await client.get_board_info()
            except Exception:
                state.board_info = None
            return web.json_response(state.to_dict())
        except Exception as exc:
            await client.disconnect()
            state.client = None
            return web.json_response({"error": str(exc)}, status=500)


async def handle_disconnect(_request: web.Request) -> web.Response:
    state.cancel_melody()
    if state.client:
        try:
            if state.connected:
                await state.client.stop_servos()
        except Exception:
            pass
        await state.client.disconnect()
        state.client = None
        state.board_info = None
        state.device_type = ""
    return web.json_response(state.to_dict())


async def handle_servo_rotate(request: web.Request) -> web.Response:
    bot = _require_connected()
    state.cancel_melody()
    data = await request.json()

    # Supports either {"ids": [1, 2], "speed": 400} or {"speeds": {"1": 400, "2": -400}}
    if "speeds" in data:
        grouped: Dict[int, List[int]] = {}
        for sid_str, spd in data["speeds"].items():
            grouped.setdefault(int(spd), []).append(int(sid_str))
        for spd, sids in grouped.items():
            await bot.rotate_servos(sorted(sids), spd)
    else:
        ids = [int(x) for x in data.get("ids", state.to_dict()["servos"])]
        speed = int(data.get("speed", 0))
        await bot.rotate_servos(ids, speed)

    return web.json_response({"ok": True})


async def handle_servo_angle(request: web.Request) -> web.Response:
    bot = _require_connected()
    state.cancel_melody()
    data = await request.json()
    angles = {int(k): float(v) for k, v in data["angles"].items()}
    duration_ms = int(data.get("duration_ms", 400))
    await bot.set_servos(angles, duration_ms=duration_ms)
    return web.json_response({"ok": True})


async def handle_servo_read(request: web.Request) -> web.Response:
    bot = _require_connected()
    ids_param = request.query.get("ids", "")
    if ids_param:
        ids = [int(x) for x in ids_param.split(",") if x.strip()]
    else:
        ids = state.to_dict()["servos"] or [1, 2]
    power_down = request.query.get("power_down", "1") != "0"

    readings = []
    for sid in ids:
        try:
            info = await bot.read_servo_angle(sid, power_down=power_down)
            readings.append({
                "id": info.servo_id,
                "success": info.success,
                "actual_deg": info.actual_deg,
                "target_deg": info.target_deg,
                "actual_raw": info.actual_raw,
                "target_raw": info.target_raw,
            })
        except Exception as exc:
            readings.append({"id": sid, "success": False, "error": str(exc)})
    return web.json_response({"servos": readings})


async def handle_servo_replay(request: web.Request) -> web.Response:
    bot = _require_connected()
    state.cancel_melody()
    data = await request.json()
    poses = data.get("poses", [])
    duration_ms = int(data.get("duration_ms", 500))
    for pose in poses:
        angles = {int(k): float(v) for k, v in pose.items()}
        if angles:
            await bot.set_servos(angles, duration_ms=duration_ms)
            await asyncio.sleep(duration_ms / 1000.0 + 0.15)
    return web.json_response({"ok": True, "played": len(poses)})


async def handle_servo_stop(_request: web.Request) -> web.Response:
    bot = _require_connected()
    state.cancel_melody()
    servos = state.to_dict()["servos"] or [1, 2]
    try:
        await bot.rotate_servos(servos, 0)
    except Exception:
        pass
    await bot.stop_servos()
    if state.board_info and state.board_info.motors:
        try:
            await bot.stop_motors(state.board_info.motors)
        except Exception:
            pass
    return web.json_response({"ok": True})


async def handle_motor_set(request: web.Request) -> web.Response:
    bot = _require_connected()
    state.cancel_melody()
    data = await request.json()
    speeds = {int(k): int(v) for k, v in data["speeds"].items()}
    duration_ms = int(data.get("duration_ms", 1500))
    await bot.set_motors(speeds, duration_ms=duration_ms)
    return web.json_response({"ok": True})


async def handle_motor_stop(request: web.Request) -> web.Response:
    bot = _require_connected()
    data = await request.json() if request.can_read_body else {}
    ids = data.get("ids") or (state.board_info.motors if state.board_info else None)
    await bot.stop_motors([int(x) for x in ids] if ids else None)
    return web.json_response({"ok": True})


async def handle_melody(_request: web.Request) -> web.Response:
    bot = _require_connected()
    state.cancel_melody()
    servos = state.to_dict()["servos"] or [1, 2]

    async def _play() -> None:
        try:
            for note, dur in MELODY:
                speed = NOTE_SPEED[note]
                if speed == 0:
                    await bot.rotate_servos(servos, 0)
                    await asyncio.sleep(dur)
                else:
                    await bot.rotate_servos(servos, speed)
                    await asyncio.sleep(max(0.05, dur - 0.05))
                    await bot.rotate_servos(servos, 0)
                    await asyncio.sleep(0.05)
            await bot.stop_servos()
        except asyncio.CancelledError:
            try:
                await bot.rotate_servos(servos, 0)
                await bot.stop_servos()
            except Exception:
                pass

    state.melody_task = asyncio.create_task(_play())
    return web.json_response({"ok": True})


async def on_shutdown(_app: web.Application) -> None:
    state.cancel_melody()
    if state.client:
        await state.client.disconnect()


def create_app() -> web.Application:
    app = web.Application()
    app.router.add_get("/", handle_index)
    app.router.add_get("/api/status", handle_status)
    app.router.add_post("/api/connect", handle_connect)
    app.router.add_post("/api/disconnect", handle_disconnect)
    app.router.add_post("/api/servo/rotate", handle_servo_rotate)
    app.router.add_post("/api/servo/angle", handle_servo_angle)
    app.router.add_get("/api/servo/read", handle_servo_read)
    app.router.add_post("/api/servo/replay", handle_servo_replay)
    app.router.add_post("/api/servo/stop", handle_servo_stop)
    app.router.add_post("/api/motor/set", handle_motor_set)
    app.router.add_post("/api/motor/stop", handle_motor_stop)
    app.router.add_post("/api/melody", handle_melody)
    app.on_shutdown.append(on_shutdown)
    return app


if __name__ == "__main__":
    print("JIMU Web Controller running at http://127.0.0.1:8765")
    web.run_app(create_app(), host="127.0.0.1", port=8765, print=None)
