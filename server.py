"""Local-only, bounded WebSocket service for the educational p13 simulator."""
import asyncio
from collections import deque
import logging
import math
from contextlib import suppress
from pathlib import Path

import uvicorn
from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles

from mission import MissionInputError, parse_config
from physics import Phase, RocketSimulation, SimulationModelError

ROOT = Path(__file__).resolve().parent
MAX_ACTIVE = 2
MAX_STEPS = 12_000
MAX_HISTORY_FRAMES = 256
INITIAL_TIMEOUT = 30
FRAME_INTERVAL = 0.05
STEPS_PER_FRAME = 2
LOG = logging.getLogger(__name__)
app = FastAPI(title="p13 educational simulator")
@app.middleware("http")
async def response_security(request, call_next):
    response = await call_next(request)
    response.headers["X-Content-Type-Options"] = "nosniff"
    response.headers["Referrer-Policy"] = "no-referrer"
    if request.url.path == "/health":
        response.headers["Cache-Control"] = "no-store"
    if request.url.path == "/static/replay.html":
        response.headers["Content-Security-Policy"] = (
            "default-src 'none'; script-src 'self'; style-src 'self'; "
            "connect-src 'none'; frame-ancestors 'none'; base-uri 'none'; form-action 'none'"
        )
        response.headers["X-Frame-Options"] = "DENY"
    return response


app.mount("/static", StaticFiles(directory=ROOT / "web"), name="static")
active = 0


@app.get("/")
async def get():
    return FileResponse(ROOT / "web" / "index.html")


@app.get("/health")
async def health():
    return {"status": "ok", "active_missions": active,
            "model_validation": "not_validated"}


def _is_finite_real(value):
    return type(value) is not bool and isinstance(value, (int, float)) and math.isfinite(float(value))


def finite_telemetry(data):
    """Validate telemetry fields and return a strictly finite, JSON-safe copy."""
    if not isinstance(data, dict):
        raise ValueError("Telemetry payload must be a mapping.")
    sanitized = {}
    for name in ("time", "lat", "lon", "alt", "velocity"):
        if name not in data or not _is_finite_real(data[name]):
            raise ValueError("Non-finite simulation telemetry.")
        sanitized[name] = float(data[name])
    q = data.get("quaternion")
    if not isinstance(q, (list, tuple)) or len(q) != 4:
        raise ValueError("Invalid orientation telemetry.")
    quat = []
    for x in q:
        if not _is_finite_real(x):
            raise ValueError("Invalid orientation telemetry.")
        quat.append(float(x))
    q_norm_sq = sum(x * x for x in quat)
    if not math.isfinite(q_norm_sq) or q_norm_sq <= 1e-12 or abs(math.sqrt(q_norm_sq) - 1.0) > 1e-2:
        raise ValueError("Invalid orientation quaternion norm.")
    sanitized["quaternion"] = quat
    if "phase" in data:
        if not isinstance(data["phase"], str):
            raise ValueError("Invalid simulation phase telemetry.")
        sanitized["phase"] = data["phase"]
    return sanitized


class BoundedTelemetryBuffer:
    """Bounded FIFO ring buffer keeping only validated finite telemetry frames."""

    def __init__(self, maxlen=MAX_HISTORY_FRAMES):
        if type(maxlen) is not int or maxlen <= 0:
            raise ValueError("maxlen must be a positive integer.")
        self._frames = deque(maxlen=maxlen)

    @property
    def maxlen(self):
        return self._frames.maxlen

    def __len__(self):
        return len(self._frames)

    def append(self, frame):
        sanitized = finite_telemetry(frame)
        self._frames.append(sanitized)
        return sanitized

    def snapshot(self):
        return list(self._frames)

    def clear(self):
        self._frames.clear()


async def finish(websocket, status, message):
    await websocket.send_json({"type": "status", "status": status, "message": message})


@app.websocket("/ws")
async def websocket_endpoint(websocket: WebSocket):
    global active
    origin = websocket.headers.get("origin")
    if origin and origin not in {
        "http://127.0.0.1:8000", "http://localhost:8000",
        "https://127.0.0.1:8000", "https://localhost:8000",
    }:
        await websocket.close(code=1008)
        return
    await websocket.accept()
    if active >= MAX_ACTIVE:
        await finish(websocket, "busy", "The local simulation limit has been reached.")
        await websocket.close(code=1013)
        return
    active += 1
    sim = None
    receiver = None
    history = BoundedTelemetryBuffer(maxlen=MAX_HISTORY_FRAMES)
    try:
        raw = await asyncio.wait_for(websocket.receive_text(), INITIAL_TIMEOUT)
        config = parse_config(raw)
        sim = RocketSimulation(config, log_dir=ROOT / "logs")
        sim.display_orientation()
        await finish(websocket, "running", "Educational simulation started.")
        receiver = asyncio.create_task(websocket.receive_text())
        steps = 0
        while steps < MAX_STEPS and sim.current_phase != Phase.LANDED:
            if receiver.done():
                command = receiver.result()
                if command == "stop":
                    await finish(websocket, "cancelled", "Simulation stopped by user.")
                    return
                await finish(websocket, "invalid", "Only the stop command is accepted during a run.")
                return
            for _ in range(STEPS_PER_FRAME):
                if steps >= MAX_STEPS or sim.current_phase == Phase.LANDED:
                    break
                telemetry = sim.step()
                steps += 1
            safe_frame = history.append(telemetry)
            await websocket.send_json({"type": "telemetry", **safe_frame})
            if sim.current_phase == Phase.LANDED:
                break
            await asyncio.wait({receiver}, timeout=FRAME_INTERVAL)
        if sim.current_phase == Phase.LANDED:
            await finish(websocket, "finished", "Model reached a terminal state; landing success is not established.")
        else:
            await finish(websocket, "limit", "Simulation reached its configured step limit.")
    except WebSocketDisconnect:
        pass
    except asyncio.TimeoutError:
        await finish(websocket, "timeout", "No mission configuration received.")
    except MissionInputError as exc:
        await finish(websocket, "invalid", str(exc))
    except SimulationModelError as exc:
        LOG.warning("Experimental model rejected: %s", exc)
        with suppress(WebSocketDisconnect, RuntimeError, OSError):
            await finish(websocket, "error",
                         "Simulation unavailable: invalid model orientation. "
                         "The experimental flight model requires independent validation.")
    except Exception:
        LOG.exception("Simulation failed")
        with suppress(WebSocketDisconnect, RuntimeError, OSError):
            await finish(websocket, "error", "Simulation failed. See local server logs.")
    finally:
        try:
            if receiver is not None:
                receiver.cancel()
                with suppress(asyncio.CancelledError, Exception):
                    await receiver
        finally:
            history.clear()
            try:
                if sim is not None:
                    sim.close()
            finally:
                active = max(0, active - 1)
                with suppress(WebSocketDisconnect, RuntimeError, OSError):
                    await websocket.close()


if __name__ == "__main__":
    uvicorn.run(app, host="127.0.0.1", port=8000, ws_max_size=4096, ws_max_queue=4)
