"""Local-only, bounded WebSocket service for the educational p13 simulator."""
import asyncio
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


def finite_telemetry(data):
    for name in ("time", "lat", "lon", "alt", "velocity"):
        if not math.isfinite(data[name]):
            raise ValueError("Non-finite simulation telemetry.")
    q = data["quaternion"]
    if len(q) != 4 or not all(math.isfinite(x) for x in q):
        raise ValueError("Invalid orientation telemetry.")
    return data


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
            await websocket.send_json({"type": "telemetry", **finite_telemetry(telemetry)})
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
        if receiver is not None:
            receiver.cancel()
            with suppress(asyncio.CancelledError, Exception):
                await receiver
        try:
            if sim is not None:
                sim.close()
        finally:
            active -= 1
            with suppress(WebSocketDisconnect, RuntimeError, OSError):
                await websocket.close()


if __name__ == "__main__":
    uvicorn.run(app, host="127.0.0.1", port=8000, ws_max_size=4096, ws_max_queue=4)
