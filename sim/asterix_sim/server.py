"""FastAPI + WebSocket Mission Control SIL Server for Astérix 2-9."""

from __future__ import annotations

import asyncio
from contextlib import asynccontextmanager
from typing import AsyncIterator

from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from pydantic import BaseModel

from asterix_sim.bridge import SilSimulationEngine

engine = SilSimulationEngine(seed=42)
_engine_lock = asyncio.Lock()


class ControlRequest(BaseModel):
    time_warp: int | None = None
    paused: bool | None = None
    reset: bool = False
    umbilical_override: bool | None = None
    initial_tumble_dps: tuple[float, float, float] | None = None


class TelecommandRequest(BaseModel):
    cmd_id: int
    param_u32: int = 0
    param_f1: float = 0.0
    param_f2: float = 0.0


class FaultRequest(BaseModel):
    name: str
    active: bool


async def _simulation_loop() -> None:
    tick_accum = 0.0
    last_t = asyncio.get_running_loop().time()
    while True:
        now = asyncio.get_running_loop().time()
        elapsed = min(0.1, now - last_t)
        last_t = now

        if not engine.paused:
            tick_accum += elapsed * 10.0 * engine.time_warp
            steps = min(25, int(tick_accum))
            if steps > 0:
                tick_accum -= steps
                async with _engine_lock:
                    for _ in range(steps):
                        engine.step_once()
        await asyncio.sleep(0.02)


@asynccontextmanager
async def lifespan(_app: FastAPI) -> AsyncIterator[None]:
    engine.start()
    task = asyncio.create_task(_simulation_loop())
    try:
        yield
    finally:
        task.cancel()
        try:
            await task
        except asyncio.CancelledError:
            pass
        engine.stop()


app = FastAPI(title="Astérix 2-9 SIL Mission Control API", version="0.1.0", lifespan=lifespan)

app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_credentials=True,
    allow_methods=["*"],
    allow_headers=["*"],
)


@app.get("/api/state")
async def get_state() -> dict:
    async with _engine_lock:
        return engine.snapshot()


@app.post("/api/control")
async def post_control(req: ControlRequest) -> dict:
    async with _engine_lock:
        if req.time_warp is not None:
            engine.time_warp = max(1, min(50, req.time_warp))
        if req.paused is not None:
            engine.paused = req.paused
        if req.umbilical_override is not None:
            engine.umbilical_override = req.umbilical_override
        if req.reset:
            engine.reset_simulation(initial_tumble_dps=req.initial_tumble_dps)
        return engine.snapshot()


@app.post("/api/tc")
async def post_tc(req: TelecommandRequest) -> dict:
    async with _engine_lock:
        ack = engine.send_tc(req.cmd_id, req.param_u32, req.param_f1, req.param_f2)
        return {"ack": ack, "state": engine.snapshot()}


@app.post("/api/faults")
async def post_fault(req: FaultRequest) -> dict:
    async with _engine_lock:
        try:
            engine.set_fault(req.name, req.active)
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc
        return engine.snapshot()


@app.websocket("/ws/telemetry")
async def ws_telemetry(websocket: WebSocket) -> None:
    await websocket.accept()
    try:
        while True:
            async with _engine_lock:
                snap = engine.snapshot()
            await websocket.send_json(snap)
            await asyncio.sleep(0.066)  # ~15 Hz UI update
    except WebSocketDisconnect:
        return
