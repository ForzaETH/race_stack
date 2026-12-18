"""
The RoboRacer sim's 3D browser viewer, using the car our server steps.
"""

import math
import tempfile
import threading
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import uvicorn
from fastapi.responses import HTMLResponse
from fastapi.routing import APIRoute
from roboracer_sim.replay import snapshot_track_assets, snapshot_vehicle_asset
from roboracer_sim.replay.server import STATIC_DIR
from roboracer_sim.replay.store import RolloutWriter
from roboracer_sim.replay.teleop import _Shared, create_live_app, frame_json
from roboracer_sim.training.common import _frame

PUBLISH_HZ = 30.0

# Panels of the sim's page that currently are not useful for the stack
HIDDEN_PANELS = [
    ".depth-panel",  # policy camera: there is no depth camera here
    ".chart-panel:has(#reward-chart)",  # the sim's RL training reward
    ".reward-breakdown",
    ".metric-grid article:has(#metric-reward)",
]


def page():
    """The sim's page with HIDDEN_PANELS hidden."""
    style = "<style>" + ", ".join(HIDDEN_PANELS) + " { display: none !important; }</style>"
    return HTMLResponse((STATIC_DIR / "index.html").read_text().replace("</head>", style + "</head>", 1))


class Viewer:
    def __init__(self, env, world, port: int, host: str = "127.0.0.1"):
        """The stack drives; in the page, Space pauses, R restarts, double-click the car to place it."""
        self.env, self.world = env, world
        self.timestep = float(env.control_timestep)
        self.every = max(1, round(1.0 / (PUBLISH_HZ * self.timestep)))
        # Restart puts the car here (chassis centre): the server sets it to where the bridge spawns it
        self.start = tuple(float(v) for v in world.slots[0])
        # The page's files of this run, deleted when the server exits
        self.live_dir = tempfile.TemporaryDirectory(prefix="roboracer-bridge-")
        live_root = Path(self.live_dir.name)

        # The live run: the track and car the page draws, and a first frame
        frame0 = self.frame(np.zeros(2, np.float32), 0.0, None)
        writer = RolloutWriter(live_root, track_id=env.track_spec.track_id, timestep=self.timestep,
                               seed=0, policy={"name": "race_stack (live)"}, kind="live", config={})
        snapshot_track_assets(writer, env.track_spec)
        snapshot_vehicle_asset(writer, env.model_mujoco)
        writer.append(frame0)
        run_id = writer.finalize(termination_reason="live").manifest.run_id

        # What the sim's live page reads from a session
        self.session = SimpleNamespace(
            shared=_Shared(), live_run_id=run_id, mode="policy", policy_name="race_stack",
            track=env.track_spec, timestep=self.timestep, _live_root=live_root,
            replay_root=live_root, path_root=live_root)
        self.steps = 0
        app = create_live_app(self.session)
        app.router.routes.insert(0, APIRoute("/", page, include_in_schema=False))  # before the sim's own
        server = uvicorn.Server(uvicorn.Config(app, host=host, port=port, log_level="warning"))
        threading.Thread(target=server.run, daemon=True).start()
        self.url = f"http://{host}:{port}/?run={run_id}&live=1"

    def frame(self, action, reward, info):
        return _frame(self.world.states[0], action, np.float32(reward), info,
                      vehicle_model=self.env.model_mujoco, env=self.env, model_ids=self.env.model_ids)

    def publish(self, action, result) -> None:
        """After each step: the step counts for the page's clock, every few are drawn."""
        self.steps += 1
        draw = self.steps % self.every == 0 or result.done
        self.send(self.frame(action, result.reward, result.info) if draw else None)

    def requested_place(self):
        """Where the page asked to put the car (x, y, yaw of the chassis centre), or None. Restart:
        the car's start."""
        shared = self.session.shared
        with shared.lock:
            place, shared.place = shared.place, None
            restart, shared.restart = shared.restart, False
        if place is not None:
            return place
        return self.start if restart else None

    def paused(self) -> bool:
        """The page's pause (Space or the Pause button)."""
        with self.session.shared.lock:
            return self.session.shared.paused

    def placed(self, requested_yaw: float | None = None) -> None:
        """After the car is placed: a new segment, so the page jumps instead of gliding there."""
        with self.session.shared.lock:
            self.session.shared.segment += 1
        self.send(self.frame(np.zeros(2, np.float32), 0.0, None))
        if requested_yaw is not None:
            self.event("placed", **self.placed_heading(requested_yaw))

    def placed_heading(self, requested_yaw: float) -> dict:
        """The settled car's heading and its angle to the track, for the page's placing notice."""
        qpos = np.asarray(self.world.data.qpos, dtype=np.float64)
        w, x, y, z = qpos[3:7]
        heading = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
        reference = self.env.track_spec.reference_line
        points, tangents = np.asarray(reference.points), np.asarray(reference.tangents)
        nearest = int(np.argmin(np.sum((points[:, :2] - qpos[:2]) ** 2, axis=1)))
        along = math.atan2(tangents[nearest, 1], tangents[nearest, 0])
        relative = (heading - along + math.pi) % (2.0 * math.pi) - math.pi
        return {"x": round(float(qpos[0]), 3), "y": round(float(qpos[1]), 3), "yaw": heading,
                "heading_deg": round(math.degrees(heading), 1),
                "track_relative_deg": round(math.degrees(relative), 1),
                "requested_yaw": float(requested_yaw)}

    def event(self, name: str, **details) -> None:
        shared = self.session.shared
        with shared.lock:
            shared.event_count += 1
            shared.events.append((shared.event_count, {**details, "event": name}))

    def send(self, frame) -> None:
        payload = frame_json(frame) if frame is not None else None
        shared = self.session.shared
        with shared.lock:
            shared.frame_index += 1
            if payload is not None:
                shared.frames.append((shared.frame_index, shared.segment, payload))
