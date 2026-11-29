"""Validated HTTP bridge to the C planner and opt-in local simulation."""

import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import signal
import threading
from urllib.parse import urlparse

from flask import Flask, jsonify, request, send_from_directory

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from simulation.environment_validator import (
    SETTINGS,
    run_planner,
    validate_environment,
    validate_path,
)
from simulation.robot_geometry import bounding_radius

app = Flask(__name__, static_folder=str(ROOT / "frontend"), static_url_path="")
app.config["MAX_CONTENT_LENGTH"] = 2 * 1024 * 1024
manager = None
manager_lock = threading.Lock()


def local_simulation():
    if os.environ.get("RRT_ENABLE_SIMULATION") != "1":
        raise ValueError(
            "Local simulation is disabled. Export the path or enable it locally"
        )
    if request.remote_addr not in ("127.0.0.1", "::1"):
        raise ValueError("Simulation is available only from this computer")
    origin = request.headers.get("Origin")
    if origin and urlparse(origin).netloc != request.host:
        raise ValueError("Cross-origin simulation requests are disabled")
    if request.host.split(":")[0] not in ("localhost", "127.0.0.1"):
        raise ValueError("Use localhost to launch simulations")
    global manager
    with manager_lock:
        if manager is None:
            from simulation.simulation_launcher import SimulationManager

            manager = SimulationManager()
    return manager


@app.get("/")
def index():
    return send_from_directory(app.static_folder, "index.html")


@app.get("/api/simulation/config")
def simulation_config():
    return jsonify(
        enabled=os.environ.get("RRT_ENABLE_SIMULATION") == "1",
        robot_radius=bounding_radius(),
        **SETTINGS,
    )


@app.post("/api/plan")
def plan():
    try:
        environment = validate_environment(request.get_json(silent=True))
        result = run_planner(environment)
        result["environment"] = environment
        result["clearance"] = environment["clearance"]
        return jsonify(result)
    except (ValueError, TypeError, KeyError) as error:
        return jsonify(error=str(error)), 400
    except subprocess.TimeoutExpired:
        return jsonify(error="Planner timed out"), 504
    except (OSError, subprocess.CalledProcessError):
        return jsonify(error="Planner failed. Run make before starting the server"), 500


@app.post("/api/simulation/launch")
def launch_simulation():
    try:
        service = local_simulation()
        payload = request.get_json()
        return jsonify(
            service.launch(
                payload["environment"],
                payload["path"],
                gui=os.environ.get("RRT_SIMULATION_HEADLESS") != "1",
            )
        )
    except (ValueError, TypeError, KeyError) as error:
        return jsonify(error=str(error)), 400
    except (OSError, subprocess.SubprocessError) as error:
        return jsonify(error=f"Simulation startup failed: {error}"), 500


@app.post("/api/simulation/stop")
def stop_simulation():
    try:
        return jsonify(local_simulation().stop())
    except ValueError as error:
        return jsonify(error=str(error)), 400


@app.get("/api/simulation/status")
def simulation_status():
    try:
        return jsonify(local_simulation().status())
    except ValueError as error:
        return jsonify(error=str(error)), 400


@app.post("/api/simulation/export")
def export_simulation():
    try:
        payload = request.get_json()
        environment = validate_environment(payload["environment"])
        validate_path(environment, payload["path"])
        response = jsonify(environment=environment, path=payload["path"])
        response.headers["Content-Disposition"] = (
            'attachment; filename="rrt-simulation.json"'
        )
        return response
    except (ValueError, TypeError, KeyError) as error:
        return jsonify(error=str(error)), 400


if __name__ == "__main__":

    def shutdown(signum, frame):
        if manager is not None:
            manager.stop()
        raise SystemExit(0)

    signal.signal(signal.SIGTERM, shutdown)
    parser = argparse.ArgumentParser(description="Run the local RRT website")
    parser.add_argument("--port", type=int, default=5000)
    args = parser.parse_args()
    if not 1 <= args.port <= 65535:
        parser.error("--port must be between 1 and 65535")
    app.run(host="127.0.0.1", port=args.port, debug=False, threaded=True)
