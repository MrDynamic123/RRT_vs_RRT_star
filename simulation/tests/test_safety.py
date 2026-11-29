"""Verify feedback loss, cancellation and process ownership in live simulation."""

import json
import os
import signal
import time

from simulation.simulation_launcher import SimulationManager
from simulation.tests.test_geometry import environment


def wait_running(manager):
    deadline = time.monotonic() + 40
    while time.monotonic() < deadline:
        status = manager.status()
        if status["state"] == "running":
            return
        assert status["state"] not in ("failed", "stopped"), status
        time.sleep(0.1)
    raise TimeoutError("Controller did not become ready")


def main():
    payload = environment(start=[40, 40], goal=[300, 40])
    manager = SimulationManager()
    try:
        manager.launch(payload, [payload["start"], payload["goal"]], gui=False)
        wait_running(manager)
        bridge = manager.processes[1]
        # Freeze transport without terminating it, exercising the odometry watchdog.
        os.killpg(bridge.pid, signal.SIGSTOP)
        deadline = time.monotonic() + 4
        status_file = manager.directory / "status.json"
        while time.monotonic() < deadline:
            data = json.loads(status_file.read_text())
            if data["state"] == "failed":
                assert "Odometry" in data["message"], data
                print("Feedback-loss watchdog passed", data["message"], flush=True)
                break
            time.sleep(0.05)
        else:
            raise AssertionError("Odometry loss was not detected")
        os.killpg(bridge.pid, signal.SIGCONT)
    finally:
        manager.stop()
    manager = SimulationManager()
    try:
        manager.launch(payload, [payload["start"], payload["goal"]], gui=False)
        wait_running(manager)
        processes = list(manager.processes)
        manager.stop()
        assert all(p.poll() is not None for p in processes)
        assert manager.status()["state"] == "stopped"
        print("Session cancellation and owned-process cleanup passed", flush=True)
    finally:
        manager.stop()


if __name__ == "__main__":
    main()
