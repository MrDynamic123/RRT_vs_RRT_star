"""Inject a real obstacle after planning and verify contact-triggered stopping."""
import os
import subprocess
import time

from simulation.simulation_launcher import SimulationManager
from simulation.tests.test_geometry import environment
from simulation.tests.test_safety import wait_running


def main():
    payload = environment(start=[40, 40], goal=[300, 40])
    manager = SimulationManager()
    try:
        manager.launch(payload, [payload["start"], payload["goal"]], gui=False)
        wait_running(manager)
        child_env = os.environ.copy()
        child_env["GZ_PARTITION"] = "rrt-" + manager.directory.name
        sdf = """<sdf version='1.10'><model name='obstacle_injected'>
          <static>true</static><pose>0.9 2.6 0.25 0 0 0</pose>
          <link name='body'><collision name='wall'>
          <geometry><box><size>0.05 0.5 0.5</size></box></geometry>
          </collision></link></model></sdf>"""
        subprocess.run(
            ["gz", "service", "-s", "/world/rrt_session/create",
             "--reqtype", "gz.msgs.EntityFactory", "--reptype", "gz.msgs.Boolean",
             "--timeout", "5000", "--req", 'sdf: "' + sdf.replace("\n", " ") + '"'],
            env=child_env, check=True, capture_output=True, timeout=10,
        )
        deadline = time.monotonic() + 20
        while time.monotonic() < deadline:
            status = manager.status()
            if status["state"] == "failed":
                assert status["message"] == "Robot contacted an obstacle", status
                assert status["collision_occurrences"] > 0, status
                print("Physical contact-triggered stopping passed", status, flush=True)
                return
            time.sleep(.1)
        raise AssertionError("Obstacle contact did not trigger stopping")
    finally:
        manager.stop()


if __name__ == "__main__":
    main()
