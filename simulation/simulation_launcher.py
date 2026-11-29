"""Local, session-scoped Gazebo lifecycle management and CLI."""

import argparse
import atexit
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import threading
import uuid
import xml.etree.ElementTree as ET

from .environment_validator import validate_environment, validate_path, SETTINGS
from .robot_geometry import ROOT, MODEL
from .world_generator import generate_world


def workspace_environment():
    """Load the built workspace for subprocesses, including Python metadata."""
    setup = ROOT / "ros2_ws/install/setup.bash"
    if not setup.exists():
        raise ValueError("Build ros2_ws with colcon build --symlink-install first")
    process = subprocess.run(
        ["bash", "-c", 'source "$1" >/dev/null && env -0', "rrt-workspace", str(setup)],
        capture_output=True,
        check=True,
        timeout=60,
    )
    return dict(
        entry.decode().split("=", 1)
        for entry in process.stdout.split(b"\0")
        if b"=" in entry
    )


class SimulationManager:
    def __init__(self):
        self.lock = threading.RLock()
        self.processes = []
        self.directory = None
        self.log = None
        self.terminal_status = None
        atexit.register(self.stop)

    def launch(self, environment, path, gui=True):
        with self.lock:
            if any(p.poll() is None for p in self.processes):
                raise ValueError("A simulation is already active. Stop it first")
            environment = validate_environment(environment)
            validate_path(environment, path)
            launch_env = workspace_environment()
            for command in ("ros2", "gz"):
                if shutil.which(command, path=launch_env.get("PATH")) is None:
                    raise ValueError(
                        "Source ROS Jazzy and the built workspace before launching"
                    )
            prefix = (
                ROOT
                / "ros2_ws/install/rrt_navigation/lib/rrt_navigation/waypoint_follower"
            )
            if not prefix.exists():
                raise ValueError("Build the ROS workspace before launching")
            session_id = uuid.uuid4().hex
            self.directory = ROOT / "generated/sessions" / session_id
            self.directory.mkdir(parents=True)
            world, points, yaw = generate_world(
                environment, path, ROOT / "generated/worlds" / session_id
            )
            validation_env = launch_env.copy()
            validation_env["GZ_SIM_RESOURCE_PATH"] = str(
                ROOT / "ros2_ws/src/rrt_description/models"
            )
            subprocess.run(
                ["gz", "sdf", "-k", str(world)],
                env=validation_env,
                capture_output=True,
                text=True,
                check=True,
                timeout=30,
            )
            session = dict(
                environment=environment,
                path=path,
                world_path=points,
                spawn_yaw=yaw,
                world_name="rrt_session",
                safety_margin=environment["safety_margin"],
            )
            session["contact_topics"] = [
                f"/world/rrt_session/model/rrt_rover/link/{link.get('name')}/sensor/{collision.get('name')}_contact/contact"
                for link in ET.parse(MODEL).getroot().findall("model/link")
                for collision in link.findall("collision")
            ]
            session_file = self.directory / "session.json"
            session_file.write_text(json.dumps(session, indent=2))
            child_env = launch_env.copy()
            child_env["GZ_PARTITION"] = "rrt-" + session_id
            child_env["ROS_DOMAIN_ID"] = str(20 + int(session_id[:4], 16) % 180)
            child_env["GZ_SIM_RESOURCE_PATH"] = str(
                ROOT / "ros2_ws/src/rrt_description/models"
            )
            commands = [
                ["gz", "sim", "-r", *([] if gui else ["-s"]), str(world)],
                [
                    "ros2",
                    "run",
                    "ros_gz_bridge",
                    "parameter_bridge",
                    "--ros-args",
                    "-p",
                    "config_file:="
                    + str(ROOT / "ros2_ws/src/rrt_gazebo/config/bridge.yaml"),
                ],
                [
                    str(prefix),
                    "--ros-args",
                    "--params-file",
                    str(ROOT / "ros2_ws/src/rrt_navigation/config/controller.yaml"),
                    "-p",
                    "session:=" + str(session_file),
                ],
            ]
            self.processes = []
            self.terminal_status = None
            self.log = (self.directory / "process.log").open("w")
            try:
                for command in commands:
                    self.processes.append(
                        subprocess.Popen(
                            command,
                            env=child_env,
                            start_new_session=True,
                            stdout=self.log,
                            stderr=self.log,
                        )
                    )
            except Exception:
                self.stop()
                raise
            threading.Thread(
                target=self._monitor, args=(session_id,), daemon=True
            ).start()
            return self.status()

    def _monitor(self, session_id):
        import time

        while True:
            time.sleep(0.2)
            with self.lock:
                if not self.processes or self.directory.name != session_id:
                    return
                status = self.status()
                if status["state"] in ("failed", "cancelled"):
                    self.stop()
                    self.terminal_status = status
                    return

    def status(self):
        with self.lock:
            if self.terminal_status:
                return self.terminal_status
            if self.directory is None:
                return dict(state="idle", message="No simulation running")
            status_file = self.directory / "status.json"
            data = (
                json.loads(status_file.read_text())
                if status_file.exists()
                else dict(
                    state="starting", message="Starting Gazebo and waiting for odometry"
                )
            )
            data["session_id"] = self.directory.name
            if any(p.poll() is not None for p in self.processes):
                if data["state"] not in ("succeeded", "failed", "cancelled"):
                    data = dict(
                        state="failed",
                        message="A simulation process exited. See "
                        + str(self.directory / "process.log"),
                        session_id=self.directory.name,
                        exit_codes=[p.poll() for p in self.processes],
                    )
                self.stop()
                self.terminal_status = data
            return data

    def stop(self):
        with self.lock:
            # Stop the controller first so it can publish zero before the bridge exits.
            for process in reversed(self.processes):
                if process.poll() is None:
                    os.killpg(process.pid, signal.SIGINT)
                    try:
                        process.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        os.killpg(process.pid, signal.SIGKILL)
                        process.wait()
            self.processes = []
            if self.log:
                self.log.close()
                self.log = None
            self.terminal_status = dict(state="stopped", message="Simulation stopped")
            return self.terminal_status


def main():
    parser = argparse.ArgumentParser(
        description="Execute an exported physical RRT path locally"
    )
    parser.add_argument("snapshot", type=Path)
    parser.add_argument("--headless", action="store_true")
    args = parser.parse_args()
    payload = json.loads(args.snapshot.read_text())
    manager = SimulationManager()
    manager.launch(payload["environment"], payload["path"], gui=not args.headless)
    import time

    try:
        while True:
            result = manager.status()
            if result["state"] in ("succeeded", "failed", "cancelled"):
                print(json.dumps(result, indent=2))
                break
            time.sleep(0.5)
    finally:
        manager.stop()


if __name__ == "__main__":
    main()
