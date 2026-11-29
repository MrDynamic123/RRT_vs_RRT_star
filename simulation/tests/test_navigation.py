"""Integration tests using real Gazebo, ROS bridge and waypoint controller."""

import json
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

ROOT = Path(__file__).resolve().parents[2]


def run_path(points):
    with tempfile.TemporaryDirectory(prefix="rrt-navigation-") as directory:
        session = Path(directory) / "session.json"
        session.write_text(
            json.dumps(dict(world_path=points, safety_margin=0.05, spawn_yaw=0))
        )
        environment = os.environ.copy()
        environment["GZ_PARTITION"] = f"rrt-nav-{os.getpid()}"
        environment["ROS_DOMAIN_ID"] = str(50 + os.getpid() % 100)
        environment["GZ_SIM_RESOURCE_PATH"] = str(
            ROOT / "ros2_ws/src/rrt_description/models"
        )
        commands = [
            [
                "gz",
                "sim",
                "-s",
                "-r",
                str(ROOT / "ros2_ws/src/rrt_gazebo/worlds/empty_test.sdf"),
            ],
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
                "ros2",
                "run",
                "rrt_navigation",
                "waypoint_follower",
                "--ros-args",
                "--params-file",
                str(ROOT / "ros2_ws/src/rrt_navigation/config/controller.yaml"),
                "-p",
                "session:=" + str(session),
            ],
        ]
        processes = []
        log = open(Path(directory) / "process.log", "w+")
        try:
            for command in commands:
                processes.append(
                    subprocess.Popen(
                        command,
                        env=environment,
                        start_new_session=True,
                        stdout=log,
                        stderr=log,
                    )
                )
            deadline = time.monotonic() + 180
            while time.monotonic() < deadline:
                status = session.with_name("status.json")
                if status.exists():
                    data = json.loads(status.read_text())
                    if data["state"] in ("succeeded", "failed"):
                        print(json.dumps(data), flush=True)
                        assert data["state"] == "succeeded", data
                        return data
                if any(p.poll() is not None for p in processes):
                    raise RuntimeError("A simulation process exited")
                time.sleep(0.2)
            raise TimeoutError("Navigation did not finish")
        except Exception:
            log.seek(0)
            print(log.read())
            raise
        finally:
            for process in reversed(processes):
                if process.poll() is None:
                    os.killpg(process.pid, signal.SIGINT)
                    try:
                        process.wait(timeout=8)
                    except subprocess.TimeoutExpired:
                        os.killpg(process.pid, signal.SIGKILL)
                        process.wait()
            log.close()


if __name__ == "__main__":
    for points in [
        [[0, 0], [0.5, 0]],
        [[0, 0], [0.4, 0], [0.4, 0.4]],
        [[0, 0], [0.4, 0], [0.4, 0.4], [0, 0.4], [0, 0.1]],
    ]:
        run_path(points)
