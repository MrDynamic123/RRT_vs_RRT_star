"""Run independent rover motion checks against Gazebo ground truth."""

import math
import os
from pathlib import Path
import signal
import subprocess
import time

from gz.transport13 import Node
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.twist_pb2 import Twist

ROOT = Path(__file__).resolve().parents[2]


def main():
    environment = os.environ.copy()
    environment["GZ_PARTITION"] = f"rrt-test-{os.getpid()}"
    os.environ["GZ_PARTITION"] = environment["GZ_PARTITION"]
    environment["GZ_SIM_RESOURCE_PATH"] = str(
        ROOT / "ros2_ws/src/rrt_description/models"
    )
    latest = {}
    node = Node()

    def receive(message):
        for pose in message.pose:
            if pose.name == "rrt_rover":
                latest["pose"] = pose
                latest["received"] = time.monotonic()

    node.subscribe(Pose_V, "/world/rrt_test/dynamic_pose/info", receive)
    publisher = node.advertise("/cmd_vel", Twist)
    process = subprocess.Popen(
        [
            "gz",
            "sim",
            "-s",
            "-r",
            str(ROOT / "ros2_ws/src/rrt_gazebo/worlds/empty_test.sdf"),
        ],
        env=environment,
        start_new_session=True,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.PIPE,
    )

    def sample():
        assert time.monotonic() - latest["received"] < 1, "Pose feedback lost"
        pose = latest["pose"]
        q = pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return pose.position.x, pose.position.y, pose.position.z, yaw

    def command(linear, angular, duration):
        deadline = time.monotonic() + duration
        message = Twist()
        message.linear.x = linear
        message.angular.z = angular
        while time.monotonic() < deadline:
            publisher.publish(message)
            time.sleep(0.05)

    try:
        deadline = time.monotonic() + 30
        while "pose" not in latest:
            if process.poll() is not None:
                raise RuntimeError(process.stderr.read().decode())
            if time.monotonic() > deadline:
                raise TimeoutError("No Gazebo ground-truth pose")
            time.sleep(0.05)
        command(0, 0, 2)
        for name, linear, angular in [
            ("stationary", 0, 0),
            ("forward", 0.2, 0),
            ("backward", -0.2, 0),
            ("counterclockwise", 0, 0.5),
            ("clockwise", 0, -0.5),
            ("curve", 0.15, 0.4),
        ]:
            before = sample()
            command(linear, angular, 2)
            after = sample()
            displacement = math.hypot(after[0] - before[0], after[1] - before[1])
            rotation = math.atan2(
                math.sin(after[3] - before[3]), math.cos(after[3] - before[3])
            )
            print(
                name,
                "distance",
                round(displacement, 4),
                "rotation",
                round(rotation, 4),
                "height",
                round(after[2], 4),
                flush=True,
            )
            assert abs(after[2]) < 0.02, "Rover height unstable"
            if linear:
                travel = (after[0] - before[0]) * math.cos(before[3]) + (
                    after[1] - before[1]
                ) * math.sin(before[3])
                assert travel * linear > 0.005, "Incorrect travel direction"
            if angular:
                assert rotation * angular > 0.05, "Incorrect turn direction"
            command(0, 0, 1)
            stopped = sample()
            command(0, 0, 1)
            end = sample()
            assert (
                math.hypot(end[0] - stopped[0], end[1] - stopped[1]) < 0.01
            ), "Failed to stop"
    finally:
        publisher.publish(Twist())
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()


if __name__ == "__main__":
    main()
