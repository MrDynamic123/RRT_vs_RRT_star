"""Feedback waypoint navigation with wall-clock safety watchdogs."""

import json
import math
from pathlib import Path
import time
import signal

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import QoSProfile, DurabilityPolicy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry, Path as RosPath
from std_msgs.msg import String
from gz.transport13 import Node as GazeboNode
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.contacts_pb2 import Contacts
from .navigation_utils import normalize_angle, segment_distance


class WaypointFollower(Node):
    def __init__(self):
        super().__init__("waypoint_follower")
        self.declare_parameter("session", "")
        defaults = dict(
            max_linear_velocity=10.00,
            max_angular_velocity=0.7,
            linear_gain=1.0,
            angular_gain=2.5,
            waypoint_tolerance=0.008,
            goal_tolerance=0.015,
            heading_tolerance=0.04,
            control_frequency=30.0,
            odometry_timeout=1.0,
            navigation_timeout=600.0,
            stall_timeout=20.0,
            readiness_timeout=30.0,
            max_odometry_divergence=0.25,
        )
        self.settings = {}
        for key, default in defaults.items():
            self.declare_parameter(key, default)
            value = float(self.get_parameter(key).value)
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"Invalid controller parameter {key}")
            self.settings[key] = value
        self.session_file = Path(self.get_parameter("session").value)
        self.session = json.loads(self.session_file.read_text())
        self.path = [[float(v) for v in point] for point in self.session["world_path"]]
        if not self.path or any(
            len(p) != 2 or not all(math.isfinite(v) for v in p) for p in self.path
        ):
            raise ValueError("Invalid waypoint path")
        self.margin = self.session["safety_margin"]
        if self.margin < 0.03:
            raise ValueError("Tracking requires at least 0.03 m safety margin")
        self.truth = None
        self.truth_received = None
        self.transport = GazeboNode()
        world = self.session.get("world_name", "rrt_test")
        self.transport.subscribe(
            Pose_V, f"/world/{world}/dynamic_pose/info", self.ground_truth
        )
        self.collision_count = 0
        self.contacts_received = False
        for topic in self.session.get("contact_topics", []):
            self.transport.subscribe(Contacts, topic, self.contacts)
        self.pose = None
        self.received = None
        self.started = time.monotonic()
        self.last_progress = self.started
        self.best_distance = math.inf
        self.index = 1 if len(self.path) > 1 else 0
        self.done = False
        self.errors = []
        self.length = 0.0
        self.previous = None
        self.cmd = self.create_publisher(Twist, "/cmd_vel", 10)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.planned = self.create_publisher(RosPath, "/planned_path", qos)
        self.executed = self.create_publisher(RosPath, "/executed_path", qos)
        self.status = self.create_publisher(String, "/navigation_status", qos)
        self.trajectory = RosPath()
        self.trajectory.header.frame_id = "world"
        self.create_subscription(Odometry, "/odom", self.odometry, 20)
        self.timer = self.create_timer(
            1 / self.settings["control_frequency"],
            self.control,
            clock=Clock(clock_type=ClockType.STEADY_TIME),
        )
        self.report("waiting", "Waiting for odometry")

    def report(self, state, message):
        data = dict(
            state=state,
            message=message,
            waypoint=self.index,
            elapsed_seconds=time.monotonic() - self.started,
            executed_length=self.length,
            collision_occurrences=(
                self.collision_count if self.contacts_received else None
            ),
            mean_cross_track_error=sum(self.errors) / max(1, len(self.errors)),
            max_cross_track_error=max(self.errors, default=0),
            final_goal_error=(
                None if self.truth is None else math.dist(self.truth[:2], self.path[-1])
            ),
        )
        output = self.session_file.with_name("status.json")
        temporary = output.with_suffix(".tmp")
        temporary.write_text(json.dumps(data))
        temporary.replace(output)
        self.status.publish(String(data=json.dumps(data)))

    def finish(self, state, message):
        self.done = True
        self.cmd.publish(Twist())
        self.report(state, message)

    def contacts(self, message):
        self.contacts_received = True
        for contact in message.contact:
            names = contact.collision1.name + " " + contact.collision2.name
            if "obstacle_" in names:
                self.collision_count = 1

    def ground_truth(self, message):
        for pose in message.pose:
            if pose.name == "rrt_rover":
                q = pose.orientation
                yaw = math.atan2(
                    2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)
                )
                self.truth = (pose.position.x, pose.position.y, yaw)
                self.truth_received = time.monotonic()

    def odometry(self, message):
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        if stamp < getattr(self, "_last_stamp", stamp):
            self.finish("failed", "Simulation time reset")
        self._last_stamp = stamp
        position = message.pose.pose.position
        q = message.pose.pose.orientation
        local_yaw = math.atan2(
            2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)
        )
        # DiffDrive odometry starts at zero. Transform once into the world frame.
        x0, y0 = self.path[0]
        yaw0 = self.session.get("spawn_yaw", 0.0)
        x = x0 + math.cos(yaw0) * position.x - math.sin(yaw0) * position.y
        y = y0 + math.sin(yaw0) * position.x + math.cos(yaw0) * position.y
        self.wheel_pose = (x, y, normalize_angle(local_yaw + yaw0))
        # Gazebo ground truth supplies simulated localization correction.
        self.pose = self.truth or self.wheel_pose
        x, y = self.pose[:2]
        self.received = time.monotonic()
        if self.previous:
            self.length += math.dist((x, y), self.previous)
        self.previous = (x, y)
        pose = PoseStamped()
        pose.header = message.header
        pose.header.frame_id = "world"
        pose.pose.position.x, pose.pose.position.y = x, y
        pose.pose.orientation.z = math.sin(self.pose[2] / 2)
        pose.pose.orientation.w = math.cos(self.pose[2] / 2)
        self.trajectory.poses.append(pose)
        self.trajectory.header.stamp = message.header.stamp
        if len(self.trajectory.poses) % 10 == 0:
            self.executed.publish(self.trajectory)

    def control(self):
        if self.done:
            self.cmd.publish(Twist())
            return
        now = time.monotonic()
        if self.pose is None or self.truth is None:
            if now - self.started > self.settings["readiness_timeout"]:
                self.finish("failed", "Odometry readiness timed out")
            return
        if now - self.received > self.settings["odometry_timeout"]:
            self.finish("failed", "Odometry became unavailable")
            return
        if now - self.started > self.settings["navigation_timeout"]:
            self.finish("failed", "Navigation timed out")
            return
        if self.collision_count:
            self.finish("failed", "Robot contacted an obstacle")
            return
        if now - self.truth_received > self.settings["odometry_timeout"]:
            self.finish("failed", "Ground-truth safety feedback became unavailable")
            return
        if (
            math.dist(self.wheel_pose[:2], self.truth[:2])
            > self.settings["max_odometry_divergence"]
        ):
            self.finish("failed", "Wheel odometry diverged from physical motion")
            return
        target = self.path[self.index]
        error = segment_distance(self.truth, self.path[max(0, self.index - 1)], target)
        self.errors.append(error)
        if error > self.margin * 0.6:
            self.finish("failed", "Tracking error exceeded the safety margin")
            return
        distance = math.dist(self.pose[:2], target)
        tolerance = (
            self.settings["goal_tolerance"]
            if self.index == len(self.path) - 1
            else self.settings["waypoint_tolerance"]
        )
        if distance <= tolerance:
            self.cmd.publish(Twist())
            if self.index == len(self.path) - 1:
                self.finish("succeeded", "Goal reached")
            else:
                self.index += 1
                self.best_distance = math.inf
                self.last_progress = now
            return
        if distance < self.best_distance - 0.002:
            self.best_distance = distance
            self.last_progress = now
        if now - self.last_progress > self.settings["stall_timeout"]:
            self.finish("failed", "Navigation stalled")
            return
        heading = normalize_angle(
            math.atan2(target[1] - self.pose[1], target[0] - self.pose[0])
            - self.pose[2]
        )
        command = Twist()
        command.angular.z = max(
            -self.settings["max_angular_velocity"],
            min(
                self.settings["max_angular_velocity"],
                self.settings["angular_gain"] * heading,
            ),
        )
        if abs(heading) < self.settings["heading_tolerance"]:
            command.linear.x = min(
                self.settings["max_linear_velocity"],
                math.sqrt(0.2 * self.margin),
                self.settings["linear_gain"] * distance,
            )
        self.cmd.publish(command)
        if int(now * 10) != getattr(self, "_last_report", None):
            self._last_report = int(now * 10)
            self.report("running", "Following planner waypoints")
            path = RosPath()
            path.header = self.trajectory.header
            for x, y in self.path:
                pose = PoseStamped()
                pose.header = path.header
                pose.pose.position.x, pose.pose.position.y = x, y
                pose.pose.orientation.w = 1.0
                path.poses.append(pose)
            self.planned.publish(path)


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)

    def interrupt(signum, frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGINT, interrupt)
    signal.signal(signal.SIGTERM, interrupt)
    node = None
    try:
        node = WaypointFollower()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node:
            node.cmd.publish(Twist())
            if not node.done:
                node.report("cancelled", "Navigation stopped")
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
