"""Regression checks for footprint clearance and faithful world geometry."""

import math
import tempfile
import unittest
from pathlib import Path
import xml.etree.ElementTree as ET

from simulation.coordinate_transform import CoordinateTransform
from simulation.environment_validator import (
    validate_environment,
    run_planner,
    validate_path,
    triangulate,
)
from simulation.robot_geometry import bounding_radius
from simulation.world_generator import generate_world


def environment(**changes):
    payload = dict(
        algorithm="rrt",
        width=400,
        height=300,
        start=[40, 40],
        goal=[360, 260],
        step_size=20,
        goal_threshold=30,
        max_iterations=1000,
        seed=42,
        obstacles=[],
        planning_mode="physical",
    )
    payload.update(changes)
    return validate_environment(payload)


class GeometryTests(unittest.TestCase):
    def test_transform_round_trip(self):
        transform = CoordinateTransform(600)
        for point in ([0, 0], [800, 600], [32.25, 531.7]):
            self.assertLess(
                math.dist(point, transform.inverse(transform.forward(point))), 1e-9
            )

    def test_radius_and_minimum(self):
        self.assertAlmostEqual(bounding_radius(), math.hypot(0.19, 0.11))
        with self.assertRaises(ValueError):
            environment(safety_margin=0.001)
        self.assertGreater(environment(clearance=0)["clearance"], 21.95)

    def edge(self, obstacles, start, end, mode="physical"):
        payload = environment(obstacles=obstacles, planning_mode=mode)
        return run_planner(
            dict(payload, validate_edge=True, edge_start=start, edge_end=end)
        )["valid"]

    def test_full_edge_circle_and_boundary(self):
        obstacles = [dict(type="circle", x=200, y=150, radius=20)]
        self.assertFalse(self.edge(obstacles, [60, 150], [340, 150]))
        self.assertFalse(self.edge(obstacles, [60, 190], [340, 190]))
        self.assertTrue(self.edge(obstacles, [60, 210], [340, 210]))
        self.assertFalse(self.edge([], [10, 40], [100, 40]))
        self.assertTrue(self.edge([], [10, 40], [100, 40], "point"))

    def test_rotated_rectangle(self):
        obstacles = [
            dict(
                type="rectangle",
                x=170,
                y=140,
                width=60,
                height=20,
                rotation=math.pi / 2,
            )
        ]
        self.assertFalse(self.edge(obstacles, [40, 100], [360, 100]))
        self.assertTrue(self.edge(obstacles, [40, 70], [360, 70]))

    def test_concave_polygon(self):
        polygon = dict(
            type="polygon",
            vertices=[
                [100, 100],
                [200, 100],
                [200, 150],
                [150, 150],
                [150, 200],
                [100, 200],
            ],
        )
        self.assertEqual(len(triangulate(polygon["vertices"])), 4)
        self.assertFalse(self.edge([polygon], [50, 125], [250, 125]))
        self.assertTrue(self.edge([polygon], [190, 190], [250, 250]))
        with self.assertRaises(ValueError):
            triangulate([[0, 0], [100, 100], [0, 100], [100, 0]])

    def test_narrow_passage_and_no_path(self):
        obstacles = [
            dict(type="rectangle", x=180, y=0, width=40, height=130),
            dict(type="rectangle", x=180, y=170, width=40, height=130),
        ]
        self.assertTrue(self.edge(obstacles, [60, 150], [340, 150], "point"))
        self.assertFalse(self.edge(obstacles, [60, 150], [340, 150]))
        for algorithm in ("rrt", "rrt_star"):
            result = run_planner(environment(algorithm=algorithm, obstacles=obstacles))
            self.assertFalse(result["success"])

    def test_invalid_start_and_goal(self):
        for key in ("start", "goal"):
            self.assertFalse(run_planner(environment(**{key: [5, 5]}))["success"])

    def test_world_original_footprints_and_overlap(self):
        obstacles = [
            dict(type="circle", x=100, y=100, radius=20),
            dict(type="rectangle", x=90, y=90, width=40, height=20, rotation=0.4),
            dict(type="triangle", vertices=[[250, 100], [270, 140], [230, 140]]),
        ]
        payload = environment(obstacles=obstacles)
        with tempfile.TemporaryDirectory() as directory:
            output, points, yaw = generate_world(
                payload, [[40, 40], [40, 260]], directory
            )
            world = ET.parse(output).getroot().find("world")
            self.assertEqual(len(world.findall("model")), 7)
            self.assertEqual(
                world.findtext(
                    "model[@name='obstacle_0']/link/collision/geometry/cylinder/radius"
                ),
                "0.2",
            )
            self.assertTrue(
                all(
                    m.findtext("static") == "true"
                    for m in world.findall("model")
                    if m.get("name") != "rrt_rover"
                )
            )
            self.assertIn("-0.4", world.findtext("model[@name='obstacle_1']/pose"))
            self.assertEqual(len(list(Path(directory).glob("*.obj"))), 1)

    def test_complete_path_rejection(self):
        payload = environment(obstacles=[dict(type="circle", x=200, y=150, radius=20)])
        with self.assertRaises(ValueError):
            validate_path(payload, [payload["start"], payload["goal"]])


if __name__ == "__main__":
    unittest.main()
