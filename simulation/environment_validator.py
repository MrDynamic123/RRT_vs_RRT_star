"""Validate environment geometry and planner paths before physical execution."""

import copy
import json
import math
from pathlib import Path
import subprocess
import yaml

from .robot_geometry import ROOT, bounding_radius

SETTINGS = yaml.safe_load(
    (Path(__file__).parent / "config/simulation.yaml").read_text()
)


def number(value, name):
    if (
        isinstance(value, bool)
        or not isinstance(value, (int, float))
        or not math.isfinite(value)
    ):
        raise ValueError(f"{name} must be a finite number")
    return value


def triangulate(vertices):
    """Ear clipping for a simple polygon. Reject degenerate or intersecting input."""
    points = [list(p) for p in vertices]

    def cross(a, b, c):
        return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])

    def on(a, b, p):
        return (
            abs(cross(a, b, p)) < 1e-9
            and min(a[0], b[0]) <= p[0] <= max(a[0], b[0])
            and min(a[1], b[1]) <= p[1] <= max(a[1], b[1])
        )

    for i in range(len(points)):
        a, b = points[i], points[(i + 1) % len(points)]
        if a == b:
            raise ValueError("Polygon has duplicate adjacent vertices")
        for j in range(i + 1, len(points)):
            if j == i + 1 or (i == 0 and j == len(points) - 1):
                continue
            c, d = points[j], points[(j + 1) % len(points)]
            if (
                cross(a, b, c) * cross(a, b, d) < 0
                and cross(c, d, a) * cross(c, d, b) < 0
                or any((on(a, b, c), on(a, b, d), on(c, d, a), on(c, d, b)))
            ):
                raise ValueError("Polygon edges intersect")
    area = sum(
        a[0] * b[1] - b[0] * a[1] for a, b in zip(points, points[1:] + points[:1])
    )
    if abs(area) < 1e-8:
        raise ValueError("Polygon has zero area")
    if area < 0:
        points.reverse()
    triangles = []
    while len(points) > 3:
        for i, b in enumerate(points):
            a, c = points[i - 1], points[(i + 1) % len(points)]
            if cross(a, b, c) <= 1e-9:
                continue
            others = [
                p
                for j, p in enumerate(points)
                if j not in ((i - 1) % len(points), i, (i + 1) % len(points))
            ]
            if any(
                min(cross(a, b, p), cross(b, c, p), cross(c, a, p)) >= -1e-9
                for p in others
            ):
                continue
            triangles.append([a, b, c])
            points.pop(i)
            break
        else:
            raise ValueError("Polygon cannot be triangulated")
    triangles.append(points)
    return triangles


def validate_environment(payload):
    if not isinstance(payload, dict):
        raise ValueError("Expected an environment object")
    p = copy.deepcopy(payload)
    for name in ("width", "height", "step_size"):
        if not 0 < number(p.get(name), name) <= 2000:
            raise ValueError(f"Invalid {name}")
    if p.get("algorithm") not in ("rrt", "rrt_star"):
        raise ValueError("Select RRT or RRT*")
    for name in ("max_iterations", "seed"):
        value = number(p.get(name), name)
        if int(value) != value or not 0 <= value <= (
            20000 if name == "max_iterations" else 4294967295
        ):
            raise ValueError(f"Invalid {name}")
    if (
        p["max_iterations"] == 0
        or number(p.get("goal_threshold"), "goal threshold") < 0
    ):
        raise ValueError("Invalid planner parameters")
    for name in ("start", "goal"):
        point = p.get(name)
        if not isinstance(point, list) or len(point) != 2:
            raise ValueError(f"Invalid {name}")
        for value in point:
            number(value, name)
    obstacles = p.get("obstacles")
    if not isinstance(obstacles, list) or len(obstacles) > 200:
        raise ValueError("Use at most 200 obstacles")
    for index, obstacle in enumerate(obstacles):
        if not isinstance(obstacle, dict):
            raise ValueError("Invalid obstacle")
        kind = obstacle.setdefault("type", "circle")
        obstacle.setdefault("id", str(index))
        if kind in ("polygon", "triangle"):
            vertices = obstacle.get("vertices")
            if not isinstance(vertices, list) or not 3 <= len(vertices) <= 64:
                raise ValueError("Polygons require 3–64 vertices")
            for point in vertices:
                if not isinstance(point, list) or len(point) != 2:
                    raise ValueError("Invalid polygon vertex")
                for value in point:
                    number(value, "vertex")
            triangulate(vertices)
        elif kind in ("rectangle", "circle"):
            for name in ("x", "y"):
                number(obstacle.get(name), name)
            for name in (("radius",) if kind == "circle" else ("width", "height")):
                if not 0 < number(obstacle.get(name), name) <= 4000:
                    raise ValueError("Invalid obstacle dimensions")
            if kind == "rectangle":
                number(obstacle.setdefault("rotation", 0), "rotation")
        else:
            raise ValueError("Unsupported obstacle type")
        allowed = (
            ("type", "id", "vertices")
            if kind in ("polygon", "triangle")
            else (
                ("type", "id", "x", "y", "radius")
                if kind == "circle"
                else ("type", "id", "x", "y", "width", "height", "rotation")
            )
        )
        p["obstacles"][index] = {key: obstacle[key] for key in allowed}
    mode = p.setdefault("planning_mode", "point")
    if mode not in ("point", "physical"):
        raise ValueError("Invalid planning mode")
    margin = number(
        p.get("safety_margin", SETTINGS["default_safety_margin"]), "safety margin"
    )
    if not SETTINGS["minimum_safety_margin"] <= margin <= 0.5:
        raise ValueError("Safety margin must be between 0.03 and 0.5 m")
    p["safety_margin"] = margin
    p["clearance"] = (
        (bounding_radius() + margin) / SETTINGS["metres_per_unit"]
        if mode == "physical"
        else 0
    )
    fields = (
        "algorithm",
        "width",
        "height",
        "start",
        "goal",
        "step_size",
        "goal_threshold",
        "max_iterations",
        "seed",
        "obstacles",
        "planning_mode",
        "safety_margin",
        "clearance",
    )
    return {name: p[name] for name in fields}


def run_planner(payload):
    process = subprocess.run(
        [str(ROOT / "planner")],
        input=json.dumps(payload, separators=(",", ":")),
        text=True,
        capture_output=True,
        timeout=15,
        check=True,
    )
    return json.loads(process.stdout)


def validate_path(environment, path):
    if environment["planning_mode"] != "physical":
        raise ValueError("Generate a physical-robot path first")
    if not isinstance(path, list) or not 1 <= len(path) <= 20002:
        raise ValueError("Invalid path")
    for point in path:
        if not isinstance(point, list) or len(point) != 2:
            raise ValueError("Invalid path waypoint")
        for value in point:
            number(value, "waypoint")
    if (
        math.dist(path[0], environment["start"]) > 0.002
        or math.dist(path[-1], environment["goal"]) > 0.002
    ):
        raise ValueError("Path endpoints do not match the environment")
    for a, b in zip(path, path[1:] or path):
        request = dict(environment, validate_edge=True, edge_start=a, edge_end=b)
        if not run_planner(request)["valid"]:
            raise ValueError("Path violates robot clearance. Replan before launching")
