"""Derive a conservative sweep radius from authored collision geometry."""

import math
from pathlib import Path
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
MODEL = ROOT / "ros2_ws/src/rrt_description/models/rrt_rover/model.sdf"


def bounding_radius():
    model = ET.parse(MODEL).getroot().find("model")
    radii = []
    for link in model.findall("link"):
        x, y, _, roll, pitch, _ = map(float, link.findtext("pose").split())
        for collision in link.findall("collision"):
            geometry = collision.find("geometry")
            box = geometry.find("box")
            if box is not None:
                if roll or pitch:
                    raise ValueError("Unsupported tilted box in footprint calculation")
                sx, sy, _ = map(float, box.findtext("size").split())
                radii.append(math.hypot(abs(x) + sx / 2, abs(y) + sy / 2))
            else:
                cylinder = geometry.find("cylinder")
                if cylinder is None:
                    raise ValueError("Unsupported robot collision geometry")
                radius = float(cylinder.findtext("radius"))
                half_width = float(cylinder.findtext("length")) / 2
                # A sphere enclosing the cylinder also bounds its entire swivel sweep.
                extent = math.hypot(radius, half_width)
                if link.get("name") == "caster_wheel":
                    swivel = model.find("link[@name='caster_fork']")
                    pivot = list(map(float, swivel.findtext("pose").split()))
                    radii.append(
                        math.hypot(*pivot[:2])
                        + math.hypot(x - pivot[0], y - pivot[1])
                        + extent
                    )
                else:
                    radii.append(math.hypot(x, y) + extent)
    return max(radii)
