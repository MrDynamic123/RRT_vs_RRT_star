"""Generate static Gazebo geometry from the original logical environment."""

import math
from pathlib import Path
import xml.etree.ElementTree as ET
from .coordinate_transform import CoordinateTransform
from .environment_validator import SETTINGS, triangulate
from .robot_geometry import ROOT, MODEL


def element(parent, tag, text=None, **attributes):
    result = ET.SubElement(parent, tag, attributes)
    if text is not None:
        result.text = str(text)
    return result


def generate_world(environment, path, directory):
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    tree = ET.parse(ROOT / "ros2_ws/src/rrt_gazebo/worlds/empty_test.sdf")
    world = tree.getroot().find("world")
    world.set("name", "rrt_session")
    transform = CoordinateTransform(environment["height"], SETTINGS["metres_per_unit"])
    scale = transform.scale
    converted = [transform.forward(p) for p in path]
    yaw = 0.0
    if len(converted) > 1:
        yaw = math.atan2(
            converted[1][1] - converted[0][1], converted[1][0] - converted[0][0]
        )
    world.remove(world.find("include"))
    rover = ET.parse(MODEL).getroot().find("model")
    element(rover, "pose", f"{converted[0][0]} {converted[0][1]} 0.002 0 0 {yaw}")
    for link in rover.findall("link"):
        for collision in link.findall("collision"):
            sensor = element(
                link, "sensor", name=collision.get("name") + "_contact", type="contact"
            )
            element(sensor, "always_on", "true")
            element(sensor, "update_rate", 30)
            element(sensor, "topic", "/contacts")
            element(element(sensor, "contact"), "collision", collision.get("name"))
    element(
        world,
        "plugin",
        filename="gz-sim-contact-system",
        name="gz::sim::systems::Contact",
    )
    world.append(rover)
    ground = world.find("model[@name='ground']")
    element(
        ground,
        "pose",
        f'{environment["width"]*scale/2} {environment["height"]*scale/2} 0 0 0 0',
    )
    for size in ground.findall(".//plane/size"):
        size.text = f'{environment["width"]*scale+2} {environment["height"]*scale+2}'
    height = SETTINGS["obstacle_height"]

    def model(name, pose, geometry, collision=True):
        body = element(world, "model", name=name)
        element(body, "static", "true")
        element(body, "pose", pose)
        link = element(body, "link", name="body")
        for tag in (("collision", "visual") if collision else ("visual",)):
            shape = element(link, tag, name=tag)
            shape.append(ET.fromstring(ET.tostring(geometry)))
            if tag == "visual":
                material = element(shape, "material")
                element(
                    material,
                    "diffuse",
                    "0.39 0.46 0.54 1" if collision else "0.33 0.45 0.40 1",
                )

    for index, obstacle in enumerate(environment["obstacles"]):
        kind = obstacle["type"]
        geometry = ET.Element("geometry")
        if kind == "circle":
            x, y = transform.forward([obstacle["x"], obstacle["y"]])
            cylinder = element(geometry, "cylinder")
            element(cylinder, "radius", obstacle["radius"] * scale)
            element(cylinder, "length", height)
            model(f"obstacle_{index}", f"{x} {y} {height/2} 0 0 0", geometry)
        elif kind == "rectangle":
            x, y = transform.forward(
                [
                    obstacle["x"] + obstacle["width"] / 2,
                    obstacle["y"] + obstacle["height"] / 2,
                ]
            )
            element(
                element(geometry, "box"),
                "size",
                f'{obstacle["width"]*scale} {obstacle["height"]*scale} {height}',
            )
            model(
                f"obstacle_{index}",
                f'{x} {y} {height/2} 0 0 {-obstacle["rotation"]}',
                geometry,
            )
        else:
            for part, triangle in enumerate(triangulate(obstacle["vertices"])):
                vertices = [transform.forward(v) for v in reversed(triangle)]
                mesh_file = directory / f"obstacle_{index}_{part}.obj"
                prism = [(x, y, z) for z in (0, height) for x, y in vertices]
                faces = [
                    (1, 3, 2),
                    (4, 5, 6),
                    (1, 2, 5),
                    (1, 5, 4),
                    (2, 3, 6),
                    (2, 6, 5),
                    (3, 1, 4),
                    (3, 4, 6),
                ]
                lines = [f"v {x} {y} {z}" for x, y, z in prism]
                for normal_index, face in enumerate(faces, start=1):
                    a, b, c = [prism[index - 1] for index in face]
                    u = [b[i] - a[i] for i in range(3)]
                    v = [c[i] - a[i] for i in range(3)]
                    normal = [
                        u[1] * v[2] - u[2] * v[1],
                        u[2] * v[0] - u[0] * v[2],
                        u[0] * v[1] - u[1] * v[0],
                    ]
                    length = math.sqrt(sum(value * value for value in normal))
                    lines.append(
                        "vn " + " ".join(str(value / length) for value in normal)
                    )
                    lines.append(
                        "f " + " ".join(f"{index}//{normal_index}" for index in face)
                    )
                mesh_file.write_text("\n".join(lines) + "\n")
                geometry = ET.Element("geometry")
                element(element(geometry, "mesh"), "uri", mesh_file.resolve().as_uri())
                model(f"obstacle_{index}_{part}", "0 0 0 0 0 0", geometry)
    for name, point in (("start", converted[0]), ("goal", converted[-1])):
        geometry = ET.Element("geometry")
        cylinder = element(geometry, "cylinder")
        element(cylinder, "radius", 0.08)
        element(cylinder, "length", 0.002)
        model(name, f"{point[0]} {point[1]} 0.002 0 0 0", geometry, False)
    ET.indent(tree, space="  ")
    output = directory / "world.sdf"
    tree.write(output, encoding="utf-8", xml_declaration=True)
    return output, converted, yaw
