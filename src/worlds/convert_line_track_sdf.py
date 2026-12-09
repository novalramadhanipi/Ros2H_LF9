"""Convert the user's Gazebo Sim track SDF to a Gazebo Classic world.

The source ``line_track_gz.sdf`` at the repository root targets Gazebo Sim
(SDF 1.8 + gz-sim plugins) and draws the line with visuals only.  Gazebo Classic
11 cannot load SDF 1.8, and its IR ray sensors only respond to *collision*
geometry, so this script writes a Classic-compatible copy with:

  * SDF version 1.6,
  * the gz-sim system plugins removed (Classic provides physics/sensors),
  * a collision for every line segment/joint, tagged ``laser_retro=10``,
  * ``laser_retro=100`` on the white floor collision,
  * a ``line_track_gz_meta.json`` holding the spawn/finish pose.

The original file is never modified.
"""

import copy
import json
import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

BASE_DIR = Path(__file__).resolve().parent
SOURCE = BASE_DIR.parent.parent / "line_track_gz.sdf"
TARGET = BASE_DIR / "line_track_gz.world"
META = BASE_DIR / "line_track_gz_meta.json"

FLOOR_RETRO = "100"
LINE_RETRO = "10"

# Spawn the robot this far behind the start so the front IR array sits on the
# first 5 cm of the line (sensor x offset is 0.10 m).
SPAWN_BACKOFF = 0.05
SENSOR_X = 0.10


def make_collision(visual):
    """Mirror a visual element as a collision with low laser reflectivity."""
    collision = copy.deepcopy(visual)
    collision.tag = "collision"
    collision.set("name", "col_" + visual.get("name", "part"))
    for material in collision.findall("material"):
        collision.remove(material)

    retro = ET.Element("laser_retro")
    retro.text = LINE_RETRO
    pose = collision.find("pose")
    if pose is not None:
        collision.insert(list(collision).index(pose) + 1, retro)
    else:
        collision.insert(0, retro)

    surface = ET.SubElement(collision, "surface")
    friction = ET.SubElement(surface, "friction")
    ode = ET.SubElement(friction, "ode")
    ET.SubElement(ode, "mu").text = "1.0"
    ET.SubElement(ode, "mu2").text = "1.0"
    return collision


def add_floor_retro(floor):
    collision = floor.find("collision")
    retro = ET.Element("laser_retro")
    retro.text = FLOOR_RETRO
    pose = collision.find("pose")
    if pose is not None:
        collision.insert(list(collision).index(pose) + 1, retro)
    else:
        collision.insert(0, retro)


def _ends(pose, length):
    x, y, _z, _r, _p, yaw = pose
    dx, dy = math.cos(yaw) * length / 2.0, math.sin(yaw) * length / 2.0
    return (x - dx, y - dy), (x + dx, y + dy)


def _dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def track_geometry(source):
    """Return (spawn, finish, length, min_radius) for the source SDF."""
    root = ET.parse(source).getroot()
    line = root.find(".//model[@name='line_track']/link[@name='line']")

    segments, joints = [], []
    for child in line:
        pose = [float(v) for v in child.find("pose").text.split()]
        geometry = child.find("geometry")
        if geometry.find("box") is not None:
            size = [float(v) for v in geometry.find("box/size").text.split()]
            segments.append((pose, size))
        elif geometry.find("cylinder") is not None:
            cyl = geometry.find("cylinder")
            joints.append((pose, float(cyl.find("radius").text)))

    # Start = free end of the first segment (the end away from the first joint).
    a0, b0 = _ends(segments[0][0], segments[0][1][0])
    j0 = (joints[0][0][0], joints[0][0][1])
    start = a0 if _dist(a0, j0) > _dist(b0, j0) else b0

    # Walk the vertices to recover the polyline and its length.
    points = [start]
    for pose, _radius in joints:
        points.append((pose[0], pose[1]))
    length = sum(_dist(points[i], points[i + 1]) for i in range(len(points) - 1))

    # Finish = last joint (the final vertex of the open line).
    finish = (joints[-1][0][0], joints[-1][0][1])

    forward = (
        (j0[0] - start[0]) / _dist(start, j0),
        (j0[1] - start[1]) / _dist(start, j0),
    )
    yaw = math.atan2(forward[1], forward[0])

    spawn = (
        start[0] - SPAWN_BACKOFF * forward[0],
        start[1] - SPAWN_BACKOFF * forward[1],
    )
    sensor = (spawn[0] + SENSOR_X * forward[0], spawn[1] + SENSOR_X * forward[1])

    # Minimum radius over a 3-vertex window (informational only).
    radii = []
    for i in range(3, len(points) - 3):
        a, b, c = points[i - 3], points[i], points[i + 3]
        cross = abs((b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0]))
        if cross < 1e-12:
            continue
        ab = _dist(a, b)
        bc = _dist(b, c)
        ca = _dist(c, a)
        radii.append(ab * bc * ca / (2.0 * cross))

    width = segments[0][1][1]
    return spawn, yaw, finish, length, min(radii) if radii else 0.0, width, sensor


def convert(source: Path, target: Path, meta_path: Path):
    if not source.exists():
        raise SystemExit(f"source SDF not found: {source}")

    tree = ET.parse(source)
    root = tree.getroot()
    root.set("version", "1.6")

    world = root.find("world")
    for plugin in list(world.findall("plugin")):
        world.remove(plugin)

    # White floor: make it highly reflective for the IR rays.
    floor = world.find(".//model[@name='line_track']/link[@name='floor']")
    add_floor_retro(floor)

    # Black line: mirror every visual with a collision.
    line = world.find(".//model[@name='line_track']/link[@name='line']")
    visuals = line.findall("visual")
    for visual in visuals:
        line.remove(visual)
    for visual in visuals:
        line.append(make_collision(visual))
    for visual in visuals:
        line.append(visual)

    tree.write(target, encoding="UTF-8", xml_declaration=True)

    spawn, yaw, finish, length, min_radius, width, sensor = track_geometry(source)
    meta = {
        "start": {"x": round(spawn[0], 4), "y": round(spawn[1], 4), "yaw": round(yaw, 4)},
        "finish": {"x": round(finish[0], 4), "y": round(finish[1], 4),
                   "yaw": round(math.pi, 4)},
        "length": round(length, 3),
        "line_width": round(width, 4),
        "min_radius": round(min_radius, 3),
        "sensor_on_line_at": {"x": round(sensor[0], 4), "y": round(sensor[1], 4)},
        "source": source.name,
    }
    meta_path.write_text(json.dumps(meta, indent=2) + "\n")

    print(f"wrote {target} ({target.stat().st_size} bytes)")
    print(f"wrote {meta_path}")
    print(f"  line collisions: {len(visuals)}")
    print(f"  floor laser_retro: {FLOOR_RETRO}, line laser_retro: {LINE_RETRO}")
    print(f"  track length: {length:.3f} m, width: {width * 1000:.1f} mm, "
          f"min radius: {min_radius:.3f} m")
    print(f"  spawn: ({spawn[0]:.3f}, {spawn[1]:.3f}, yaw {yaw:.4f}) "
          f"sensor at ({sensor[0]:.3f}, {sensor[1]:.3f})")


if __name__ == "__main__":
    src = Path(sys.argv[1]) if len(sys.argv) > 1 else SOURCE
    dst = Path(sys.argv[2]) if len(sys.argv) > 2 else TARGET
    convert(src, dst, META)
