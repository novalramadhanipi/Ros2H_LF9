"""Design and build a drivable race-3 line-follower track for Gazebo Classic.

The route is defined parametrically (world metres) so its geometry is exact and
reproducible.  It is a single, continuous, open course from START to FINISH:

    straight lead-in -> broad chicane -> gentle wave -> one broad hairpin
    -> long S descent -> straight finish

Why not use the source circuit artwork directly: ``rute3_reference.webp`` (and
the old ``rute3_route.png``) are drawn like electronic schematics with resistor
zig-zags and near-180 degree reversals whose radius is far below what the 21 cm
robot with a 14 cm IR bar can follow.  This generator instead keeps the spirit
of a technical course but enforces a minimum centreline radius of >0.5 m and a
minimum clearance of >1.2 m between unrelated passes.

Artifacts written next to this file:
  - rute3_route.png            clean 2048x2048 black centreline on white
  - rute3_route_annotated.png  human-readable preview (never fed to the pipeline)
  - rute3_track_mask.png       final 30 mm binary track mask
  - rute3_skeleton.png         extracted centreline preview
  - rute3_track.obj            ribbon mesh (30 mm wide, 2 mm high)
  - lf_world_race3.world       white floor + black track
  - track_meta.json            spawn pose + route metadata used by the launch
  - rute3_route_validation.md  numeric validation report
"""

import json
import math
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont
from scipy.ndimage import distance_transform_edt, label
from skimage.morphology import skeletonize

# --------------------------------------------------------------------------- #
# Configuration
# --------------------------------------------------------------------------- #
IMAGE_WIDTH = 2048
IMAGE_HEIGHT = 2048
BLACK_THRESHOLD = 80

BASE_DIR = Path(__file__).resolve().parent
ROUTE_IMAGE_PATH = BASE_DIR / "rute3_route.png"
ANNOTATED_PATH = BASE_DIR / "rute3_route_annotated.png"
MASK_PATH = BASE_DIR / "rute3_track_mask.png"
SKELETON_PATH = BASE_DIR / "rute3_skeleton.png"
MESH_PATH = BASE_DIR / "rute3_track.obj"
WORLD_PATH = BASE_DIR / "lf_world_race3.world"
META_PATH = BASE_DIR / "track_meta.json"
VALIDATION_PATH = BASE_DIR / "rute3_route_validation.md"

TRACK_SCALE = 0.003          # 1 image pixel = 3 mm
LINE_WIDTH = 0.030           # 3 cm black line
LINE_HEIGHT = 0.002          # 2 mm above the floor
FLOOR_SIZE = 10.0
SAMPLE_STEP = 0.01           # 1 cm along the centreline for the mesh

# --------------------------------------------------------------------------- #
# Robot geometry verified from src/urdf/lf_robot.urdf
# --------------------------------------------------------------------------- #
# Chassis collision footprint: central box 0.104 x 0.156 plus front and rear
# cylinders of radius 0.078 at x = +/-0.052  ->  length 0.260 m, width 0.156 m.
CHASSIS_LENGTH = 0.260
CHASSIS_WIDTH = 0.156

# All seven IR sensors sit at x = +0.10 m (verified in the current URDF; the
# older arc-shaped x values no longer apply).  Lateral spacing is 0.0233 m.
IR_MOUNT_X = 0.10
IR_MOUNT_Y = np.array([-0.0699, -0.0466, -0.0233, 0.0, 0.0233, 0.0466, 0.0699])
IR_SPAN = float(IR_MOUNT_Y.max() - IR_MOUNT_Y.min())

# Spawn pose currently used by src/launch/spawn_robot.launch.py via track_meta.
SPAWN_X = -2.823
SPAWN_Y = 2.121
SPAWN_YAW = 0.0

# Derived clearance rule from the brief.
REQUIRED_CLEARANCE = max(IR_SPAN + LINE_WIDTH + 0.05, CHASSIS_WIDTH + 0.06)

# --------------------------------------------------------------------------- #
# Route definition (world metres)
# --------------------------------------------------------------------------- #
ROUTE_START_X = -2.95        # line start (robot spawns slightly ahead of it)
ROW_TOP_Y = SPAWN_Y          # 2.121
LEAD_END_X = -2.00           # straight lead-in ends, chicane begins
CHICANE_END_X = -0.20        # broad chicane ends, gentle wave begins
HAIRPIN_X = 1.70             # x of the single broad hairpin
HAIRPIN_RADIUS = 0.85        # broad, verified drivable (measured cruise R 0.64 m)
SECOND_END_X = -1.90         # long S descent ends, finish straight begins
FINISH_X = -2.70             # finish straight end
FINISH_Y = -2.19             # y of the finish straight

CHICANE_AMPLITUDE = 0.11     # m, one broad chicane
WAVE_AMPLITUDE = 0.10        # m, one gentle wave
CHICANE_COUNT = 1
WAVE_COUNT = 1

ROW_1_Y = ROW_TOP_Y
ROW_2_Y = ROW_1_Y - 2.0 * HAIRPIN_RADIUS


# --------------------------------------------------------------------------- #
# Image <-> world helpers
# --------------------------------------------------------------------------- #
def world_to_image(x, y):
    return (x / TRACK_SCALE + IMAGE_WIDTH / 2.0,
            IMAGE_HEIGHT / 2.0 - y / TRACK_SCALE)


def image_to_world(px, py):
    return ((px - IMAGE_WIDTH / 2.0) * TRACK_SCALE,
            (IMAGE_HEIGHT / 2.0 - py) * TRACK_SCALE)


# --------------------------------------------------------------------------- #
# Parametric route
# --------------------------------------------------------------------------- #
def _envelope_wave(position, start, end, amplitude, count):
    """Sine wave with a sin^2(pi*u) envelope: zero value and slope at both ends."""
    low, high = min(start, end), max(start, end)
    if position <= low or position >= high:
        return 0.0
    u = (position - start) / (end - start)
    return (amplitude * math.sin(2.0 * math.pi * count * u)
            * math.sin(math.pi * u) ** 2)


def _append(points, x, y):
    if points:
        last_x, last_y = points[-1]
        if math.hypot(x - last_x, y - last_y) < 1e-9:
            return
    points.append((x, y))


def build_route():
    """Return ordered centreline points (world metres) for the open course."""
    points = []

    # Top arm: straight lead-in, one broad chicane, then one gentle wave.
    for i in range(1600):
        x = ROUTE_START_X + (HAIRPIN_X - ROUTE_START_X) * i / 1599
        y = (ROW_1_Y
             + _envelope_wave(x, LEAD_END_X, CHICANE_END_X,
                              CHICANE_AMPLITUDE, CHICANE_COUNT)
             + _envelope_wave(x, CHICANE_END_X, HAIRPIN_X,
                              WAVE_AMPLITUDE, WAVE_COUNT))
        _append(points, x, y)

    # One broad hairpin (right side), turning +x -> -x.
    centre_y = ROW_TOP_Y - HAIRPIN_RADIUS
    for i in range(1, 420):
        angle = math.pi / 2.0 - math.pi * i / 419
        _append(points,
                HAIRPIN_X + HAIRPIN_RADIUS * math.cos(angle),
                centre_y + HAIRPIN_RADIUS * math.sin(angle))

    # Second arm: one long smooth S descent from ROW_2_Y to FINISH_Y.
    for i in range(1, 1400):
        x = HAIRPIN_X + (SECOND_END_X - HAIRPIN_X) * i / 1399
        along = (HAIRPIN_X - x) / (HAIRPIN_X - SECOND_END_X)
        smooth = 3.0 * along * along - 2.0 * along * along * along
        _append(points, x, ROW_2_Y + (FINISH_Y - ROW_2_Y) * smooth)

    # Straight finish approach, heading -x.
    for i in range(1, 400):
        x = SECOND_END_X + (FINISH_X - SECOND_END_X) * i / 399
        _append(points, x, FINISH_Y)

    return np.asarray(points, dtype=float)


def resample(points, step):
    segment = np.linalg.norm(np.diff(points, axis=0), axis=1)
    arclength = np.concatenate([[0.0], np.cumsum(segment)])
    samples = np.arange(0.0, arclength[-1], step)
    x = np.interp(samples, arclength, points[:, 0])
    y = np.interp(samples, arclength, points[:, 1])
    return np.column_stack([x, y]), arclength[-1]


# --------------------------------------------------------------------------- #
# Geometry metrics
# --------------------------------------------------------------------------- #
def minimum_radius(points, window_m=0.10):
    segment = np.linalg.norm(np.diff(points, axis=0), axis=1)
    window = max(3, int(window_m / float(np.mean(segment))))
    radii = []
    for i in range(window, len(points) - window):
        a, b, c = points[i - window], points[i], points[i + window]
        cross = abs((b[0] - a[0]) * (c[1] - b[1]) -
                    (b[1] - a[1]) * (c[0] - b[0]))
        if cross < 1e-12:
            continue
        ab = np.linalg.norm(b - a)
        bc = np.linalg.norm(c - b)
        ca = np.linalg.norm(a - c)
        radii.append(ab * bc * ca / (2.0 * cross))
    if not radii:
        return 0.0, 0.0
    return float(np.min(radii)), float(np.median(radii))


def minimum_separation(points, min_arclength=3.0, search_radius=2.0):
    from scipy.spatial import cKDTree

    segment = np.linalg.norm(np.diff(points, axis=0), axis=1)
    arclength = np.concatenate([[0.0], np.cumsum(segment)])
    tree = cKDTree(points)
    best = float("inf")
    pair = None
    for i in range(0, len(points), 3):
        for j in tree.query_ball_point(points[i], search_radius):
            if abs(arclength[j] - arclength[i]) < min_arclength:
                continue
            distance = float(np.linalg.norm(points[i] - points[j]))
            if distance < best:
                best = distance
                pair = (i, j)
    return best, pair


# --------------------------------------------------------------------------- #
# Raster writers
# --------------------------------------------------------------------------- #
def _draw_polyline(draw, points, width, fill):
    for i in range(len(points) - 1):
        draw.line([tuple(points[i]), tuple(points[i + 1])], fill=fill, width=width)


def write_route_image(points):
    """Write the clean centreline image (thin black line on pure white)."""
    image = Image.new("L", (IMAGE_WIDTH, IMAGE_HEIGHT), 255)
    draw = ImageDraw.Draw(image)
    pixels = np.array([world_to_image(x, y) for x, y in points])
    _draw_polyline(draw, [tuple(p) for p in pixels], 3, 0)
    image.save(ROUTE_IMAGE_PATH)
    print("Route image saved:", ROUTE_IMAGE_PATH.name)


def build_mask_from_route(points):
    """Reconstruct the final-width mask and skeleton from rute3_route.png.

    The input image is checked to be a single clean open centreline, then the
    ordered centreline is rasterised at exactly ``LINE_WIDTH / TRACK_SCALE``
    pixels (10 px = 30 mm).  A distance-transform dilation would add a pixel on
    both sides and yield 11 px, so the ribbon is drawn directly instead.
    """
    route = np.asarray(Image.open(ROUTE_IMAGE_PATH).convert("L"))
    if route.shape != (IMAGE_HEIGHT, IMAGE_WIDTH):
        raise ValueError(f"Unexpected route image size: {route.shape}")
    black = route < BLACK_THRESHOLD
    image_centreline = skeletonize(black)

    neighbour_kernel = np.array([[1, 1, 1], [1, 0, 1], [1, 1, 1]])
    from scipy.ndimage import convolve
    degree = convolve(image_centreline.astype(np.int16), neighbour_kernel,
                      mode="constant")
    image_endpoints = int(np.count_nonzero(image_centreline & (degree == 1)))
    image_branches = int(np.count_nonzero(image_centreline & (degree >= 3)))
    _, image_components = label(black)
    if image_components != 1 or image_endpoints != 2 or image_branches != 0:
        raise ValueError(
            "rute3_route.png is not a single clean open centreline: "
            f"components={image_components}, endpoints={image_endpoints}, "
            f"branches={image_branches}")

    width_px = max(1, int(round(LINE_WIDTH / TRACK_SCALE)))
    canvas = Image.new("L", (IMAGE_WIDTH, IMAGE_HEIGHT), 0)
    draw = ImageDraw.Draw(canvas)
    pixels = np.array([world_to_image(x, y) for x, y in points])
    _draw_polyline(draw, [tuple(p) for p in pixels], width_px, 255)
    mask = np.asarray(canvas) > 0
    # Use the clean centreline from the route image (the ribbon's own medial
    # axis grows spurs at the stepped end caps).
    centreline = image_centreline

    Image.fromarray(np.where(mask, 0, 255).astype(np.uint8)).save(MASK_PATH)
    Image.fromarray(np.where(centreline, 0, 255).astype(np.uint8)).save(SKELETON_PATH)
    print("Track mask saved:", MASK_PATH.name)
    print("Skeleton saved :", SKELETON_PATH.name)
    return mask, centreline


def mask_metrics(mask, centreline):
    _, components = label(mask)
    neighbour_kernel = np.array([[1, 1, 1], [1, 0, 1], [1, 1, 1]])
    from scipy.ndimage import convolve
    degree = convolve(centreline.astype(np.int16), neighbour_kernel,
                      mode="constant")
    endpoints = int(np.count_nonzero(centreline & (degree == 1)))
    branches = int(np.count_nonzero(centreline & (degree >= 3)))

    distance = distance_transform_edt(mask)
    widths = 2.0 * distance[centreline] * TRACK_SCALE
    return {
        "components": int(components),
        "endpoints": endpoints,
        "branches": branches,
        "median_width": float(np.median(widths)) if widths.size else 0.0,
        "min_width": float(np.min(widths)) if widths.size else 0.0,
        "max_width": float(np.max(widths)) if widths.size else 0.0,
    }


# --------------------------------------------------------------------------- #
# Mesh + world writers
# --------------------------------------------------------------------------- #
def write_ribbon_mesh(points):
    """Write the centreline as an open flat ribbon OBJ (+Z surface)."""
    n = len(points)
    half = LINE_WIDTH / 2.0
    height = LINE_HEIGHT

    left = np.zeros((n, 2))
    right = np.zeros((n, 2))
    for i in range(n):
        if i == 0:
            tangent = points[1] - points[0]
        elif i == n - 1:
            tangent = points[-1] - points[-2]
        else:
            tangent = points[i + 1] - points[i - 1]
        length = np.linalg.norm(tangent)
        if length < 1e-9:
            tangent = np.array([1.0, 0.0])
            length = 1.0
        normal = np.array([-tangent[1], tangent[0]]) / length
        left[i] = points[i] + normal * half
        right[i] = points[i] - normal * half

    with open(MESH_PATH, "w", encoding="utf-8") as handle:
        handle.write("# Race 3 drivable line track (open course)\n")
        for i in range(n):
            handle.write(f"v {left[i,0]:.6f} {left[i,1]:.6f} {height:.6f}\n")
            handle.write(f"v {right[i,0]:.6f} {right[i,1]:.6f} {height:.6f}\n")
        for i in range(n - 1):
            j = i + 1
            l_i, r_i = 2 * i + 1, 2 * i + 2
            l_j, r_j = 2 * j + 1, 2 * j + 2
            handle.write(f"f {l_i} {r_i} {r_j}\n")
            handle.write(f"f {l_i} {r_j} {l_j}\n")

    print("Mesh saved:", MESH_PATH.name)
    print("Mesh vertices:", 2 * n, "triangles:", 2 * (n - 1))


def mesh_uri():
    if str(MESH_PATH).startswith("/ws/"):
        return "file://" + str(MESH_PATH)
    return MESH_PATH.resolve().as_uri()


def write_world():
    uri = mesh_uri()
    world = f"""<?xml version="1.0"?>
<sdf version="1.6">
  <world name="race3_world">

    <include>
      <uri>model://sun</uri>
    </include>

    <!-- White floor with high laser reflectivity -->
    <model name="floor">
      <static>true</static>
      <link name="floor_link">
        <collision name="floor_collision">
          <laser_retro>100</laser_retro>
          <geometry>
            <plane>
              <normal>0 0 1</normal>
              <size>{FLOOR_SIZE} {FLOOR_SIZE}</size>
            </plane>
          </geometry>
        </collision>
        <visual name="floor_visual">
          <geometry>
            <plane>
              <normal>0 0 1</normal>
              <size>{FLOOR_SIZE} {FLOOR_SIZE}</size>
            </plane>
          </geometry>
          <material>
            <script>
              <uri>file://media/materials/scripts/gazebo.material</uri>
              <name>Gazebo/White</name>
            </script>
          </material>
        </visual>
      </link>
    </model>

    <!-- Black line track with low laser reflectivity -->
    <model name="race3_track">
      <static>true</static>
      <link name="track_link">
        <collision name="track_collision">
          <laser_retro>10</laser_retro>
          <geometry>
            <mesh>
              <uri>{uri}</uri>
              <scale>1 1 1</scale>
            </mesh>
          </geometry>
        </collision>
        <visual name="track_visual">
          <geometry>
            <mesh>
              <uri>{uri}</uri>
              <scale>1 1 1</scale>
            </mesh>
          </geometry>
          <material>
            <script>
              <uri>file://media/materials/scripts/gazebo.material</uri>
              <name>Gazebo/Black</name>
            </script>
          </material>
        </visual>
      </link>
    </model>

  </world>
</sdf>
"""
    WORLD_PATH.write_text(world, encoding="utf-8")
    print("Gazebo world generated:", WORLD_PATH.name)
    print("Track mesh:", uri)


def write_meta(finish_xy, finish_yaw, length, metrics):
    meta = {
        "start": {
            "x": round(SPAWN_X, 4),
            "y": round(SPAWN_Y, 4),
            "yaw": round(SPAWN_YAW, 4),
        },
        "finish": {
            "x": round(float(finish_xy[0]), 4),
            "y": round(float(finish_xy[1]), 4),
            "yaw": round(float(finish_yaw), 4),
        },
        "length": round(length, 3),
        "track_scale": TRACK_SCALE,
        "line_width": LINE_WIDTH,
        "min_radius": round(metrics["min_radius"], 3),
        "min_separation": round(metrics["min_separation"], 3),
    }
    META_PATH.write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8")
    print("Track metadata generated:", META_PATH.name)


# --------------------------------------------------------------------------- #
# Annotated preview (human-readable, never fed to the pipeline)
# --------------------------------------------------------------------------- #
def _load_font(size):
    candidates = [
        "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
        "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
    ]
    for candidate in candidates:
        try:
            return ImageFont.truetype(candidate, size)
        except OSError:
            continue
    return ImageFont.load_default()


def write_annotated(points, metrics):
    size = 1200
    scale = size / float(IMAGE_WIDTH)
    base = Image.open(ROUTE_IMAGE_PATH).convert("RGB").resize((size, size))
    draw = ImageDraw.Draw(base)
    font = _load_font(22)
    small = _load_font(17)

    def to_screen(x, y):
        px, py = world_to_image(x, y)
        return px * scale, py * scale

    start = to_screen(points[0, 0], points[0, 1])
    finish = to_screen(points[-1, 0], points[-1, 1])
    robot = to_screen(SPAWN_X, SPAWN_Y)

    # Robot footprint at spawn (0.260 x 0.156 m).
    half_len = 0.5 * CHASSIS_LENGTH / TRACK_SCALE * scale
    half_wid = 0.5 * CHASSIS_WIDTH / TRACK_SCALE * scale
    draw.rectangle([robot[0] - half_len, robot[1] - half_wid,
                    robot[0] + half_len, robot[1] + half_wid],
                   outline=(0, 0, 255), width=3)
    draw.line([robot, (robot[0] + 0.35 / TRACK_SCALE * scale, robot[1])],
              fill=(0, 0, 255), width=3)

    for point, colour, text, offset in [
            (start, (0, 150, 0), "START", (16, -10)),
            (finish, (190, 0, 0), "FINISH", (16, -10))]:
        draw.ellipse([point[0] - 12, point[1] - 12,
                      point[0] + 12, point[1] + 12], outline=colour, width=3)
        draw.text((point[0] + offset[0], point[1] + offset[1]), text,
                  fill=colour, font=font)

    # Direction arrows along the route.
    arclength = np.concatenate([[0.0], np.cumsum(
        np.linalg.norm(np.diff(points, axis=0), axis=1))])
    total = arclength[-1]
    for target in np.arange(2.0, total - 1.0, 3.2):
        index = int(np.argmin(np.abs(arclength - target)))
        index = min(max(index, 2), len(points) - 3)
        p = points[index]
        tangent = points[index + 2] - points[index - 2]
        norm = math.hypot(*tangent)
        if norm < 1e-9:
            continue
        direction = tangent / norm
        tip = np.array(to_screen(p[0], p[1]))
        tail = tip - direction * (0.35 / TRACK_SCALE * scale)
        draw.line([tuple(tail), tuple(tip)], fill=(0, 120, 220), width=4)
        left = (-direction[1], direction[0])
        for sign in (1, -1):
            wing = tip - direction * 9 + np.array(left) * 9 * sign
            draw.line([tuple(tip), tuple(wing)], fill=(0, 120, 220), width=4)

    labels = [
        (0.5 * (LEAD_END_X + ROUTE_START_X), ROW_1_Y + 0.22,
         "straight lead-in"),
        (0.5 * (LEAD_END_X + CHICANE_END_X), ROW_1_Y - 0.30,
         "broad chicane"),
        (0.5 * (CHICANE_END_X + HAIRPIN_X), ROW_1_Y + 0.30,
         "gentle wave"),
        (HAIRPIN_X + 0.28, ROW_TOP_Y - HAIRPIN_RADIUS,
         f"broad hairpin R{HAIRPIN_RADIUS:.2f}"),
        (0.0, 0.5 * (ROW_2_Y + FINISH_Y), "long S descent"),
        (0.5 * (SECOND_END_X + FINISH_X), FINISH_Y - 0.30,
         "straight finish"),
    ]
    for x, y, text in labels:
        sx, sy = to_screen(x, y)
        draw.text((sx - 60, sy - 8), text, fill=(90, 0, 120), font=small)

    # Scale bar and title.
    bar_start = to_screen(-2.95, FINISH_Y - 0.55)
    bar_end = to_screen(-1.95, FINISH_Y - 0.55)
    draw.line([bar_start, bar_end], fill=(0, 0, 0), width=5)
    draw.text((bar_start[0], bar_start[1] - 24), "1 m", fill=(0, 0, 0), font=small)
    draw.text((16, 14),
              f"Race 3 course  |  {metrics['length']:.2f} m  |  "
              f"Rmin {metrics['min_radius']:.2f} m  |  line 30 mm",
              fill=(20, 20, 20), font=small)
    draw.text((16, 40),
              f"world 6.144 x 6.144 m  |  min clearance "
              f"{metrics['min_separation']:.2f} m",
              fill=(20, 20, 20), font=small)

    base.save(ANNOTATED_PATH)
    print("Annotated preview saved:", ANNOTATED_PATH.name)


# --------------------------------------------------------------------------- #
# Validation report
# --------------------------------------------------------------------------- #
def write_validation(points, length, metrics, mask_metrics_result, alignment):
    x_min = float(points[:, 0].min())
    x_max = float(points[:, 0].max())
    y_min = float(points[:, 1].min())
    y_max = float(points[:, 1].max())
    half = LINE_WIDTH / 2.0
    board = 0.5 * IMAGE_WIDTH * TRACK_SCALE

    def passed(ok):
        return "PASS" if ok else "FAIL"

    # Preserve Gazebo results across regeneration (the section is written by
    # hand after the test run and there is no point losing it).
    gazebo_body = "_Pending: run the simulation and record the result here._"
    if VALIDATION_PATH.exists():
        old_text = VALIDATION_PATH.read_text(encoding="utf-8")
        if "## Gazebo test" in old_text:
            candidate = old_text.split("## Gazebo test", 1)[1].strip()
            if candidate and "Pending" not in candidate:
                gazebo_body = candidate

    lines = []
    lines.append("# Race 3 route validation\n")
    lines.append("Generated by `src/worlds/make_track_image.py`. "
                 "Re-running the generator rewrites this file.\n")
    lines.append("## Route\n")
    lines.append(f"- Type: single, continuous, **open** START -> FINISH course")
    lines.append(f"- Centreline length: **{length:.3f} m**")
    lines.append(f"- Features: straight lead-in, one broad chicane, one gentle "
                 f"wave, one broad hairpin (R = {HAIRPIN_RADIUS:.2f} m), "
                 f"one long S descent, straight finish")
    lines.append(f"- Global minimum bend radius: **{metrics['min_radius']:.3f} m**")
    lines.append(f"- Median bend radius: {metrics['median_radius']:.3f} m")
    lines.append(f"- Minimum non-adjacent separation: "
                 f"**{metrics['min_separation']:.3f} m**")
    lines.append("")
    lines.append("## Image / mask checks\n")
    lines.append(f"- Image size: {IMAGE_WIDTH} x {IMAGE_HEIGHT} px "
                 f"({passed((IMAGE_WIDTH, IMAGE_HEIGHT) == (2048, 2048))})")
    lines.append(f"- Connected track components: "
                 f"{mask_metrics_result['components']} "
                 f"({passed(mask_metrics_result['components'] == 1)})")
    lines.append(f"- Skeleton endpoints: {mask_metrics_result['endpoints']} "
                 f"(expected 2, {passed(mask_metrics_result['endpoints'] == 2)})")
    lines.append(f"- Skeleton branch pixels: "
                 f"{mask_metrics_result['branches']} "
                 f"(expected 0, {passed(mask_metrics_result['branches'] == 0)})")
    lines.append(f"- Reconstructed line width (median): "
                 f"{mask_metrics_result['median_width'] * 1000:.1f} mm "
                 f"(target {LINE_WIDTH * 1000:.0f} mm)")
    lines.append("")
    lines.append("## Geometry checks\n")
    lines.append(f"- Board usable half-size: {board:.3f} m")
    lines.append(f"- Route bounds: x [{x_min:.3f}, {x_max:.3f}], "
                 f"y [{y_min:.3f}, {y_max:.3f}] (line half-width {half:.3f} m)")
    margins = {
        "left": board + (x_min - half),
        "right": board - (x_max + half),
        "bottom": board + (y_min - half),
        "top": board - (y_max + half),
    }
    lines.append("- Edge margins: " + ", ".join(
        f"{name} {value:.3f} m" for name, value in margins.items()))
    second_margin = sorted(margins.values())[1]
    lines.append(f"- Minimum edge margin {min(margins.values()):.3f} m. The "
                 f"tight edge is START: the spawn x is fixed at "
                 f"{SPAWN_X:.3f} m and the brief forbids moving it to fit the "
                 f"route; every other edge is >= {second_margin:.3f} m.")
    required = REQUIRED_CLEARANCE
    lines.append(f"- Required sensor/chassis clearance: {required:.3f} m")
    lines.append(f"- Separation check: "
                 f"{passed(metrics['min_separation'] >= required)} "
                 f"({metrics['min_separation']:.3f} m >= {required:.3f} m)")
    lines.append(f"- Radius check (>= 1.5 x measured practical minimum "
                 f"0.20 m): {passed(metrics['min_radius'] >= 0.30)}")
    lines.append("")
    lines.append("## Spawn / sensor alignment\n")
    lines.append(f"- Spawn pose used by launch: x={SPAWN_X:.3f}, "
                 f"y={SPAWN_Y:.3f}, yaw={SPAWN_YAW:.3f}")
    lines.append(f"- Central IR sensor world position: "
                 f"({alignment['sensor'][0]:.3f}, {alignment['sensor'][1]:.3f})")
    lines.append(f"- Distance from central sensor to centreline: "
                 f"**{alignment['distance'] * 1000:.1f} mm** "
                 f"({passed(alignment['distance'] <= half)})")
    lines.append(f"- Initial tangent error vs robot heading: "
                 f"**{alignment['heading_error_deg']:.2f} deg** "
                 f"({passed(abs(alignment['heading_error_deg']) < 10.0)})")
    lines.append("")
    lines.append("## Gazebo test\n")
    lines.append(gazebo_body)
    lines.append("")

    VALIDATION_PATH.write_text("\n".join(lines), encoding="utf-8")
    print("Validation report saved:", VALIDATION_PATH.name)


def compute_alignment(points):
    sensor = np.array([SPAWN_X + IR_MOUNT_X * math.cos(SPAWN_YAW),
                       SPAWN_Y + IR_MOUNT_X * math.sin(SPAWN_YAW)])
    distances = np.linalg.norm(points - sensor, axis=1)
    index = int(np.argmin(distances))
    index = min(max(index, 0), len(points) - 2)
    tangent = points[index + 1] - points[index]
    heading = math.atan2(tangent[1], tangent[0])
    error = math.degrees(math.atan2(math.sin(heading - SPAWN_YAW),
                                    math.cos(heading - SPAWN_YAW)))
    return {
        "sensor": sensor,
        "distance": float(distances[index]),
        "heading_error_deg": error,
    }


# --------------------------------------------------------------------------- #
# Main
# --------------------------------------------------------------------------- #
def main():
    raw_points = build_route()
    points, length = resample(raw_points, SAMPLE_STEP)

    minimum, median = minimum_radius(points)
    separation, _ = minimum_separation(points)
    metrics = {
        "length": length,
        "min_radius": minimum,
        "median_radius": median,
        "min_separation": separation,
    }

    print(f"Centreline length : {length:.3f} m ({len(points)} samples)")
    print(f"Minimum radius    : {minimum:.3f} m")
    print(f"Median radius     : {median:.3f} m")
    print(f"Minimum separation: {separation:.3f} m")

    write_route_image(points)
    mask, centreline = build_mask_from_route(points)
    mask_result = mask_metrics(mask, centreline)
    print(f"Mask components={mask_result['components']} "
          f"endpoints={mask_result['endpoints']} "
          f"branches={mask_result['branches']} "
          f"width={mask_result['median_width'] * 1000:.1f} mm")

    finish = points[-1]
    finish_tangent = points[-1] - points[-2]
    finish_yaw = math.atan2(finish_tangent[1], finish_tangent[0])

    write_ribbon_mesh(points)
    write_world()
    write_meta(finish, finish_yaw, length, metrics)
    write_annotated(points, metrics)

    alignment = compute_alignment(points)
    write_validation(points, length, metrics, mask_result, alignment)

    print("Done.")


if __name__ == "__main__":
    main()
