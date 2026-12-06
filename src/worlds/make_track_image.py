"""Generate a drivable race-3 line track for Gazebo Classic.

The original circuit drawing (rute3_reference.webp / rute3_route.png) contains
resistor zigzags and tiny loops whose radius is far smaller than the 21 cm
robot with its 14 cm IR array can follow.  This generator keeps the macro shape
of the circuit (green start -> top run -> right turn -> middle return -> left
turn) but turns it into one smooth closed loop with a generous minimum radius.

Outputs:
  - rute3_track.obj    : ribbon mesh (3 cm wide, 2 mm high)
  - lf_world_race3.world : white floor + black track
  - track_meta.json    : spawn pose and lap length used by the launch file
  - rute3_track_preview.png : debug overlay on the reference image
"""

import json
import math
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw
from skimage.morphology import skeletonize

# --------------------------------------------------------------------------- #
# Configuration
# --------------------------------------------------------------------------- #
IMAGE_WIDTH = 2048
IMAGE_HEIGHT = 2048
BLACK_THRESHOLD = 80

BASE_DIR = Path(__file__).resolve().parent
IMAGE_PATH = BASE_DIR / "rute3_route.png"
COLOR_REFERENCE_PATH = BASE_DIR / "rute3_reference.webp"
MESH_PATH = BASE_DIR / "rute3_track.obj"
WORLD_PATH = BASE_DIR / "lf_world_race3.world"
META_PATH = BASE_DIR / "track_meta.json"
PREVIEW_PATH = BASE_DIR / "rute3_track_preview.png"

TRACK_SCALE = 0.003          # 1 image pixel = 3 mm
LINE_WIDTH = 0.030           # 3 cm black line
LINE_HEIGHT = 0.002          # 2 mm above the floor
FLOOR_SIZE = 10.0
SAMPLE_STEP = 0.01           # 1 cm between ribbon cross-sections

# Gentle wiggles so the track still looks like the circuit, not a plain oval.
WAVE_AMPLITUDE = 0.10        # metres
WAVE_COUNT = 3               # full waves along each straight

# Fallback values measured from rute3_route.png
DEFAULT_Y_MIDDLE = 0.7785


# --------------------------------------------------------------------------- #
# Image helpers
# --------------------------------------------------------------------------- #
def load_black_mask():
    image = Image.open(IMAGE_PATH).convert("RGB")
    array = np.asarray(image)
    if array.shape[:2] != (IMAGE_HEIGHT, IMAGE_WIDTH):
        raise ValueError(f"Unexpected image dimensions: {array.shape[:2]}")

    black = np.max(array, axis=2) < BLACK_THRESHOLD
    print("Black pixels detected:", int(black.sum()))
    return black


def image_to_world(px, py):
    x = (px - IMAGE_WIDTH / 2.0) * TRACK_SCALE
    y = (IMAGE_HEIGHT / 2.0 - py) * TRACK_SCALE
    return x, y


def world_to_image(x, y):
    return (x / TRACK_SCALE + IMAGE_WIDTH / 2.0,
            IMAGE_HEIGHT / 2.0 - y / TRACK_SCALE)


def find_start_pixel(black):
    """Snap the green start marker onto the track centreline."""
    if not COLOR_REFERENCE_PATH.exists():
        raise RuntimeError(f"Missing colour reference: {COLOR_REFERENCE_PATH}")

    image = np.asarray(Image.open(COLOR_REFERENCE_PATH).convert("RGB")).astype(int)
    r, g, b = image[:, :, 0], image[:, :, 1], image[:, :, 2]
    marker = (g > 90) & (g > r + 30) & (g > b + 30)

    ys, xs = np.nonzero(marker)
    if len(xs) == 0:
        raise RuntimeError("Green start marker not found.")

    marker_x, marker_y = xs.mean(), ys.mean()

    skeleton = skeletonize(black)
    sy, sx = np.nonzero(skeleton)
    nearest = int(np.argmin((sx - marker_x) ** 2 + (sy - marker_y) ** 2))
    return float(sx[nearest]), float(sy[nearest])


def measure_rows(black, start_px):
    """Return the right end x and the middle-row y from the drawing."""
    start_x, start_y = start_px

    # Middle row: scan the column through the red marker and take the first
    # horizontal black run clearly below the top row.
    red_x, red_y = 1023.5, 551.6
    column = black[:, int(round(red_x))]
    rows = np.nonzero(column)[0]

    groups = []
    if len(rows):
        begin = prev = rows[0]
        for row in rows[1:]:
            if row > prev + 1:
                groups.append((begin, prev))
                begin = row
            prev = row
        groups.append((begin, prev))

    middle_center = None
    for begin, end in groups:
        center = 0.5 * (begin + end)
        if center > red_y + 100:
            middle_center = center
            break

    if middle_center is None:
        raise RuntimeError("Middle row not found at the red marker column.")

    # Right end: rightmost track pixel in the top/middle band.
    band = black[
        max(0, int(start_y) - 20): int(middle_center) + 20,
        :
    ]
    _, band_xs = np.nonzero(band)
    if len(band_xs) == 0:
        raise RuntimeError("Top/middle band is empty.")

    return float(band_xs.max()), float(middle_center)


# --------------------------------------------------------------------------- #
# Loop geometry
# --------------------------------------------------------------------------- #
def build_loop(x_left, x_right, y_top, y_middle):
    """Build a smooth closed stadium loop with gentle wiggles."""
    radius = 0.5 * (y_top - y_middle)
    y_center = 0.5 * (y_top + y_middle)
    span = x_right - x_left

    def top_y(x):
        u = (x - x_left) / span
        return y_top + WAVE_AMPLITUDE * math.sin(
            2.0 * math.pi * WAVE_COUNT * u) * math.sin(math.pi * u)

    def middle_y(x):
        u = (x - x_left) / span
        return y_middle - WAVE_AMPLITUDE * math.sin(
            2.0 * math.pi * WAVE_COUNT * u) * math.sin(math.pi * u)

    points = []

    # Top straight: left -> right
    count = max(200, int(span / 0.005))
    for i in range(count):
        x = x_left + span * i / count
        points.append((x, top_y(x)))

    # Right semicircle: top -> bottom
    count = max(60, int(math.pi * radius / 0.005))
    for i in range(count):
        angle = math.pi / 2.0 - math.pi * i / count
        points.append((x_right + radius * math.cos(angle),
                       y_center + radius * math.sin(angle)))

    # Middle straight: right -> left
    count = max(200, int(span / 0.005))
    for i in range(count):
        x = x_right - span * i / count
        points.append((x, middle_y(x)))

    # Left semicircle: bottom -> top
    count = max(60, int(math.pi * radius / 0.005))
    for i in range(count):
        angle = -math.pi / 2.0 - math.pi * i / count
        points.append((x_left + radius * math.cos(angle),
                       y_center + radius * math.sin(angle)))

    points = np.asarray(points, dtype=float)

    # Resample by arclength so the ribbon has an even 1 cm pitch.
    closed = np.vstack([points, points[0]])
    segment = np.linalg.norm(np.diff(closed, axis=0), axis=1)
    arclength = np.concatenate([[0.0], np.cumsum(segment)])
    total = float(arclength[-1])

    samples = np.arange(0.0, total, SAMPLE_STEP)
    x = np.interp(samples, arclength, closed[:, 0])
    y = np.interp(samples, arclength, closed[:, 1])
    return np.column_stack([x, y]), total


def minimum_radius(points, window=20):
    radii = []
    n = len(points)
    for i in range(n):
        a = points[(i - window) % n]
        b = points[i]
        c = points[(i + window) % n]
        cross = abs((b[0] - a[0]) * (c[1] - b[1]) -
                    (b[1] - a[1]) * (c[0] - b[0]))
        if cross < 1e-12:
            continue
        ab = np.linalg.norm(b - a)
        bc = np.linalg.norm(c - b)
        ca = np.linalg.norm(a - c)
        radii.append(ab * bc * ca / (4.0 * cross * 2.0))
    return min(radii) if radii else 0.0


# --------------------------------------------------------------------------- #
# Output writers
# --------------------------------------------------------------------------- #
def write_ribbon_mesh(points):
    """Write the centreline as a flat ribbon OBJ (top surface at z=LINE_HEIGHT)."""
    n = len(points)
    half = LINE_WIDTH / 2.0
    z = LINE_HEIGHT

    left = np.zeros((n, 2))
    right = np.zeros((n, 2))
    for i in range(n):
        tangent = points[(i + 1) % n] - points[(i - 1) % n]
        length = np.linalg.norm(tangent)
        if length < 1e-9:
            tangent = np.array([1.0, 0.0])
            length = 1.0
        normal = np.array([-tangent[1], tangent[0]]) / length
        left[i] = points[i] + normal * half
        right[i] = points[i] - normal * half

    with open(MESH_PATH, "w", encoding="utf-8") as handle:
        handle.write("# Race 3 drivable line track\n")
        for i in range(n):
            handle.write(f"v {left[i,0]:.6f} {left[i,1]:.6f} {z:.6f}\n")
            handle.write(f"v {right[i,0]:.6f} {right[i,1]:.6f} {z:.6f}\n")

        for i in range(n):
            j = (i + 1) % n
            l_i, r_i = 2 * i + 1, 2 * i + 2
            l_j, r_j = 2 * j + 1, 2 * j + 2
            # Counter-clockwise when seen from above (+Z normal).
            handle.write(f"f {l_i} {r_i} {r_j}\n")
            handle.write(f"f {l_i} {r_j} {l_j}\n")

    print("Mesh saved:", MESH_PATH.name)
    print("Mesh vertices:", 2 * n, "triangles:", 2 * n)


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


def write_meta(x_left, y_top, lap_length):
    meta = {
        "start": {
            "x": round(x_left, 4),
            "y": round(y_top, 4),
            "yaw": 0.0,
        },
        "finish": {
            "x": round(x_left, 4),
            "y": round(y_top, 4),
            "yaw": 0.0,
        },
        "lap_length": round(lap_length, 3),
        "track_scale": TRACK_SCALE,
        "line_width": LINE_WIDTH,
    }
    META_PATH.write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8")
    print("Track metadata generated:", META_PATH.name)


def write_preview(points):
    if not COLOR_REFERENCE_PATH.exists():
        return
    image = Image.open(COLOR_REFERENCE_PATH).convert("RGB").resize((700, 700))
    draw = ImageDraw.Draw(image)
    screen = np.column_stack([
        (points[:, 0] / TRACK_SCALE + IMAGE_WIDTH / 2.0) * 700.0 / IMAGE_WIDTH,
        (IMAGE_HEIGHT / 2.0 - points[:, 1] / TRACK_SCALE) * 700.0 / IMAGE_HEIGHT,
    ])
    for i in range(len(screen)):
        j = (i + 1) % len(screen)
        draw.line([tuple(screen[i]), tuple(screen[j])], fill=(255, 0, 255), width=2)
    image.save(PREVIEW_PATH)
    print("Preview saved:", PREVIEW_PATH.name)


# --------------------------------------------------------------------------- #
# Main
# --------------------------------------------------------------------------- #
def main():
    black = load_black_mask()

    start_px = find_start_pixel(black)
    x_left, y_top = image_to_world(*start_px)

    right_px, middle_py = measure_rows(black, start_px)
    x_right, _ = image_to_world(right_px, middle_py)
    _, y_middle = image_to_world(start_px[0], middle_py)

    # Guard against a bad measurement.
    if y_middle >= y_top - 0.2:
        print("Warning: middle row measurement looks wrong, using fallback.")
        y_middle = DEFAULT_Y_MIDDLE

    print(f"Start (green): x={x_left:.3f} y={y_top:.3f}")
    print(f"Right end    : x={x_right:.3f}")
    print(f"Middle row   : y={y_middle:.3f}")

    points, lap_length = build_loop(x_left, x_right, y_top, y_middle)
    print(f"Loop length  : {lap_length:.3f} m ({len(points)} samples)")
    print(f"Minimum radius: {minimum_radius(points):.3f} m")

    write_ribbon_mesh(points)
    write_world()
    write_meta(x_left, y_top, lap_length)
    write_preview(points)

    print("Done.")


if __name__ == "__main__":
    main()
