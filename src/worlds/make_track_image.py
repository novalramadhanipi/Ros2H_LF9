import json
import math

import numpy as np
from PIL import Image
from pathlib import Path
from skimage.morphology import skeletonize
from scipy.ndimage import distance_transform_edt

# Reference image configuration
IMAGE_WIDTH = 2048
IMAGE_HEIGHT = 2048

# Image processing configuration
BLACK_THRESHOLD = 80

# File locations
BASE_DIR = Path(__file__).resolve().parent
IMAGE_PATH = BASE_DIR / "rute3_route.png"
COLOR_REFERENCE_PATH = BASE_DIR / "rute3_reference.webp"
MASK_PATH = BASE_DIR / "rute3_mask.png"
SKELETON_PATH = BASE_DIR / "rute3_skeleton.png"
MESH_PATH = BASE_DIR / "rute3_track.obj"
WORLD_PATH = BASE_DIR / "lf_world_race3.world"
META_PATH = BASE_DIR / "track_meta.json"

# Simulation geometry
# Simulation geometry
TRACK_SCALE = 0.003
LINE_WIDTH = 0.030
LINE_HEIGHT = 0.002
TRACK_MASK_PATH = BASE_DIR / "rute3_track_mask.png"
FLOOR_SIZE = 10.0

def load_track_image():
    """
    Load the race track reference image.
    """
    image = Image.open(IMAGE_PATH).convert("RGB")
    image_array = np.asarray(image)

    if image_array.shape[:2] != (IMAGE_HEIGHT, IMAGE_WIDTH):
        raise ValueError(
            f"Unexpected image dimensions: {image_array.shape[:2]}"
        )

    print("Image loaded successfully.")
    print("Image dimensions:", image_array.shape[:2])

    return image_array


def extract_black_track(image_array):
    """
    Separate black track pixels from the background.
    """
    black_mask = np.max(image_array, axis=2) < BLACK_THRESHOLD

    print("Black pixels detected:", int(black_mask.sum()))
    print("Threshold value:", BLACK_THRESHOLD)

    return black_mask

def save_binary_mask(black_mask):
    """
    Save the extracted black track as a binary image.
    """
    output = np.where(black_mask, 0, 255).astype(np.uint8)

    Image.fromarray(output, mode="L").save(MASK_PATH)

    print("Binary mask saved:", MASK_PATH.name)

def extract_centerline(black_mask):
    """
    Reduce thick track regions into one-pixel centerlines.
    """
    skeleton = skeletonize(black_mask)

    print("Skeleton pixels:", int(skeleton.sum()))

    return skeleton

def save_skeleton(skeleton):
    """
    Save the extracted centerline as a binary image.
    """
    output = np.where(skeleton, 0, 255).astype(np.uint8)

    Image.fromarray(output).save(SKELETON_PATH)

    print("Skeleton saved:", SKELETON_PATH.name)

def reconstruct_track_width(skeleton):
    """
    Reconstruct track width around the extracted centerline.
    """
    target_width_px = LINE_WIDTH / TRACK_SCALE
    radius_px = target_width_px / 2.0

    # Calculate distance from each pixel to the centerline.
    distance = distance_transform_edt(~skeleton)

    # Restore the desired track width.
    track_mask = distance <= radius_px

    print("Target track width:", round(target_width_px, 2), "pixels")
    print("Reconstructed track pixels:", int(track_mask.sum()))

    return track_mask

def save_track_mask(track_mask):
    """
    Save the reconstructed track geometry.
    """
    output = np.where(track_mask, 0, 255).astype(np.uint8)

    Image.fromarray(output).save(TRACK_MASK_PATH)

    print("Track mask saved:", TRACK_MASK_PATH.name)

def extract_rectangles(track_mask):
    """
    Convert the binary track mask into non-overlapping rectangles.
    Identical horizontal runs are merged vertically.
    """
    active = {}
    rectangles = []

    for y, row in enumerate(track_mask):
        padded = np.pad(row.astype(np.int8), (1, 1))
        changes = np.diff(padded)

        starts = np.where(changes == 1)[0]
        ends = np.where(changes == -1)[0]

        current = set(zip(starts, ends))

        # Close rectangles that no longer continue in this row.
        for span, y_start in list(active.items()):
            if span not in current:
                rectangles.append(
                    (span[0], y_start, span[1], y)
                )
                del active[span]

        # Start new rectangles.
        for span in current:
            if span not in active:
                active[span] = y

    # Close rectangles that reach the final image row.
    for span, y_start in active.items():
        rectangles.append(
            (span[0], y_start, span[1], track_mask.shape[0])
        )

    print("Rectangle count:", len(rectangles))

    return rectangles
def write_track_mesh(rectangles):
    """
    Convert track rectangles into one OBJ triangle mesh.
    """

    vertices = []
    faces = []

    z = LINE_HEIGHT

    for x0, y0, x1, y1 in rectangles:

        # Convert image coordinates into Gazebo coordinates.
        xmin = (x0 - IMAGE_WIDTH / 2) * TRACK_SCALE
        xmax = (x1 - IMAGE_WIDTH / 2) * TRACK_SCALE

        ymin = (IMAGE_HEIGHT / 2 - y1) * TRACK_SCALE
        ymax = (IMAGE_HEIGHT / 2 - y0) * TRACK_SCALE

        base = len(vertices) + 1

        vertices.extend([
            (xmin, ymin, z),
            (xmax, ymin, z),
            (xmax, ymax, z),
            (xmin, ymax, z)
        ])

        # Divide rectangle into two triangles.
        faces.append((base, base + 1, base + 2))
        faces.append((base, base + 2, base + 3))

    with open(MESH_PATH, "w", encoding="utf-8") as f:

        f.write("# Rute 3 track mesh\n")

        for x, y, z in vertices:
            f.write(f"v {x:.6f} {y:.6f} {z:.6f}\n")

        for face in faces:
            f.write(f"f {face[0]} {face[1]} {face[2]}\n")

    print("Mesh vertices:", len(vertices))
    print("Mesh triangles:", len(faces))
    print("Mesh saved:", MESH_PATH.name)

def find_marker_centroid(kind):
    """
    Locate the coloured start/finish marker in the original reference image.
    The route image itself is black & white, so the colour reference is used.
    """
    if not COLOR_REFERENCE_PATH.exists():
        print(f"Colour reference not found, skipping {kind} marker:", COLOR_REFERENCE_PATH.name)
        return None

    image = np.asarray(Image.open(COLOR_REFERENCE_PATH).convert("RGB")).astype(int)
    r, g, b = image[:, :, 0], image[:, :, 1], image[:, :, 2]

    if kind == "start":
        mask = (g > 90) & (g > r + 30) & (g > b + 30)
    else:
        mask = (r > 120) & (r > g + 60) & (r > b + 60)

    ys, xs = np.nonzero(mask)
    if len(xs) == 0:
        print(f"No {kind} marker pixels found.")
        return None

    return np.array([xs.mean(), ys.mean()])


def pose_on_skeleton(skeleton, target_px, radius=20):
    """
    Snap an image-space target onto the track skeleton and derive a world pose.
    Returns (x, y, yaw, pixel_point).
    """
    ys, xs = np.nonzero(skeleton)
    points = np.column_stack([xs, ys]).astype(float)

    distance = np.linalg.norm(points - target_px, axis=1)
    closest = points[int(np.argmin(distance))]

    # Estimate the local tangent from the neighbouring centerline pixels.
    local = points[np.linalg.norm(points - closest, axis=1) <= radius]
    centered = local - local.mean(axis=0)
    _, _, vh = np.linalg.svd(centered, full_matrices=False)
    tangent = vh[0]

    # Travelling along the drawn route is towards increasing image x here.
    if tangent[0] < 0:
        tangent = -tangent

    x = (closest[0] - IMAGE_WIDTH / 2.0) * TRACK_SCALE
    y = (IMAGE_HEIGHT / 2.0 - closest[1]) * TRACK_SCALE
    yaw = math.atan2(-tangent[1], tangent[0])

    return x, y, yaw, closest


def write_track_meta(skeleton, track_mask):
    """
    Write the spawn pose used by spawn_robot.launch.py.
    The pose is taken from the green marker so the robot starts on the line.
    """
    start_marker = find_marker_centroid("start")
    if start_marker is None:
        raise RuntimeError("Start marker (green) not found in reference image.")

    start_x, start_y, start_yaw, start_px = pose_on_skeleton(skeleton, start_marker)

    print(f"Start marker centroid: ({start_marker[0]:.1f}, {start_marker[1]:.1f})")
    print(f"Start snapped to skeleton: ({start_px[0]:.0f}, {start_px[1]:.0f})")
    print(f"Start pose: x={start_x:.4f} y={start_y:.4f} yaw={start_yaw:.4f}")

    finish_marker = find_marker_centroid("finish")
    if finish_marker is not None:
        fin_x, fin_y, fin_yaw, fin_px = pose_on_skeleton(skeleton, finish_marker)
        finish = {
            "x": round(fin_x, 4),
            "y": round(fin_y, 4),
            "yaw": round(fin_yaw, 4),
        }
    else:
        finish = None

    # Approximate path length from the reconstructed band area.
    width_px = LINE_WIDTH / TRACK_SCALE
    path_length = float(track_mask.sum()) / width_px * TRACK_SCALE

    meta = {
        "start": {
            "x": round(start_x, 4),
            "y": round(start_y, 4),
            "yaw": round(start_yaw, 6),
        },
        "finish": finish,
        "lap_length": round(path_length, 3),
        "track_scale": TRACK_SCALE,
        "line_width": LINE_WIDTH,
    }

    META_PATH.write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8")

    print("Track metadata generated:", META_PATH.name)


def write_gazebo_world():
    """
    Generate a Gazebo world containing:
    - White floor with high laser reflectivity.
    - Black track mesh with low laser reflectivity.
    """

    mesh_uri = MESH_PATH.resolve().as_uri()

    world = f"""<?xml version="1.0"?>
<sdf version="1.6">
  <world name="race3_world">

    <include>
      <uri>model://sun</uri>
    </include>

    <!-- White floor -->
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

    <!-- Black track mesh -->
    <model name="race3_track">
      <static>true</static>
      <link name="track_link">

        <collision name="track_collision">
          <laser_retro>10</laser_retro>
          <geometry>
            <mesh>
              <uri>{mesh_uri}</uri>
              <scale>1 1 1</scale>
            </mesh>
          </geometry>
        </collision>

        <visual name="track_visual">
          <geometry>
            <mesh>
              <uri>{mesh_uri}</uri>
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
    print("Track mesh:", mesh_uri)

def main():
    image = load_track_image()

    black_mask = extract_black_track(image)
    save_binary_mask(black_mask)

    skeleton = extract_centerline(black_mask)
    save_skeleton(skeleton)

    track_mask = reconstruct_track_width(skeleton)
    save_track_mask(track_mask)

    rectangles = extract_rectangles(track_mask)
    write_track_mesh(rectangles)

    write_track_meta(skeleton, track_mask)

    write_gazebo_world()


if __name__ == "__main__":
    main()