import re
from pathlib import Path

import matplotlib.pyplot as plt
from PIL import Image

# Load the reference image and track definition.
image_path = Path("rute3_reference.webp")
source_path = Path("make_track.py")

image = Image.open(image_path).convert("RGB")
source = source_path.read_text(encoding="utf-8")

# Read the START coordinate.
start_match = re.search(
    r"START_PIXEL\s*=\s*\((\d+),\s*(\d+)\)",
    source
)

if not start_match:
    raise ValueError("START_PIXEL was not found.")

start = tuple(map(int, start_match.groups()))

# Extract waypoint coordinates from all WAYPOINTS_PX blocks.
blocks = re.findall(
    r"WAYPOINTS_PX\s*(?:=|\+=)\s*\[(.*?)\]",
    source,
    re.DOTALL
)

waypoints = [start]

for block in blocks:
    coordinates = re.findall(
        r"\(\s*(\d+)\s*,\s*(\d+)\s*\)",
        block
    )
    waypoints.extend(
        [(int(x), int(y)) for x, y in coordinates]
    )

# Plot the reference image and waypoint path.
x = [point[0] for point in waypoints]
y = [point[1] for point in waypoints]

plt.figure(figsize=(11, 11))
plt.imshow(image)

plt.plot(
    x, y,
    color="red",
    marker="o",
    markersize=3,
    linewidth=1.5,
    label="Waypoint path"
)

plt.scatter(
    x[0], y[0],
    marker="s",
    s=100,
    label="START"
)

plt.scatter(
    x[-1], y[-1],
    marker="x",
    s=100,
    label="Last waypoint"
)

plt.title("Rute 3 - Waypoint Validation")
plt.xlabel("X (pixel)")
plt.ylabel("Y (pixel)")
plt.legend()
plt.grid(alpha=0.2)

plt.savefig(
    "rute3_waypoints_preview.png",
    dpi=180,
    bbox_inches="tight"
)

print(f"Total waypoints: {len(waypoints)}")
print("Preview saved: rute3_waypoints_preview.png")

plt.show()