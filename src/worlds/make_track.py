import cv2
import numpy as np
from pathlib import Path

WORLD_DIR = Path(__file__).resolve().parent
IMAGE = WORLD_DIR / 'rute_lintasan.png'
OUTPUT = WORLD_DIR / 'lf_world.world'

SCALE = 0.00444
WIDTH = 0.025
HEIGHT = 0.002
SIZE = 2048
ORIGIN = SIZE / 2

img = cv2.imread(str(IMAGE))
if img is None:
    raise RuntimeError(f"Gagal membaca {IMAGE}")

gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)

_, binary = cv2.threshold(gray, 80, 255, cv2.THRESH_BINARY_INV)

green = cv2.inRange(hsv, (35, 40, 40), (90, 255, 255))
red = (
    cv2.inRange(hsv, (0, 80, 80), (10, 255, 255)) |
    cv2.inRange(hsv, (170, 80, 80), (180, 255, 255))
)

binary[green > 0] = 0
binary[red > 0] = 0

skeleton = cv2.ximgproc.thinning(binary)
cv2.imwrite(str(WORLD_DIR / 'lintasan_skeleton_debug.png'), skeleton)

visuals = []
collisions = []
count = 0

# Ubah setiap rangkaian piksel horizontal menjadi geometri garis.
for y in range(0, binary.shape[0], 1):
    xs = np.where(binary[y] > 0)[0]
    if len(xs) == 0:
        continue

    groups = np.split(xs, np.where(np.diff(xs) > 1)[0] + 1)

    for group in groups:
        x1 = int(group[0])
        x2 = int(group[-1])

        cx = ((x1 + x2) / 2 - ORIGIN) * SCALE
        cy = (ORIGIN - y) * SCALE
        length = max((x2 - x1 + 1) * SCALE, SCALE)

        visuals.append(f"""
          <visual name="line_visual_{count}">
            <pose>{cx:.5f} {cy:.5f} 0.001 0 0 0</pose>
            <geometry><box><size>{length:.5f} {WIDTH} {HEIGHT}</size></box></geometry>
            <laser_retro>10</laser_retro>
            <material>
              <script>
                <uri>file://media/materials/scripts/gazebo.material</uri>
                <name>Gazebo/Black</name>
              </script>
            </material>
          </visual>""")

        collisions.append(f"""
          <collision name="line_collision_{count}">
            <pose>{cx:.5f} {cy:.5f} 0.001 0 0 0</pose>
            <laser_retro>10</laser_retro>
            <geometry><box><size>{length:.5f} {WIDTH} {HEIGHT}</size></box></geometry>
          </collision>""")

        count += 1



markers = []

for name, color, mask in [
    ("start", "Gazebo/Green", green),
    ("finish", "Gazebo/Red", red),
]:
    M = cv2.moments(mask)
    if M["m00"] == 0:
        raise RuntimeError(f"Marker {name} tidak ditemukan")

    px = M["m10"] / M["m00"]
    py = M["m01"] / M["m00"]

    cx = (px - ORIGIN) * SCALE
    cy = (ORIGIN - py) * SCALE

    markers.append(f"""
      <visual name="{name}">
        <pose>{cx:.5f} {cy:.5f} 0.004 0 0 0</pose>
        <geometry>
          <box><size>0.06 0.06 0.004</size></box>
        </geometry>
        <material>
          <script>
            <uri>file://media/materials/scripts/gazebo.material</uri>
            <name>{color}</name>
          </script>
        </material>
      </visual>
    """)

world = f"""<?xml version="1.0"?>
<sdf version="1.6">
  <world name="lf_world">
    <include><uri>model://sun</uri></include>

    <model name="lantai">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <laser_retro>100</laser_retro>
          <geometry>
            <plane><normal>0 0 1</normal><size>10 10</size></plane>
          </geometry>
        </collision>
        <visual name="visual">
          <laser_retro>100</laser_retro>
          <cast_shadows>false</cast_shadows>
          <geometry>
            <plane><normal>0 0 1</normal><size>10 10</size></plane>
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

    <model name="lintasan">
      <static>true</static>
      <link name="link">
        {''.join(visuals)}
        {''.join(collisions)}
      {''.join(markers)}
      </link>
    </model>
  </world>
</sdf>
"""

with open(OUTPUT, 'w') as f:
    f.write(world)

print("World berhasil dibuat:", OUTPUT)
print("Jumlah segmen lintasan:", count)
print("Ukuran arena: 2.048 x 2.048 meter")
