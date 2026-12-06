import math

# Reference image dimensions
IMAGE_WIDTH = 2048
IMAGE_HEIGHT = 2048

# Physical board dimensions
BOARD_WIDTH = 1.2
BOARD_HEIGHT = 1.2

# Image-to-world conversion
TRACK_SCALE_X = BOARD_WIDTH / IMAGE_WIDTH
TRACK_SCALE_Y = BOARD_HEIGHT / IMAGE_HEIGHT

# Physical track geometry
LINE_WIDTH = 0.0225
LINE_HEIGHT = 0.002

# Geometry resolution
MAX_SEGMENT_LENGTH = 0.01

# Gazebo environment
FLOOR_WIDTH = 1.2
FLOOR_HEIGHT = 1.2

def image_to_world(point):
    px, py = point

    x = (px - IMAGE_WIDTH / 2) * TRACK_SCALE_X
    y = (IMAGE_HEIGHT / 2 - py) * TRACK_SCALE_Y

    return x, y

# Route definition: travel from the green START to the red FINISH.
START_PIXEL = (120, 330)

# Ordered centerline coordinates of the race track.
WAYPOINTS_PX = [
    START_PIXEL,
    (180, 330),
    (205, 325),
    (220, 310),
    (235, 285),
    (250, 275),
    (265, 285),
    (280, 325),
    (295, 365),
    (305, 380),
    (320, 380),
    (335, 365),
    (350, 325),
    (365, 285),
    (375, 275),
    (390, 285),
    (405, 325),
    (420, 365),
    (430, 380),
    (445, 380),
    (460, 365),
    (475, 325),
    (490, 285),
    (500, 275),
    (515, 285),
    (530, 325),
    (545, 365),
    (555, 380),
    (570, 380),
    (590, 365),
    (610, 350),
    (630, 340),
    (650, 332),
    (700, 330),
    # Upper horizontal section leading to the connected loops.
    (800, 330),
    (900, 330),
    (1000, 330),
    (1100, 330),
    (1200, 330),
    (1240, 330),
]
# Two connected loop sections on the upper track.
WAYPOINTS_PX += [
    # First upper loop
    (1260, 330),
    (1290, 325),
    (1315, 305),
    (1330, 275),
    (1335, 245),
    (1328, 215),
    (1335, 185),
    (1350, 160),
    (1375, 150),
    (1400, 160),
    (1420, 185),
    (1430, 215),
    (1425, 245),
    (1410, 275),
    (1390, 305),
    (1370, 325),
    (1390, 338),
    (1420, 345),
    (1450, 335),

    # Second upper loop
    (1470, 325),
    (1500, 305),
    (1515, 275),
    (1520, 245),
    (1513, 215),
    (1520, 185),
    (1535, 160),
    (1560, 150),
    (1585, 160),
    (1605, 185),
    (1615, 215),
    (1610, 245),
    (1595, 275),
    (1575, 305),
    (1555, 325),
    (1575, 338),
    (1605, 345),
    (1635, 335),
]
# Upper-right peak and descending right-side track.
WAYPOINTS_PX += [
    # Triangular peak
    (1660, 330),
    (1685, 310),
    (1705, 275),
    (1725, 230),
    (1740, 190),
    (1755, 175),
    (1770, 190),
    (1785, 225),
    (1805, 270),
    (1825, 310),
    (1845, 330),

    # Transition to the right boundary
    (1880, 330),
    (1910, 335),
    (1930, 355),

    # Right-side curved section
    (1930, 400),
    (1950, 430),
    (1970, 455),
    (1975, 480),
    (1960, 505),
    (1940, 530),
    (1920, 555),
    (1910, 580),
    (1915, 610),
    (1935, 635),
    (1955, 660),
    (1960, 690),
    (1945, 715),
    (1920, 735),
    (1890, 760),
    (1840, 760),
]
# Middle horizontal return section.
# The robot travels from right to left.
WAYPOINTS_PX += [
    (1840, 775),
    (1800, 775),
]
# First loop on the middle horizontal track.
# The path travels from right to left.
WAYPOINTS_PX += [
    (1785, 765),
    (1765, 745),
    (1745, 715),
    (1730, 680),
    (1720, 645),
    (1725, 615),
    (1740, 595),
    (1765, 590),
    (1785, 600),
    (1800, 625),
    (1810, 655),
    (1805, 685),
    (1790, 715),
    (1770, 740),
    (1745, 760),
    (1715, 775),
    (1680, 775),
]
# Second loop on the middle horizontal track.
# The robot continues traveling from right to left.
WAYPOINTS_PX += [
    (1610, 775),
    (1585, 765),
    (1565, 745),
    (1545, 715),
    (1525, 680),
    (1510, 645),
    (1515, 620),
    (1530, 600),
    (1555, 590),
    (1580, 600),
    (1595, 625),
    (1605, 655),
    (1600, 685),
    (1585, 715),
    (1565, 740),
    (1540, 760),
    (1510, 775),
    (1450, 775),
]
# 1. Buat daftar titik yang membentuk garis oval
pts = []
n = int(L / STEP)
m = int(math.pi * R / STEP)

# jalur lurus bawah: dari kiri ke kanan
for i in range(n + 1):
    pts.append((-L / 2 + i * L / n, -R))
# belokan kanan (setengah lingkaran)
for i in range(1, m + 1):
    a = -math.pi / 2 + math.pi * i / m
    pts.append((L / 2 + R * math.cos(a), R * math.sin(a)))
# jalur lurus atas: dari kanan ke kiri
for i in range(1, n + 1):
    pts.append((L / 2 - i * L / n, R))
# belokan kiri (setengah lingkaran)
for i in range(1, m + 1):
    a = math.pi / 2 + math.pi * i / m
    pts.append((-L / 2 + R * math.cos(a), R * math.sin(a)))

# 2. Ubah tiap pasang titik menjadi satu kotak tipis berwarna hitam
visuals = ""
for k in range(len(pts) - 1):
    x1, y1 = pts[k]
    x2, y2 = pts[k + 1]
    cx, cy = (x1 + x2) / 2, (y1 + y2) / 2
    yaw = math.atan2(y2 - y1, x2 - x1)
    panjang = math.hypot(x2 - x1, y2 - y1) + 0.01  # sedikit tumpang tindih
    visuals += f'''
      <visual name='seg{k}'>
        <pose>{cx:.4f} {cy:.4f} 0.001 0 0 {yaw:.4f}</pose>
        <geometry><box><size>{panjang:.4f} {W} 0.002</size></box></geometry>
        <laser_retro>10</laser_retro>
        <material><script>
          <uri>file://media/materials/scripts/gazebo.material</uri>
          <name>Gazebo/Black</name>
        </script></material>
      </visual>
      <collision name='col{k}'>
        <pose>{cx:.4f} {cy:.4f} 0.001 0 0 {yaw:.4f}</pose>
        <laser_retro>10</laser_retro>
        <geometry><box><size>{panjang:.4f} {W} 0.002</size></box></geometry>
      </collision>'''

# 3. Tulis file world lengkap
world = f"""<?xml version="1.0"?>
<sdf version="1.6">
  <world name="lf_world">

    <include><uri>model://sun</uri></include>

    <!-- Lantai putih 10 x 10 meter -->
    <model name="lantai">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <laser_retro>100</laser_retro>
          <geometry><plane><normal>0 0 1</normal><size>10 10</size></plane></geometry>
        </collision>
        <visual name="visual">
          <laser_retro>100</laser_retro>
          <cast_shadows>false</cast_shadows>
          <geometry><plane><normal>0 0 1</normal><size>10 10</size></plane></geometry>
          <material><script>
            <uri>file://media/materials/scripts/gazebo.material</uri>
            <name>Gazebo/White</name>
          </script></material>
        </visual>
      </link>
    </model>

    <!-- Garis lintasan (hanya tampilan, tanpa tabrakan) -->
    <model name="lintasan">
      <static>true</static>
      <link name="link">{visuals}
      </link>
    </model>

  </world>
</sdf>
"""

with open("lf_world.world", "w") as f:
    f.write(world)
print("Selesai: lf_world.world dibuat dengan", len(pts) - 1, "segmen garis")
