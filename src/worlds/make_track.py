import math

# ====== Atur ukuran lintasan di sini (satuan meter) ======
R = 0.6      # jari-jari belokan
L = 2.0      # panjang jalur lurus
W = 0.03     # lebar garis hitam (3 cm)
STEP = 0.04  # jarak antar titik (makin kecil = makin mulus)
# =========================================================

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
