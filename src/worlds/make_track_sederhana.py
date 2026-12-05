#!/usr/bin/env python3
"""
make_track_sederhana.py
Membuat lintasan line follower sederhana (format sama dengan make_track.py):

    START (hijau) ---------------------------------------.
                                                          |  belokan U (kanan)
         .------------------------------------------------'
         |  belokan U (kiri)
         '--------------------------------------------[ FINISH (merah) ]

Komponennya sama dengan oval bawaan: jalur lurus + belokan setengah lingkaran
berjari-jari 0,6 m. Tidak ada celah, tidak ada persimpangan, tidak ada tikungan tajam.

Zona merah dibuat dari bahan yang terbaca GELAP oleh sensor (laser_retro 10)
selebar 40 cm, jadi ke-7 sensor akan gelap bersamaan saat robot masuk. Itu yang
dipakai ir_follower.py (opsi finish_stop) untuk berhenti.

Cara pakai:  python3 make_track_sederhana.py
Hasil     :  lintasan_sederhana.world  (di folder tempat skrip dijalankan)
"""
import math

# ====== Atur ukuran di sini (satuan meter) ======
R = 0.6            # jari-jari belokan (sama dengan oval bawaan)
GAP_BARIS = 2 * R  # jarak antar jalur lurus (tiga baris: y = +R*2, 0, -R*2)
X_KIRI = -1.5      # ujung kiri jalur lurus (tempat belokan kiri)
X_KANAN = 1.5      # ujung kanan jalur lurus (tempat belokan kanan)
X_START = -2.0     # titik awal garis (ada jalur masuk 0,5 m sebelum belokan)
X_FINISH = 1.3     # garis berakhir di sini, zona merah mulai
PANJANG_MERAH = 0.5   # panjang zona merah searah jalur
LEBAR_MERAH = 0.4     # lebar zona merah (lebih lebar dari susunan sensor 14 cm)
W = 0.03           # lebar garis hitam (3 cm)
TINGGI = 0.002     # tebal garis (2 mm)
STEP = 0.04        # jarak antar titik (makin kecil = makin mulus)
UKURAN_HIJAU = 0.3
# =================================================

Y1, Y2, Y3 = GAP_BARIS, 0.0, -GAP_BARIS


def lurus(x0, y0, x1, y1):
    n = max(1, int(round(math.hypot(x1 - x0, y1 - y0) / STEP)))
    return [(x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n) for i in range(n + 1)]


def setengah_lingkaran(cx, cy, a0, a1):
    """Titik busur dari sudut a0 ke a1 (radian) berpusat di (cx, cy)."""
    m = max(2, int(round(abs(a1 - a0) * R / STEP)))
    return [(cx + R * math.cos(a0 + (a1 - a0) * i / m),
             cy + R * math.sin(a0 + (a1 - a0) * i / m)) for i in range(m + 1)]


# 1. Daftar titik jalur dari START ke FINISH
pts = []
pts += lurus(X_START, Y1, X_KANAN, Y1)                                   # baris atas, ke kanan
pts += setengah_lingkaran(X_KANAN, (Y1 + Y2) / 2, math.pi / 2, -math.pi / 2)[1:]   # belok kanan
pts += lurus(X_KANAN, Y2, X_KIRI, Y2)[1:]                                # baris tengah, ke kiri
pts += setengah_lingkaran(X_KIRI, (Y2 + Y3) / 2, math.pi / 2, 3 * math.pi / 2)[1:]  # belok kiri
pts += lurus(X_KIRI, Y3, X_FINISH, Y3)[1:]                               # baris bawah, ke kanan


# 2. Ubah tiap pasang titik menjadi satu kotak tipis (garis hitam, laser_retro 10)
MATERIAL = ("<material><script>"
            "<uri>file://media/materials/scripts/gazebo.material</uri>"
            "<name>{}</name></script></material>")


def kotak(nama, cx, cy, yaw, panjang, lebar, tinggi, bahan, retro=None, tabrakan=True):
    pose = f"{cx:.4f} {cy:.4f} {tinggi / 2:.4f} 0 0 {yaw:.4f}"
    geo = f"<geometry><box><size>{panjang:.4f} {lebar:.4f} {tinggi:.4f}</size></box></geometry>"
    r = f"<laser_retro>{retro}</laser_retro>" if retro is not None else ""
    s = f"      <visual name='{nama}_v'><pose>{pose}</pose>{r}{geo}{MATERIAL.format(bahan)}</visual>\n"
    if tabrakan:
        s += f"      <collision name='{nama}_c'><pose>{pose}</pose>{r}{geo}</collision>\n"
    return s


visuals = ""
for k in range(len(pts) - 1):
    x1, y1 = pts[k]
    x2, y2 = pts[k + 1]
    visuals += kotak(f"seg{k}", (x1 + x2) / 2, (y1 + y2) / 2, math.atan2(y2 - y1, x2 - x1),
                     math.hypot(x2 - x1, y2 - y1) + 0.01, W, TINGGI, "Gazebo/Black", 10)

# Zona FINISH merah: dibaca gelap oleh sensor (retro 10) supaya robot tahu harus berhenti
visuals += kotak("finish", X_FINISH + PANJANG_MERAH / 2, Y3, 0.0, PANJANG_MERAH, LEBAR_MERAH,
                 TINGGI, "Gazebo/Red", 10)
# Penanda START hijau: hanya tampilan (tidak terbaca sensor, tanpa tabrakan)
visuals += kotak("start", X_START, Y1, 0.0, UKURAN_HIJAU, UKURAN_HIJAU, 0.001,
                 "Gazebo/Green", None, tabrakan=False)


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
          {MATERIAL.format("Gazebo/White")}
        </visual>
      </link>
    </model>

    <!-- Garis lintasan, penanda start (hijau) dan zona finish (merah) -->
    <model name="lintasan">
      <static>true</static>
      <link name="link">{visuals}
      </link>
    </model>

  </world>
</sdf>
"""

with open("lintasan_sederhana.world", "w") as f:
    f.write(world)

panjang_total = sum(math.hypot(pts[k + 1][0] - pts[k][0], pts[k + 1][1] - pts[k][1])
                    for k in range(len(pts) - 1))
print("Selesai: lintasan_sederhana.world dibuat dengan", len(pts) - 1, "segmen garis")
print(f"Panjang jalur: {panjang_total:.1f} m | jari-jari belokan: {R} m")
print(f"Posisi robot awal (spawn): x={X_START + 0.25:.2f}  y={Y1:.2f}  yaw=0.0")
