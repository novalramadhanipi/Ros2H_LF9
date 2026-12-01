import re
import shutil
import sys

URDF = 'lf_robot.urdf'
N = 7                  # jumlah sensor
JARAK = 0.015          # jarak antar sensor (m)
X = 0.103              # posisi depan dari pusat bodi (m)
Z = -0.018             # tinggi terhadap base_link (m), sekitar 1,2 cm dari lantai
LIHAT_SINAR = 'true'   # ganti 'false' kalau simulasi terasa berat

teks = open(URDF).read()
if 'ir_0_link' in teks:
    sys.exit('Sensor IR sudah ada, tidak ada yang diubah.')

shutil.copy(URDF, URDF + '.bak_kamera')   # cadangan versi kamera

# 1. Hapus sensor kamera (pod di ujung tanduk tetap jadi hiasan)
teks, n = re.subn(
    r'<gazebo reference="camera_link">\s*<sensor type="camera".*?</sensor>\s*</gazebo>',
    '', teks, flags=re.S)
print('Blok sensor kamera dihapus:', n)

# 2. Susun blok array IR
lebar = (N - 1) * JARAK + 0.02
blok = f'''
  <!-- ===== ARRAY SENSOR IR ({N} sensor) ===== -->
  <link name="ir_bar">
    <visual>
      <origin xyz="{X} 0 {Z + 0.004:.4f}" rpy="0 0 0"/>
      <geometry><box size="0.008 {lebar:.3f} 0.006"/></geometry>
    </visual>
    <inertial>
      <mass value="0.002"/>
      <inertia ixx="1e-7" iyy="1e-7" izz="1e-7" ixy="0" ixz="0" iyz="0"/>
    </inertial>
  </link>
  <joint name="ir_bar_joint" type="fixed">
    <parent link="base_link"/>
    <child link="ir_bar"/>
    <origin xyz="0 0 0" rpy="0 0 0"/>
  </joint>
  <gazebo reference="ir_bar"><material>Gazebo/Black</material></gazebo>
'''

for i in range(N):
    y = (i - (N - 1) / 2) * JARAK     # positif = kiri, negatif = kanan
    blok += f'''
  <link name="ir_{i}_link">
    <inertial>
      <mass value="0.001"/>
      <inertia ixx="1e-7" iyy="1e-7" izz="1e-7" ixy="0" ixz="0" iyz="0"/>
    </inertial>
  </link>
  <joint name="ir_{i}_joint" type="fixed">
    <parent link="base_link"/>
    <child link="ir_{i}_link"/>
    <origin xyz="{X} {y:.4f} {Z}" rpy="0 1.5708 0"/>
  </joint>
  <gazebo reference="ir_{i}_link">
    <sensor type="ray" name="ir_{i}">
      <always_on>true</always_on>
      <update_rate>50</update_rate>
      <visualize>{LIHAT_SINAR}</visualize>
      <ray>
        <scan>
          <horizontal>
            <samples>1</samples>
            <resolution>1</resolution>
            <min_angle>0</min_angle>
            <max_angle>0</max_angle>
          </horizontal>
        </scan>
        <range>
          <min>0.005</min>
          <max>0.05</max>
          <resolution>0.001</resolution>
        </range>
      </ray>
      <plugin name="ir_{i}_plugin" filename="libgazebo_ros_ray_sensor.so">
        <ros>
          <namespace>/ir</namespace>
          <argument>~/out:=ir_{i}</argument>
        </ros>
        <output_type>sensor_msgs/LaserScan</output_type>
        <frame_name>ir_{i}_link</frame_name>
      </plugin>
    </sensor>
  </gazebo>
'''

# 3. Sisipkan sebelum </robot>
akhir = teks.rindex('</robot>')
teks = teks[:akhir] + blok + '\n' + teks[akhir:]

open(URDF, 'w').write(teks)
print('Selesai:', N, 'sensor IR ditambahkan. Cadangan: lf_robot.urdf.bak_kamera')
