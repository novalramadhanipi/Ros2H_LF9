#!/usr/bin/env bash
# Dijalankan di dalam container buat lintasan, build, lalu jalankan simulasi
set -e
cd /ws
source /opt/ros/humble/setup.bash

echo "[1/3] Generating image-based race track"
( cd src/worlds && python3 make_track_image.py )

echo "[1b/3] Converting line_track_gz.sdf to a Gazebo Classic world"
( cd src/worlds && python3 convert_line_track_sdf.py )

echo "[2/3] build sekk boloo"
colcon build --symlink-install

echo "[3/3] sokkk mulai yokk"
source install/setup.bash
ros2 launch line_follower_sim spawn_robot.launch.py
