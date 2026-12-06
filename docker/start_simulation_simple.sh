#!/usr/bin/env bash
# Dijalankan di dalam container buat lintasan, build, lalu jalankan simulasi
set -e
cd /ws
source /opt/ros/humble/setup.bash

echo "[1/3] loading lintasann boloo (lf_world.world)"
(cd src/worlds && python3 make_track_sederhana.py && cp lintasan_sederhana.world lf_world.world)

echo "[2/3] build sekk boloo"
colcon build --symlink-install

echo "[3/3] sokkk mulai yokk"
source install/setup.bash
ros2 launch line_follower_sim spawn_robot_simple.launch.py
