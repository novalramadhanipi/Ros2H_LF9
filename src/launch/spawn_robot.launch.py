import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import json

# Dunia default: hasil konversi line_track_gz.sdf ke Gazebo Classic.
DEFAULT_WORLD = 'line_track_gz.world'

# Metadata spawn per dunia. Dunia lain memakai track_meta.json (race3).
META_BY_WORLD = {
    'line_track_gz.world': 'line_track_gz_meta.json',
}


def launch_setup(context, *args, **kwargs):
    pkg = get_package_share_directory('line_follower_sim')
    gui = LaunchConfiguration('gui')
    world_name = LaunchConfiguration('world').perform(context)

    world_file = os.path.join(pkg, 'worlds', world_name)
    if not os.path.exists(world_file):
        raise RuntimeError(
            f"World '{world_name}' tidak ditemukan di {world_file}. "
            f"Jalankan src/worlds/convert_line_track_sdf.py untuk "
            f"menghasilkan line_track_gz.world.")

    # Read track metadata for spawn pose
    meta_name = META_BY_WORLD.get(world_name, 'track_meta.json')
    meta_path = os.path.join(pkg, 'worlds', meta_name)
    with open(meta_path, 'r') as f:
        meta = json.load(f)

    start = meta['start']
    spawn_x = start['x']
    spawn_y = start['y']
    spawn_yaw = start['yaw']

    # 1. Gazebo dengan lintasan
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('gazebo_ros'),
                         'launch', 'gazebo.launch.py')),
        launch_arguments={'world': world_file, 'gui': gui}.items())

    # 2. Deskripsi robot
    urdf_path = os.path.join(pkg, 'urdf', 'lf_robot.urdf')
    with open(urdf_path, 'r') as f:
        robot_desc = f.read()

    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_desc,
                     'use_sim_time': True}])

    # 3. Masukkan robot ke Gazebo, di atas garis awal (dari metadata dunia)
    spawn = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-topic', 'robot_description',
                   '-entity', 'lf_robot',
                   '-x', str(spawn_x),
                   '-y', str(spawn_y),
                   '-z', '0.05',
                   '-Y', str(spawn_yaw)],
        output='screen')

    # 4. Dikasih jeda 10 detik, supaya robot sudah muncul dan plugin selesai load
    follower = TimerAction(
        period=10.0,
        actions=[Node(
            package='line_follower_sim',
            executable='ir_follower.py',
            output='screen',
            parameters=[{'use_sim_time': True,
                         'kp': 3.0,
                         'kd': 0.1,
                         'speed': 0.4,
                         'threshold': 55.0,
                         'max_turn': 2.0,
                         'slow_gain': 0.3,
                         'search_turn': 3.0,
                         'search_speed': 0.02,
                         'alpha': 0.35,
                         'lost_grace': 0.25,
                         'reacquire_speed': 0.04,
                         'reacquire_time': 0.25,
                         'finish_x': meta['finish']['x'],
                         'finish_y': meta['finish']['y'],
                         'finish_half_x': 0.2,
                         'finish_half_y': 0.2}])])

    return [gazebo, rsp, spawn, follower]


def generate_launch_description():
    # Argumen: gui:=false untuk jalan tanpa jendela Gazebo (server saja)
    gui = LaunchConfiguration('gui')
    declare_gui = DeclareLaunchArgument(
        'gui', default_value='true',
        description='Tampilkan Gazebo GUI (true/false)')

    # Argumen: world:=<nama file> di folder worlds.
    declare_world = DeclareLaunchArgument(
        'world', default_value=DEFAULT_WORLD,
        description='File dunia Gazebo (default: line_track_gz.world, '
                    'hasil konversi line_track_gz.sdf)')

    return LaunchDescription([declare_gui, declare_world,
                              OpaqueFunction(function=launch_setup)])
