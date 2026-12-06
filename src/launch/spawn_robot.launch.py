import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import json


def generate_launch_description():
    pkg = get_package_share_directory('line_follower_sim')
    world_file = os.path.join(pkg, 'worlds', 'lf_world_race3.world')

    # Read track metadata for spawn pose
    meta_path = os.path.join(pkg, 'worlds', 'track_meta.json')
    with open(meta_path, 'r') as f:
        meta = json.load(f)

    start = meta['start']
    spawn_x = start['x']
    spawn_y = start['y']
    spawn_yaw = start['yaw']

    # Argumen: gui:=false untuk jalan tanpa jendela Gazebo (server saja)
    gui = LaunchConfiguration('gui')
    declare_gui = DeclareLaunchArgument(
        'gui', default_value='true',
        description='Tampilkan Gazebo GUI (true/false)')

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

    # 3. Masukkan robot ke Gazebo, di atas garis awal (dari track_meta.json)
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
                         'kp': 1.2,
                         'kd': 0.05,
                         'speed': 0.08,
                         'threshold': 55.0,
                         'max_turn': 1.2,
                         'slow_gain': 0.5,
                         'search_turn': 0.55,
                         'search_speed': 0.02}])])

    return LaunchDescription([declare_gui, gazebo, rsp, spawn, follower])