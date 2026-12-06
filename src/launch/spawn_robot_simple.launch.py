import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('line_follower_sim')

    # Baca isi file URDF robot
    with open(os.path.join(pkg, 'urdf', 'lf_robot.urdf'), 'r') as f:
        robot_desc = f.read()

    world_file = os.path.join(pkg, 'worlds', 'lf_world.world')

    # 1. Gazebo dengan lintasan
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('gazebo_ros'),
                         'launch', 'gazebo.launch.py')),
        launch_arguments={'world': world_file}.items())

    # 2. Deskripsi robot
    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_desc,
                     'use_sim_time': True}])

    # 3. Masukkan robot ke Gazebo, di atas garis jalur bawah (y = -0,6)
    spawn = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-topic', 'robot_description',
                   '-entity', 'lf_robot',
                   '-x', '-1.75', '-y', '1.2', '-z', '0.05', '-timeout', '120'],
        output='screen')

    # 4. Dikasih jeda 8 detik, supaya robot sudah muncul dan plugin selesai load
    follower = TimerAction(
        period=10.0,
        actions=[Node(
            package='line_follower_sim',
            executable='ir_follower.py',
            output='screen',
            parameters=[{'use_sim_time': True,
             'finish_stop': True, 'kp': 0.65, 'speed': 0.08, 'threshold': 55.0,
             'max_turn': 0.45, 'slow_gain': 0.7,
             'search_turn': 0.12, 'search_speed': 0.10}])])

    return LaunchDescription([gazebo, rsp, spawn, follower])
