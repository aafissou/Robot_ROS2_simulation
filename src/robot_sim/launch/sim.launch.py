"""Démarre Gazebo, le monde, le robot et le pont ROS 2 <-> Gazebo (F1).

Usage :
    ros2 launch robot_sim sim.launch.py
    ros2 launch robot_sim sim.launch.py headless:=true
Puis, pour tester :
    ros2 run teleop_twist_keyboard teleop_twist_keyboard
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('robot_sim')
    gz_pkg = get_package_share_directory('ros_gz_sim')

    world = LaunchConfiguration('world')
    headless = LaunchConfiguration('headless')
    x = LaunchConfiguration('x')
    y = LaunchConfiguration('y')

    robot_description = ParameterValue(
        Command(['xacro ', os.path.join(pkg, 'urdf', 'robot.urdf.xacro')]),
        value_type=str)

    # -r : lance la simulation immédiatement ; -s : serveur seul (sans GUI).
    gz_args = PythonExpression([
        "'-r ' + ('-s ' if '", headless, "' == 'true' else '') + '", world, "'"])

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gz_pkg, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items())

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description,
                     'use_sim_time': True}],
        output='screen')

    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description', '-name', 'diffbot',
                   '-x', x, '-y', y, '-z', '0.02'],
        output='screen')

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{'config_file': os.path.join(pkg, 'config', 'bridge.yaml'),
                     'use_sim_time': True}],
        output='screen')

    return LaunchDescription([
        DeclareLaunchArgument(
            'world', default_value=os.path.join(pkg, 'worlds', 'obstacles.sdf'),
            description='Fichier SDF du monde'),
        DeclareLaunchArgument('headless', default_value='false',
                              description='true = sans interface Gazebo'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        gazebo,
        robot_state_publisher,
        spawn,
        bridge,
    ])
