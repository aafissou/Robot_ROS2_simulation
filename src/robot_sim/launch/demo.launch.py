"""Démonstration complète en une seule commande (F5).

    ros2 launch robot_sim demo.launch.py
    ros2 launch robot_sim demo.launch.py goal_x:=4.5 goal_y:=1.5
    ros2 launch robot_sim demo.launch.py mode:=avoid      # errance seule (F3)
    ros2 launch robot_sim demo.launch.py rviz:=false headless:=true

Démarre : Gazebo + robot + pont (sim.launch.py), lidar_monitor,
trajectory_recorder, RViz, et goal_follower (mode goal) ou
obstacle_avoider (mode avoid).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('robot_sim')
    params = os.path.join(pkg, 'config', 'params.yaml')
    sim_time = {'use_sim_time': True}

    def node(executable, condition=None, extra=None):
        return Node(package='robot_sim', executable=executable, output='screen',
                    parameters=[params, sim_time, extra or {}],
                    condition=condition)

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'sim.launch.py')),
        launch_arguments={'headless': LaunchConfiguration('headless')}.items())

    # value_type=float : accepte goal_x:=4 aussi bien que goal_x:=4.0
    goal = {'goal_x': ParameterValue(LaunchConfiguration('goal_x'), value_type=float),
            'goal_y': ParameterValue(LaunchConfiguration('goal_y'), value_type=float)}

    rviz = Node(
        package='rviz2', executable='rviz2', output='log',
        arguments=['-d', os.path.join(pkg, 'rviz', 'robot_sim.rviz')],
        parameters=[sim_time],
        condition=IfCondition(LaunchConfiguration('rviz')))

    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='goal',
                              description='goal = suivi de point, avoid = errance'),
        DeclareLaunchArgument('goal_x', default_value='5.0'),
        DeclareLaunchArgument('goal_y', default_value='0.0'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('headless', default_value='false'),
        sim,
        node('lidar_monitor'),
        node('trajectory_recorder'),
        node('goal_follower', LaunchConfigurationEquals('mode', 'goal'), goal),
        node('obstacle_avoider', LaunchConfigurationEquals('mode', 'avoid')),
        rviz,
    ])
