"""Start RViz2 with one of the layouts in simulation_resources_pkg/rviz.

Usage:
    ros2 launch simulation_resources_pkg rviz_launch.py                     # overview
    ros2 launch simulation_resources_pkg rviz_launch.py layout:=mppi        # robot-centred MPPI view
    ros2 launch simulation_resources_pkg rviz_launch.py layout:=planner     # global planner comparison
    ros2 launch simulation_resources_pkg rviz_launch.py layout:=all         # all three windows at once
    ros2 launch simulation_resources_pkg rviz_launch.py rviz_config:=/abs/path/my.rviz
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

LAYOUTS = ('overview', 'mppi', 'planner')


def _rviz_nodes(context):
    rviz_dir = os.path.join(get_package_share_directory('simulation_resources_pkg'), 'rviz')
    layout = LaunchConfiguration('layout').perform(context)
    custom = LaunchConfiguration('rviz_config').perform(context)
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() == 'true'

    if custom:
        configs = [('custom', custom)]
    elif layout == 'all':
        configs = [(name, os.path.join(rviz_dir, f'{name}.rviz')) for name in LAYOUTS]
    elif layout in LAYOUTS:
        configs = [(layout, os.path.join(rviz_dir, f'{layout}.rviz'))]
    else:
        raise RuntimeError(
            f"Unknown layout '{layout}'. Choose one of: {', '.join(LAYOUTS)}, all")

    return [
        Node(
            package='rviz2',
            executable='rviz2',
            name=f'rviz2_{name}',
            arguments=['-d', path],
            parameters=[{'use_sim_time': use_sim_time}],
            output='screen',
        )
        for name, path in configs
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'layout', default_value='overview',
            description=f"RViz layout: {', '.join(LAYOUTS)} or all"),
        DeclareLaunchArgument(
            'rviz_config', default_value='',
            description='Absolute path to a custom .rviz file (overrides layout)'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='true',
            description='Use the Gazebo /clock'),
        DeclareLaunchArgument(
            'lidar_tf', default_value='true',
            description='Publish base_link -> Gazebo LiDAR frame so /scan is shown in RViz'),

        # ros_gz_bridge stamps /scan with the Gazebo sensor frame, which is not
        # in the TF tree; the offset comes from model/my_robot_3.sdf
        # (chassis 0.125 0 0.1 + lidar_frame 0.2 0 0.125).
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='static_base_link_to_lidar',
            arguments=['--x', '0.325', '--y', '0', '--z', '0.225',
                       '--frame-id', 'base_link',
                       '--child-frame-id', 'vehicle_blue/chassis/gpu_lidar'],
            condition=IfCondition(LaunchConfiguration('lidar_tf')),
            output='screen',
        ),

        OpaqueFunction(function=_rviz_nodes),
    ])
