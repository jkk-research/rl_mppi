from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():

    pkg_dir = get_package_share_directory('d_star_lite_pkg')

    nav2_controller_params = os.path.join(pkg_dir, 'configs', 'nav2_controller_params.yaml')

    # 1) Path -> FollowPath kliens
    nav2_path_client = Node(
        package='d_star_lite_pkg',
        executable='nav2_path',
        name='nav2_path_client',
        output='screen',
        parameters=[{'path_topic': 'planned_path_dilated', 'use_sim_time': True,'min_preempt_dt': 0.4, 
                     'goal_shift_thresh': 0.30, 'goal_reached_tolerance': 0.8, 'path_change_thresh': 0.25, 'compare_poses_n': 25}])

    # 2) Nav2 controller_server
    controller_server = Node(
        package='nav2_controller',
        executable='controller_server',
        name='controller_server',
        output='screen',
        parameters=[nav2_controller_params],
        arguments=['--ros-args', '--log-level', 'controller_server:=debug']
    )

    # 3) lifecycle manager csak a controllerre
    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_controller',
        output='screen',
        parameters=[{'use_sim_time': True, 'autostart': True, 'node_names': ['controller_server']}]
    )
    
    static_map_to_odom = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_map_to_odom',
        arguments=['-10', '10', '0', '0', '0', '0', 'map', 'odom'],
        output='screen'
    )


    # A gpu_lidar frame-je (vehicle_blue/chassis/gpu_lidar) TF nélkül a costmap eldobná a szkent.
    # Helyzete a modell origójához (base_link) képest: chassis (0.125, 0, 0.1) + lidar_frame (0.2, 0, 0.125).
    static_base_to_lidar = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_base_to_lidar',
        arguments=['0.325', '0', '0.225', '0', '0', '0', 'base_link', 'vehicle_blue/chassis/gpu_lidar'],
        output='screen'
    )

    # Gazebo ground-truth pózok a metrics_log-nak (a kerékodometria érintkezéskor elcsúszik).
    gz_bridge_gt_pose = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='bridge_gt_pose',
        arguments=['/world/custom_world/pose/info@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V'],
        remappings=[('/world/custom_world/pose/info', '/ground_truth/poses')],
        output='screen'
    )

    return LaunchDescription([
        nav2_path_client,
        controller_server,
        lifecycle_manager,
        static_map_to_odom,
        static_base_to_lidar,
        gz_bridge_gt_pose
    ])