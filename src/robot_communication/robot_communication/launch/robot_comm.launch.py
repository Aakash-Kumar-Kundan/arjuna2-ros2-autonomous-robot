#!/usr/bin/env python3
"""
Namespaced Arjuna Navigation Launch File
Modified to support multiple robots running on separate Jetson boards.
Allows setting robot_namespace to prevent collisions on topics and TFs.
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler, EmitEvent, OpaqueFunction
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node
from launch.conditions import IfCondition
from launch_ros.parameter_descriptions import ParameterValue

def launch_setup(context, *args, **kwargs):
    # Retrieve launch configurations
    robot_namespace_val = context.perform_substitution(LaunchConfiguration('robot_namespace')).strip()
    mode_val = context.perform_substitution(LaunchConfiguration('mode')).strip()
    serial_port_val = context.perform_substitution(LaunchConfiguration('serial_port')).strip()
    publish_map_odom_val = context.perform_substitution(LaunchConfiguration('publish_map_odom')).strip()
    map_file_val = context.perform_substitution(LaunchConfiguration('map_file')).strip()
    map_posegraph_val = context.perform_substitution(LaunchConfiguration('map_posegraph')).strip()
    gui_val = context.perform_substitution(LaunchConfiguration('gui')).strip()

    # Determine frame prefix and namespace
    if robot_namespace_val:
        ns_prefix = robot_namespace_val + '/'
        namespace = robot_namespace_val
    else:
        ns_prefix = ''
        namespace = ''

    # Packages directories
    pkg_arjuna = get_package_share_directory('arjuna')
    pkg_arjuna_description = get_package_share_directory('arjuna_description')

    # Resolve URDF path dynamically
    ws_base = '/home/hacker/arjuna2_ws'
    urdf_file = os.path.join(pkg_arjuna_description, 'urdf', 'arjuna.urdf')
    if not os.path.exists(urdf_file):
        urdf_file = os.path.join(ws_base, 'src/arjuna_description/urdf/arjuna.urdf')

    # Read URDF
    robot_description = ParameterValue(
        Command(['cat ', urdf_file]),
        value_type=str
    )

    entities = []

    # 1. Robot State Publisher Node (under namespace, with frame_prefix)
    entities.append(Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        namespace=namespace,
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': False,
            'frame_prefix': ns_prefix
        }]
    ))

    # 2. Joint State Publisher Node
    entities.append(Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        namespace=namespace,
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': False
        }]
    ))

    # 3. Static Transform: Map -> Odom (for localization deconfliction)
    # If namespaces are used, we connect the global shared "/map" to "<namespace>/odom"
    if publish_map_odom_val.lower() == 'true' and mode_val not in ['nav', 'slam']:
        entities.append(Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='map_to_odom_broadcaster',
            namespace=namespace,
            arguments=[
                '--x', '0', '--y', '0', '--z', '0',
                '--yaw', '0', '--pitch', '0', '--roll', '0',
                '--frame-id', 'map',
                '--child-frame-id', f'{ns_prefix}odom'
            ]
        ))

    # 4. Camera base static transform
    entities.append(Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='camera_base_link_broadcaster',
        namespace=namespace,
        arguments=[
            '0', '0', '0.1', '0', '0', '0',
            f'{ns_prefix}base_link',
            f'{ns_prefix}camera_optical_frame'
        ]
    ))

    # 5. Map Server (Namespaced, but loads the same map)
    if mode_val == 'nav':
        entities.append(Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            namespace=namespace,
            output='screen',
            emulate_tty=True,
            parameters=[{
                'yaml_filename': map_file_val,
                'topic_name': 'map',
                'frame_id': 'map',  # Map frame is global and shared
                'use_sim_time': False,
                'autostart': True
            }]
        ))

        # 6. AMCL (Namespaced, listens to local map and laser, maps base_footprint and odom)
        entities.append(Node(
            package='nav2_amcl',
            executable='amcl',
            name='amcl',
            namespace=namespace,
            output='screen',
            parameters=[{
                'use_sim_time': False,
                'alpha1': 0.2,
                'alpha2': 0.2,
                'alpha3': 0.2,
                'alpha4': 0.2,
                'alpha5': 0.2,
                'base_frame_id': f'{ns_prefix}base_footprint',
                'beam_skip_distance': 0.5,
                'beam_skip_error_threshold': 0.9,
                'beam_skip_threshold': 0.3,
                'do_beamskip': False,
                'global_frame_id': 'map',  # Global shared map
                'lambda_short': 0.1,
                'laser_likelihood_max_dist': 2.0,
                'laser_max_range': 100.0,
                'laser_min_range': -1.0,
                'laser_model_type': 'likelihood_field',
                'max_beams': 60,
                'max_particles': 2000,
                'min_particles': 500,
                'odom_frame_id': f'{ns_prefix}odom',
                'pf_err': 0.05,
                'pf_z': 0.99,
                'recovery_alpha_fast': 0.1,
                'recovery_alpha_slow': 0.001,
                'resample_interval': 1,
                'robot_model_type': 'differential',
                'save_pose_rate': 0.5,
                'sigma_hit': 0.2,
                'transform_tolerance': 1.0,
                'update_min_a': 0.05,
                'update_min_d': 0.05,
                'z_hit': 0.5,
                'z_max': 0.05,
                'z_rand': 0.5,
                'z_short': 0.05,
            }]
        ))

        # 7. Lifecycle Manager
        entities.append(Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_map',
            namespace=namespace,
            output='screen',
            parameters=[{
                'use_sim_time': False,
                'autostart': True,
                'node_names': ['map_server', 'amcl']
            }]
        ))

    # 8. SLAM Toolbox (Alternative mapping mode)
    if mode_val == 'slam':
        slam_params = {
            'use_sim_time': False,
            'base_frame': f'{ns_prefix}base_footprint',
            'odom_frame': f'{ns_prefix}odom',
            'map_frame': 'map',
            'scan_topic': 'scan',  # Relative to namespace
            'mode': 'mapping',
            'minimum_travel_distance': 0.01,
            'minimum_travel_heading': 0.01,
            'minimum_time_interval': 0.1,
            'transform_publish_period': 0.02,
            'transform_timeout': 0.2,
            'tf_buffer_duration': 30.0,
            'resolution': 0.05,
            'max_laser_range': 12.0,
            'map_update_interval': 1.0,
            'throttle_scans': 1,
            'stack_size_to_use': 40000000,
            'enable_interactive_mode': True,
            'do_loop_closing': True,
            'loop_search_maximum_distance': 3.0,
            'loop_match_minimum_chain_size': 10,
            'scan_buffer_size': 10,
            'scan_buffer_maximum_scan_distance': 10.0,
            'link_match_minimum_response_fine': 0.1,
            'link_scan_maximum_distance': 1.5,
            'correlation_search_space_dimension': 0.5,
            'correlation_search_space_resolution': 0.01
        }
        if map_posegraph_val.strip():
            slam_params['map_file_name'] = map_posegraph_val
            slam_params['map_start_at_dock'] = False

        entities.append(Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            namespace=namespace,
            output='screen',
            parameters=[slam_params]
        ))

    # 9. Motor Driver & Encoder Publisher Node
    entities.append(Node(
        package='motor_ops',
        executable='motor_node',
        name='motor_driver',
        namespace=namespace
    ))

    # 10. Wheel odometry
    entities.append(Node(
        package='odometry',
        executable='ekf_data_pub',
        name='ekf_data_pub',
        namespace=namespace,
        parameters=[{'publish_tf': False}],
        remappings=[
            ('odom', 'wheel/odom'),
            ('odom_data_quat', 'wheel/odom_data_quat'),
            ('odom_data_euler', 'wheel/odom_data_euler')
        ]
    ))

    # 11. IMU (Namespaced with correct config)
    entities.append(Node(
        package='imu_bno055',
        executable='bno055_i2c_node',
        name='imu_node',
        namespace=os.path.join(namespace, 'imu') if namespace else 'imu',
        parameters=[{
            'device': '/dev/i2c-0',
            'address': 40,
            'frame_id': f'{ns_prefix}imu'
        }],
        remappings=[
            ('data', 'data'),
            ('raw', 'raw'),
            ('mag', 'mag'),
            ('status', 'status'),
            ('temp', 'temp'),
        ]
    ))

    # 12. LiDAR Node
    entities.append(Node(
        package='sllidar_ros2',
        executable='sllidar_node',
        name='sllidar_node',
        namespace=namespace,
        parameters=[{
            'channel_type': 'serial',
            'serial_port': serial_port_val,
            'serial_baudrate': 460800,
            'frame_id': f'{ns_prefix}laser',
            'inverted': False,
            'angle_compensate': True,
            'scan_mode': 'Standard'
        }]
    ))

    # 13. Camera Publisher
    entities.append(Node(
        package='demo_okd_lite_camera',
        executable='okd_camera_pub',
        name='demo_camera_publisher',
        namespace=namespace,
        output='screen'
    ))

    # 14. EKF Localization Node (Fuses wheel + IMU under namespaced frames)
    entities.append(Node(
        package='robot_localization',
        executable='ekf_node',
        name='robot_pose_ekf',
        namespace=namespace,
        output='screen',
        parameters=[{
            'frequency': 30.0,
            'sensor_timeout': 1.0,
            'two_d_mode': False,
            'publish_tf': True,
            'map_frame': 'map',
            'odom_frame': f'{ns_prefix}odom',
            'base_link_frame': f'{ns_prefix}base_footprint',
            'world_frame': f'{ns_prefix}odom',
            # Inputs (relative to namespace)
            'odom0': 'wheel/odom',
            'odom0_config': [False, False, False,
                            False, False, False,
                            True,  False, False,
                            False, False, True,
                            False, False, False],
            'odom0_differential': False,
            'imu0': 'imu/data',
            'imu0_config': [False, False, False,
                          True,  True,  False,
                          False, False, False,
                          True,  True,  True,
                          False, False, False],
            'imu0_differential': False,
            'imu0_remove_gravitational_acceleration': True,
            'debug': False
        }],
        remappings=[
            ('odometry/filtered', 'robot_pose_ekf/odom_combined')
        ]
    ))

    # 15. RViz Data Publisher
    entities.append(Node(
        package='odometry',
        executable='rviz_data_pub',
        name='rviz_data_pub',
        namespace=namespace,
        output='screen'
    ))

    # 16. Optional RViz Node
    rviz_config_path = os.path.join(pkg_arjuna, 'rviz', 'arjuna.rviz')
    if gui_val.lower() == 'true' and os.path.exists(rviz_config_path):
        rviz_node = Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            namespace=namespace,
            arguments=['-d', rviz_config_path],
            output='screen'
        )
        entities.append(rviz_node)
        
        # Shutdown launch if RViz exits
        entities.append(RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=rviz_node,
                on_exit=[EmitEvent(event=Shutdown())]
            )
        ))

    return entities

def generate_launch_description():
    ws_base = '/home/hacker/arjuna2_ws'
    map_yaml_file = os.path.join(ws_base, 'src/arjuna/arjuna/maps/final_map.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('robot_namespace', default_value='robot1', description='Namespace of this robot'),
        DeclareLaunchArgument('gui', default_value='True', description='Whether to start RViz'),
        DeclareLaunchArgument('serial_port', default_value='/dev/ttyUSB1', description='LIDAR serial port'),
        DeclareLaunchArgument('publish_map_odom', default_value='True', description='Publish map->odom TF'),
        DeclareLaunchArgument('map_file', default_value=map_yaml_file, description='Path to map file'),
        DeclareLaunchArgument('mode', default_value='nav', description='nav, slam, or none'),
        DeclareLaunchArgument('map_posegraph', default_value='', description='SLAM posegraph path'),
        OpaqueFunction(function=launch_setup)
    ])
