import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    package_share = get_package_share_directory('parking_competition')
    nav2_share = get_package_share_directory('nav2_bringup')
    default_map = os.path.join(package_share, 'maps', 'parking_map.yaml')
    default_nav2_params = os.path.join(package_share, 'config', 'nav2_params.yaml')
    default_competition = os.path.join(package_share, 'config', 'competition.yaml')
    default_hardware = os.path.join(package_share, 'config', 'xycar_hardware.yaml')
    default_rviz = os.path.join(nav2_share, 'rviz', 'nav2_default_view.rviz')

    map_file = LaunchConfiguration('map')
    nav2_params = LaunchConfiguration('nav2_params_file')
    competition_params = LaunchConfiguration('competition_params_file')
    hardware_params = LaunchConfiguration('xycar_hardware_params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('nav2_autostart')
    mission_auto_start = LaunchConfiguration('mission_auto_start')
    use_rviz = LaunchConfiguration('use_rviz')
    use_xycar_drivers = LaunchConfiguration('use_xycar_drivers')
    use_ultrasonic = LaunchConfiguration('use_ultrasonic')
    use_motor_bridge = LaunchConfiguration('use_xycar_motor_bridge')
    use_odometry = LaunchConfiguration('use_xycar_odometry')
    publish_sensor_tf = LaunchConfiguration('publish_sensor_static_tf')
    lidar_x = LaunchConfiguration('lidar_x')
    lidar_y = LaunchConfiguration('lidar_y')
    lidar_z = LaunchConfiguration('lidar_z')
    lidar_yaw = LaunchConfiguration('lidar_yaw')
    imu_x = LaunchConfiguration('imu_x')
    imu_y = LaunchConfiguration('imu_y')
    imu_z = LaunchConfiguration('imu_z')
    imu_yaw = LaunchConfiguration('imu_yaw')
    use_sim_time_value = ParameterValue(use_sim_time, value_type=bool)
    autostart_value = ParameterValue(autostart, value_type=bool)
    mission_auto_start_value = ParameterValue(
        mission_auto_start,
        value_type=bool,
    )
    use_ultrasonic_value = ParameterValue(use_ultrasonic, value_type=bool)

    common_nav_parameters = [nav2_params, {'use_sim_time': use_sim_time_value}]
    nav_cmd_remap = [('cmd_vel', '/cmd_vel_nav')]

    declarations = [
        DeclareLaunchArgument('map', default_value=default_map),
        DeclareLaunchArgument('nav2_params_file', default_value=default_nav2_params),
        DeclareLaunchArgument(
            'competition_params_file',
            default_value=default_competition,
        ),
        DeclareLaunchArgument(
            'xycar_hardware_params_file',
            default_value=default_hardware,
        ),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('nav2_autostart', default_value='true'),
        DeclareLaunchArgument('mission_auto_start', default_value='false'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('use_xycar_drivers', default_value='true'),
        DeclareLaunchArgument('use_ultrasonic', default_value='true'),
        DeclareLaunchArgument('use_xycar_motor_bridge', default_value='true'),
        DeclareLaunchArgument('use_xycar_odometry', default_value='true'),
        DeclareLaunchArgument('publish_sensor_static_tf', default_value='true'),
        DeclareLaunchArgument('lidar_x', default_value='0.0'),
        DeclareLaunchArgument('lidar_y', default_value='0.0'),
        DeclareLaunchArgument('lidar_z', default_value='0.0'),
        DeclareLaunchArgument('lidar_yaw', default_value='0.0'),
        DeclareLaunchArgument('imu_x', default_value='0.0'),
        DeclareLaunchArgument('imu_y', default_value='0.0'),
        DeclareLaunchArgument('imu_z', default_value='0.0'),
        DeclareLaunchArgument('imu_yaw', default_value='0.0'),
    ]

    hardware_nodes = [
        LifecycleNode(
            package='xycar_lidar',
            executable='xycar_lidar_node',
            name='xycar_lidar_node',
            output='screen',
            parameters=[hardware_params],
            condition=IfCondition(use_xycar_drivers),
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_xycar_lidar',
            output='screen',
            parameters=[
                {'autostart': True},
                {'node_names': ['xycar_lidar_node']},
            ],
            condition=IfCondition(use_xycar_drivers),
        ),
        Node(
            package='xycar_imu',
            executable='imu_node',
            name='imu_node',
            output='screen',
            parameters=[hardware_params],
            condition=IfCondition(use_xycar_drivers),
        ),
        Node(
            package='xycar_ultrasonic',
            executable='xycar_ultrasonic',
            name='xycar_ultrasonic',
            output='screen',
            condition=IfCondition(use_ultrasonic),
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_to_laser_tf',
            arguments=[
                lidar_x,
                lidar_y,
                lidar_z,
                lidar_yaw,
                '0',
                '0',
                'base_link',
                'laser_frame',
            ],
            condition=IfCondition(publish_sensor_tf),
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_to_imu_tf',
            arguments=[
                imu_x,
                imu_y,
                imu_z,
                imu_yaw,
                '0',
                '0',
                'base_link',
                'base_imu_link',
            ],
            condition=IfCondition(publish_sensor_tf),
        ),
        Node(
            package='parking_competition',
            executable='xycar_motor_bridge',
            name='xycar_motor_bridge',
            output='screen',
            parameters=[hardware_params],
            condition=IfCondition(use_motor_bridge),
        ),
        Node(
            package='parking_competition',
            executable='xycar_odometry',
            name='xycar_odometry',
            output='screen',
            parameters=[hardware_params],
            condition=IfCondition(use_odometry),
        ),
    ]

    localization_nodes = [
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            output='screen',
            parameters=[
                nav2_params,
                {'yaml_filename': map_file, 'use_sim_time': use_sim_time_value},
            ],
        ),
        Node(
            package='nav2_amcl',
            executable='amcl',
            name='amcl',
            output='screen',
            parameters=common_nav_parameters,
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_localization',
            output='screen',
            parameters=[
                {'use_sim_time': use_sim_time_value},
                {'autostart': autostart_value},
                {'node_names': ['map_server', 'amcl']},
            ],
        ),
    ]

    navigation_nodes = [
        Node(
            package='nav2_controller',
            executable='controller_server',
            name='controller_server',
            output='screen',
            parameters=common_nav_parameters,
            remappings=nav_cmd_remap,
        ),
        Node(
            package='nav2_smoother',
            executable='smoother_server',
            name='smoother_server',
            output='screen',
            parameters=common_nav_parameters,
        ),
        Node(
            package='nav2_planner',
            executable='planner_server',
            name='planner_server',
            output='screen',
            parameters=common_nav_parameters,
        ),
        Node(
            package='nav2_behaviors',
            executable='behavior_server',
            name='behavior_server',
            output='screen',
            parameters=common_nav_parameters,
            remappings=nav_cmd_remap,
        ),
        Node(
            package='nav2_bt_navigator',
            executable='bt_navigator',
            name='bt_navigator',
            output='screen',
            parameters=common_nav_parameters,
        ),
        Node(
            package='nav2_waypoint_follower',
            executable='waypoint_follower',
            name='waypoint_follower',
            output='screen',
            parameters=common_nav_parameters,
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_navigation',
            output='screen',
            parameters=[
                {'use_sim_time': use_sim_time_value},
                {'autostart': autostart_value},
                {
                    'node_names': [
                        'controller_server',
                        'smoother_server',
                        'planner_server',
                        'behavior_server',
                        'bt_navigator',
                        'waypoint_follower',
                    ]
                },
            ],
        ),
    ]

    parking_nodes = [
        Node(
            package='parking_competition',
            executable='path_controller',
            name='parking_path_controller',
            output='screen',
            parameters=[competition_params, {'use_sim_time': use_sim_time_value}],
        ),
        Node(
            package='parking_competition',
            executable='command_mux',
            name='parking_command_mux',
            output='screen',
            parameters=[competition_params, {'use_sim_time': use_sim_time_value}],
        ),
        Node(
            package='parking_competition',
            executable='safety',
            name='parking_safety',
            output='screen',
            parameters=[
                competition_params,
                {
                    'use_sim_time': use_sim_time_value,
                    'use_ultrasonic': use_ultrasonic_value,
                },
            ],
        ),
        Node(
            package='parking_competition',
            executable='mission',
            name='parking_mission',
            output='screen',
            parameters=[
                competition_params,
                {
                    'use_sim_time': use_sim_time_value,
                    'auto_start': mission_auto_start_value,
                },
            ],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', default_rviz],
            parameters=[{'use_sim_time': use_sim_time_value}],
            condition=IfCondition(use_rviz),
        ),
    ]

    return LaunchDescription(
        declarations
        + hardware_nodes
        + localization_nodes
        + navigation_nodes
        + parking_nodes
    )
