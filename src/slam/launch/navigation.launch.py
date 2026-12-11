from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from ament_index_python.packages import get_package_share_directory

import os


def generate_launch_description():

    use_sim_time = LaunchConfiguration('use_sim_time')
    rgb_info = LaunchConfiguration('rgb_info')
    depth_topic = LaunchConfiguration('depth_topic')
    map2d_yaml = LaunchConfiguration('map2d_yaml')

    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation time'
    )

    declare_rgb_info = DeclareLaunchArgument(
        'rgb_info',
        default_value='/ascamera_hp60c/camera_publisher/depth0/camera_info',
    )

    declare_depth_topic = DeclareLaunchArgument(
        'depth_topic',
        default_value='/ascamera_hp60c/camera_publisher/depth0/image_raw',
    )

    declare_map2d_yaml = DeclareLaunchArgument(
        'map2d_yaml',
        default_value='/home/orsted/AGV_EEPIS/maps/real/robot_map.yaml',
        description='Static map YAML for Nav2'
    )

    nav2_params = os.path.join(
        get_package_share_directory('slam'),
        'config',
        'nav_params.yaml'
    )

    depth_remappings = [
        (
            'camera_info',
            rgb_info
        ),
        (
            'image_rect',
            depth_topic
        )
    ]

    rgbd_to_pointcloud2 = Node(
        package="depth_image_proc",
        executable="point_cloud_xyz_node",
        name="rgbd_to_pointcloud2",
        output="screen",
        remappings = depth_remappings,
        parameters=[
            {
                'queue_size': 5,
            }
        ]
    )

    controller_server = Node(
        package='nav2_controller',
        executable='controller_server',
        name='controller_server',
        output='screen',

        parameters=[
            nav2_params,
            {
                'use_sim_time': use_sim_time
            }
        ],

        remappings=[
            ('cmd_vel', '/cmd_vel')
        ]
    )

    planner_server = Node(
        package='nav2_planner',
        executable='planner_server',
        name='planner_server',
        output='screen',

        parameters=[
            nav2_params,
            {
                'use_sim_time': use_sim_time
            }
        ]
    )

    behavior_server = Node(
        package='nav2_behaviors',
        executable='behavior_server',
        name='behavior_server',
        output='screen',

        parameters=[
            nav2_params,
            {
                'use_sim_time': use_sim_time
            }
        ]
    )

    bt_navigator = Node(
        package='nav2_bt_navigator',
        executable='bt_navigator',
        name='bt_navigator',
        output='screen',

        parameters=[
            nav2_params,
            {
                'use_sim_time': use_sim_time
            }
        ]
    )

    waypoint_follower = Node(
        package='nav2_waypoint_follower',
        executable='waypoint_follower',
        name='waypoint_follower',
        output='screen',

        parameters=[
            nav2_params,
            {
                'use_sim_time': use_sim_time
            }
        ]
    )

    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',

        parameters=[
            nav2_params,
            {
                'use_sim_time': use_sim_time,
                'yaml_filename': map2d_yaml,
            }
        ]
    )

    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',

        parameters=[
            nav2_params,
            {
                'use_sim_time': use_sim_time,

                'autostart': True,

                'node_names': [
                    'map_server',
                    'controller_server',
                    'planner_server',
                    'behavior_server',
                    'bt_navigator',
                    'waypoint_follower',
                ]
            }
        ]
    )

    return LaunchDescription([
        declare_use_sim_time,
        declare_rgb_info,
        declare_depth_topic,
        declare_map2d_yaml,
        
        rgbd_to_pointcloud2,

        map_server,
        controller_server,
        planner_server,
        behavior_server,
        bt_navigator,
        waypoint_follower,

        lifecycle_manager,
    ])