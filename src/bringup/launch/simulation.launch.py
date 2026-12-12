import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution, PythonExpression, EqualsSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.conditions import IfCondition


def generate_launch_description():
    headless_sim = LaunchConfiguration('headless')
    use_display = LaunchConfiguration('use_display')
    mode = LaunchConfiguration('mode')
    
    headless_declare = DeclareLaunchArgument(name='headless', default_value='false', description='Whether to execute gzclient')
    use_display_declare = DeclareLaunchArgument(name='use_display',default_value='false',description='Whether to execute rviz')
    mode_declare = DeclareLaunchArgument(name='mode',default_value='nav',description="robot running mode")
    
    share_dir = get_package_share_directory('bringup')
    rviz_config_file = os.path.join(share_dir, 'rviz', 'simulation.rviz')

    is_mapping = IfCondition(
        PythonExpression([
            "'", mode, "' in ['map', 'map-new']"
        ])
    )

    is_navigating = IfCondition(
        EqualsSubstitution(mode, 'nav')
    )

    is_remote_active = IfCondition(
        PythonExpression([
            "'", mode, "' in ['map', 'map-new', 'remote']"
        ])
    )

    is_slam_active = IfCondition(
        PythonExpression([
            "'", mode, "' in ['map', 'map-new', 'nav']"
        ])
    )

    robot_model = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare('agv_description'), 'launch', 'agv_world.launch.py']
            )
        ),
        launch_arguments={'headless': headless_sim}.items() 
    )
    
    # Only when using Ps4 for controller
    remote_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare('remote'), 'launch', 'ps4_remote.launch.py']
            )
        ),
        condition=is_remote_active,
    )

    kinematics_node = Node(
        package='drive_controller',
        executable='agv_kinec_node',
        output='screen',
        parameters=[
            {
                'sim': True,
                'use_sim_time': True,
                'direct_control': PythonExpression([
                    "'", mode, "' in ['map', 'map-new', 'remote']"
                ]),
                'steering_sign': -1.0
            }
        ]
    )
    
    scan_merger_node =  Node(
        package='scan_merger',
        executable='scan_merger',
        output='screen',
        condition=is_slam_active,
        parameters=[
            {
                'use_sim_time': True
            }
        ]
    )

    slam_mapping_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare('slam'), 'launch', 'mapping.launch.py']
            )
        ),
        launch_arguments={
            'mode': mode,
            'rgb_topic': '/camera/image',
            'depth_topic': '/depth_camera/image',
            'rgb_info': '/camera/camera_info',
            'use_sim_time': 'true',
            'database_path': '/home/orsted/AGV_EEPIS/maps/sim/robot_map.db',
        }.items(),
        condition=is_mapping
    )

    slam_localization_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare('slam'), 'launch', 'localization.launch.py']
            )
        ),
        launch_arguments={
            'use_sim_time': 'true',
            'rgb_topic': '/camera/image',
            'depth_topic': '/depth_camera/image',
            'rgb_info': '/camera/camera_info',
            'database_path': '/home/orsted/AGV_EEPIS/maps/sim/robot_map.db',
        }.items(),
        condition=is_navigating
    )

    slam_navigation_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare('slam'), 'launch', 'navigation.launch.py']
            )
        ),
        launch_arguments={
            'use_sim_time': 'true',
            'database_path': '/home/orsted/AGV_EEPIS/maps/sim/robot_map.db',
            'depth_topic': '/depth_camera/image',
            'rgb_info': '/camera/camera_info',
            'map2d_yaml': '/home/orsted/AGV_EEPIS/maps/sim/robot_map.yaml'
        }.items(),
        condition=is_navigating
    )

    display_node =  Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_file],
        parameters=[{'use_sim_time': True}],
        condition=is_navigating
    )

    return LaunchDescription([
        headless_declare,
        use_display_declare,
        mode_declare,
        
        robot_model,
        remote_launch,

        kinematics_node,

        scan_merger_node,

        slam_mapping_node,
        slam_localization_node,
        slam_navigation_node,

        display_node,
    ])