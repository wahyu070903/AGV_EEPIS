import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, EqualsSubstitution

def generate_launch_description():
    # launching mode
    # nav       = navigation
    # map       = mapping from existing database
    # map-new   = mapping from zero
    # remote    = manual operation with remote (no mapping)
        
    mode = LaunchConfiguration('mode')
    model = LaunchConfiguration('model')

    mode_declare = DeclareLaunchArgument(
        name='mode',
        default_value='nav',
        description="robot running mode"
    )

    model_declare = DeclareLaunchArgument(
        name='model',
        default_value='agv',
        description='robot model ddmr/agv'
    )

    is_mapping = IfCondition(
        PythonExpression([
            "'", mode, "' in ['map', 'map-new']"
        ])
    )

    is_navigating = IfCondition(
        EqualsSubstitution(mode, 'nav')
    )

    is_manual_remote = IfCondition(
        EqualsSubstitution(mode, 'remote')
    )

    is_camera_active = IfCondition(
        PythonExpression([
            "'", mode, "' in ['map', 'map-new', 'nav']"
        ])
    )

    is_remote_active = IfCondition(
        PythonExpression([
            "'", mode, "' in ['map', 'map-new', 'remote']"
        ])
    )

    share_dir = get_package_share_directory('bringup')
    rviz_config_file = os.path.join(share_dir, 'rviz', 'robot.rviz')
    
    # NOTE: Below is always active node at any mode
    robot_description_ddmr = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare('ddmr_description'), 'launch', 'display.launch.py']
            )
        ), 
        condition = IfCondition(
            EqualsSubstitution(model, 'ddmr')
        )
    )

    robot_description_agv = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare('agv_description'), 'launch', 'display.launch.py']
            )
        ),
        condition = IfCondition(
            EqualsSubstitution(model, 'agv')
        )
    )

    canbus_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare('canbus'), 'launch','canbus.launch.py']
            )
        )
    )

    kinematics_node = Node(
        package='drive_controller',
        executable='agv_kinec_node',
        output='screen',
        parameters=[{
            'direct_control': PythonExpression([
                "'", mode, "' in ['map', 'map-new', 'remote']"
            ])
        }]
    )

    # NOTE: Mode dependent active node
    remote_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare('remote'), 'launch', 'radiomaster_ER6.launch.py']
            )
        ),
        condition=is_remote_active,
        launch_arguments={
            'sim' : 'true'
        }.items()
    )

    camera_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare('ascamera'), 'launch','hp60c.launch.py']
            )
        ),
        condition=is_camera_active
    )

    camera_tf_link = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="base_to_camera_tf",
        arguments=[
            "--x", "0.0",
            "--y", "0.0",
            "--z", "0.0",
            "--roll", "0.0",
            "--pitch", "0.0",
            "--yaw", "0.0",
            "--frame-id", 'depthcam_link',
            "--child-frame-id", 'ascamera_hp60c_camera_link_0',
        ],
        condition=is_camera_active
    )

    lidar_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare('ldlidar_ros2'),'launch','mylidar.launch.py']
            )
        ),
        condition=is_camera_active
    )

    scan_merger_node =  Node(
        package='scan_merger',
        executable='scan_merger',
        output='screen',
        condition=is_camera_active
    )

    slam_mapping_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare('slam'), 'launch', 'mapping.launch.py']
            )
        ),
        launch_arguments={
            'mode': mode,
            'database_path': '/home/orsted/AGV_EEPIS/maps/real/robot_map.db',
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
            'use_sim_time': 'false',
            'database_path': '/home/orsted/AGV_EEPIS/maps/real/robot_map.db',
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
            'use_sim_time': 'false',
            'database_path': '/home/orsted/AGV_EEPIS/maps/real/robot_map.db',
        }.items(),
        condition=is_navigating
    )

    display_node =  Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_file],
        parameters=[{'use_sim_time': False}],
        condition=is_navigating
    )

    return LaunchDescription([
        mode_declare,
        model_declare,

        robot_description_ddmr,
        robot_description_agv,
        canbus_node,
        remote_node,

        kinematics_node,
        

        camera_node,
        camera_tf_link,
        lidar_node,
        scan_merger_node,

        slam_mapping_node,
        slam_localization_node,
        slam_navigation_node,

        display_node,
    ])

