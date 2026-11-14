'''
    NOTE:   This launchfile used for my lidar configuration 
            2 lidar scan data and merge it to one topic

            launchfile code based on given example by manufacturer ld06.launch.py
'''

from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():

    right_lidar_node = Node(
        package='ldlidar_ros2',
        executable='ldlidar_ros2_node',
        name='ld06_right',
        output='screen',
        parameters=[
            {'product_name': 'LDLiDAR_LD06'},
            {'laser_scan_topic_name': 'right_scan'},
            {'point_cloud_2d_topic_name': 'right_pcloud'},
            {'frame_id': 'right_laser'},
            {'port_name': '/dev/lidar_right'},  # TODO: gimana caranya ttyUSB* nggak berubah (fix)
            {'serial_baudrate': 230400},
            {'laser_scan_dir': True},
            {'enable_angle_crop_func': True},
            {'angle_crop_min': 90.0},  # unit is degress
            {'angle_crop_max': 270.0},  # unit is degress
            {'range_min': 0.02}, # unit is meter
            {'range_max': 12.0}   # unit is meter
        ]
    )

    left_lidar_node = Node(
        package='ldlidar_ros2',
        executable='ldlidar_ros2_node',
        name='ld06_left',
        output='screen',
        parameters=[
            {'product_name': 'LDLiDAR_LD06'},
            {'laser_scan_topic_name': 'left_scan'},
            {'point_cloud_2d_topic_name': 'left_pcloud'},
            {'frame_id': 'left_laser'},
            {'port_name': '/dev/lidar_left'},
            {'serial_baudrate': 230400},
            {'laser_scan_dir': True},
            {'enable_angle_crop_func': True},
            {'angle_crop_min': 90.0},  # unit is degress
            {'angle_crop_max': 270.0},  # unit is degress
            {'range_min': 0.02}, # unit is meter
            {'range_max': 12.0}   # unit is meter
        ]
    )

    link_to_right_laser_tf_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='link_to_right_laser_tf_node',
        arguments=['0','0','0','-1.5707963268','0','0','right_lidar_link','right_laser']
    )

    link_to_left_laser_tf_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='link_to_left_laser_tf_node',
        arguments=['0','0','0','1.5707963268','0','0','left_lidar_link','left_laser']
    )

    ld = LaunchDescription()

    ld.add_action(right_lidar_node)
    ld.add_action(left_lidar_node)
    ld.add_action(link_to_right_laser_tf_node)
    ld.add_action(link_to_left_laser_tf_node)

    return ld