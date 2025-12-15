#!/usr/bin/env python3
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro

def generate_launch_description():

    pkg_path = get_package_share_directory('my_datn_pkg') 
    nav2_bringup_pkg_path = get_package_share_directory('nav2_bringup')
    params_file = os.path.join(pkg_path, 'config', 'navigation_cover_params.yaml')
    map_file_path = '/home/datn/auto_map_cleaned.yaml' 

    
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')

    xacro_file = os.path.join(pkg_path, 'urdf', 'robot_static.urdf.xacro')
    robot_description = xacro.process_file(xacro_file).toxml()

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': use_sim_time}],
        output='screen'
    )
    
    joint_state_publisher_node = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher'
    )
    
    micro_ros_agent_node = Node(
        package='micro_ros_agent',
        executable='micro_ros_agent',
        arguments=['udp4', '--port', '1605'],
        output='screen'
    )

    odom_to_tf_node = Node(
        package='my_datn_pkg', 
        executable='odom_to_tf_node',
        name='odom_to_tf_node',
        output='screen'
    )
    

    nav2_bringup_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_pkg_path, 'launch', 'bringup_launch.py')),
        launch_arguments={
            'map': map_file_path,
            'use_sim_time': use_sim_time,
            'params_file': params_file,
            'autostart': 'true' 
        }.items()
    )


    delayed_cleaning_manager_node = TimerAction(
        period=15.0,
        actions=[
            Node(
                package='my_datn_pkg', 
                executable='cleaning_manager', 
                name='cleaning_manager',
                output='screen'
            )
        ]
    )

 
    rviz_config_file = os.path.join(nav2_bringup_pkg_path, 'rviz', 'nav2_default_view.rviz')
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_file],
        output='screen'
    )


    return LaunchDescription([
 
        robot_state_publisher_node,
        joint_state_publisher_node,
        micro_ros_agent_node,
        odom_to_tf_node,
        nav2_bringup_node,
        delayed_cleaning_manager_node, 

        rviz_node
    ])