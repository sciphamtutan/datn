import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction, RegisterEventHandler
from launch.event_handlers import OnProcessStart
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
import xacro

def generate_launch_description():
    
    pkg_path = get_package_share_directory('my_datn_pkg')
    nav2_bringup_pkg_path = get_package_share_directory('nav2_bringup')
    
    mapping_params_file = os.path.join(pkg_path, 'config', 'mapping_params.yaml')
    rviz_config_file = os.path.join(pkg_path, 'rviz', 'mapping_config.rviz')
    xacro_file = os.path.join(pkg_path, 'urdf', 'robot_static.urdf.xacro')
    robot_description = xacro.process_file(xacro_file).toxml()

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': False}],
        output='screen'
    )
    joint_state_publisher_node = Node(package='joint_state_publisher', executable='joint_state_publisher')
    micro_ros_agent_node = Node(package='micro_ros_agent', executable='micro_ros_agent', arguments=['udp4', '--port', '1605'])
  
    odom_to_tf_node = Node(
        package='my_datn_pkg',
        executable='odom_to_tf_node',
        name='odom_to_tf_node',
        output='screen'
    )
    start_slam_toolbox_node = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[mapping_params_file, {'use_sim_time': False}]
    )
    start_nav2_stack_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_pkg_path, 'launch', 'navigation_launch.py')
        ),
        launch_arguments={
            'use_sim_time': 'False',
            'params_file': mapping_params_file,
            'autostart': 'true'
        }.items()
    )
    explorer_node = Node(
        package='custom_explorer', 
        executable='explorer',
        name='explorer_node',
        output='screen',
        parameters=[mapping_params_file, {'use_sim_time': False}]
    )
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config_file],
        output='screen'
    )


    slam_event_handler = RegisterEventHandler(
        event_handler=OnProcessStart(
            target_action=odom_to_tf_node,
            on_start=[
                TimerAction(
                    period=10.0,
                    actions=[start_slam_toolbox_node]
                )
            ]
        )
    )


    nav_and_explorer_handler = RegisterEventHandler(
        event_handler=OnProcessStart(
            target_action=start_slam_toolbox_node, 
            on_start=[
                TimerAction(
                    period=10.0, 
                    actions=[
                        start_nav2_stack_node,
                        TimerAction(period=7.0, actions=[explorer_node])
                    ]
                )
            ]
        )
    )

    return LaunchDescription([
        robot_state_publisher_node,
        joint_state_publisher_node,
        micro_ros_agent_node,
        rviz_node,
        odom_to_tf_node,
        slam_event_handler,
        nav_and_explorer_handler
    ])