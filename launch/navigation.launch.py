import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, ExecuteProcess, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
import xacro

def generate_launch_description():
    
    pkg_path = get_package_share_directory('my_datn_pkg')
    nav2_bringup_pkg_path = get_package_share_directory('nav2_bringup')
    
    xacro_file = os.path.join(pkg_path, 'urdf', 'robot_static.urdf.xacro')
    robot_description = xacro.process_file(xacro_file).toxml()
    nav2_params_file = os.path.join(pkg_path, 'config', 'n.yaml')
    
    map_file_path = '/home/datn/my_map.yaml' 
    
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': False}],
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
        output='screen'
    )


    nav2_bringup_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_pkg_path, 'launch', 'bringup_launch.py')
        ),
        launch_arguments={
            'use_sim_time': 'False',
            'map': map_file_path,           
            'params_file': nav2_params_file,
            'autostart': 'true' 
        }.items()
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', os.path.join(nav2_bringup_pkg_path, 'rviz', 'nav2_default_view.rviz')],
        output='screen'
    )
    

    initial_pose_x = '0.060289'
    initial_pose_y = '0.191506'
    initial_pose_z = '-1.829e-06'
    initial_pose_w = '0.999999'

   
    initial_pose_cmd_str = (
        'ros2 topic pub -1 --qos-reliability reliable /initialpose '
        'geometry_msgs/PoseWithCovarianceStamped '
        '"{ '
        '\\"header\\": { \\"frame_id\\": \\"map\\" }, '
        '\\"pose\\": { \\"pose\\": { '
        '\\"position\\": { \\"x\\": ' + initial_pose_x + ', \\"y\\": ' + initial_pose_y + ', \\"z\\": 0.0 }, '
        '\\"orientation\\": { \\"x\\": 0.0, \\"y\\": 0.0, \\"z\\": ' + initial_pose_z + ', \\"w\\": ' + initial_pose_w + ' } '
        '} } }"'
    )

  
    initial_pose_cmd = ExecuteProcess(
        cmd=[initial_pose_cmd_str],
        shell=True,
        output='screen'
    )


    delayed_initial_pose_cmd = TimerAction(
        period=8.0, 
        actions=[initial_pose_cmd]
    )



    return LaunchDescription([
        robot_state_publisher_node,
        joint_state_publisher_node,
        micro_ros_agent_node,
        odom_to_tf_node,
        nav2_bringup_node,
        rviz_node,
        delayed_initial_pose_cmd
    ])
