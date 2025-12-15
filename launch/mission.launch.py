from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    
    mission_manager_node = Node(
        package='my_datn_pkg',
        executable='mission_manager', 
        name='mission_manager',
        output='screen'
    )

    return LaunchDescription([
        mission_manager_node
    ])