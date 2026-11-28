from launch import LaunchDescription
from launch_ros.actions import Node

import os
def generate_launch_description():
    node1 = Node(
        package='joy',
        executable='joy_node',
    )
    joy_node = Node(
        package='yahboomcar_multi',
        executable='multi_joy_ctrl',
    )
    launch_description = LaunchDescription([node1,joy_node])
    return launch_description
