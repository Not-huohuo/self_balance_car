import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():

    default_map_file = os.path.join('/home/yahboom/yahboomcar_ws/src/yahboomcar_nav', 'maps', 'yahboom_map.yaml')

    map_param = DeclareLaunchArgument(
        'map',
        default_value=default_map_file,
    )

    map_file = LaunchConfiguration('map')

    map_node = Node(
        name="map_server_node",
        package='nav2_map_server',
        executable='map_server',
        parameters=[{'use_sim_time': False},
                    {'yaml_filename': map_file}],
        output="screen"
    )

    life_node = Node(
        name="map_lifecycle_manager",
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        output='screen',
        parameters=[{'use_sim_time': False},
                    {'autostart': True},
                    {'node_names': ['map_server_node']}]
    )

    return LaunchDescription([
        map_param, 
        map_node,
        life_node
    ])