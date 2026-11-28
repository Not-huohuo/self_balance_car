from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch.actions import OpaqueFunction
import os

def generate_launch_description():
    package_path = get_package_share_path('yahboomcar_nav')

    default_rviz_config_path = os.path.join(package_path, 'rviz/view.rviz')
    toolbox_rviz_config_path = os.path.join(package_path, 'rviz/slam_toolbox.rviz')

    rviz_arg = DeclareLaunchArgument(
        name='rviz',
        default_value='default',
        description='rviz:=toolbox or default'
    )

    def set_rviz_config(context):
        rviz_value = LaunchConfiguration('rviz').perform(context)
        if rviz_value == 'toolbox':
            return [Node(
                package='rviz2',
                executable='rviz2',
                name='rviz2',
                output='screen',
                arguments=[
                    '-d', 
                    toolbox_rviz_config_path,
                ]
            )]
        else:
            return [Node(
                package='rviz2',
                executable='rviz2',
                name='rviz2',
                output='screen',
                arguments=[
                    '-d', 
                    default_rviz_config_path,
                ]
            )]

    return LaunchDescription([
        rviz_arg,
        OpaqueFunction(function=set_rviz_config),
    ])