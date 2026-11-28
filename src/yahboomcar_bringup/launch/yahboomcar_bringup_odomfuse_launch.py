from ament_index_python.packages import get_package_share_path

from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration
import os
from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription,DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource

print("---------------------robot_type = odomfuse---------------------")

def generate_launch_description():
    ekf_params_file = LaunchConfiguration('ekf_params_file')
    ekf_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory('robot_localization'), 'launch'),
            '/ekf.launch.py']),
        launch_arguments={'ekf_params_file': ekf_params_file}.items()
    )
    #rf2o_laser_odometry 
    rf2o_laser_odometry_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory('rf2o_laser_odometry'), 'launch'),
            '/rf2o_laser_odometry.launch.py'])
    )
    return LaunchDescription([
        rf2o_laser_odometry_launch,
        DeclareLaunchArgument(
            'ekf_params_file',
            default_value=os.path.join(get_package_share_directory("robot_localization"), 'params', 'ekfrfodom2.yaml'),
            description='Path to the EKF parameters file.'
        ),
        ekf_node,
    ])