from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, LogInfo,Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, TextSubstitution
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.substitutions import FindPackageShare
def generate_launch_description():
    robot_name = 'robot2'

    load_state_filename_arg = DeclareLaunchArgument(
        'load_state_filename',
        default_value='/home/yahboom/yahboomcar_ws/src/yahboomcar_nav/maps/yahboom_map.pbstream'
    )

    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz',
        default_value='true',
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        on_exit=Shutdown(),
        arguments=['-d', FindPackageShare('yahboomcar_nav').find('yahboomcar_nav') + '/rviz/multi_cartonav.rviz'],
        parameters=[{'use_sim_time': False}],
        condition=IfCondition(LaunchConfiguration('use_rviz'))
    )
    base_link_to_laser_tf_node = Node(
    	package='tf2_ros',
    	executable='static_transform_publisher',
    	name='base_link_to_base_laser',
    	namespace = 'robot2',
    	arguments=['0', '0' , '0.138','0','0','0','robot2/base_link','robot2/laser_frame']
    )
    group = GroupAction([
        PushRosNamespace(namespace=robot_name),

        Node(
            package='cartographer_ros',
            executable='cartographer_node',
            parameters=[{'use_sim_time': False}],
            arguments=[
                '-configuration_directory', FindPackageShare('cartographer_ros').find('cartographer_ros') + '/configuration_files',
                '-configuration_basename', f'ros1_backpack_2d_localization_imu_odom_{robot_name}.lua',
                '-load_state_filename', LaunchConfiguration('load_state_filename')],
            remappings=[
                ('imu', 'imu/data'),
                ('scan', 'scan')],
            output='screen'
        ),

        Node(
            package='cartographer_ros',
            executable='cartographer_occupancy_grid_node',
            parameters=[
                {'use_sim_time': False},
                {'resolution': 0.05}],
            remappings=[
                ('map', 'map')]
        ),

        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_link_to_base_laser',
            arguments=['0', '0' , '0.138','0','0','0','robot2/base_link','robot2/laser_frame']
        ),

        rviz_node,

    ])

    return LaunchDescription([
        # Launch arguments
        load_state_filename_arg,
        use_rviz_arg,
        # Group for robot2
        base_link_to_laser_tf_node,
        group
    ])