import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    bringup_share = get_package_share_directory('nav11_bringup')
    slam_launch = os.path.join(bringup_share, 'launch', 'slam.launch.py')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('frontend', default_value='lio'),
        DeclareLaunchArgument('sim_world', default_value=''),
        DeclareLaunchArgument('robot_type', default_value='ugv'),
        DeclareLaunchArgument('points_topic', default_value=''),
        DeclareLaunchArgument('imu_topic', default_value=''),
        DeclareLaunchArgument('config_dir', default_value=''),
        # Declared for compatibility with web_viewer.launch_args, but always forced true below
        DeclareLaunchArgument('enable_explorer', default_value='true'),
        DeclareLaunchArgument('explorer_auto_start', default_value='true'),
        DeclareLaunchArgument('explorer_return_to_home', default_value='true'),
        DeclareLaunchArgument('explorer_auto_save_map', default_value='false'),
        DeclareLaunchArgument('explorer_param_file', default_value=''),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(slam_launch),
            launch_arguments={
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'frontend': LaunchConfiguration('frontend'),
                'sim_world': LaunchConfiguration('sim_world'),
                'robot_type': LaunchConfiguration('robot_type'),
                'points_topic': LaunchConfiguration('points_topic'),
                'imu_topic': LaunchConfiguration('imu_topic'),
                'config_dir': LaunchConfiguration('config_dir'),
                'enable_explorer': 'true',
                'explorer_auto_start': 'true',
                'explorer_return_to_home': LaunchConfiguration('explorer_return_to_home'),
                'explorer_auto_save_map': LaunchConfiguration('explorer_auto_save_map'),
                'explorer_param_file': LaunchConfiguration('explorer_param_file'),
            }.items(),
        ),
    ])
