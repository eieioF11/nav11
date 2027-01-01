import os
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode


def _as_bool(value: str) -> bool:
    return value.strip().lower() in ('true', '1', 'yes')


def launch_setup(context, *args, **kwargs):
    pkg_share = get_package_share_directory('person_follower')

    launch_slam = _as_bool(LaunchConfiguration('launch_slam').perform(context))
    launch_slam_web = _as_bool(LaunchConfiguration('launch_slam_web').perform(context))
    slam_web_port = int(LaunchConfiguration('slam_web_port').perform(context))
    web_host = LaunchConfiguration('web_host').perform(context)

    actions = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg_share, 'launch', 'sim_person_follow_world.launch.py')),
            launch_arguments={
                'headless': LaunchConfiguration('headless').perform(context),
                'use_nvidia_gpu': LaunchConfiguration('use_nvidia_gpu').perform(context),
                'person_mode': LaunchConfiguration('person_mode').perform(context),
                'walk_speed': LaunchConfiguration('walk_speed').perform(context),
                'wait_for_robot': LaunchConfiguration('wait_for_robot').perform(context),
                'lidar_topic': '/sim/lidar/points',
                'imu_topic': '/imu',
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg_share, 'launch', 'person_follow.launch.py')),
            launch_arguments={
                'use_sim_time': 'true',
                'image_topic': '/camera/image_raw',
                'camera_info_topic': '/camera/camera_info',
                'pointcloud_topic': '/sim/lidar/points',
                'odom_topic': '/odom',
                'planner_type': LaunchConfiguration('planner_type').perform(context),
                'detector_backend': LaunchConfiguration('detector_backend').perform(context),
                'onnx_model_path': LaunchConfiguration('onnx_model_path').perform(context),
                'enable_sim_color_fallback': 'true',
                'follow_distance': LaunchConfiguration('follow_distance').perform(context),
                'auto_start': LaunchConfiguration('auto_start').perform(context),
                'launch_nav_web': LaunchConfiguration('launch_nav_web').perform(context),
                'nav_web_port': LaunchConfiguration('nav_web_port').perform(context),
                'web_host': web_host,
            }.items(),
        ),
    ]

    if launch_slam:
        try:
            bringup_share = get_package_share_directory('nav11_bringup')
            slam_cfg_dir = os.path.join(bringup_share, 'config', 'slam_sim')
            slam_launch = os.path.join(bringup_share, 'launch', 'slam.launch.py')
            plugins_cfg = os.path.join(bringup_share, 'config', 'plugins.json')
            actions.append(
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(slam_launch),
                    launch_arguments={
                        'use_sim_time': 'true',
                        'sim_world': 'mpc_3d',
                        'robot_type': 'ugv',
                        'points_topic': '/sim/lidar/points',
                        'imu_topic': '/imu',
                        'config_dir': slam_cfg_dir,
                        'enable_explorer': 'false',
                    }.items(),
                )
            )
            if launch_slam_web:
                ros_distro = os.environ.get('ROS_DISTRO', '')
                events_cbg_bin = f'/opt/ros/{ros_distro}/lib/rclcpp_components/component_container_events_cbg'
                container_exec = 'component_container_events_cbg' if os.path.exists(events_cbg_bin) else 'component_container_mt'
                actions.append(
                    ComposableNodeContainer(
                        name='simple_slam_web_viewer_container',
                        namespace='',
                        package='rclcpp_components',
                        executable=container_exec,
                        parameters=[{'use_sim_time': True}],
                        composable_node_descriptions=[
                            ComposableNode(
                                package='simple_slam',
                                plugin='simple_slam::WebViewer',
                                name='simple_slam_web_viewer',
                                parameters=[
                                    os.path.join(slam_cfg_dir, 'web_viewer_param.yaml'),
                                    {
                                        'use_sim_time': True,
                                        'web_viewer.host': web_host,
                                        'web_viewer.port': slam_web_port,
                                        'web_viewer.config_dir': slam_cfg_dir,
                                        'web_viewer.launch_dir': os.path.join(bringup_share, 'launch'),
                                        'web_viewer.plugins_config': plugins_cfg,
                                    },
                                ],
                                extra_arguments=[{'use_intra_process_comms': True}],
                            )
                        ],
                        output='screen',
                    )
                )
        except PackageNotFoundError:
            pass

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false', description='Run Gazebo headless (-s --headless-rendering).'),
        DeclareLaunchArgument('use_nvidia_gpu', default_value='auto'),
        DeclareLaunchArgument(
            'person_mode',
            default_value='patrol',
            description='Simulated person behavior: patrol (auto loop), stationary, or manual (drive via /target_person/cmd_vel).',
        ),
        DeclareLaunchArgument('walk_speed', default_value='0.36'),
        DeclareLaunchArgument('wait_for_robot', default_value='true'),
        DeclareLaunchArgument('planner_type', default_value='ilqr'),
        DeclareLaunchArgument('detector_backend', default_value='auto'),
        DeclareLaunchArgument('onnx_model_path', default_value=''),
        DeclareLaunchArgument('follow_distance', default_value='1.7'),
        DeclareLaunchArgument('auto_start', default_value='true'),
        DeclareLaunchArgument(
            'launch_slam',
            default_value='false',
            description='Also launch simple_slam concurrently so you can build a map while following the person.',
        ),
        DeclareLaunchArgument('launch_slam_web', default_value='true'),
        DeclareLaunchArgument('launch_nav_web', default_value='true'),
        DeclareLaunchArgument('slam_web_port', default_value='8080'),
        DeclareLaunchArgument('nav_web_port', default_value='8081'),
        DeclareLaunchArgument('web_host', default_value='0.0.0.0'),
        OpaqueFunction(function=launch_setup),
    ])
