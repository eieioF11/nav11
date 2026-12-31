import os
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, SetParameter
from launch_ros.descriptions import ComposableNode


def _as_bool(value: str) -> bool:
    return value.strip().lower() in ('true', '1', 'yes')


def launch_setup(context, *args, **kwargs):
    bringup_share = get_package_share_directory('nav11_bringup')
    nav_share = get_package_share_directory('mpc_navigation')

    use_sim = _as_bool(LaunchConfiguration('use_sim').perform(context))
    use_sim_time_arg = LaunchConfiguration('use_sim_time').perform(context).strip().lower()
    use_sim_time = True if use_sim else _as_bool(use_sim_time_arg)
    sim_time_str = 'true' if use_sim_time else 'false'

    sim_world = LaunchConfiguration('sim_world').perform(context).strip().lower()
    mode = LaunchConfiguration('mode').perform(context).strip().lower()
    if mode not in ('none', 'slam', 'localization'):
        raise ValueError(
            f"Invalid mode '{mode}'. Choose one of: 'none', 'slam', or 'localization' "
            "(SLAM and Localization are mutually exclusive)."
        )

    frontend = LaunchConfiguration('frontend').perform(context).strip().lower()
    if frontend not in ('lio', 'scan_matcher'):
        frontend = 'lio'

    robot_type = LaunchConfiguration('robot_type').perform(context).strip().lower()
    if not robot_type:
        robot_type = 'quadruped' if (use_sim and sim_world == 'rubicon_spot') else 'ugv'

    planner_type = LaunchConfiguration('planner_type').perform(context).strip()
    planar_mode = LaunchConfiguration('planar_mode').perform(context)
    launch_nav = _as_bool(LaunchConfiguration('launch_nav').perform(context))
    headless = LaunchConfiguration('headless').perform(context)
    use_nvidia_gpu = LaunchConfiguration('use_nvidia_gpu').perform(context)

    points_topic = LaunchConfiguration('points_topic').perform(context).strip()
    imu_topic = LaunchConfiguration('imu_topic').perform(context).strip()
    if not points_topic:
        points_topic = '/sim/lidar/points' if use_sim else '/velodyne_points'
    if not imu_topic:
        imu_topic = '/imu' if use_sim else '/witmotion/imu'

    map_path = LaunchConfiguration('map_path').perform(context).strip()
    auto_init_at_origin = LaunchConfiguration('auto_init_at_origin').perform(context).strip().lower()
    enable_explorer = LaunchConfiguration('enable_explorer').perform(context).strip().lower()
    explorer_auto_start = LaunchConfiguration('explorer_auto_start').perform(context).strip().lower()
    explorer_return_to_home = LaunchConfiguration('explorer_return_to_home').perform(context).strip().lower()
    explorer_auto_save_map = LaunchConfiguration('explorer_auto_save_map').perform(context).strip().lower()

    web_host = LaunchConfiguration('web_host').perform(context)
    slam_web_port = int(LaunchConfiguration('slam_web_port').perform(context))
    nav_web_port = LaunchConfiguration('nav_web_port').perform(context)
    loc_web_port = int(LaunchConfiguration('loc_web_port').perform(context))
    rosbag_dir = LaunchConfiguration('rosbag_dir').perform(context)
    map_dir = LaunchConfiguration('map_dir').perform(context)
    data_log_dir = LaunchConfiguration('data_log_dir').perform(context)

    launch_dir = os.path.join(bringup_share, 'launch')
    nav_cfg_dir = os.path.join(bringup_share, 'config', 'nav')
    loc_cfg_dir = os.path.join(bringup_share, 'config', 'localization')

    if use_sim:
        if sim_world == 'rubicon_spot':
            try:
                ign_share = get_package_share_directory('ign_gazebo_sim')
                slam_cfg_dir = os.path.join(ign_share, 'config', 'slam3d_rubicon')
            except PackageNotFoundError:
                slam_cfg_dir = os.path.join(bringup_share, 'config', 'slam_sim')
        else:
            slam_cfg_dir = os.path.join(bringup_share, 'config', 'slam_sim')
    else:
        slam_cfg_dir = os.path.join(bringup_share, 'config', 'slam')

    slam_launch_file = 'slam_auto_explore.launch.py' if (_as_bool(enable_explorer) and _as_bool(explorer_auto_start)) else 'slam.launch.py'
    loc_launch_file = 'localization.launch.py'

    slam_args = [
        f'use_sim_time:={sim_time_str}',
        f'frontend:={frontend}',
        f'robot_type:={robot_type}',
        f'points_topic:={points_topic}',
        f'imu_topic:={imu_topic}',
        f'config_dir:={slam_cfg_dir}',
        f'enable_explorer:={enable_explorer}',
        f'explorer_auto_start:={explorer_auto_start}',
        f'explorer_return_to_home:={explorer_return_to_home}',
        f'explorer_auto_save_map:={explorer_auto_save_map}',
    ]
    if use_sim:
        slam_args.append(f'sim_world:={sim_world}')

    loc_args = [
        f'use_sim_time:={sim_time_str}',
        f'frontend:={frontend}',
        f'robot_type:={robot_type}',
        f'points_topic:={points_topic}',
        f'imu_topic:={imu_topic}',
        f'auto_init_at_origin:={auto_init_at_origin}',
        f'slam_config_dir:={slam_cfg_dir}',
        f'loc_config_dir:={loc_cfg_dir}',
    ]
    if use_sim:
        loc_args.append(f'sim_world:={sim_world}')
    if map_path:
        loc_args.append(f'map_path:={map_path}')

    ros_distro = os.environ.get('ROS_DISTRO', '')
    events_cbg_bin = f'/opt/ros/{ros_distro}/lib/rclcpp_components/component_container_events_cbg'
    container_exec = 'component_container_events_cbg' if os.path.exists(events_cbg_bin) else 'component_container_mt'

    actions = [
        SetEnvironmentVariable('OMP_WAIT_POLICY', 'PASSIVE'),
        SetEnvironmentVariable('GOMP_SPINCOUNT', '0'),
        SetParameter(name='use_sim_time', value=use_sim_time),
    ]

    # 0. Optional Gazebo simulation
    if use_sim:
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(launch_dir, 'sim.launch.py')),
                launch_arguments={
                    'sim_world': sim_world,
                    'robot_type': robot_type,
                    'headless': headless,
                    'use_nvidia_gpu': use_nvidia_gpu,
                    'publish_gt_tf': 'false',
                    'publish_sim_map': 'false',
                    'lidar_topic': points_topic,
                    'imu_topic': imu_topic,
                }.items(),
            )
        )

    # 1. Always-on simple_slam WebViewer (:8080)
    slam_web_yaml = os.path.join(slam_cfg_dir, 'web_viewer_param.yaml')
    if not os.path.isfile(slam_web_yaml):
        slam_web_yaml = os.path.join(bringup_share, 'config', 'slam', 'web_viewer_param.yaml')

    actions.append(
        ComposableNodeContainer(
            name='simple_slam_web_viewer_container',
            namespace='',
            package='rclcpp_components',
            executable=container_exec,
            parameters=[{'use_sim_time': use_sim_time}],
            composable_node_descriptions=[
                ComposableNode(
                    package='simple_slam',
                    plugin='simple_slam::WebViewer',
                    name='simple_slam_web_viewer',
                    parameters=[
                        slam_web_yaml,
                        {
                            'use_sim_time': use_sim_time,
                            'web_viewer.host': web_host,
                            'web_viewer.port': slam_web_port,
                            'web_viewer.launch_dir': launch_dir,
                            'web_viewer.config_dir': slam_cfg_dir,
                            'web_viewer.default_rosbag_dir': rosbag_dir,
                            'web_viewer.default_map_dir': map_dir,
                            'web_viewer.default_launch_file': slam_launch_file,
                            'web_viewer.auto_start_launch': slam_launch_file if mode == 'slam' else '',
                            'web_viewer.launch_args': ' '.join(slam_args),
                        },
                    ],
                    extra_arguments=[{'use_intra_process_comms': True}],
                )
            ],
            output='screen',
        )
    )

    # 2. Always-on simple_localization WebViewer (:8082)
    actions.append(
        ComposableNodeContainer(
            name='simple_localization_web_viewer_container',
            namespace='',
            package='rclcpp_components',
            executable=container_exec,
            parameters=[{'use_sim_time': use_sim_time}],
            composable_node_descriptions=[
                ComposableNode(
                    package='simple_localization',
                    plugin='simple_localization::WebViewer',
                    name='simple_localization_web_viewer',
                    parameters=[
                        os.path.join(loc_cfg_dir, 'web_viewer_param.yaml'),
                        {
                            'use_sim_time': use_sim_time,
                            'web_viewer.host': web_host,
                            'web_viewer.port': loc_web_port,
                            'web_viewer.launch_dir': launch_dir,
                            'web_viewer.config_dir': loc_cfg_dir,
                            'web_viewer.default_rosbag_dir': rosbag_dir,
                            'web_viewer.default_map_dir': map_dir,
                            'web_viewer.default_launch_file': loc_launch_file,
                            'web_viewer.auto_start_launch': loc_launch_file if mode == 'localization' else '',
                            'web_viewer.launch_args': ' '.join(loc_args),
                        },
                    ],
                    extra_arguments=[{'use_intra_process_comms': True}],
                )
            ],
            output='screen',
        )
    )

    # 3. Always-on mpc_navigation stack + WebViewer (:8081)
    if launch_nav:
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(launch_dir, 'navigation.launch.py')),
                launch_arguments={
                    'use_sim_time': sim_time_str,
                    'robot_type': robot_type,
                    'planner_type': planner_type,
                    'planar_mode': planar_mode,
                    'pointcloud_topic': '/scan_matcher/out_points',
                    'map_pointcloud_topic': '/map_builder/global_map',
                    'global_pointcloud_topic': '/scan_matcher/out_points',
                    'config_dir': nav_cfg_dir,
                    'launch_dir': launch_dir,
                    'launch_web': 'true',
                    'web_port': nav_web_port,
                    'web_host': web_host,
                    'rosbag_dir': rosbag_dir,
                    'data_log_dir': data_log_dir,
                }.items(),
            )
        )
    else:
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(nav_share, 'launch', 'web_viewer.launch.py')),
                launch_arguments={
                    'use_sim_time': sim_time_str,
                    'robot_type': robot_type,
                    'web_port': nav_web_port,
                    'web_host': web_host,
                    'rosbag_dir': rosbag_dir,
                    'data_log_dir': data_log_dir,
                    'pointcloud_topic': '/scan_matcher/out_points',
                    'map_pointcloud_topic': '/map_builder/global_map',
                }.items(),
            )
        )

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim',
            default_value='false',
            description='Enable Gazebo simulation (true) or run for real robot (false).',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use /clock time (forced true when use_sim:=true; useful for rosbag playback when use_sim:=false).',
        ),
        DeclareLaunchArgument(
            'sim_world',
            default_value='hilly_terrain',
            description='Simulation world when use_sim:=true: hilly_terrain, forest_slam, rubicon_spot, or mpc_3d.',
        ),
        DeclareLaunchArgument(
            'mode',
            default_value='none',
            description="Initial backend mode: 'none' (start from WebViewer), 'slam', or 'localization' (mutually exclusive).",
        ),
        DeclareLaunchArgument(
            'frontend',
            default_value='lio',
            description='Odometry frontend: lio (LiDAR+IMU) or scan_matcher (LiDAR only).',
        ),
        DeclareLaunchArgument(
            'robot_type',
            default_value='',
            description='Robot preset: ugv, ackermann, quadruped, or drone (auto-selected when empty).',
        ),
        DeclareLaunchArgument(
            'planner_type',
            default_value='',
            description='MPC planner override (ilqr or mppi). Empty uses YAML setting.',
        ),
        DeclareLaunchArgument('planar_mode', default_value='false'),
        DeclareLaunchArgument('launch_nav', default_value='true'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('use_nvidia_gpu', default_value='auto'),
        DeclareLaunchArgument(
            'points_topic',
            default_value='',
            description='Raw LiDAR PointCloud2 topic (default: /velodyne_points for real, /sim/lidar/points for sim).',
        ),
        DeclareLaunchArgument(
            'imu_topic',
            default_value='',
            description='IMU topic (default: /witmotion/imu for real, /imu for sim).',
        ),
        DeclareLaunchArgument('map_path', default_value=''),
        DeclareLaunchArgument('auto_init_at_origin', default_value='false'),
        DeclareLaunchArgument(
            'enable_explorer',
            default_value='true',
            description='Enable slam_explorer autonomous mapping plugin inside simple_slam_container (starts in idle standby unless explorer_auto_start:=true).',
        ),
        DeclareLaunchArgument('explorer_auto_start', default_value='false'),
        DeclareLaunchArgument('explorer_return_to_home', default_value='true'),
        DeclareLaunchArgument('explorer_auto_save_map', default_value='false'),
        DeclareLaunchArgument('web_host', default_value='0.0.0.0'),
        DeclareLaunchArgument('slam_web_port', default_value='8080'),
        DeclareLaunchArgument('nav_web_port', default_value='8081'),
        DeclareLaunchArgument('loc_web_port', default_value='8082'),
        DeclareLaunchArgument('rosbag_dir', default_value='~/rosbag'),
        DeclareLaunchArgument('map_dir', default_value='~/map'),
        DeclareLaunchArgument('data_log_dir', default_value=''),
        OpaqueFunction(function=launch_setup),
    ])
