import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, SetParameter
from launch_ros.descriptions import ComposableNode


# LiDAR -> IMU extrinsics [x, y, z, qx, qy, qz, qw] for simulation worlds
MPC3D_T_LIDAR_IMU = {
    'ugv':       [-0.08, 0.0, -0.19, 0.0, 0.0, 0.0, 1.0],
    'quadruped': [-0.06, 0.0, -0.13, 0.0, 0.0, 0.0, 1.0],
    'drone':     [0.0,   0.0, -0.075, 0.0, 0.0, 0.0, 1.0],
    'ackermann': [0.0,   0.0, -0.20, 0.0, 0.0, 0.0, 1.0],
}

IGN_WORLD_T_LIDAR_IMU = {
    'hilly_terrain': [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
    'forest_slam':   [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
    'rubicon_spot':  [0.0, 0.0, -0.06, 0.0, 0.0, 0.0, 1.0],
}


def _as_bool(value: str) -> bool:
    return value.strip().lower() in ('true', '1', 'yes')


def _resolve_sim_extrinsics(sim_world: str, robot_type: str):
    if sim_world in IGN_WORLD_T_LIDAR_IMU:
        return IGN_WORLD_T_LIDAR_IMU[sim_world]
    if sim_world == 'mpc_3d':
        return MPC3D_T_LIDAR_IMU.get(robot_type, MPC3D_T_LIDAR_IMU['ugv'])
    return None


def launch_setup(context, *args, **kwargs):
    bringup_share = get_package_share_directory('nav11_bringup')

    use_sim_time = _as_bool(LaunchConfiguration('use_sim_time').perform(context))
    frontend = LaunchConfiguration('frontend').perform(context).strip().lower()
    if frontend not in ('lio', 'scan_matcher'):
        frontend = 'lio'

    sim_world = LaunchConfiguration('sim_world').perform(context).strip().lower()
    robot_type = LaunchConfiguration('robot_type').perform(context).strip().lower() or 'ugv'
    points_topic = LaunchConfiguration('points_topic').perform(context).strip()
    imu_topic = LaunchConfiguration('imu_topic').perform(context).strip()
    config_dir = LaunchConfiguration('config_dir').perform(context).strip()

    enable_explorer = _as_bool(LaunchConfiguration('enable_explorer').perform(context))
    explorer_auto_start = _as_bool(LaunchConfiguration('explorer_auto_start').perform(context))
    explorer_return_to_home = _as_bool(LaunchConfiguration('explorer_return_to_home').perform(context))
    explorer_auto_save_map = _as_bool(LaunchConfiguration('explorer_auto_save_map').perform(context))
    explorer_param_file = LaunchConfiguration('explorer_param_file').perform(context).strip()

    if not config_dir:
        config_dir = os.path.join(bringup_share, 'config', 'slam_sim' if use_sim_time else 'slam')

    if not points_topic:
        points_topic = '/sim/lidar/points' if use_sim_time else '/velodyne_points'
    if not imu_topic:
        imu_topic = '/imu' if use_sim_time else '/witmotion/imu'

    lio_overrides = {'use_sim_time': use_sim_time}
    pgo_overrides = {'use_sim_time': use_sim_time}
    if use_sim_time:
        t_lidar_imu = _resolve_sim_extrinsics(sim_world, robot_type)
        if t_lidar_imu is not None:
            lio_overrides['lio.T_lidar_imu'] = t_lidar_imu
            pgo_overrides['pose_graph_optimizer.T_lidar_imu'] = t_lidar_imu

    nodes = []
    if frontend == 'lio':
        nodes.append(
            ComposableNode(
                package='lio_odometry',
                plugin='simple_slam::LioOdometry',
                name='lio_odometry',
                parameters=[
                    os.path.join(config_dir, 'lio_odometry_param.yaml'),
                    lio_overrides,
                ],
                remappings=[
                    ('in_points', points_topic),
                    ('imu', imu_topic),
                ],
                extra_arguments=[{'use_intra_process_comms': True}],
            )
        )
    else:
        sm_yaml = os.path.join(config_dir, 'scan_matcher_param.yaml')
        if not os.path.isfile(sm_yaml):
            sm_yaml = os.path.join(bringup_share, 'config', 'slam', 'scan_matcher_param.yaml')
        nodes.append(
            ComposableNode(
                package='scan_matcher',
                plugin='simple_slam::ScanMatcher',
                name='scan_matcher',
                parameters=[
                    sm_yaml,
                    {'use_sim_time': use_sim_time},
                ],
                remappings=[
                    ('in_points', points_topic),
                ],
                extra_arguments=[{'use_intra_process_comms': True}],
            )
        )

    nodes.extend([
        ComposableNode(
            package='pose_graph_optimizer',
            plugin='simple_slam::PoseGraphOptimizer',
            name='pose_graph_optimizer',
            parameters=[
                os.path.join(config_dir, 'pose_graph_optimizer_param.yaml'),
                pgo_overrides,
            ],
            extra_arguments=[{'use_intra_process_comms': True}],
        ),
        ComposableNode(
            package='map_builder',
            plugin='simple_slam::MapBuilder',
            name='map_builder',
            parameters=[
                os.path.join(config_dir, 'map_builder_param.yaml'),
                {'use_sim_time': use_sim_time},
            ],
            extra_arguments=[{'use_intra_process_comms': True}],
        ),
        ComposableNode(
            package='loop_closure',
            plugin='simple_slam::LoopClosure',
            name='loop_closure',
            parameters=[
                os.path.join(config_dir, 'loop_closure_param.yaml'),
                {'use_sim_time': use_sim_time},
            ],
            extra_arguments=[{'use_intra_process_comms': True}],
        ),
    ])

    if enable_explorer:
        if not explorer_param_file:
            cand = os.path.join(config_dir, 'frontier_explorer_param.yaml')
            if os.path.isfile(cand):
                explorer_param_file = cand
            else:
                explorer_param_file = os.path.join(
                    get_package_share_directory('slam_explorer'),
                    'config',
                    'frontier_explorer_param.yaml',
                )
        nodes.append(
            ComposableNode(
                package='slam_explorer',
                plugin='slam_explorer::FrontierExplorer',
                name='frontier_explorer',
                parameters=[
                    explorer_param_file,
                    {
                        'use_sim_time': use_sim_time,
                        'frontier_explorer.auto_start': explorer_auto_start,
                        'frontier_explorer.return_to_home': explorer_return_to_home,
                        'frontier_explorer.auto_save_map': explorer_auto_save_map,
                    },
                ],
                extra_arguments=[{'use_intra_process_comms': True}],
            )
        )

    ros_distro = os.environ.get('ROS_DISTRO', '')
    events_cbg_bin = f'/opt/ros/{ros_distro}/lib/rclcpp_components/component_container_events_cbg'
    container_exec = 'component_container_events_cbg' if os.path.exists(events_cbg_bin) else 'component_container_mt'

    container = ComposableNodeContainer(
        name='simple_slam_container',
        namespace='',
        package='rclcpp_components',
        executable=container_exec,
        parameters=[{'use_sim_time': use_sim_time}],
        composable_node_descriptions=nodes,
        output='screen',
    )

    return [
        SetEnvironmentVariable('OMP_WAIT_POLICY', 'PASSIVE'),
        SetEnvironmentVariable('GOMP_SPINCOUNT', '0'),
        SetParameter(name='use_sim_time', value=use_sim_time),
        container,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument(
            'frontend',
            default_value='lio',
            description='SLAM odometry frontend: lio (LiDAR+IMU) or scan_matcher (LiDAR only).',
        ),
        DeclareLaunchArgument(
            'sim_world',
            default_value='',
            description='Optional simulation world name for T_lidar_imu extrinsics (hilly_terrain, forest_slam, rubicon_spot, mpc_3d).',
        ),
        DeclareLaunchArgument('robot_type', default_value='ugv'),
        DeclareLaunchArgument('points_topic', default_value=''),
        DeclareLaunchArgument('imu_topic', default_value=''),
        DeclareLaunchArgument(
            'config_dir',
            default_value='',
            description='SLAM YAML directory (defaults to nav11_bringup/config/slam or slam_sim).',
        ),
        DeclareLaunchArgument(
            'enable_explorer',
            default_value='true',
            description='Load slam_explorer::FrontierExplorer plugin into simple_slam_container for autonomous mapping.',
        ),
        DeclareLaunchArgument('explorer_auto_start', default_value='false'),
        DeclareLaunchArgument('explorer_return_to_home', default_value='true'),
        DeclareLaunchArgument('explorer_auto_save_map', default_value='false'),
        DeclareLaunchArgument('explorer_param_file', default_value=''),
        OpaqueFunction(function=launch_setup),
    ])
