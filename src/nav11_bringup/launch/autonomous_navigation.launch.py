import json
import os
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node, SetParameter
from launch_ros.descriptions import ComposableNode


def _as_bool(value: str) -> bool:
    return value.strip().lower() in ('true', '1', 'yes')


def _resolve_tri_bool(cli_val: str, default_bool: bool) -> bool:
    v = cli_val.strip().lower()
    if v in ('', 'auto'):
        return bool(default_bool)
    return v in ('true', '1', 'yes')


def _load_plugins_manifest(path: str):
    if not path or not os.path.isfile(path):
        return []
    try:
        with open(path, 'r', encoding='utf-8') as f:
            data = json.load(f)
        plugins = data.get('plugins', [])
        return plugins if isinstance(plugins, list) else []
    except Exception:
        return []


def launch_setup(context, *args, **kwargs):
    bringup_share = get_package_share_directory('nav11_bringup')
    nav_share = get_package_share_directory('mpc_navigation')

    use_sim = _as_bool(LaunchConfiguration('use_sim').perform(context))
    use_sim_time_arg = LaunchConfiguration('use_sim_time').perform(context).strip().lower()
    use_sim_time = True if use_sim else _as_bool(use_sim_time_arg)
    sim_time_str = 'true' if use_sim_time else 'false'

    plugins_config = LaunchConfiguration('plugins_config').perform(context).strip()
    if not plugins_config:
        plugins_config = os.path.join(bringup_share, 'config', 'plugins.json')
    plugins_list = _load_plugins_manifest(plugins_config)
    plugins_by_id = {
        str(p.get('id', '')).strip(): p
        for p in plugins_list
        if isinstance(p, dict) and str(p.get('id', '')).strip()
    }

    # Resolve plugin enablement from plugins.json with CLI override (auto/true/false)
    exp_cfg = plugins_by_id.get('slam_explorer', {})
    exp_launch_cfg = exp_cfg.get('launch', {}) if isinstance(exp_cfg.get('launch'), dict) else {}
    enable_explorer_bool = _resolve_tri_bool(
        LaunchConfiguration('enable_explorer').perform(context),
        bool(exp_cfg.get('enabled', True)),
    )
    explorer_auto_start_bool = _resolve_tri_bool(
        LaunchConfiguration('explorer_auto_start').perform(context),
        bool(exp_launch_cfg.get('auto_start', False)),
    )
    explorer_return_to_home_bool = _resolve_tri_bool(
        LaunchConfiguration('explorer_return_to_home').perform(context),
        bool(exp_launch_cfg.get('return_to_home', True)),
    )
    explorer_auto_save_map_bool = _resolve_tri_bool(
        LaunchConfiguration('explorer_auto_save_map').perform(context),
        bool(exp_launch_cfg.get('auto_save_map', False)),
    )

    pf_cfg = plugins_by_id.get('person_follower', {})
    pf_launch_cfg = pf_cfg.get('launch', {}) if isinstance(pf_cfg.get('launch'), dict) else {}
    pf_launch_args_cfg = pf_launch_cfg.get('arguments', {}) if isinstance(pf_launch_cfg.get('arguments'), dict) else {}
    enable_person_follower_bool = _resolve_tri_bool(
        LaunchConfiguration('enable_person_follower').perform(context),
        bool(pf_cfg.get('enabled', False)),
    )
    pf_auto_start_bool = _resolve_tri_bool(
        LaunchConfiguration('person_follower_auto_start').perform(context),
        _as_bool(str(pf_launch_args_cfg.get('auto_start', 'false'))),
    )

    sim_world = LaunchConfiguration('sim_world').perform(context).strip().lower()
    if not sim_world:
        sim_world = 'person_follow' if enable_person_follower_bool else 'hilly_terrain'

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
    image_topic = LaunchConfiguration('image_topic').perform(context).strip() or '/camera/image_raw'
    camera_info_topic = LaunchConfiguration('camera_info_topic').perform(context).strip() or '/camera/camera_info'
    odom_topic = LaunchConfiguration('odom_topic').perform(context).strip() or '/odom'
    if not points_topic:
        points_topic = '/sim/lidar/points' if use_sim else '/velodyne_points'
    if not imu_topic:
        imu_topic = '/imu' if use_sim else '/witmotion/imu'

    map_path = LaunchConfiguration('map_path').perform(context).strip()
    auto_init_at_origin = LaunchConfiguration('auto_init_at_origin').perform(context).strip().lower()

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

    enable_explorer_str = 'true' if enable_explorer_bool else 'false'
    explorer_auto_start_str = 'true' if explorer_auto_start_bool else 'false'
    explorer_return_to_home_str = 'true' if explorer_return_to_home_bool else 'false'
    explorer_auto_save_map_str = 'true' if explorer_auto_save_map_bool else 'false'

    slam_launch_file = 'slam_auto_explore.launch.py' if (enable_explorer_bool and explorer_auto_start_bool) else 'slam.launch.py'
    loc_launch_file = 'localization.launch.py'

    slam_args = [
        f'use_sim_time:={sim_time_str}',
        f'frontend:={frontend}',
        f'robot_type:={robot_type}',
        f'points_topic:={points_topic}',
        f'imu_topic:={imu_topic}',
        f'config_dir:={slam_cfg_dir}',
        f'enable_explorer:={enable_explorer_str}',
        f'explorer_auto_start:={explorer_auto_start_str}',
        f'explorer_return_to_home:={explorer_return_to_home_str}',
        f'explorer_auto_save_map:={explorer_auto_save_map_str}',
    ]
    if use_sim:
        slam_sim_world = 'mpc_3d' if sim_world == 'person_follow' else sim_world
        slam_args.append(f'sim_world:={slam_sim_world}')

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
        loc_sim_world = 'mpc_3d' if sim_world == 'person_follow' else sim_world
        loc_args.append(f'sim_world:={loc_sim_world}')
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
                    'person_mode': LaunchConfiguration('person_mode').perform(context),
                    'walk_speed': LaunchConfiguration('walk_speed').perform(context),
                    'wait_for_robot': LaunchConfiguration('wait_for_robot').perform(context),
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
                            'web_viewer.plugins_config': plugins_config,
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
    # When person_follower is enabled, feed raw live LiDAR so local base_link obstacle avoidance works
    # without SLAM/Localization, while still keeping /map_builder/global_map and /mpc_nav/sub_goal active
    # so switching to SLAM Auto-Explorer or Set Goal works seamlessly in the same session.
    nav_cloud_topic = points_topic if enable_person_follower_bool else '/scan_matcher/out_points'
    nav_map_topic = '/map_builder/global_map'

    if launch_nav:
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(launch_dir, 'navigation.launch.py')),
                launch_arguments={
                    'use_sim_time': sim_time_str,
                    'robot_type': robot_type,
                    'planner_type': planner_type,
                    'planar_mode': planar_mode,
                    'pointcloud_topic': nav_cloud_topic,
                    'map_pointcloud_topic': nav_map_topic,
                    'global_pointcloud_topic': nav_cloud_topic,
                    'config_dir': nav_cfg_dir,
                    'launch_dir': launch_dir,
                    'launch_web': 'true',
                    'web_port': nav_web_port,
                    'web_host': web_host,
                    'rosbag_dir': rosbag_dir,
                    'data_log_dir': data_log_dir,
                    'plugins_config': plugins_config,
                    'local_follow_mode': 'true' if enable_person_follower_bool else 'false',
                    'odom_topic': odom_topic,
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
                    'pointcloud_topic': nav_cloud_topic,
                    'map_pointcloud_topic': nav_map_topic,
                    'map_frame_id': 'base_link' if enable_person_follower_bool else 'map',
                    'goal_topic': '/person_follower/target_pose' if enable_person_follower_bool else '/goal_pose',
                    'plugins_config': plugins_config,
                }.items(),
            )
        )

    # 4. Person Follower plugin (when enabled via plugins.json or enable_person_follower:=true)
    if enable_person_follower_bool:
        try:
            pf_share = get_package_share_directory('person_follower')
            pf_args = {
                'use_sim_time': sim_time_str,
                'image_topic': image_topic,
                'camera_info_topic': camera_info_topic,
                'pointcloud_topic': points_topic,
                'odom_topic': odom_topic,
                'launch_mpc': 'false',
                'launch_nav_web': 'false',
                'enable_sim_color_fallback': 'true' if use_sim else 'false',
                'auto_start': 'true' if pf_auto_start_bool else 'false',
                'follow_distance': str(pf_launch_args_cfg.get('follow_distance', '1.7')),
                'detector_backend': LaunchConfiguration('detector_backend').perform(context).strip()
                or str(pf_launch_args_cfg.get('detector_backend', 'auto')),
                'onnx_model_path': LaunchConfiguration('onnx_model_path').perform(context).strip()
                or str(pf_launch_args_cfg.get('onnx_model_path', '')),
            }
            actions.append(
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(os.path.join(pf_share, 'launch', 'person_follow.launch.py')),
                    launch_arguments=pf_args.items(),
                )
            )
        except PackageNotFoundError:
            pass

    # 5. Any additional custom plugins enabled in plugins.json (generic include / node launcher)
    for p in plugins_list:
        if not isinstance(p, dict):
            continue
        pid = str(p.get('id', '')).strip()
        if not pid or pid in ('slam_explorer', 'person_follower') or not bool(p.get('enabled', False)):
            continue
        lcfg = p.get('launch')
        if not isinstance(lcfg, dict):
            continue
        kind = str(lcfg.get('kind', '')).strip().lower()
        pkg = str(lcfg.get('package', '')).strip()
        if not pkg:
            continue
        if kind == 'include':
            lf = str(lcfg.get('launch_file', '')).strip()
            if not lf:
                continue
            try:
                pkg_dir = get_package_share_directory(pkg)
                lf_path = lf if os.path.isabs(lf) else os.path.join(pkg_dir, lf)
                if os.path.isfile(lf_path):
                    raw_args = lcfg.get('arguments', {})
                    inc_args = {'use_sim_time': sim_time_str}
                    if isinstance(raw_args, dict):
                        for k, v in raw_args.items():
                            inc_args[str(k)] = str(v)
                    actions.append(
                        IncludeLaunchDescription(
                            PythonLaunchDescriptionSource(lf_path),
                            launch_arguments=inc_args.items(),
                        )
                    )
            except PackageNotFoundError:
                pass
        elif kind == 'node':
            exe = str(lcfg.get('executable', '')).strip()
            if not exe:
                continue
            node_name = str(lcfg.get('name', pid)).strip() or pid
            raw_params = lcfg.get('parameters', {})
            params = {'use_sim_time': use_sim_time}
            if isinstance(raw_params, dict):
                params.update(raw_params)
            actions.append(
                Node(
                    package=pkg,
                    executable=exe,
                    name=node_name,
                    parameters=[params],
                    output='screen',
                )
            )

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'plugins_config',
            default_value='',
            description='Path to plugins.json manifest (default: nav11_bringup/config/plugins.json).',
        ),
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
            default_value='',
            description='Simulation world when use_sim:=true: hilly_terrain, forest_slam, rubicon_spot, mpc_3d, or person_follow (auto-selects person_follow when enable_person_follower:=true).',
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
        DeclareLaunchArgument('image_topic', default_value='/camera/image_raw'),
        DeclareLaunchArgument('camera_info_topic', default_value='/camera/camera_info'),
        DeclareLaunchArgument('odom_topic', default_value='/odom'),
        DeclareLaunchArgument('map_path', default_value=''),
        DeclareLaunchArgument('auto_init_at_origin', default_value='false'),
        DeclareLaunchArgument(
            'enable_explorer',
            default_value='auto',
            description='Enable slam_explorer plugin (auto=from plugins.json, true, or false).',
        ),
        DeclareLaunchArgument('explorer_auto_start', default_value='auto'),
        DeclareLaunchArgument('explorer_return_to_home', default_value='auto'),
        DeclareLaunchArgument('explorer_auto_save_map', default_value='auto'),
        DeclareLaunchArgument(
            'enable_person_follower',
            default_value='auto',
            description='Enable person_follower plugin (auto=from plugins.json, true, or false).',
        ),
        DeclareLaunchArgument('person_follower_auto_start', default_value='auto'),
        DeclareLaunchArgument('detector_backend', default_value=''),
        DeclareLaunchArgument('onnx_model_path', default_value=''),
        DeclareLaunchArgument('person_mode', default_value='patrol'),
        DeclareLaunchArgument('walk_speed', default_value='0.36'),
        DeclareLaunchArgument('wait_for_robot', default_value='true'),
        DeclareLaunchArgument('web_host', default_value='0.0.0.0'),
        DeclareLaunchArgument('slam_web_port', default_value='8080'),
        DeclareLaunchArgument('nav_web_port', default_value='8081'),
        DeclareLaunchArgument('loc_web_port', default_value='8082'),
        DeclareLaunchArgument('rosbag_dir', default_value='~/rosbag'),
        DeclareLaunchArgument('map_dir', default_value='~/map'),
        DeclareLaunchArgument('data_log_dir', default_value=''),
        OpaqueFunction(function=launch_setup),
    ])
