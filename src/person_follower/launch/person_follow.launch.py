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


def launch_setup(context, *args, **kwargs):
    pkg_share = get_package_share_directory('person_follower')

    use_sim_time = _as_bool(LaunchConfiguration('use_sim_time').perform(context))
    image_topic = LaunchConfiguration('image_topic').perform(context)
    camera_info_topic = LaunchConfiguration('camera_info_topic').perform(context)
    pointcloud_topic = LaunchConfiguration('pointcloud_topic').perform(context)
    odom_topic = LaunchConfiguration('odom_topic').perform(context)
    planner_type = LaunchConfiguration('planner_type').perform(context).strip()
    planar_mode = _as_bool(LaunchConfiguration('planar_mode').perform(context))
    detector_backend = LaunchConfiguration('detector_backend').perform(context).strip()
    onnx_model_path = LaunchConfiguration('onnx_model_path').perform(context).strip()
    enable_sim_color_fallback = _as_bool(LaunchConfiguration('enable_sim_color_fallback').perform(context))
    follow_distance = float(LaunchConfiguration('follow_distance').perform(context))
    auto_start = _as_bool(LaunchConfiguration('auto_start').perform(context))
    launch_mpc = _as_bool(LaunchConfiguration('launch_mpc').perform(context))
    launch_nav_web = _as_bool(LaunchConfiguration('launch_nav_web').perform(context))
    nav_web_port = LaunchConfiguration('nav_web_port').perform(context)
    web_host = LaunchConfiguration('web_host').perform(context)
    data_log_dir = LaunchConfiguration('data_log_dir').perform(context).strip() or '/tmp/person_follower_data_log'

    follower_yaml = LaunchConfiguration('follower_param_file').perform(context).strip()
    if not follower_yaml:
        follower_yaml = os.path.join(pkg_share, 'config', 'person_follower_param.yaml')

    mpc_yaml = LaunchConfiguration('mpc_param_file').perform(context).strip()
    if not mpc_yaml:
        mpc_yaml = os.path.join(pkg_share, 'config', 'local_mpc_follow_param.yaml')

    actions = [
        SetEnvironmentVariable('OMP_WAIT_POLICY', 'PASSIVE'),
        SetEnvironmentVariable('GOMP_SPINCOUNT', '0'),
        SetParameter(name='use_sim_time', value=use_sim_time),
        Node(
            package='person_follower',
            executable='person_follower_node',
            name='person_follower_node',
            output='screen',
            parameters=[
                follower_yaml,
                {
                    'use_sim_time': use_sim_time,
                    'image_topic': image_topic,
                    'camera_info_topic': camera_info_topic,
                    'auto_start': auto_start,
                    'detector.backend': detector_backend,
                    'detector.onnx_model_path': onnx_model_path,
                    'detector.enable_sim_color_fallback': enable_sim_color_fallback,
                    'estimator.follow_distance_m': follow_distance,
                },
            ],
        ),
    ]

    if launch_mpc:
        mpc_override = {
            'use_sim_time': use_sim_time,
            'mpc_path_planner.topic_name.pointcloud': pointcloud_topic,
            'mpc_path_planner.topic_name.map_pointcloud': '',
            'mpc_path_planner.topic_name.odom': odom_topic,
            'mpc_path_planner.terrain.planar_mode': planar_mode,
        }
        if planner_type:
            mpc_override['mpc_path_planner.planner_type'] = planner_type

        control_override = {
            'use_sim_time': use_sim_time,
            'control.topic_name.odom': odom_topic,
        }

        ros_distro = os.environ.get('ROS_DISTRO', '')
        events_cbg_bin = f'/opt/ros/{ros_distro}/lib/rclcpp_components/component_container_events_cbg'
        container_exec = 'component_container_events_cbg' if os.path.exists(events_cbg_bin) else 'component_container_mt'

        local_mpc_container = ComposableNodeContainer(
            name='person_follow_mpc_container',
            namespace='',
            package='rclcpp_components',
            executable=container_exec,
            parameters=[{'use_sim_time': use_sim_time}],
            composable_node_descriptions=[
                ComposableNode(
                    package='mpc_path_planner',
                    plugin='mpc_navigation::MPCPathPlanning',
                    name='mpc_path_planner_node',
                    parameters=[mpc_yaml, mpc_override],
                    extra_arguments=[{'use_intra_process_comms': True}],
                ),
                ComposableNode(
                    package='control',
                    plugin='mpc_navigation::Control',
                    name='control_node',
                    parameters=[mpc_yaml, control_override],
                    extra_arguments=[{'use_intra_process_comms': True}],
                ),
                ComposableNode(
                    package='twist_switcher',
                    plugin='TwistSwitcher',
                    name='twist_bridge_node',
                    parameters=[mpc_yaml, {'use_sim_time': use_sim_time}],
                    extra_arguments=[{'use_intra_process_comms': True}],
                ),
            ],
            output='screen',
        )

        actions.extend([
            Node(
                package='data_logger',
                executable='data_logger',
                namespace='',
                parameters=[{'log_dir': data_log_dir, 'use_sim_time': use_sim_time}],
                respawn=True,
            ),
            local_mpc_container,
        ])

    if launch_nav_web:
        try:
            nav_share = get_package_share_directory('mpc_navigation')
            plugins_cfg = ''
            try:
                bringup_share = get_package_share_directory('nav11_bringup')
                cand = os.path.join(bringup_share, 'config', 'plugins.json')
                if os.path.isfile(cand):
                    plugins_cfg = cand
            except PackageNotFoundError:
                pass
            actions.append(
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(os.path.join(nav_share, 'launch', 'web_viewer.launch.py')),
                    launch_arguments={
                        'use_sim_time': 'true' if use_sim_time else 'false',
                        'robot_type': 'ugv',
                        'web_port': nav_web_port,
                        'web_host': web_host,
                        'data_log_dir': data_log_dir,
                        'pointcloud_topic': pointcloud_topic,
                        'map_pointcloud_topic': '',
                        'map_frame_id': 'base_link',
                        'goal_topic': '/person_follower/target_pose',
                        'plugins_config': plugins_cfg,
                    }.items(),
                )
            )
        except PackageNotFoundError:
            pass

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('image_topic', default_value='/camera/image_raw'),
        DeclareLaunchArgument('camera_info_topic', default_value='/camera/camera_info'),
        DeclareLaunchArgument(
            'pointcloud_topic',
            default_value='/velodyne_points',
            description='Live 3D LiDAR PointCloud2 topic in base_link or lidar_link frame for obstacle avoidance.',
        ),
        DeclareLaunchArgument('odom_topic', default_value='/odom'),
        DeclareLaunchArgument('planner_type', default_value='ilqr', description='Local MPC planner: ilqr or mppi.'),
        DeclareLaunchArgument('planar_mode', default_value='false'),
        DeclareLaunchArgument(
            'detector_backend',
            default_value='auto',
            description='Person detector backend: auto, onnx_yolo, hog, or sim_color.',
        ),
        DeclareLaunchArgument('onnx_model_path', default_value=''),
        DeclareLaunchArgument('enable_sim_color_fallback', default_value='false'),
        DeclareLaunchArgument('follow_distance', default_value='1.7'),
        DeclareLaunchArgument('auto_start', default_value='true'),
        DeclareLaunchArgument('launch_mpc', default_value='true'),
        DeclareLaunchArgument('launch_nav_web', default_value='true', description='Launch mpc_navigation WebViewer (:8081) with Person Follower plugin UI.'),
        DeclareLaunchArgument('nav_web_port', default_value='8081'),
        DeclareLaunchArgument('web_host', default_value='0.0.0.0'),
        DeclareLaunchArgument('follower_param_file', default_value=''),
        DeclareLaunchArgument('mpc_param_file', default_value=''),
        DeclareLaunchArgument('data_log_dir', default_value=''),
        OpaqueFunction(function=launch_setup),
    ])
