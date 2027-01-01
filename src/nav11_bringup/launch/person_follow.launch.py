import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode


def _as_bool(value: str) -> bool:
    return value.strip().lower() in ('true', '1', 'yes')


def launch_setup(context, *args, **kwargs):
    pf_share = get_package_share_directory('person_follower')
    bringup_share = get_package_share_directory('nav11_bringup')

    use_sim = _as_bool(LaunchConfiguration('use_sim').perform(context))
    launch_slam = _as_bool(LaunchConfiguration('launch_slam').perform(context))
    launch_slam_web = _as_bool(LaunchConfiguration('launch_slam_web').perform(context))

    if use_sim:
        return [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(pf_share, 'launch', 'sim_person_follow.launch.py')),
                launch_arguments={
                    'headless': LaunchConfiguration('headless').perform(context),
                    'use_nvidia_gpu': LaunchConfiguration('use_nvidia_gpu').perform(context),
                    'person_mode': LaunchConfiguration('person_mode').perform(context),
                    'walk_speed': LaunchConfiguration('walk_speed').perform(context),
                    'wait_for_robot': LaunchConfiguration('wait_for_robot').perform(context),
                    'planner_type': LaunchConfiguration('planner_type').perform(context),
                    'detector_backend': LaunchConfiguration('detector_backend').perform(context),
                    'onnx_model_path': LaunchConfiguration('onnx_model_path').perform(context),
                    'follow_distance': LaunchConfiguration('follow_distance').perform(context),
                    'auto_start': LaunchConfiguration('auto_start').perform(context),
                    'launch_slam': 'true' if launch_slam else 'false',
                    'launch_slam_web': 'true' if launch_slam_web else 'false',
                    'launch_nav_web': LaunchConfiguration('launch_nav_web').perform(context),
                    'slam_web_port': LaunchConfiguration('slam_web_port').perform(context),
                    'nav_web_port': LaunchConfiguration('nav_web_port').perform(context),
                    'web_host': LaunchConfiguration('web_host').perform(context),
                }.items(),
            )
        ]

    # Real robot mode (works with or without SLAM/Localization)
    points_topic = LaunchConfiguration('points_topic').perform(context)
    imu_topic = LaunchConfiguration('imu_topic').perform(context)
    actions = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pf_share, 'launch', 'person_follow.launch.py')),
            launch_arguments={
                'use_sim_time': LaunchConfiguration('use_sim_time').perform(context),
                'image_topic': LaunchConfiguration('image_topic').perform(context),
                'camera_info_topic': LaunchConfiguration('camera_info_topic').perform(context),
                'pointcloud_topic': points_topic,
                'odom_topic': LaunchConfiguration('odom_topic').perform(context),
                'planner_type': LaunchConfiguration('planner_type').perform(context),
                'planar_mode': LaunchConfiguration('planar_mode').perform(context),
                'detector_backend': LaunchConfiguration('detector_backend').perform(context),
                'onnx_model_path': LaunchConfiguration('onnx_model_path').perform(context),
                'follow_distance': LaunchConfiguration('follow_distance').perform(context),
                'auto_start': LaunchConfiguration('auto_start').perform(context),
                'launch_nav_web': LaunchConfiguration('launch_nav_web').perform(context),
                'nav_web_port': LaunchConfiguration('nav_web_port').perform(context),
                'web_host': LaunchConfiguration('web_host').perform(context),
            }.items(),
        )
    ]

    if launch_slam:
        slam_cfg_dir = os.path.join(bringup_share, 'config', 'slam')
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(bringup_share, 'launch', 'slam.launch.py')),
                launch_arguments={
                    'use_sim_time': LaunchConfiguration('use_sim_time').perform(context),
                    'frontend': LaunchConfiguration('frontend').perform(context),
                    'points_topic': points_topic,
                    'imu_topic': imu_topic,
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
                    composable_node_descriptions=[
                        ComposableNode(
                            package='simple_slam',
                            plugin='simple_slam::WebViewer',
                            name='simple_slam_web_viewer',
                            parameters=[
                                os.path.join(slam_cfg_dir, 'web_viewer_param.yaml'),
                                {
                                    'web_viewer.host': LaunchConfiguration('web_host').perform(context),
                                    'web_viewer.port': int(LaunchConfiguration('slam_web_port').perform(context)),
                                    'web_viewer.config_dir': slam_cfg_dir,
                                    'web_viewer.launch_dir': os.path.join(bringup_share, 'launch'),
                                },
                            ],
                            extra_arguments=[{'use_intra_process_comms': True}],
                        )
                    ],
                    output='screen',
                )
            )

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim', default_value='false', description='Launch Gazebo person-following simulation.'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('use_nvidia_gpu', default_value='auto'),
        DeclareLaunchArgument('person_mode', default_value='patrol', description='patrol, stationary, or manual.'),
        DeclareLaunchArgument('walk_speed', default_value='0.36'),
        DeclareLaunchArgument('wait_for_robot', default_value='true'),
        DeclareLaunchArgument('image_topic', default_value='/camera/image_raw'),
        DeclareLaunchArgument('camera_info_topic', default_value='/camera/camera_info'),
        DeclareLaunchArgument('points_topic', default_value='/velodyne_points'),
        DeclareLaunchArgument('imu_topic', default_value='/witmotion/imu'),
        DeclareLaunchArgument('odom_topic', default_value='/odom'),
        DeclareLaunchArgument('frontend', default_value='lio'),
        DeclareLaunchArgument('planner_type', default_value='ilqr'),
        DeclareLaunchArgument('planar_mode', default_value='false'),
        DeclareLaunchArgument('detector_backend', default_value='auto'),
        DeclareLaunchArgument('onnx_model_path', default_value=''),
        DeclareLaunchArgument('follow_distance', default_value='1.7'),
        DeclareLaunchArgument('auto_start', default_value='true'),
        DeclareLaunchArgument(
            'launch_slam',
            default_value='false',
            description='Optionally launch simple_slam concurrently to map while following a person.',
        ),
        DeclareLaunchArgument('launch_slam_web', default_value='true'),
        DeclareLaunchArgument('launch_nav_web', default_value='true'),
        DeclareLaunchArgument('slam_web_port', default_value='8080'),
        DeclareLaunchArgument('nav_web_port', default_value='8081'),
        DeclareLaunchArgument('web_host', default_value='0.0.0.0'),
        OpaqueFunction(function=launch_setup),
    ])
