import os
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


IGN_WORLDS = {
    'hilly_terrain': 'hilly_terrain.launch.py',
    'forest_slam': 'forest_slam.launch.py',
    'rubicon_spot': 'rubicon_spot.launch.py',
}


def launch_setup(context, *args, **kwargs):
    sim_world = LaunchConfiguration('sim_world').perform(context).strip().lower()
    robot_type = LaunchConfiguration('robot_type').perform(context).strip().lower() or 'ugv'
    headless = LaunchConfiguration('headless').perform(context)
    use_nvidia_gpu = LaunchConfiguration('use_nvidia_gpu').perform(context)
    publish_gt_tf = LaunchConfiguration('publish_gt_tf').perform(context)
    publish_sim_map = LaunchConfiguration('publish_sim_map').perform(context)
    lidar_topic = LaunchConfiguration('lidar_topic').perform(context)
    imu_topic = LaunchConfiguration('imu_topic').perform(context)

    if sim_world in IGN_WORLDS:
        try:
            ign_share = get_package_share_directory('ign_gazebo_sim')
        except PackageNotFoundError as exc:
            raise RuntimeError(
                "Package 'ign_gazebo_sim' was not found. "
                "Run './update.sh --sim' and build with the simulation environment enabled "
                "(e.g., 'NAV11_MODE=sim docker compose run --rm build')."
            ) from exc

        return [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(ign_share, 'launch', IGN_WORLDS[sim_world])
                ),
                launch_arguments={
                    'headless': headless,
                    'use_nvidia_gpu': use_nvidia_gpu,
                    'publish_gt_tf': publish_gt_tf,
                    'lidar_topic': lidar_topic,
                    'imu_topic': imu_topic,
                    'launch_slam': 'false',
                    'launch_nav': 'false',
                    'launch_slam_web': 'false',
                    'launch_nav_web': 'false',
                }.items(),
            )
        ]

    if sim_world == 'mpc_3d':
        nav_share = get_package_share_directory('mpc_navigation')
        return [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(nav_share, 'launch', 'sim_3d.launch.py')
                ),
                launch_arguments={
                    'robot_type': robot_type,
                    'headless': headless,
                    'use_nvidia_gpu': use_nvidia_gpu,
                    'publish_gt_tf': publish_gt_tf,
                    'publish_sim_map': publish_sim_map,
                    'launch_nav': 'false',
                    'launch_web': 'false',
                    'lidar_topic': lidar_topic,
                    'map_pointcloud_topic': '',
                }.items(),
            )
        ]

    if sim_world == 'person_follow':
        try:
            pf_share = get_package_share_directory('person_follower')
        except PackageNotFoundError as exc:
            raise RuntimeError("Package 'person_follower' was not found.") from exc
        return [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(pf_share, 'launch', 'sim_person_follow_world.launch.py')
                ),
                launch_arguments={
                    'headless': headless,
                    'use_nvidia_gpu': use_nvidia_gpu,
                    'person_mode': LaunchConfiguration('person_mode').perform(context),
                    'walk_speed': LaunchConfiguration('walk_speed').perform(context),
                    'wait_for_robot': LaunchConfiguration('wait_for_robot').perform(context),
                    'lidar_topic': lidar_topic,
                    'imu_topic': imu_topic,
                }.items(),
            )
        ]

    valid = ', '.join(list(IGN_WORLDS.keys()) + ['mpc_3d', 'person_follow'])
    raise ValueError(f"Unknown sim_world '{sim_world}'. Valid options: {valid}")


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'sim_world',
            default_value='hilly_terrain',
            description='Simulation world: hilly_terrain, forest_slam, rubicon_spot (ign_gazebo_sim), mpc_3d (mpc_navigation), or person_follow (person_follower).',
        ),
        DeclareLaunchArgument(
            'robot_type',
            default_value='ugv',
            description='Robot type for mpc_3d world: ugv, ackermann, quadruped, or drone.',
        ),
        DeclareLaunchArgument(
            'headless',
            default_value='false',
            description='Run Gazebo server-only (-s --headless-rendering) without GUI.',
        ),
        DeclareLaunchArgument(
            'use_nvidia_gpu',
            default_value='auto',
            description='Offload Gazebo rendering & gpu_lidar to discrete NVIDIA GPU (auto, true, or false).',
        ),
        DeclareLaunchArgument('publish_gt_tf', default_value='false'),
        DeclareLaunchArgument('publish_sim_map', default_value='false'),
        DeclareLaunchArgument('lidar_topic', default_value='/sim/lidar/points'),
        DeclareLaunchArgument('imu_topic', default_value='/imu'),
        DeclareLaunchArgument('person_mode', default_value='patrol'),
        DeclareLaunchArgument('walk_speed', default_value='0.36'),
        DeclareLaunchArgument('wait_for_robot', default_value='true'),
        OpaqueFunction(function=launch_setup),
    ])
