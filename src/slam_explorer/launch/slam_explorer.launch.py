import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, LoadComposableNodes, SetParameter
from launch_ros.descriptions import ComposableNode


def _as_bool(value: str) -> bool:
    return value.strip().lower() in ('true', '1', 'yes')


def launch_setup(context, *args, **kwargs):
    pkg_share = get_package_share_directory('slam_explorer')

    use_sim_time = _as_bool(LaunchConfiguration('use_sim_time').perform(context))
    load_into_container = _as_bool(LaunchConfiguration('load_into_container').perform(context))
    target_container = LaunchConfiguration('target_container').perform(context).strip()
    auto_start = _as_bool(LaunchConfiguration('auto_start').perform(context))
    return_to_home = _as_bool(LaunchConfiguration('return_to_home').perform(context))
    auto_save_map = _as_bool(LaunchConfiguration('auto_save_map').perform(context))
    max_exploration_radius = float(LaunchConfiguration('max_exploration_radius').perform(context))
    param_file = LaunchConfiguration('param_file').perform(context).strip()
    if not param_file:
        param_file = os.path.join(pkg_share, 'config', 'frontier_explorer_param.yaml')

    explorer_node = ComposableNode(
        package='slam_explorer',
        plugin='slam_explorer::FrontierExplorer',
        name='frontier_explorer',
        parameters=[
            param_file,
            {
                'use_sim_time': use_sim_time,
                'frontier_explorer.auto_start': auto_start,
                'frontier_explorer.return_to_home': return_to_home,
                'frontier_explorer.auto_save_map': auto_save_map,
                'frontier_explorer.frontier.max_exploration_radius': max_exploration_radius,
            },
        ],
        extra_arguments=[{'use_intra_process_comms': True}],
    )

    actions = [SetParameter(name='use_sim_time', value=use_sim_time)]

    if load_into_container:
        actions.append(
            LoadComposableNodes(
                target_container=target_container,
                composable_node_descriptions=[explorer_node],
            )
        )
    else:
        ros_distro = os.environ.get('ROS_DISTRO', '')
        events_cbg_bin = f'/opt/ros/{ros_distro}/lib/rclcpp_components/component_container_events_cbg'
        container_exec = 'component_container_events_cbg' if os.path.exists(events_cbg_bin) else 'component_container_mt'
        actions.append(
            ComposableNodeContainer(
                name='slam_explorer_container',
                namespace='',
                package='rclcpp_components',
                executable=container_exec,
                parameters=[{'use_sim_time': use_sim_time}],
                composable_node_descriptions=[explorer_node],
                output='screen',
            )
        )

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument(
            'load_into_container',
            default_value='false',
            description='If true, dynamically load FrontierExplorer plugin into an existing container (e.g. /simple_slam_container).',
        ),
        DeclareLaunchArgument(
            'target_container',
            default_value='/simple_slam_container',
            description='Target component container name when load_into_container:=true.',
        ),
        DeclareLaunchArgument('auto_start', default_value='true'),
        DeclareLaunchArgument('return_to_home', default_value='true'),
        DeclareLaunchArgument('auto_save_map', default_value='false'),
        DeclareLaunchArgument('max_exploration_radius', default_value='0.0'),
        DeclareLaunchArgument('param_file', default_value=''),
        OpaqueFunction(function=launch_setup),
    ])
