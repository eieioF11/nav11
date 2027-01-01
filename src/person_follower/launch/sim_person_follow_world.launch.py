import os
import shutil
import subprocess
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter


def _as_bool(value: str) -> bool:
    return value.strip().lower() in ('true', '1', 'yes')


def _nvidia_gpu_usable(nv_egl_json: str) -> bool:
    """Return True only when NVIDIA device, GLVND config, and active driver all match."""
    if not (os.path.exists('/dev/nvidiactl') and os.path.exists(nv_egl_json)):
        return False
    nvidia_smi = shutil.which('nvidia-smi')
    if not nvidia_smi:
        return False
    try:
        res = subprocess.run(
            [nvidia_smi, '-L'],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            timeout=2.0,
            check=False,
        )
        return res.returncode == 0
    except Exception:
        return False


def launch_setup(context, *args, **kwargs):
    pkg_share = get_package_share_directory('person_follower')
    ros_gz_sim_dir = get_package_share_directory('ros_gz_sim')
    world_file = os.path.join(pkg_share, 'worlds', 'person_follow_world.sdf')

    headless = _as_bool(LaunchConfiguration('headless').perform(context))
    use_nvidia_gpu_arg = LaunchConfiguration('use_nvidia_gpu').perform(context).strip().lower()
    nv_egl_json = '/usr/share/glvnd/egl_vendor.d/10_nvidia.json'
    mesa_egl_json = '/usr/share/glvnd/egl_vendor.d/50_mesa.json'
    has_nvidia_gpu = _nvidia_gpu_usable(nv_egl_json)
    use_nvidia_gpu = (
        has_nvidia_gpu if use_nvidia_gpu_arg == 'auto'
        else (use_nvidia_gpu_arg in ('true', '1', 'yes'))
    )

    person_mode = LaunchConfiguration('person_mode').perform(context).strip().lower()
    walk_speed = float(LaunchConfiguration('walk_speed').perform(context))
    wait_for_robot = _as_bool(LaunchConfiguration('wait_for_robot').perform(context))
    lidar_topic = LaunchConfiguration('lidar_topic').perform(context)
    imu_topic = LaunchConfiguration('imu_topic').perform(context)

    if headless:
        if (not use_nvidia_gpu) and bool(os.environ.get('DISPLAY', '').strip()):
            gz_args = f'-r -s {world_file}'
        else:
            gz_args = f'-r -s --headless-rendering {world_file}'
    else:
        gz_args = f'-r {world_file}'

    gz_sim_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ros_gz_sim_dir, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_args}.items(),
    )
    if use_nvidia_gpu:
        gz_env = [
            SetEnvironmentVariable('__NV_PRIME_RENDER_OFFLOAD', '1'),
            SetEnvironmentVariable('__GLX_VENDOR_LIBRARY_NAME', 'nvidia'),
            SetEnvironmentVariable('__VK_LAYER_NV_optimus', 'NVIDIA_only'),
        ]
        if os.path.exists(nv_egl_json):
            gz_env.append(SetEnvironmentVariable('__EGL_VENDOR_LIBRARY_FILENAMES', nv_egl_json))
        gz_sim = GroupAction(gz_env + [gz_sim_include])
    else:
        gz_env = []
        if os.path.exists(mesa_egl_json):
            gz_env.append(SetEnvironmentVariable('__EGL_VENDOR_LIBRARY_FILENAMES', mesa_egl_json))
            gz_env.append(SetEnvironmentVariable('__GLX_VENDOR_LIBRARY_NAME', 'mesa'))
        gz_sim = GroupAction(gz_env + [gz_sim_include]) if gz_env else gz_sim_include

    bridge_args = [
        '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        '/model/follow_robot/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
        '/model/follow_robot/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry',
        '/sim/lidar/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
        '/sim/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
        '/sim/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
        '/sim/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
        '/model/target_person/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
        '/model/target_person/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry',
        '/model/bystander_person/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
        '/model/bystander_person/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry',
    ]
    bridge_remaps = [
        ('/model/follow_robot/cmd_vel', '/cmd_vel'),
        ('/model/follow_robot/odometry', '/odom'),
        ('/sim/lidar/points', lidar_topic),
        ('/sim/imu', imu_topic),
        ('/sim/camera/image_raw', '/camera/image_raw'),
        ('/sim/camera/camera_info', '/camera/camera_info'),
        ('/model/target_person/cmd_vel', '/target_person/cmd_vel'),
        ('/model/target_person/odometry', '/target_person/odom'),
        ('/model/bystander_person/cmd_vel', '/bystander_person/cmd_vel'),
        ('/model/bystander_person/odometry', '/bystander_person/odom'),
    ]

    bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='gz_bridge_person_follow',
        arguments=bridge_args,
        remappings=bridge_remaps,
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    lidar_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='lidar_static_tf',
        arguments=['--x', '0.08', '--y', '0.0', '--z', '0.34',
                   '--roll', '0.0', '--pitch', '0.0', '--yaw', '0.0',
                   '--frame-id', 'base_link', '--child-frame-id', 'lidar_link'],
        parameters=[{'use_sim_time': True}],
    )
    imu_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='imu_static_tf',
        arguments=['--x', '0.0', '--y', '0.0', '--z', '0.15',
                   '--roll', '0.0', '--pitch', '0.0', '--yaw', '0.0',
                   '--frame-id', 'base_link', '--child-frame-id', 'imu_link'],
        parameters=[{'use_sim_time': True}],
    )
    cam_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='camera_static_tf',
        arguments=['--x', '0.26', '--y', '0.0', '--z', '0.45',
                   '--roll', '0.0', '--pitch', '-0.06', '--yaw', '0.0',
                   '--frame-id', 'base_link', '--child-frame-id', 'camera_link'],
        parameters=[{'use_sim_time': True}],
    )
    cam_opt_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='camera_optical_static_tf',
        arguments=['--x', '0.0', '--y', '0.0', '--z', '0.0',
                   '--roll', '-1.5707963', '--pitch', '0.0', '--yaw', '-1.5707963',
                   '--frame-id', 'camera_link', '--child-frame-id', 'camera_optical_frame'],
        parameters=[{'use_sim_time': True}],
    )

    actions = [
        SetEnvironmentVariable('OMP_WAIT_POLICY', 'PASSIVE'),
        SetEnvironmentVariable('GOMP_SPINCOUNT', '0'),
        SetParameter(name='use_sim_time', value=True),
        gz_sim,
        bridge_node,
        lidar_tf,
        imu_tf,
        cam_tf,
        cam_opt_tf,
    ]

    if person_mode != 'manual':
        actions.append(
            Node(
                package='person_follower',
                executable='sim_person_walker.py',
                name='sim_person_walker',
                output='screen',
                parameters=[{
                    'use_sim_time': True,
                    'mode': person_mode,
                    'walk_speed': walk_speed,
                    'wait_for_robot': wait_for_robot,
                }],
            )
        )

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('use_nvidia_gpu', default_value='auto'),
        DeclareLaunchArgument('person_mode', default_value='patrol'),
        DeclareLaunchArgument('walk_speed', default_value='0.36'),
        DeclareLaunchArgument('wait_for_robot', default_value='true'),
        DeclareLaunchArgument('lidar_topic', default_value='/sim/lidar/points'),
        DeclareLaunchArgument('imu_topic', default_value='/imu'),
        OpaqueFunction(function=launch_setup),
    ])
