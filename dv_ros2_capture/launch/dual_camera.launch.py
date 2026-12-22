"""Run two serial-bound live cameras in one container or separate processes."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue
from rclpy.validate_full_topic_name import validate_full_topic_name
from rclpy.validate_namespace import validate_namespace


def config_path(name):
    share = Path(get_package_share_directory('dv_ros2_capture'))
    return str(share / 'config' / name)


def camera_settings(context):
    """Validate both slots before opening either USB device."""
    cameras = []
    for slot in ('cam0', 'cam1'):
        serial = LaunchConfiguration(slot + '_serial').perform(context).strip()
        prefix = LaunchConfiguration(slot + '_ns').perform(context)
        namespace = prefix.strip().strip('/')
        config = LaunchConfiguration(slot + '_config').perform(context).strip()
        if not serial or not namespace:
            raise ValueError(
                f'{slot} requires a USB serial and a nonempty namespace')
        validate_namespace('/' + namespace)
        if config and not Path(config).is_file():
            raise ValueError(f'{slot} parameter file does not exist: {config}')
        cameras.append((serial, namespace, config))

    if cameras[0][0] == cameras[1][0]:
        raise ValueError('cam0_serial and cam1_serial must be different')
    if cameras[0][1] == cameras[1][1]:
        raise ValueError('cam0_ns and cam1_ns must be different')
    return cameras


def camera_nodes(cameras, separate):
    defaults = config_path('dual_camera.yaml')
    nodes = []
    for serial, namespace, config in cameras:
        parameters = [defaults]
        if config:
            parameters.append(config)
        # Identity is owned by the launch file. A reused parameter file must
        # never redirect one slot to the other sensor or to a recording.
        parameters.append({
            'cameraName': ParameterValue(serial, value_type=str),
            'aedat4FilePath': ParameterValue('', value_type=str),
            'cameraFrameName': namespace + '/camera',
            'imuFrameName': namespace + '/imu',
        })
        node = dict(package='dv_ros2_capture',
                    name='capture_node',
                    namespace='/' + namespace,
                    parameters=parameters)
        if separate:
            nodes.append(
                Node(**node,
                     executable='capture_node',
                     output='screen',
                     respawn=True,
                     respawn_delay=3.0))
        else:
            intra = [{'use_intra_process_comms': True}]
            nodes.append(
                ComposableNode(**node,
                               plugin='dv_capture_node::CaptureNode',
                               extra_arguments=intra))
    return nodes


def recorder_command(context, cameras, bag):
    if Path(bag).exists():
        raise ValueError(f'Bag output already exists: {bag}')
    qos = LaunchConfiguration('recorder_qos').perform(context)
    if not Path(qos).is_file():
        raise ValueError(f'Recorder QoS file does not exist: {qos}')

    extra = LaunchConfiguration('extra_record_topics').perform(context)
    streams = ['events', 'imu', 'camera_info', 'diagnostics', *extra.split()]
    topics = []
    for _, namespace, _ in cameras:
        for stream in dict.fromkeys(streams):
            topic = f'/{namespace}/{stream}'
            validate_full_topic_name(topic)
            topics.append(topic)

    # Default MCAP writer settings use uncompressed, indexed chunks.
    return [
        'ros2', 'bag', 'record', '--disable-keyboard-controls', '-s', 'mcap',
        '--output', bag, '--max-cache-size', str(256 * 1024 * 1024),
        '--qos-profile-overrides-path', qos, '--topics', *topics
    ]


def start_cameras(context):
    layout = LaunchConfiguration('separate_processes')
    separate = layout.perform(context) == 'true'
    cameras = camera_settings(context)
    nodes = camera_nodes(cameras, separate)
    if not separate:
        nodes = [
            ComposableNodeContainer(
                package='rclcpp_components',
                executable=LaunchConfiguration('container_executable'),
                namespace='',
                name='dv_camera_container',
                output='screen',
                composable_node_descriptions=nodes)
        ]
    bag = LaunchConfiguration('bag').perform(context).strip()
    if bag:
        command = recorder_command(context, cameras, bag)
        nodes.append(ExecuteProcess(cmd=command, output='screen'))
    return nodes


def generate_launch_description():
    args = []
    for slot, serial in (('cam0', 'DXUS0031'), ('cam1', 'DXUS0034')):
        args.extend([
            DeclareLaunchArgument(slot + '_serial',
                                  default_value=serial,
                                  description=f'USB serial for {slot}'),
            DeclareLaunchArgument(slot + '_ns',
                                  default_value=slot,
                                  description=f'Namespace for {slot}'),
            DeclareLaunchArgument(slot + '_config',
                                  default_value='',
                                  description=f'Overrides YAML for {slot}'),
        ])
    args.extend([
        DeclareLaunchArgument(
            'separate_processes',
            default_value='false',
            choices=['true', 'false'],
            description='Run each camera separately and retry after 3 s'),
        DeclareLaunchArgument(
            'container_executable',
            default_value='component_container',
            choices=['component_container', 'component_container_mt'],
            description='Component container for both cameras'),
        DeclareLaunchArgument(
            'bag',
            default_value='',
            description='New MCAP directory, empty disables recording'),
        DeclareLaunchArgument(
            'extra_record_topics',
            default_value='',
            description='Extra space-separated topics per camera namespace'),
        DeclareLaunchArgument(
            'recorder_qos',
            default_value=config_path('recorder_qos.yaml'),
            description='Recorder QoS overrides keyed by topic name'),
    ])
    return LaunchDescription(args + [OpaqueFunction(function=start_cameras)])
