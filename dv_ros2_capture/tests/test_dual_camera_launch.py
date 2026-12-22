"""Check camera assignment without requiring USB devices or a ROS graph."""

import runpy
from pathlib import Path

import pytest
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.utilities import perform_substitutions
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.utilities import evaluate_parameters
from rclpy.exceptions import InvalidNamespaceException, InvalidTopicNameException

driver = runpy.run_path(
    str(Path(__file__).parents[1] / 'launch' / 'dual_camera.launch.py'))


def context(**overrides):
    ctx = LaunchContext()
    ctx.launch_configurations.update(overrides)
    for action in driver['generate_launch_description']().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(ctx)
    return ctx


def test_serial_mapping():
    assert driver['camera_settings'](context()) == [('DXUS0031', 'cam0', ''),
                                                    ('DXUS0034', 'cam1', '')]


def test_component_identity(tmp_path):
    config = tmp_path / 'left.yaml'
    config.write_text(
        '/**:\n  ros__parameters:\n    cameraName: WRONG\n    timeIncrement: 2000\n'
    )
    ctx = context(cam0_serial='00042',
                  cam1_serial='01234',
                  cam0_ns='/rig/left',
                  cam1_ns='rig/right',
                  cam0_config=str(config))
    settings = driver['camera_settings'](ctx)
    left, right = driver['camera_nodes'](settings, separate=False)
    expected = [(left, 'rig/left', '00042'), (right, 'rig/right', '01234')]
    for node, ns, serial in expected:
        assert perform_substitutions(ctx, node.node_namespace) == '/' + ns
        defaults, *overrides, identity = evaluate_parameters(
            ctx, node.parameters)
        assert defaults.name == 'dual_camera.yaml'
        assert overrides == ([config] if node is left else [])
        assert identity == {
            'cameraName': serial,
            'aedat4FilePath': '',
            'cameraFrameName': ns + '/camera',
            'imuFrameName': ns + '/imu',
        }


def test_process_layout():
    container, = driver['start_cameras'](context())
    assert isinstance(container, ComposableNodeContainer)
    nodes = driver['start_cameras'](context(separate_processes='true'))
    assert len(nodes) == 2
    assert all(type(node) is Node for node in nodes)


def test_recording_is_opt_in_and_never_replaces_a_bag(tmp_path):
    ctx = context(bag=str(tmp_path / 'new_bag'),
                  cam0_ns='rig/left',
                  cam1_ns='rig/right')
    container, recorder = driver['start_cameras'](ctx)
    assert isinstance(container, ComposableNodeContainer)
    assert isinstance(recorder, ExecuteProcess)
    with pytest.raises(ValueError, match='already exists'):
        driver['start_cameras'](context(bag=str(tmp_path)))


def test_recorder_uses_camera_namespaces(tmp_path):
    ctx = context(cam0_ns='rig/left',
                  cam1_ns='rig/right',
                  extra_record_topics='epa/pose epa/diagnostics events')
    cameras = driver['camera_settings'](ctx)
    command = driver['recorder_command'](ctx, cameras, str(tmp_path / 'bag'))
    streams = ['events', 'imu', 'camera_info', 'diagnostics',
               'epa/pose', 'epa/diagnostics']
    assert command[command.index('--topics') + 1:] == [
        f'/rig/{side}/{topic}' for side in ('left', 'right') for topic in streams
    ]


def test_recorder_rejects_absolute_extra_topics(tmp_path):
    ctx = context(bag=str(tmp_path / 'bag'), extra_record_topics='/events')
    with pytest.raises(InvalidTopicNameException):
        driver['start_cameras'](ctx)


@pytest.mark.parametrize('overrides', [
    {
        'cam0_serial': ' '
    },
    {
        'cam1_serial': 'DXUS0031'
    },
    {
        'cam1_ns': '/cam0/'
    },
    {
        'cam0_ns': '/'
    },
    {
        'cam1_ns': 'bad namespace'
    },
    {
        'cam0_config': '/nonexistent/parameters.yaml'
    },
])
def test_invalid_pair_never_launches(overrides):
    with pytest.raises((ValueError, InvalidNamespaceException)):
        driver['start_cameras'](context(**overrides))
