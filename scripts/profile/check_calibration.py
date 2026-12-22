#!/usr/bin/env python3
"""Replay the fork's DAVIS sample and check calibration persistence and IMU alignment."""

import json
import os
from pathlib import Path
import subprocess
import tempfile
import time

import numpy as np
import rclpy
from ament_index_python.packages import get_package_prefix
from dv_ros2_capture.srv import SetImuInfo
from sensor_msgs.msg import CameraInfo, Imu
from sensor_msgs.srv import SetCameraInfo
from tf2_msgs.msg import TFMessage

OFFSET_US = 1234
SOURCE_ROOT = Path(__file__).resolve().parents[3]
SAMPLE = SOURCE_ROOT / 'dv-processing/tests/io/test_files/sample_data.aedat4'


def stamp(message):
    return message.header.stamp.sec * 1_000_000 + message.header.stamp.nanosec // 1000


def calibrate(node, info):

    def call(service, name, request):
        client = node.create_client(service, name)
        if not client.wait_for_service(timeout_sec=1):
            raise TimeoutError(f'Service {name} is unavailable')
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=2)
        if not future.done():
            raise TimeoutError(f'Service {name} timed out')
        response = future.result()
        if not response.success:
            raise RuntimeError(f'{name} failed: {response.status_message}')

    # Save nonzero distortion while rectified output is enabled.
    info.k = [230., 0., 172., 0., 230., 130., 0., 0., 1.]
    info.d = [-0.05, 0.01, 0., 0., 0.]
    call(SetCameraInfo, 'set_camera_info',
         SetCameraInfo.Request(camera_info=info))
    request = SetImuInfo.Request()
    transform = request.imu_info.t_sc
    transform.rotation.z = transform.rotation.w = 0.5**0.5
    transform.translation.x = 0.1
    transform.translation.z = -0.03
    request.imu_info.time_offset_micros = OFFSET_US
    call(SetImuInfo, 'set_imu_info', request)


def replay(home, mode):
    prefix = Path(get_package_prefix('dv_ros2_capture'))
    namespace = f'/dv_replay_{os.getpid()}_{mode}'
    node = rclpy.create_node('verify', namespace=namespace)
    info, tf, samples = [], [], []
    node.create_subscription(CameraInfo, 'camera_info', info.append, 100)
    node.create_subscription(TFMessage, 'tf', tf.append, 100)
    node.create_subscription(Imu, 'imu', samples.append, 1000)
    args = [
        prefix / 'lib/dv_ros2_capture/capture_node', '--ros-args', '-r',
        f'__ns:={namespace}', '-r', '/tf:=tf', '--params-file',
        prefix / 'share/dv_ros2_capture/config/settings.yaml', '-p',
        f'aedat4FilePath:={SAMPLE}', '-p', 'undistortEvents:=true',
        '--log-level', 'warn'
    ]
    try:
        with subprocess.Popen(args, env=dict(os.environ, HOME=home)) as proc:
            try:
                pending = mode == 'set'
                deadline = time.monotonic() + 12
                while proc.poll() is None and time.monotonic() < deadline:
                    rclpy.spin_once(node, timeout_sec=0.02)
                    if pending and info and samples:
                        calibrate(node, info[-1])
                        pending = False
                if proc.poll() is None:
                    raise TimeoutError(f'Capture timed out during {mode}')
                if proc.returncode:
                    raise subprocess.CalledProcessError(proc.returncode, args)
            finally:
                if proc.poll() is None:
                    proc.kill()
    finally:
        node.destroy_node()
    if not info or not samples:
        raise ValueError(f'Missing camera info or IMU data during {mode}')
    if any(stamp(a) > stamp(b) for a, b in zip(info, info[1:])):
        raise ValueError('Camera info timestamps decreased')
    if mode == 'reload':
        if not tf or not tf[-1].transforms:
            raise ValueError('Missing camera-to-IMU transform after reload')
        transform = tf[-1].transforms[0]
        frames = transform.header.frame_id, transform.child_frame_id
        if frames != ('camera', 'imu'):
            raise ValueError(f'Unexpected transform frames {frames}')
        t, q = transform.transform.translation, transform.transform.rotation
        np.testing.assert_allclose([t.x, t.z, q.z, q.w],
                                   [.1, -.03, .5**.5, .5**.5],
                                   atol=1e-6)
    vectors = {}
    for sample in samples:
        if sample.header.frame_id != 'camera':
            raise ValueError('Expected IMU measurements in the camera frame')
        if sample.orientation_covariance[0] != -1:
            raise ValueError('IMU orientation must be marked unavailable')
        w, a = sample.angular_velocity, sample.linear_acceleration
        vectors[stamp(sample)] = [w.x, w.y, w.z, a.x, a.y, a.z]
    return vectors


def main():
    if not SAMPLE.is_file():
        raise FileNotFoundError(SAMPLE)
    rclpy.init()
    try:
        with tempfile.TemporaryDirectory() as home:
            raw = replay(home, 'raw')
            replay(home, 'set')
            active = next(Path(home).rglob('active_calibration.json'))
            saved = json.loads(active.read_text())['cameras']['C0']
            distortion = np.asarray(saved['distortionCoefficients'], dtype=float)
            np.testing.assert_allclose(distortion, [-.05, .01, 0., 0., 0.],
                                       atol=1e-6)
            rotated = replay(home, 'reload')
            # DDS discovery can differ at the two ends of playback.
            common = [t for t in rotated if t + OFFSET_US in raw]
            if len(common) <= 100:
                raise ValueError(f'Only {len(common)} aligned IMU samples')
            for t in common:
                x, y, z, a, b, c = raw[t + OFFSET_US]
                np.testing.assert_allclose(rotated[t], [-y, x, z, -b, a, c],
                                           atol=1e-5)
            print(
                f'Checked {len(common)} time-aligned IMU samples, TF and saved intrinsics'
            )
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()
