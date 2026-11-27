#!/usr/bin/env python3
"""Isolated synthetic ROS smoke check; requires optional official 1.2.0 installed.

Run with ROS_DOMAIN_ID distinct from hardware, ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST.
This never starts robot or camera drivers and is not a physical calibration test.
"""
from pathlib import Path
import json
import math
import os
import signal
import subprocess
import tempfile
import time

import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import TransformStamped
import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster
import yaml

from bimanual_manipulation.fixed_camera_calibration_input import make_board


def main():
    assert os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') == 'LOCALHOST'
    assert os.environ.get('ROS_DOMAIN_ID'), 'Set a separate test domain explicitly'
    root = Path(__file__).resolve().parents[1]
    target = root / 'config/fixed_camera_charuco.yaml'
    run = Path(tempfile.mkdtemp(prefix='fixed-camera-synthetic-'))
    log = (run / 'launch.log').open('w')
    process = subprocess.Popen([
        'ros2', 'launch', 'bimanual_manipulation', 'fixed_camera_calibration.launch.py',
        'camera_frame:=synthetic_optical', f'target_config:={target}',
        f'save_path:={run}', 'image_topic:=/synthetic/image',
        'camera_info_topic:=/synthetic/info', 'headless:=true',
    ], stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    rclpy.init()
    node = rclpy.create_node('fixed_camera_synthetic_check')
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    def wait(predicate, timeout=10):
        until = time.monotonic() + timeout
        while time.monotonic() < until:
            executor.spin_once(timeout_sec=.01)
            assert process.poll() is None, (run / 'launch.log').read_text()
            if predicate():
                return
        raise AssertionError(f'Timeout; see {run}/launch.log')

    def spin(seconds):
        until = time.monotonic() + seconds
        while time.monotonic() < until:
            executor.spin_once(timeout_sec=.01)

    try:
        image_pub = node.create_publisher(Image, '/synthetic/image', qos_profile_sensor_data)
        info_pub = node.create_publisher(CameraInfo, '/synthetic/info', qos_profile_sensor_data)
        tf_pub = TransformBroadcaster(node)
        preview, overlay, observations = [], [], []
        node.create_subscription(Image, '/fixed_camera_calibration/image_rect', preview.append, 10)
        node.create_subscription(Image, '/fixed_camera_calibration/image_annotated', overlay.append, 10)
        node.create_subscription(Image, '/fixed_camera_calibration/observation', observations.append, 10)
        trigger = node.create_client(Trigger, '/fixed_camera_calibration/trigger')
        save = node.create_client(Trigger, '/fixed_camera_calibration/save')
        wait(lambda: trigger.service_is_ready() and save.service_is_ready()
             and image_pub.get_subscription_count() > 0 and info_pub.get_subscription_count() > 0)
        bridge = CvBridge()
        board = make_board(yaml.safe_load(target.read_text()))
        pixels = cv2.cvtColor(board.draw((400, 560)), cv2.COLOR_GRAY2BGR)
        pixels = cv2.copyMakeBorder(pixels, 40, 40, 40, 40, cv2.BORDER_CONSTANT, value=(255, 255, 255))

        def send(pixels, with_tf=True, mismatch=False):
            image = bridge.cv2_to_imgmsg(pixels, 'bgr8')
            image.header.frame_id = 'synthetic_optical'
            image.header.stamp = (node.get_clock().now() - rclpy.duration.Duration(seconds=.04)).to_msg()
            info = CameraInfo()
            info.header.frame_id = image.header.frame_id
            info.header.stamp = image.header.stamp
            info.width, info.height = image.width, image.height
            info.k = [600., 0., image.width / 2, 0., 600., image.height / 2, 0., 0., 1.]
            info.d = [.02, 0., 0., 0., 0.]
            info.distortion_model = 'plumb_bob'
            if mismatch:
                # Copy stamp before changing to avoid changing Image.header too.
                from builtin_interfaces.msg import Time
                info.header.stamp = Time(sec=image.header.stamp.sec, nanosec=image.header.stamp.nanosec + 1)
            if with_tf:
                transform = TransformStamped()
                transform.header.stamp = image.header.stamp
                transform.header.frame_id = 'world'
                transform.child_frame_id = 'right_ee_mount'
                transform.transform.translation.x = 1.2
                transform.transform.translation.y = -.4
                transform.transform.translation.z = .8
                transform.transform.rotation.z = math.sqrt(.5)
                transform.transform.rotation.w = math.sqrt(.5)
                tf_pub.sendTransform(transform)
            # Repeat best-effort sensor messages during DDS discovery/startup.
            for _ in range(4):
                image_pub.publish(image)
                info_pub.publish(info)
                spin(.02)
            return image, info

        def acquire(pixels, with_tf=True):
            before = len(preview)
            until = time.monotonic() + 5
            while time.monotonic() < until:
                image, info = send(pixels, with_tf=with_tf)
                if len(preview) > before:
                    return image, info
            raise AssertionError(f'No matched preview; see {run}/launch.log')

        def call(client):
            future = client.call_async(Trigger.Request())
            wait(future.done)
            return future.result()

        rejected = {}
        rejected['no_image'] = call(trigger).success
        # A matched fresh image with no TF must not become an observation.
        acquire(pixels, with_tf=False)
        rejected['no_tf'] = call(trigger).success
        wait(lambda: len(overlay) > 0)
        image, info = acquire(pixels)
        spin(.06)
        response = call(trigger)
        assert response.success, response.message
        wait(lambda: len(observations) == 1)
        wait(lambda: 'Observation added' in (run / 'launch.log').read_text())
        rejected['duplicate'] = call(trigger).success
        saved = call(save)
        assert saved.success, saved.message
        data = yaml.safe_load((Path(saved.message) / 'cal_data.yaml').read_text())['data']
        assert len(data) == 1
        pose = yaml.safe_load((Path(saved.message) / data[0]['pose']).read_text())
        np.testing.assert_allclose([pose[x] for x in ('x', 'y', 'z')], [1.2, -.4, .8])
        np.testing.assert_allclose([pose[x] for x in ('qx', 'qy', 'qz', 'qw')], [0, 0, math.sqrt(.5), math.sqrt(.5)])
        saved_pixels = cv2.imread(str(Path(saved.message) / data[0]['image']))
        k = np.asarray(info.k).reshape(3, 3)
        np.testing.assert_array_equal(saved_pixels, cv2.undistort(pixels, k, np.asarray(info.d), None, k))
        spin(.6)
        rejected['stale'] = call(trigger).success
        send(pixels, mismatch=True)
        spin(.1)
        rejected['unmatched_info'] = call(trigger).success
        acquire(np.full_like(pixels, 255))
        rejected['no_target'] = call(trigger).success
        assert not any(rejected.values()), rejected
        spin(.1)
        assert len(observations) == 1
        assert not any(name.startswith(('/crx5ia/', '/sharpa/'))
                       for name, _ in node.get_topic_names_and_types())
        report = dict(kind='synthetic_only_not_physical_calibration', saved_observations=1,
                      rejected=rejected, pose=pose, saved_directory=saved.message,
                      overlay_received=True, robot_drivers_started=False)
        (run / 'validation.json').write_text(json.dumps(report, indent=2))
        print(json.dumps(report, indent=2))
        print(f'Artifacts: {run}')
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=5)
        log.close()


if __name__ == '__main__':
    main()
