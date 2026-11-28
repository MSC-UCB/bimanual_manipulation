#!/usr/bin/env python3
"""Real ROS streams, image-time TF and official collector; synthetic board only.

Run in an isolated ROS domain with LOCALHOST discovery. No camera or robot driver
is started. By default this uses the installed ROS-Industrial collector; an exact
upstream source file can be supplied explicitly when testing before installation.
"""

import argparse
import json
import os
import time
from copy import deepcopy
from pathlib import Path

import cv2
import numpy as np
import rclpy
import yaml
from cv_bridge import CvBridge
from geometry_msgs.msg import TransformStamped
from rclpy.executors import MultiThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster

from bimanual_manipulation.dual_camera_calibration import (
    DualCameraCalibration,
    load_collector,
)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--collector-script", type=Path)
    parser.add_argument(
        "--mounting-mode", choices=["static", "wrist"], default="static"
    )
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    assert os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") == "LOCALHOST"
    assert os.environ.get("ROS_DOMAIN_ID") not in (None, "", "0", "87"), (
        "Use a separate test domain"
    )
    args.output.mkdir(parents=True, exist_ok=False)
    official = load_collector(args.collector_script)
    root = Path(__file__).resolve().parents[1]
    rclpy.init()
    capture = DualCameraCalibration(
        collector_class=official,
        parameter_overrides=[
            Parameter(
                "target_config", value=str(root / "config/fixed_camera_charuco.yaml")
            ),
            Parameter("save_path", value=str(args.output / "session")),
            Parameter("mounting_mode", value=args.mounting_mode),
            *[
                Parameter(f"{side}_{name}", value=f"/synthetic/{side}/{name}")
                for side in ("left", "right")
                for name in ("image_topic", "camera_info_topic")
            ],
        ],
    )
    node = rclpy.create_node("paired_calibration_synthetic_streams")
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(capture)
    executor.add_node(node)
    tf = TransformBroadcaster(node)
    images = {
        s: node.create_publisher(
            Image, f"/synthetic/{s}/image_topic", qos_profile_sensor_data
        )
        for s in ("left", "right")
    }
    infos = {
        s: node.create_publisher(
            CameraInfo, f"/synthetic/{s}/camera_info_topic", qos_profile_sensor_data
        )
        for s in ("left", "right")
    }
    trigger = node.create_client(Trigger, "/dual_camera_calibration/trigger")
    save = node.create_client(Trigger, "/dual_camera_calibration/save")
    previews = {s: [] for s in images}
    subscriptions = [
        node.create_subscription(
            Image, f"/dual_camera_calibration/{s}/image_rect", previews[s].append, 10
        )
        for s in images
    ]
    bridge = CvBridge()
    base_pixels = cv2.cvtColor(capture.board.draw((400, 560)), cv2.COLOR_GRAY2BGR)
    pixels = {
        s: cv2.copyMakeBorder(
            base_pixels, n, n, n, n, cv2.BORDER_CONSTANT, value=(255, 255, 255)
        )
        for s, n in (("left", 40), ("right", 60))
    }

    def spin(seconds):
        until = time.monotonic() + seconds
        while time.monotonic() < until:
            executor.spin_once(timeout_sec=0.005)

    def wait(predicate, seconds=5):
        until = time.monotonic() + seconds
        while time.monotonic() < until:
            executor.spin_once(timeout_sec=0.005)
            if predicate():
                return
        raise AssertionError("Timed out waiting for ROS result")

    def call(client):
        future = client.call_async(Trigger.Request())
        wait(future.done)
        return future.result()

    def send(
        *,
        sides=("left", "right"),
        with_tf=True,
        tf_sides=("left", "right"),
        blank_right=False,
        skew=False,
    ):
        now = node.get_clock().now()
        sent = {}
        for side in sides:
            age = 0.25 if skew and side == "left" else 0.06 if side == "left" else 0.04
            stamp = (now - rclpy.duration.Duration(seconds=age)).to_msg()
            image = bridge.cv2_to_imgmsg(
                np.full_like(pixels[side], 255)
                if side == "right" and blank_right
                else pixels[side],
                "bgr8",
            )
            image.header.stamp, image.header.frame_id = (
                stamp,
                f"wrist_{side}_color_optical_frame",
            )
            info = CameraInfo()
            info.header = deepcopy(image.header)
            info.width, info.height = image.width, image.height
            info.k = [
                600.0,
                0.0,
                image.width / 2,
                0.0,
                600.0,
                image.height / 2,
                0.0,
                0.0,
                1.0,
            ]
            info.d, info.distortion_model = [0.02, 0.0, 0.0, 0.0, 0.0], "plumb_bob"
            if with_tf and side in tf_sides:
                pose = TransformStamped()
                pose.header.stamp, pose.header.frame_id = stamp, "left_base_link"
                pose.child_frame_id = (
                    f"{side}_ee_mount"
                    if args.mounting_mode == "wrist"
                    else "right_ee_mount"
                )
                pose.transform.translation.x = 0.2 if side == "left" else 0.201
                pose.transform.translation.y = (
                    0.8 if args.mounting_mode == "wrist" and side == "right" else -0.3
                )
                pose.transform.translation.z = 0.7
                pose.transform.rotation.w = 1.0
                tf.sendTransform(pose)
            sent[side] = image, info
        spin(0.03)
        for _ in range(3):
            for side, (image, info) in sent.items():
                images[side].publish(image)
                infos[side].publish(info)
            spin(0.02)
        wait(
            lambda: all(
                s in capture.latest
                and capture.latest[s][0].header.stamp == image.header.stamp
                for s, (image, _) in sent.items()
            )
        )
        return sent

    try:
        wait(
            lambda: (
                trigger.service_is_ready()
                and save.service_is_ready()
                and all(
                    p.get_subscription_count()
                    for p in [*images.values(), *infos.values()]
                )
            )
        )
        rejected = {}
        rejected["no_images"] = call(trigger).success
        send(sides=("left",), with_tf=False)
        rejected["missing_camera_or_tf"] = call(trigger).success
        send(with_tf=False)
        rejected["missing_tf"] = call(trigger).success
        if args.mounting_mode == "wrist":
            send(tf_sides=("left",))
            rejected["missing_right_wrist_tf"] = call(trigger).success
            assert not capture.pairs
        sent = send()
        result = call(trigger)
        assert result.success, result.message
        assert len(capture.pairs) == 1
        for side, (image, info) in sent.items():
            row = capture.pairs[0]["cameras"][side]
            assert (
                row["image_stamp_ns"]
                == image.header.stamp.sec * 1_000_000_000 + image.header.stamp.nanosec
            )
            pose = yaml.safe_load(Path(row["files"]["pose"]["path"]).read_text())
            np.testing.assert_allclose(
                [pose["x"], pose["y"], pose["z"]],
                [
                    0.2 if side == "left" else 0.201,
                    0.8 if args.mounting_mode == "wrist" and side == "right" else -0.3,
                    0.7,
                ],
                atol=1e-12,
            )
            assert row["calibration"]["pose_parent_frame"] == "left_base_link"
            assert row["calibration"]["pose_child_frame"] == (
                f"{side}_ee_mount"
                if args.mounting_mode == "wrist"
                else "right_ee_mount"
            )
            k = np.asarray(info.k).reshape(3, 3)
            expected = cv2.undistort(pixels[side], k, np.asarray(info.d), None, k)
            np.testing.assert_array_equal(
                cv2.imread(row["files"]["image"]["path"]), expected
            )
        rejected["duplicate"] = call(trigger).success
        spin(0.55)
        rejected["stale"] = call(trigger).success
        send(blank_right=True)
        rejected["one_sided_no_board"] = call(trigger).success
        send(skew=True)
        rejected["excessive_skew"] = call(trigger).success
        original = official.save_cb

        def fail_right(state, request, response):
            if Path(state.parent_path).name == "right":
                response.success, response.message = False, "injected storage failure"
                return response
            return original(state, request, response)

        official.save_cb = fail_right
        try:
            send()
            rejected["one_sided_save_failure"] = call(trigger).success
        finally:
            official.save_cb = original
        assert len(capture.pairs) == 1
        send()
        assert call(trigger).success
        assert len(capture.pairs) == 2
        result = call(save)
        assert result.success, result.message
        exported = Path(result.message)
        for side in ("left", "right"):
            data = yaml.safe_load((exported / side / "cal_data.yaml").read_text())[
                "data"
            ]
            assert len(data) == 2
            context = json.loads(
                (exported / side / "calibration_context.json").read_text()
            )
            assert context["static_camera"] is (args.mounting_mode == "static")
            assert context["camera_mount_frame"] == (
                f"{side}_ee_mount"
                if args.mounting_mode == "wrist"
                else "left_base_link"
            )
            for index, entry in enumerate(data):
                actual = yaml.safe_load((exported / side / entry["pose"]).read_text())
                assert actual == capture.pairs[index]["cameras"][side]["T_base_mount"]
        assert len(json.loads((exported / "pairs.json").read_text())["pairs"]) == 2
        assert not any(rejected.values()), rejected
        assert all(previews.values())
        assert not any(
            name.startswith(("/crx5ia/", "/sharpa/"))
            for name, _ in node.get_topic_names_and_types()
        )
        report = {
            "kind": "synthetic_ros_official_collector_not_physical_calibration",
            "verified_pairs": 2,
            "mounting_mode": args.mounting_mode,
            "exported_directory": str(exported),
            "rejected": rejected,
            "actual_collector_source": str(args.collector_script)
            if args.collector_script
            else "installed_1.2.0",
            "per_camera_image_time_tf_verified": True,
            "saved_images_pixel_equal": True,
            "both_previews_received": True,
            "robot_commands": False,
        }
        (args.output / "validation.json").write_text(
            json.dumps(report, indent=2) + "\n"
        )
        print(json.dumps(report, indent=2))
    finally:
        del subscriptions
        executor.shutdown()
        capture.destroy_node()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
