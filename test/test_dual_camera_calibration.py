"""Paired persistence and rejection contracts; fixtures are not physical calibration."""

import importlib.util
import json
from copy import deepcopy
from pathlib import Path

import cv2
import numpy as np
import pytest
import rclpy
import yaml
from geometry_msgs.msg import TransformStamped
from rclpy.parameter import Parameter
from sensor_msgs.msg import CameraInfo
from std_srvs.srv import Trigger

from bimanual_manipulation.dual_camera_calibration import (
    POSE_FIELDS,
    DualCameraCalibration,
)

ROOT = Path(__file__).resolve().parents[1]


class CollectorFixture:
    """Fault-injectable disk fixture; official callbacks are tested by the ROS harness."""

    @staticmethod
    def img_cb(state, image):
        state.images.append(state.cvb.imgmsg_to_cv2(image, "bgr8"))
        state.poses.append(
            state.buffer.lookup_transform(
                state.base_frame,
                state.tool_frame,
                rclpy.time.Time.from_msg(image.header.stamp),
            )
        )

    @staticmethod
    def save_cb(state, request, response):
        directory = Path(state.parent_path) / "saved"
        (directory / "images").mkdir(parents=True)
        (directory / "poses").mkdir()
        cv2.imwrite(str(directory / "images/0000.png"), state.images[0])
        from bimanual_manipulation.dual_camera_calibration import pose_values

        (directory / "poses/0000.yaml").write_text(
            yaml.safe_dump(dict(zip(POSE_FIELDS, pose_values(state.poses[0]))))
        )
        (directory / "cal_data.yaml").write_text(
            yaml.safe_dump(
                {"data": [{"image": "images/0000.png", "pose": "poses/0000.yaml"}]}
            )
        )
        response.success, response.message = True, str(directory)
        return response


@pytest.fixture(scope="module", autouse=True)
def ros_context():
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture(params=["static", "wrist"])
def capture(tmp_path, request):
    node = DualCameraCalibration(
        collector_class=CollectorFixture,
        parameter_overrides=[
            Parameter(
                "target_config", value=str(ROOT / "config/fixed_camera_charuco.yaml")
            ),
            Parameter("save_path", value=str(tmp_path / "session")),
            *(
                [
                    Parameter("mounting_mode", value="wrist"),
                    Parameter("reference_frame", value="test_base"),
                    Parameter("left_camera_mount_frame", value="test_left_mount"),
                    Parameter("right_camera_mount_frame", value="test_right_mount"),
                ]
                if request.param == "wrist"
                else []
            ),
        ],
    )

    def lookup(base, mount, stamp, timeout=None):
        assert base == ("test_base" if request.param == "wrist" else "left_base_link")
        assert mount in (
            ("test_left_mount", "test_right_mount")
            if request.param == "wrist"
            else ("right_ee_mount",)
        )
        pose = TransformStamped()
        pose.header.frame_id, pose.child_frame_id = base, mount
        pose.header.stamp = stamp.to_msg()
        pose.transform.translation.x = stamp.nanoseconds / 1e9
        pose.transform.translation.y = 0.2 if mount == "test_left_mount" else -0.4
        pose.transform.rotation.w = 1.0
        return pose

    node.buffer.lookup_transform = lookup
    yield node
    node.destroy_node()


def feed(node, side, *, age=0.05, blank=False):
    pixels = cv2.cvtColor(node.board.draw((500, 700)), cv2.COLOR_GRAY2BGR)
    if blank:
        pixels[:] = 255
    if side == "right":
        pixels = cv2.copyMakeBorder(
            pixels, 10, 10, 10, 10, cv2.BORDER_CONSTANT, value=(255, 255, 255)
        )
    image = node.bridge.cv2_to_imgmsg(pixels, "bgr8")
    image.header.frame_id = node.settings[f"{side}_camera_frame"]
    image.header.stamp = (
        node.get_clock().now() - rclpy.duration.Duration(seconds=age)
    ).to_msg()
    info = CameraInfo()
    info.header = deepcopy(image.header)
    info.width, info.height = image.width, image.height
    info.k = [600.0, 0.0, image.width / 2, 0.0, 600.0, image.height / 2, 0.0, 0.0, 1.0]
    info.d, info.distortion_model = [0.0] * 5, "plumb_bob"
    node.receive(side, image, info)
    return image, info


def call(node):
    return node.capture(Trigger.Request(), Trigger.Response())


def test_pair_has_two_verified_files_and_image_time_poses(capture):
    left, _ = feed(capture, "left")
    right, _ = feed(capture, "right")
    response = call(capture)
    assert response.success, response.message
    pairs = json.loads((capture.root / "pairs.json").read_text())["pairs"]
    assert len(pairs) == 1
    for side, image in (("left", left), ("right", right)):
        row = pairs[0]["cameras"][side]
        stamp = image.header.stamp.sec * 1_000_000_000 + image.header.stamp.nanosec
        assert row["image_stamp_ns"] == stamp
        pose = yaml.safe_load(Path(row["files"]["pose"]["path"]).read_text())
        assert pose["x"] == stamp / 1e9
        wrist = capture.settings["mounting_mode"] == "wrist"
        assert pose["y"] == (0.2 if wrist and side == "left" else -0.4)
        geometry = row["calibration"]
        assert geometry["static_camera"] is (not wrist)
        assert geometry["pose_parent_frame"] == (
            "test_base" if wrist else "left_base_link"
        )
        assert geometry["pose_child_frame"] == (
            f"test_{side}_mount" if wrist else "right_ee_mount"
        )
        assert geometry["camera_mount_frame"] == (
            f"test_{side}_mount" if wrist else "left_base_link"
        )
        assert geometry["target_mount_frame"] == (
            "test_base" if wrist else "right_ee_mount"
        )
        np.testing.assert_array_equal(
            cv2.imread(row["files"]["image"]["path"]),
            capture.bridge.imgmsg_to_cv2(image, "bgr8"),
        )
    assert not call(capture).success
    exported = capture.save(Trigger.Request(), Trigger.Response())
    assert exported.success, exported.message
    for side in ("left", "right"):
        data = yaml.safe_load(
            (Path(exported.message) / side / "cal_data.yaml").read_text()
        )["data"]
        assert data == [{"image": "images/0000.png", "pose": "poses/0000.yaml"}]
        context = json.loads(
            (Path(exported.message) / side / "calibration_context.json").read_text()
        )
        assert context["static_camera"] is (
            capture.settings["mounting_mode"] == "static"
        )
        assert (
            context["pose_child_frame"]
            == pairs[0]["cameras"][side]["calibration"]["pose_child_frame"]
        )
        assert (
            yaml.safe_load(
                (Path(exported.message) / side / data[0]["pose"]).read_text()
            )
            == pairs[0]["cameras"][side]["T_base_mount"]
        )
    assert (
        json.loads((Path(exported.message) / "pairs.json").read_text())["pairs"]
        == pairs
    )


@pytest.mark.parametrize(
    "fault",
    ["missing", "stale", "skew", "no_board", "no_tf", "wrong_frame", "unmatched_info"],
)
def test_preflight_failure_never_collects_one_side(capture, monkeypatch, fault):
    feed(capture, "left", age=0.3 if fault == "skew" else 0.05)
    if fault != "missing":
        image, info = feed(
            capture,
            "right",
            age=1 if fault == "stale" else 0.05,
            blank=fault == "no_board",
        )
        if fault == "wrong_frame":
            image.header.frame_id = "wrong"
        elif fault == "unmatched_info":
            info.header.stamp.nanosec += 1
        elif fault == "no_tf":

            def missing(*args, **kwargs):
                raise RuntimeError("missing TF")

            capture.buffer.lookup_transform = missing

    def forbidden(*args):
        raise AssertionError(
            "Official collector must not run before both preflights pass"
        )

    monkeypatch.setattr(CollectorFixture, "img_cb", forbidden)
    result = call(capture)
    assert not result.success
    assert "Official collector must not run" not in result.message
    assert not capture.pairs
    assert not list(capture.root.glob("captures/*/*/saved"))


@pytest.mark.parametrize(
    "fault", ["no_append", "save_failure", "missing_png", "bad_pose"]
)
def test_one_sided_failure_is_excluded_and_next_pair_recovers(
    capture, monkeypatch, fault
):
    feed(capture, "left")
    feed(capture, "right")
    original_save, original_image = CollectorFixture.save_cb, CollectorFixture.img_cb

    def image(state, message):
        if fault == "no_append" and Path(state.parent_path).name == "right":
            return
        original_image(state, message)

    def save(state, request, response):
        if Path(state.parent_path).name == "right":
            if fault == "save_failure":
                response.success, response.message = False, "injected disk failure"
                return response
            response = original_save(state, request, response)
            if fault == "missing_png":
                (Path(response.message) / "images/0000.png").unlink()
            if fault == "bad_pose":
                (Path(response.message) / "poses/0000.yaml").write_text(
                    yaml.safe_dump(dict.fromkeys(POSE_FIELDS, 0.0))
                )
            return response
        return original_save(state, request, response)

    with monkeypatch.context() as change:
        change.setattr(CollectorFixture, "img_cb", image)
        change.setattr(CollectorFixture, "save_cb", save)
        assert not call(capture).success
    assert not capture.pairs
    rejected = json.loads((capture.root / "captures/0001/pair.json").read_text())
    assert rejected["status"] == "rejected"
    assert "files" in rejected["cameras"]["left"]
    assert not capture.save(Trigger.Request(), Trigger.Response()).success
    feed(capture, "left")
    feed(capture, "right")
    assert call(capture).success
    assert len(capture.pairs) == 1
    assert capture.pairs[0]["attempt"] == 2
    exported = capture.save(Trigger.Request(), Trigger.Response())
    assert exported.success
    assert (
        len(json.loads((Path(exported.message) / "pairs.json").read_text())["pairs"])
        == 1
    )


def test_changed_intrinsics_and_corrupt_files_cannot_export(capture):
    feed(capture, "left")
    feed(capture, "right")
    assert call(capture).success
    _image, info = feed(capture, "left")
    info.k[0] = 900.0
    feed(capture, "right")
    result = call(capture)
    assert not result.success and "CameraInfo changed" in result.message
    Path(capture.pairs[0]["cameras"]["right"]["files"]["pose"]["path"]).write_text(
        "corrupted"
    )
    result = capture.save(Trigger.Request(), Trigger.Response())
    assert not result.success and "changed" in result.message
    assert not (capture.root / "latest_export.json").exists()


@pytest.mark.parametrize("mode", ["static", "wrist"])
def test_launch_starts_one_paired_owner_and_no_hardware_drivers(
    monkeypatch, tmp_path, mode
):
    spec = importlib.util.spec_from_file_location(
        "paired_launch", ROOT / "launch/dual_camera_calibration.launch.py"
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    assert module.generate_launch_description()
    calls = []
    monkeypatch.setattr(module, "get_package_share_directory", lambda _: str(ROOT))
    monkeypatch.setattr(module, "Node", lambda **kwargs: calls.append(kwargs) or kwargs)
    from launch import LaunchContext

    context = LaunchContext()
    context.launch_configurations.update(
        dict(
            target_config=str(ROOT / "config/fixed_camera_charuco.yaml"),
            save_path=str(tmp_path / "new"),
            mounting_mode=mode,
            reference_frame="test_base",
            left_camera_mount_frame="test_left_mount",
            right_camera_mount_frame="test_right_mount",
            camera_mount_frame="left_base_link",
            target_mount_frame="right_ee_mount",
            max_image_age=".5",
            max_pair_skew_s=".1",
            tf_wait_timeout=".25",
            headless="true",
            **{
                f"{s}_{key}": f"/custom/{s}/{key}"
                for s in ("left", "right")
                for key in ("image_topic", "camera_info_topic", "camera_frame")
            },
        )
    )
    module._collection(context)
    assert [row["package"] for row in calls] == ["bimanual_manipulation", "rviz2"]
    assert calls[0]["executable"] == "dual_camera_calibration"
    assert calls[0]["parameters"][0]["right_image_topic"] == "/custom/right/image_topic"
    assert dict(calls[1]["remappings"])["trigger"] == "/dual_camera_calibration/trigger"

    settings = calls[0]["parameters"][0]
    assert settings["mounting_mode"] == mode
    assert settings["left_camera_mount_frame"] == "test_left_mount"
    assert settings["right_camera_mount_frame"] == "test_right_mount"
    assert calls[1]["arguments"][-1] == (
        "test_base" if mode == "wrist" else "left_base_link"
    )
    panel = calls[1]["parameters"][0]
    assert panel["camera_mount_frame"] == (
        "test_left_mount" if mode == "wrist" else "left_base_link"
    )
    assert panel["target_mount_frame"] == (
        "test_base" if mode == "wrist" else "right_ee_mount"
    )


@pytest.mark.parametrize("deliver_tf", [True, False])
def test_trigger_waits_for_delayed_tf_and_preserves_image_time(capture, deliver_tf):
    import time
    from threading import Event

    from rclpy.duration import Duration
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.time import Time
    from tf2_ros import TransformBroadcaster

    # Use real DDS TF reception and a real service callback, not the fixture lookup.
    del capture.buffer.lookup_transform
    lookup = capture.buffer.lookup_transform
    entered = Event()

    def observe_lookup(*args, **kwargs):
        entered.set()
        return lookup(*args, **kwargs)

    capture.buffer.lookup_transform = observe_lookup
    sender = rclpy.create_node("delayed_calibration_tf_test")
    broadcaster = TransformBroadcaster(sender)
    client = sender.create_client(Trigger, "/dual_camera_calibration/trigger")
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(capture)
    executor.add_node(sender)

    def until(predicate, timeout=3):
        deadline = time.monotonic() + timeout
        while not predicate():
            assert time.monotonic() < deadline, "Timed out in delayed TF test"
            executor.spin_once(timeout_sec=0.005)

    try:
        until(
            lambda: (
                client.service_is_ready()
                and broadcaster.pub_tf.get_subscription_count() > 0
            )
        )
        images = {side: feed(capture, side)[0] for side in ("left", "right")}
        stamps = {
            side: Time.from_msg(image.header.stamp).nanoseconds
            for side, image in images.items()
        }
        origin = min(stamps.values()) - 20_000_000
        end = max(stamps.values()) + 20_000_000
        delayed = []
        for geometry in capture.geometry.values():
            pose = TransformStamped()
            pose.header.frame_id = geometry["pose_parent_frame"]
            pose.child_frame_id = geometry["pose_child_frame"]
            pose.header.stamp = Time(nanoseconds=origin).to_msg()
            pose.transform.rotation.w = 1.0
            capture.buffer.set_transform(pose, "test")
            pose = deepcopy(pose)
            pose.header.stamp = Time(nanoseconds=end).to_msg()
            pose.transform.translation.x = (end - origin) / 1e9
            delayed.append(pose)
        started = time.monotonic()
        future = client.call_async(Trigger.Request())
        until(entered.is_set)
        # Publish only after capture has entered the otherwise-failing TF lookup.
        if deliver_tf:
            broadcaster.sendTransform(delayed)
        until(future.done)
        result = future.result()
        assert result.success is deliver_tf, result.message
        if deliver_tf:
            for side in images:
                row = capture.pairs[0]["cameras"][side]
                assert row["image_stamp_ns"] == stamps[side]
                assert row["T_base_mount"]["x"] == pytest.approx(
                    (stamps[side] - origin) / 1e9
                )
                assert row["T_base_mount"]["x"] < (end - origin) / 1e9
        else:
            assert "extrapolation" in result.message
            assert not capture.pairs
            assert (
                time.monotonic() - started
                >= Duration(seconds=capture.settings["tf_wait_timeout"]).nanoseconds
                / 1e9
            )
            assert not list(capture.root.glob("captures/*/*/saved"))
    finally:
        executor.shutdown()
        sender.destroy_node()
