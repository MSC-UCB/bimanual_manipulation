"""Calibration composition and discovery checks without hardware drivers."""

import importlib.util
import os
import subprocess
import sys
from pathlib import Path
from unittest.mock import Mock

import pytest
from launch.actions import DeclareLaunchArgument

from launch import LaunchContext

ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture
def entry():
    spec = importlib.util.spec_from_file_location(
        "calibration_launch_under_test",
        ROOT / "launch/dual_camera_calibration.launch.py",
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_default_keeps_existing_external_feedback_workflow(entry, monkeypatch):
    guard = Mock(side_effect=AssertionError("No discovery or driver by default"))
    monkeypatch.setattr(entry, "_require_crx_stopped", guard)
    assert entry._crx_bringup(LaunchContext()) == []
    guard.assert_not_called()
    arguments = {
        item.name: item
        for item in entry.generate_launch_description().entities
        if isinstance(item, DeclareLaunchArgument)
    }
    assert "start_crx" in arguments
    assert arguments["start_crx"].default_value[0].perform(LaunchContext()) == "false"


@pytest.mark.parametrize("custom_ips", [False, True])
def test_requested_bringup_fixes_real_readonly_and_isolates_arguments(
    entry, monkeypatch, custom_ips
):
    guard = Mock()
    monkeypatch.setattr(entry, "_require_crx_stopped", guard)
    monkeypatch.setattr(
        entry, "get_package_share_directory", lambda name: "/fixture/" + name
    )
    monkeypatch.setattr(entry, "PythonLaunchDescriptionSource", lambda path: path)
    monkeypatch.setattr(
        entry,
        "IncludeLaunchDescription",
        lambda source, launch_arguments: {
            "source": source,
            "arguments": dict(launch_arguments),
        },
    )
    monkeypatch.setattr(entry, "GroupAction", lambda **kwargs: kwargs)
    context = LaunchContext()
    context.launch_configurations.update(
        start_crx="true", mock="true", read_only="false", rviz="true"
    )
    if custom_ips:
        context.launch_configurations.update(
            left_robot_ip="192.0.2.1", right_robot_ip="192.0.2.2"
        )
    actions = entry._crx_bringup(context)
    guard.assert_called_once_with()
    assert len(actions) == 1 and actions[0]["scoped"] and not actions[0]["forwarding"]
    included = actions[0]["actions"][0]
    assert included["source"] == "/fixture/dual_crx_control/launch/dual_arm.launch.py"
    expected = {"mock": "false", "read_only": "true", "rviz": "false"}
    if custom_ips:
        expected.update(left_robot_ip="192.0.2.1", right_robot_ip="192.0.2.2")
    assert included["arguments"] == expected


def test_duplicate_owner_blocks_before_include(entry, monkeypatch):
    def conflict():
        raise RuntimeError("Existing owner; use start_crx:=false")

    monkeypatch.setattr(entry, "_require_crx_stopped", conflict)
    include = Mock(side_effect=AssertionError("Must not create duplicate bringup"))
    monkeypatch.setattr(entry, "IncludeLaunchDescription", include)
    context = LaunchContext()
    context.launch_configurations["start_crx"] = "true"
    with pytest.raises(RuntimeError, match="start_crx:=false"):
        entry._crx_bringup(context)
    include.assert_not_called()


@pytest.mark.parametrize(
    "nodes, conflict",
    [
        ([("controller_manager", "/crx5ia/left")], True),
        ([("dual_crx_robot_state_publisher", "/crx5ia")], True),
        ([("robot_state_publisher", "/bimanual")], True),
        ([("wrist_left", "/camera"), ("dual_camera_calibration", "/")], False),
    ],
)
def test_discovery_checks_only_graph_and_cleans_up(entry, monkeypatch, nodes, conflict):
    import rclpy
    import rclpy.context
    import rclpy.executors

    context = object()
    executor = Mock()
    make_executor = Mock(return_value=executor)
    monkeypatch.setattr(rclpy.executors, "SingleThreadedExecutor", make_executor)
    node = Mock()
    node.get_node_names_and_namespaces.return_value = nodes
    monkeypatch.setattr(rclpy.context, "Context", lambda: context)
    initialize, shutdown, spin, create = Mock(), Mock(), Mock(), Mock(return_value=node)
    monkeypatch.setattr(rclpy, "init", initialize)
    monkeypatch.setattr(rclpy, "shutdown", shutdown)
    monkeypatch.setattr(rclpy, "spin_once", spin)
    monkeypatch.setattr(rclpy, "create_node", create)
    if conflict:
        with pytest.raises(RuntimeError, match="start_crx:=false"):
            entry._require_crx_stopped()
    else:
        entry._require_crx_stopped()
    initialize.assert_called_once_with(args=[], context=context)
    assert create.call_args.kwargs["enable_rosout"] is False
    assert create.call_args.kwargs["start_parameter_services"] is False
    node.create_publisher.assert_not_called()
    node.create_client.assert_not_called()
    make_executor.assert_called_once_with(context=context)
    executor.add_node.assert_called_once_with(node)
    executor.spin_once.assert_called_with(timeout_sec=0.1)
    executor.shutdown.assert_called_once_with()
    spin.assert_not_called()
    node.destroy_node.assert_called_once_with()
    shutdown.assert_called_once_with(context=context)


def test_existing_session_rejected_before_driver_discovery(
    entry, monkeypatch, tmp_path
):
    guard = Mock(side_effect=AssertionError("No driver setup for invalid session"))
    monkeypatch.setattr(entry, "_require_crx_stopped", guard)
    context = LaunchContext()
    context.launch_configurations.update(
        target_config=str(ROOT / "config/fixed_camera_charuco.yaml"),
        save_path=str(tmp_path),
        start_crx="true",
    )
    with pytest.raises(ValueError, match="new session"):
        entry._collection(context)
    guard.assert_not_called()


def test_cameras_default_reuses_external_images(entry, monkeypatch):
    validate = Mock(side_effect=AssertionError("No camera setup by default"))
    monkeypatch.setattr(entry, "load_camera_config", validate)
    assert entry._camera_bringup(LaunchContext()) == []
    validate.assert_not_called()


@pytest.mark.parametrize("custom_config", [False, True])
def test_camera_include_isolates_roles_and_preserves_config(
    entry, monkeypatch, tmp_path, custom_config
):
    monkeypatch.setattr(
        entry, "get_package_share_directory", lambda name: "/fixture/" + name
    )
    validate = Mock()
    monkeypatch.setattr(entry, "load_camera_config", validate)
    monkeypatch.setattr(entry, "PythonLaunchDescriptionSource", lambda path: path)
    monkeypatch.setattr(
        entry,
        "IncludeLaunchDescription",
        lambda source, launch_arguments: {
            "source": source,
            "arguments": dict(launch_arguments),
        },
    )
    monkeypatch.setattr(entry, "GroupAction", lambda **kwargs: kwargs)
    context = LaunchContext()
    context.launch_configurations.update(
        start_cameras="true", enable_wrist_camera="false", enable_fix_camera="true"
    )
    config = (
        tmp_path / "my_cameras.yaml"
        if custom_config
        else Path("/fixture/bimanual_manipulation/config/cameras.yaml")
    )
    if custom_config:
        context.launch_configurations["camera_config"] = str(config)
    actions = entry._camera_bringup(context)
    validate.assert_called_once_with(config, ("wrist_left", "wrist_right"))
    assert len(actions) == 1 and actions[0]["scoped"] and not actions[0]["forwarding"]
    included = actions[0]["actions"][0]
    assert (
        included["source"] == "/fixture/bimanual_manipulation/launch/cameras.launch.py"
    )
    assert included["arguments"] == {
        "enable_wrist_camera": "true",
        "enable_fix_camera": "false",
        "camera_config": str(config),
    }


def configured_context(entry, tmp_path):
    context = LaunchContext()
    for action in entry.generate_launch_description().entities:
        if (
            isinstance(action, DeclareLaunchArgument)
            and action.default_value is not None
        ):
            action.execute(context)
    context.launch_configurations.update(
        target_config=str(ROOT / "config/fixed_camera_charuco.yaml"),
        save_path=str(tmp_path / "new_session"),
        mounting_mode="wrist",
        start_cameras="true",
        start_crx="true",
    )
    return context


def test_invalid_camera_config_prevents_crx_setup(entry, monkeypatch, tmp_path):
    context = configured_context(entry, tmp_path)
    config = tmp_path / "bad_cameras.yaml"
    config.write_text(
        'wrist_left: {serial_no: "123"}\nwrist_right: {serial_no: "123"}\n'
    )
    context.launch_configurations["camera_config"] = str(config)
    crx = Mock(
        side_effect=AssertionError("Invalid camera config must stop all startup")
    )
    monkeypatch.setattr(entry, "_crx_bringup", crx)
    with pytest.raises(ValueError, match="duplicate serial_no"):
        entry._collection(context)
    crx.assert_not_called()


def test_combined_collection_contains_both_bringups_and_rviz(
    entry, monkeypatch, tmp_path
):
    context = configured_context(entry, tmp_path)
    cameras, crx = object(), object()
    monkeypatch.setattr(entry, "_camera_bringup", lambda context: [cameras])
    monkeypatch.setattr(entry, "_crx_bringup", lambda context: [crx])
    monkeypatch.setattr(entry, "Node", lambda **kwargs: kwargs)
    actions = entry._collection(context)
    assert actions[:2] == [cameras, crx]
    assert actions[2]["executable"] == "dual_camera_calibration"
    assert actions[2]["parameters"][0]["mounting_mode"] == "wrist"
    assert actions[3]["executable"] == "rviz2"
    assert actions[3]["arguments"][-1] == "left_base_link"


def test_preflight_with_real_ros_and_uninitialized_default_context(tmp_path):
    # A fresh interpreter reproduces ros2 launch: only the private context is
    # initialized. In-process mocks (or other tests calling rclpy.init) hide this bug.
    script = """
import importlib.util
import sys
import rclpy
from rclpy.utilities import get_default_context
spec = importlib.util.spec_from_file_location("calibration_entry", sys.argv[1])
entry = importlib.util.module_from_spec(spec)
spec.loader.exec_module(entry)
assert not get_default_context().ok()
entry._require_crx_stopped()
entry._require_crx_stopped()
assert not get_default_context().ok()
print("private-context preflight passed twice")
"""
    env = os.environ.copy()
    env.update(
        ROS_DOMAIN_ID="198",
        ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST",
        ROS_LOG_DIR=str(tmp_path / "ros_logs"),
    )
    result = subprocess.run(
        [
            sys.executable,
            "-c",
            script,
            str(ROOT / "launch/dual_camera_calibration.launch.py"),
        ],
        env=env,
        check=False,
        capture_output=True,
        text=True,
        timeout=20,
    )
    assert result.returncode == 0, result.stdout + result.stderr
    assert "private-context preflight passed twice" in result.stdout
    assert "Exception ignored" not in result.stderr
