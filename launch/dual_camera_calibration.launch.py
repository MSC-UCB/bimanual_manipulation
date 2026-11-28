"""Capture two cameras with optional wrist-camera and read-only CRX bringup."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.conditions import UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from bimanual_manipulation.cameras import load_camera_config
from launch import LaunchDescription


def _require_crx_stopped():
    """Reject observable duplicate CRX/robot-TF owners in the current ROS domain.

    This is a bounded discovery check, not a lock against simultaneous launches
    or drivers in another domain. It creates no command publishers or clients.
    """
    import time

    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor

    ros_context = Context()
    rclpy.init(args=[], context=ros_context)
    node = None
    executor = None
    try:
        executor = SingleThreadedExecutor(context=ros_context)
        node = rclpy.create_node(
            "calibration_crx_start_check",
            context=ros_context,
            enable_rosout=False,
            start_parameter_services=False,
        )
        executor.add_node(node)
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.1)
            conflicts = sorted(
                f"{namespace.rstrip('/')}/{name}"
                for name, namespace in node.get_node_names_and_namespaces()
                if namespace == "/crx5ia"
                or namespace.startswith("/crx5ia/")
                or (
                    namespace == "/bimanual"
                    and name in ("robot_state_publisher", "joint_state_merger")
                )
            )
            if conflicts:
                raise RuntimeError(
                    "CRX/robot TF nodes already exist: "
                    + ", ".join(conflicts)
                    + ". Use start_crx:=false to reuse existing feedback; no second driver was started."
                )
    finally:
        if executor is not None:
            executor.shutdown()
        if node is not None:
            node.destroy_node()
        rclpy.shutdown(context=ros_context)


def _crx_bringup(context):
    """Include the maintained arm-only stack with read-only flags fixed locally."""
    if LaunchConfiguration("start_crx", default="false").perform(context) != "true":
        return []
    _require_crx_stopped()
    share = Path(get_package_share_directory("dual_crx_control"))
    arguments = {"mock": "false", "read_only": "true", "rviz": "false"}
    for side in ("left", "right"):
        key = f"{side}_robot_ip"
        value = LaunchConfiguration(key, default="").perform(context)
        if value:
            arguments[key] = value
    # Isolate the included driver's arguments from the collector and parent launch.
    return [
        GroupAction(
            scoped=True,
            forwarding=False,
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        str(share / "launch/dual_arm.launch.py")
                    ),
                    launch_arguments=arguments.items(),
                ),
            ],
        )
    ]


def _camera_bringup(context):
    """Reuse the camera launcher, validating both wrist roles before any startup."""
    if LaunchConfiguration("start_cameras", default="false").perform(context) != "true":
        return []
    own = Path(get_package_share_directory("bimanual_manipulation"))
    config = LaunchConfiguration("camera_config", default="").perform(context)
    config_path = (
        Path(config).expanduser().resolve() if config else own / "config/cameras.yaml"
    )
    load_camera_config(config_path, ("wrist_left", "wrist_right"))
    # Resolve the dependency now so a missing camera package cannot start the robot first.
    get_package_share_directory("realsense2_camera")
    return [
        GroupAction(
            scoped=True,
            forwarding=False,
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        str(own / "launch/cameras.launch.py")
                    ),
                    launch_arguments={
                        "enable_wrist_camera": "true",
                        "enable_fix_camera": "false",
                        "camera_config": str(config_path),
                    }.items(),
                ),
            ],
        )
    ]


def _collection(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    target = Path(value("target_config")).expanduser().resolve()
    if not target.is_file():
        raise ValueError("target_config must be the measured ChArUco board YAML")
    if Path(value("save_path")).expanduser().exists():
        raise ValueError(
            "save_path must be a new session directory; existing captures are preserved"
        )
    settings = {
        name: value(name)
        for name in (
            "save_path",
            "mounting_mode",
            "reference_frame",
            "left_camera_mount_frame",
            "right_camera_mount_frame",
            "camera_mount_frame",
            "target_mount_frame",
            "left_image_topic",
            "left_camera_info_topic",
            "left_camera_frame",
            "right_image_topic",
            "right_camera_info_topic",
            "right_camera_frame",
        )
    }
    settings.update(
        target_config=str(target),
        max_image_age=float(value("max_image_age")),
        max_pair_skew_s=float(value("max_pair_skew_s")),
        tf_wait_timeout=float(value("tf_wait_timeout")),
    )
    wrist = settings["mounting_mode"] == "wrist"
    reference = settings["reference_frame"] if wrist else settings["camera_mount_frame"]
    own = Path(get_package_share_directory("bimanual_manipulation"))
    return [
        *_camera_bringup(context),
        *_crx_bringup(context),
        Node(
            package="bimanual_manipulation",
            executable="dual_camera_calibration",
            name="dual_camera_calibration",
            output="screen",
            parameters=[settings],
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="dual_camera_calibration_rviz",
            arguments=[
                "-d",
                str(own / "rviz/dual_camera_calibration.rviz"),
                "-f",
                reference,
            ],
            parameters=[
                {
                    "camera_frame": settings["left_camera_frame"],
                    "camera_mount_frame": settings["left_camera_mount_frame"]
                    if wrist
                    else settings["camera_mount_frame"],
                    "target_mount_frame": reference
                    if wrist
                    else settings["target_mount_frame"],
                    "target_frame": "dual_camera_calibration_board",
                }
            ],
            remappings=[
                ("trigger", "/dual_camera_calibration/trigger"),
                ("save", "/dual_camera_calibration/save"),
            ],
            condition=UnlessCondition(LaunchConfiguration("headless")),
        ),
    ]


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument(
            "start_cameras",
            default_value="false",
            choices=["true", "false"],
            description="Start both wrist cameras; false reuses existing image topics",
        ),
        DeclareLaunchArgument(
            "camera_config",
            default_value="",
            description="Wrist camera serial/config YAML; blank uses installed config/cameras.yaml",
        ),
        DeclareLaunchArgument(
            "start_crx",
            default_value="false",
            choices=["true", "false"],
            description="Start both physical CRX arms with read_only=true; false reuses existing feedback/TF",
        ),
        DeclareLaunchArgument(
            "left_robot_ip",
            default_value="",
            description="Optional override of the CRX launch IP",
        ),
        DeclareLaunchArgument(
            "right_robot_ip",
            default_value="",
            description="Optional override of the CRX launch IP",
        ),
        DeclareLaunchArgument(
            "target_config", description="Measured ChArUco board YAML"
        ),
        DeclareLaunchArgument("save_path", description="New, unused session directory"),
        DeclareLaunchArgument(
            "mounting_mode", default_value="static", choices=["static", "wrist"]
        ),
        DeclareLaunchArgument(
            "reference_frame",
            default_value="left_base_link",
            description="Wrist mode: stationary reference for the board",
        ),
        DeclareLaunchArgument("camera_mount_frame", default_value="left_base_link"),
        DeclareLaunchArgument("target_mount_frame", default_value="right_ee_mount"),
        DeclareLaunchArgument("max_image_age", default_value="0.5"),
        DeclareLaunchArgument("max_pair_skew_s", default_value="0.1"),
        DeclareLaunchArgument(
            "tf_wait_timeout",
            default_value="0.25",
            description="Seconds to wait for TF at each captured image timestamp",
        ),
        DeclareLaunchArgument(
            "headless", default_value="false", choices=["true", "false"]
        ),
    ]
    for side in ("left", "right"):
        for suffix, default in (
            ("image_topic", f"/camera/wrist_{side}/color/image_raw"),
            ("camera_info_topic", f"/camera/wrist_{side}/color/camera_info"),
            ("camera_frame", f"wrist_{side}_color_optical_frame"),
            ("camera_mount_frame", f"{side}_ee_mount"),
        ):
            arguments.append(
                DeclareLaunchArgument(f"{side}_{suffix}", default_value=default)
            )
    return LaunchDescription([*arguments, OpaqueFunction(function=_collection)])
