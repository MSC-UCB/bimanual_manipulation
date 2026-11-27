"""Capture two fixed or wrist cameras at each stopped robot pose; no drivers or motion."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from launch import LaunchDescription


def _collection(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    target = Path(value("target_config")).expanduser().resolve()
    if not target.is_file():
        raise ValueError("target_config must be the measured ChArUco board YAML")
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
    )
    wrist = settings["mounting_mode"] == "wrist"
    reference = settings["reference_frame"] if wrist else settings["camera_mount_frame"]
    own = Path(get_package_share_directory("bimanual_manipulation"))
    return [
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
