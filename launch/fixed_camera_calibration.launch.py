"""Optional fixed-camera collection using ROS-Industrial 1.2.0 nodes and GUI."""

from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _collection(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    try:
        upstream = Path(get_package_share_directory('industrial_calibration_ros'))
    except PackageNotFoundError as error:
        raise RuntimeError(
            'Fixed camera calibration requires optional industrial_calibration_ros 1.2.0. '
            'See docs/fixed_camera_calibration.md and source the calibration workspace.') from error
    if ET.parse(upstream / 'package.xml').findtext('version') != '1.2.0':
        raise RuntimeError('This calibration entry point was checked against industrial_calibration_ros 1.2.0')
    own = Path(get_package_share_directory('bimanual_manipulation'))
    target = value('target_config')
    if not Path(target).is_file():
        raise ValueError('target_config must name a measured ChArUco target YAML file')
    common = {
        'camera_frame': value('camera_frame'),
        'camera_mount_frame': value('camera_mount_frame'),
        'target_mount_frame': value('target_mount_frame'),
        'save_path': str(Path(value('save_path')).expanduser().resolve()),
    }
    # Compose the official detector/collector directly: their XML launch has no
    # CameraInfo/rectification input and its cached trigger can reuse old targets.
    # Only the optional input/trigger is replaced. No robot/camera driver is started.
    return [
        Node(package='bimanual_manipulation', executable='fixed_camera_calibration_input',
             name='fixed_camera_calibration_input', output='screen',
             parameters=[common, {'target_config': target,
                                  'max_image_age': float(value('max_image_age'))}],
             remappings=[('image', value('image_topic')),
                         ('camera_info', value('camera_info_topic'))]),
        Node(package='industrial_calibration_ros',
             executable='industrial_calibration_ros_target_detector',
             name='fixed_camera_target_detector', output='screen',
             parameters=[{'config_file': target}],
             remappings=[('image', '/fixed_camera_calibration/image_rect'),
                         ('image_detected', '/fixed_camera_calibration/image_detected'),
                         ('image_annotated', '/fixed_camera_calibration/image_annotated')]),
        Node(package='industrial_calibration_ros', executable='data_collection_node.py',
             name='fixed_camera_data_collector', output='screen',
             parameters=[{'base_frame': common['camera_mount_frame'],
                          'tool_frame': common['target_mount_frame'],
                          'save_path': common['save_path']}],
             remappings=[('image', '/fixed_camera_calibration/observation'),
                         ('save', '/fixed_camera_calibration/save')]),
        Node(package='rviz2', executable='rviz2', name='fixed_camera_calibration_rviz',
             arguments=['-d', str(own / 'rviz/fixed_camera_calibration.rviz'),
                        '-f', common['camera_mount_frame']],
             parameters=[{key: common[key] for key in
                          ('camera_frame', 'camera_mount_frame', 'target_mount_frame')},
                         {'target_frame': 'fixed_camera_calibration_board'}],
             remappings=[('trigger', '/fixed_camera_calibration/trigger'),
                         ('save', '/fixed_camera_calibration/save')],
             condition=UnlessCondition(LaunchConfiguration('headless'))),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('image_topic', default_value='/camera/fixed/color/image_raw'),
        DeclareLaunchArgument('camera_info_topic', default_value='/camera/fixed/color/camera_info'),
        DeclareLaunchArgument('camera_frame', description='Optical frame from Image/CameraInfo headers'),
        DeclareLaunchArgument('camera_mount_frame', default_value='world'),
        DeclareLaunchArgument('target_mount_frame', default_value='right_ee_mount'),
        DeclareLaunchArgument('target_config', description='Measured board YAML; see example config'),
        DeclareLaunchArgument('save_path', description='Directory for this calibration session'),
        DeclareLaunchArgument('max_image_age', default_value='0.5'),
        DeclareLaunchArgument('headless', default_value='false', choices=['true', 'false']),
        OpaqueFunction(function=_collection),
    ])
