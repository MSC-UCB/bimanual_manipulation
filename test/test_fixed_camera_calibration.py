"""Offline input checks; synthetic boards are not physical calibration."""
import copy
import importlib.util
from pathlib import Path

import cv2
from cv_bridge import CvBridge
import numpy as np
import pytest
from sensor_msgs.msg import CameraInfo
import yaml

from bimanual_manipulation.fixed_camera_calibration_input import (
    check_target, make_board, rectified_image,
)

ROOT = Path(__file__).resolve().parents[1]


def sample():
    bridge = CvBridge()
    board = make_board(yaml.safe_load((ROOT / 'config/fixed_camera_charuco.yaml').read_text()))
    pixels = cv2.cvtColor(board.draw((500, 700)), cv2.COLOR_GRAY2BGR)
    image = bridge.cv2_to_imgmsg(pixels, 'bgr8')
    image.header.frame_id = 'test_optical'
    image.header.stamp.sec = 10
    info = CameraInfo()
    info.header = copy.deepcopy(image.header)
    info.width, info.height = 500, 700
    info.k = [600., 0., 250., 0., 600., 350., 0., 0., 1.]
    info.d = [0.] * 5
    info.distortion_model = 'plumb_bob'
    return bridge, board, image, info


def test_rectification_target_and_output_intrinsics():
    bridge, board, image, info = sample()
    pixels = rectified_image(image, info, 'test_optical', 10_100_000_000, .5, bridge)
    check_target(pixels, board)
    np.testing.assert_array_equal(pixels, bridge.imgmsg_to_cv2(image, 'bgr8'))
    # Nonzero distortion changes pixels and is equivalent to remapping into K,
    # even when CameraInfo.P advertises an unrelated projection matrix.
    info.d[0] = .2
    info.p[0] = 900.
    result = rectified_image(image, info, 'test_optical', 10_100_000_000, .5, bridge)
    k = np.array(info.k).reshape(3, 3)
    mx, my = cv2.initUndistortRectifyMap(k, np.array(info.d), None, k, (500, 700), cv2.CV_16SC2)
    expected = cv2.remap(pixels, mx, my, cv2.INTER_LINEAR)
    np.testing.assert_allclose(result, expected, atol=1)
    assert np.any(result != pixels)


@pytest.mark.parametrize('fault', ['frame', 'size', 'stamp', 'intrinsics', 'model', 'roi', 'binning'])
def test_bad_camera_info_is_rejected(fault):
    bridge, _, image, info = sample()
    if fault == 'frame':
        info.header.frame_id = 'other_optical'
    elif fault == 'size':
        info.width = 640
    elif fault == 'stamp':
        info.header.stamp.nanosec = 1
    elif fault == 'intrinsics':
        info.k[0] = float('nan')
    elif fault == 'model':
        info.distortion_model = 'equidistant'
    elif fault == 'roi':
        info.roi.x_offset = 1
    elif fault == 'binning':
        info.binning_x = 2
    with pytest.raises(ValueError):
        rectified_image(image, info, 'test_optical', 10_100_000_000, .5, bridge)


@pytest.mark.parametrize('now', [9_900_000_000, 10_600_000_000])
def test_future_and_stale_rejected(now):
    bridge, _, image, info = sample()
    with pytest.raises(ValueError):
        rectified_image(image, info, 'test_optical', now, .5, bridge)


def test_no_target_rejected():
    _, board, _, _ = sample()
    with pytest.raises(ValueError, match='No ChArUco'):
        check_target(np.full((480, 640, 3), 255, dtype=np.uint8), board)


def launch_module():
    spec = importlib.util.spec_from_file_location('fixed_launch', ROOT / 'launch/fixed_camera_calibration.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_missing_optional_dependency_is_local(monkeypatch):
    module = launch_module()
    # Merely loading the launch and listing arguments needs no optional package.
    assert module.generate_launch_description()
    def missing(_):
        raise module.PackageNotFoundError('not installed')
    monkeypatch.setattr(module, 'get_package_share_directory', missing)
    from launch import LaunchContext
    with pytest.raises(RuntimeError, match='optional industrial_calibration_ros 1.2.0'):
        module._collection(LaunchContext())


def test_launch_forwards_custom_topics_frames_and_paths(monkeypatch, tmp_path):
    module = launch_module()
    upstream = tmp_path / 'industrial_calibration_ros'
    upstream.mkdir()
    (upstream / 'package.xml').write_text('<package><version>1.2.0</version></package>')
    monkeypatch.setattr(module, 'get_package_share_directory',
                        lambda name: str(upstream if name == 'industrial_calibration_ros' else ROOT))
    calls = []
    monkeypatch.setattr(module, 'Node', lambda **kwargs: calls.append(kwargs) or kwargs)
    from launch import LaunchContext
    context = LaunchContext()
    settings = dict(camera_frame='custom_optical', camera_mount_frame='test_world',
                    target_mount_frame='test_mount', save_path=str(tmp_path / 'capture'),
                    target_config=str(ROOT / 'config/fixed_camera_charuco.yaml'),
                    image_topic='/custom/rgb', camera_info_topic='/custom/info',
                    max_image_age='0.2', headless='true')
    context.launch_configurations.update(settings)
    module._collection(context)
    adapter, detector, collector, rviz = calls
    assert adapter['parameters'][0]['camera_frame'] == 'custom_optical'
    assert dict(adapter['remappings']) == {'image': '/custom/rgb', 'camera_info': '/custom/info'}
    assert collector['parameters'] == [{'base_frame': 'test_world', 'tool_frame': 'test_mount',
                                         'save_path': str(tmp_path / 'capture')}]
    assert dict(collector['remappings'])['image'] == '/fixed_camera_calibration/observation'
    assert detector['parameters'] == [{'config_file': settings['target_config']}]
    assert rviz['arguments'][-1] == 'test_world'
    assert len(calls) == 4
    assert {c['package'] for c in calls} == {'bimanual_manipulation', 'industrial_calibration_ros', 'rviz2'}
