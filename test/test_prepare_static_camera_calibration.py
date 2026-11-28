"""Frame-direction and observability regression for automatic app initialization."""

import json

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from bimanual_manipulation.prepare_static_camera_calibration import (
    digest,
    estimate_guesses,
    from_pose,
    prepare,
    to_pose,
    transform,
)


def test_initializer_recovers_both_transforms_in_app_direction():
    rng = np.random.default_rng(41)
    camera = transform(
        Rotation.from_euler("xyz", [0.8, -0.4, 1.2]).as_matrix(), [0.7, -0.3, 0.2]
    )
    target = transform(
        Rotation.from_euler("xyz", [-0.5, 0.2, 0.9]).as_matrix(), [0.02, -0.25, 0.1]
    )
    robots = [
        transform(
            Rotation.from_rotvec(rng.normal(size=3)).as_matrix(), rng.normal(size=3)
        )
        for _ in range(20)
    ]
    boards = [np.linalg.inv(camera) @ robot @ target for robot in robots]
    estimated_camera, estimated_target = estimate_guesses(robots, boards)
    np.testing.assert_allclose(estimated_camera, camera, atol=1e-10)
    np.testing.assert_allclose(estimated_target, target, atol=1e-10)
    np.testing.assert_allclose(from_pose(to_pose(estimated_camera)), camera, atol=1e-10)


def test_single_axis_motion_is_not_a_valid_automatic_guess():
    robots = [
        transform(Rotation.from_euler("z", angle).as_matrix(), [angle, 0, 0])
        for angle in np.linspace(0, 1, 20)
    ]
    with pytest.raises(ValueError, match="multi-axis"):
        estimate_guesses(robots, robots)


def test_too_few_poses_rejected():
    with pytest.raises(ValueError, match="three"):
        estimate_guesses([np.eye(4)] * 2, [np.eye(4)] * 2)


def test_changed_board_is_rejected_before_creating_outputs(tmp_path):
    board = tmp_path / "board.yaml"
    board.write_text("target_finder: {}\n")
    original_hash = digest(board)
    (tmp_path / "session.json").write_text(
        json.dumps(
            {
                "settings": {"mounting_mode": "static", "target_config": str(board)},
                "board_sha256": original_hash,
            }
        )
    )
    board.write_text("target_finder: {rows: 99}\n")
    output = tmp_path / "inputs"
    with pytest.raises(ValueError, match="Board configuration changed"):
        prepare(tmp_path, output)
    assert not output.exists()


def test_nonstatic_session_is_rejected(tmp_path):
    (tmp_path / "session.json").write_text(
        json.dumps({"settings": {"mounting_mode": "wrist"}})
    )
    with pytest.raises(ValueError, match="static-camera"):
        prepare(tmp_path)
