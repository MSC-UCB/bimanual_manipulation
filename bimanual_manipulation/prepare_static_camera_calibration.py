"""Prepare native ROS-Industrial app inputs from a saved static-camera session.

Offline only: no ROS nodes, TF publication, or robot commands. The OpenCV
robot/world solution is an initial guess; the existing app remains the solver.
"""

import argparse
import hashlib
import json
import os
import shlex
import subprocess
import uuid
from pathlib import Path

import cv2
import numpy as np
import yaml
from scipy.spatial.transform import Rotation

SIDES = ("left", "right")
POSE_KEYS = ("x", "y", "z", "qx", "qy", "qz", "qw")
APP = "industrial_calibration_extrinsic_hand_eye_calibration_app"


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def transform(rotation, translation):
    result = np.eye(4)
    result[:3, :3] = rotation
    result[:3, 3] = np.asarray(translation).reshape(3)
    if not np.isfinite(result).all():
        raise ValueError("Non-finite transform")
    return result


def from_pose(pose):
    values = np.array([pose[k] for k in POSE_KEYS], dtype=float)
    if not np.isfinite(values).all() or not np.isclose(
        np.linalg.norm(values[3:]), 1, atol=1e-5
    ):
        raise ValueError("Invalid pose quaternion or translation")
    return transform(Rotation.from_quat(values[3:]).as_matrix(), values[:3])


def to_pose(matrix):
    values = [*matrix[:3, 3], *Rotation.from_matrix(matrix[:3, :3]).as_quat()]
    return dict(zip(POSE_KEYS, map(float, values)))


def estimate_guesses(robot_poses, board_poses):
    """Solve C_T_board * board_T_tool = C_T_base * base_T_tool.

    OpenCV solves A X = Z B. Its two outputs are inverted to obtain the
    app's base_T_camera and tool_T_board, respectively.
    """
    if len(robot_poses) != len(board_poses) or len(robot_poses) < 3:
        raise ValueError("At least three matched poses are needed")
    relative = [
        Rotation.from_matrix(robot_poses[0][:3, :3].T @ p[:3, :3]).as_rotvec()
        for p in robot_poses[1:]
    ]
    singular = np.linalg.svd(relative, compute_uv=False)
    if singular[1] < 1e-3:
        raise ValueError(
            "Insufficient multi-axis rotation; collect more varied robot orientations"
        )
    rx, tx, rz, tz = cv2.calibrateRobotWorldHandEye(
        [p[:3, :3] for p in board_poses],
        [p[:3, 3] for p in board_poses],
        [p[:3, :3] for p in robot_poses],
        [p[:3, 3] for p in robot_poses],
        method=cv2.CALIB_ROBOT_WORLD_HAND_EYE_SHAH,
    )
    return np.linalg.inv(transform(rz, tz)), np.linalg.inv(transform(rx, tx))


def prepare_side(export, side, pairs, finder):
    base = export / side
    context = json.loads((base / "calibration_context.json").read_text())
    if (
        context.get("static_camera") is not True
        or context.get("mounting_mode") != "static"
    ):
        raise ValueError("This entry supports cameras fixed on the table (static) only")
    intrinsics = context["intrinsics"]
    k = np.array(
        [
            [intrinsics["fx"], 0, intrinsics["cx"]],
            [0, intrinsics["fy"], intrinsics["cy"]],
            [0, 0, 1.0],
        ]
    )
    if not np.isfinite(k).all() or min(k[0, 0], k[1, 1]) <= 0:
        raise ValueError("Invalid saved intrinsics")
    if finder["type"] != "CharucoGridTargetFinder":
        raise ValueError("Expected a ChArUco target")
    board = cv2.aruco.CharucoBoard_create(
        finder["cols"],
        finder["rows"],
        finder["chessboard_dim"],
        finder["aruco_marker_dim"],
        cv2.aruco.getPredefinedDictionary(finder["dictionary"]),
    )
    rows = yaml.safe_load((base / "cal_data.yaml").read_text())["data"]
    if len(rows) != len(pairs):
        raise ValueError(f"{side}: observation count differs from the pair manifest")
    robots, boards, observations, hashes = [], [], [], []
    for index, (row, pair) in enumerate(zip(rows, pairs)):
        camera = pair["cameras"][side]
        if pair["status"] != "complete" or camera["intrinsics"] != intrinsics:
            raise ValueError(
                f"{side}/{index}: incomplete pair or mismatched intrinsics"
            )
        if any(
            camera["calibration"][key] != context[key] for key in camera["calibration"]
        ):
            raise ValueError(f"{side}/{index}: mismatched calibration frames")
        paths = {kind: (base / row[kind]).resolve() for kind in ("image", "pose")}
        for kind, path in paths.items():
            if (
                not path.is_relative_to(base)
                or digest(path) != camera["files"][kind]["sha256"]
            ):
                raise ValueError(f"{side}/{index}: changed or invalid {kind} file")
        image = cv2.imread(str(paths["image"]))
        if image is None:
            raise ValueError(f"{side}/{index}: unreadable image")
        corners, ids, _ = cv2.aruco.detectMarkers(image, board.dictionary)
        if ids is None:
            raise ValueError(f"{side}/{index}: no markers detected")
        count, points, ids = cv2.aruco.interpolateCornersCharuco(
            corners, ids, image, board
        )
        if count < 4:
            raise ValueError(f"{side}/{index}: insufficient ChArUco corners")
        objects = board.chessboardCorners[ids.ravel()]
        if np.linalg.matrix_rank(objects - objects[0]) < 2:
            raise ValueError(f"{side}/{index}: collinear board corners")
        # Exported images are already rectified with this K: do not undistort again.
        ok, rotation, translation = cv2.solvePnP(objects, points, k, None)
        if not ok:
            raise ValueError(f"{side}/{index}: PnP initialization failed")
        board_pose = transform(cv2.Rodrigues(rotation)[0], translation)
        if np.any((objects @ board_pose[:3, :3].T + board_pose[:3, 3])[:, 2] <= 0):
            raise ValueError(f"{side}/{index}: board behind camera in PnP estimate")
        robots.append(from_pose(yaml.safe_load(paths["pose"].read_text())))
        boards.append(board_pose)
        observations.append((objects, points))
        hashes.append(
            {
                kind: {"path": str(path), "sha256": digest(path)}
                for kind, path in paths.items()
            }
        )
    camera_guess, target_guess = estimate_guesses(robots, boards)
    errors = []
    for robot, (objects, points) in zip(robots, observations):
        predicted = np.linalg.inv(camera_guess) @ robot @ target_guess
        if np.any((objects @ predicted[:3, :3].T + predicted[:3, 3])[:, 2] <= 0):
            raise ValueError(
                f"{side}: initial hand-eye estimate puts the board behind camera"
            )
        projected, _ = cv2.projectPoints(
            objects, cv2.Rodrigues(predicted[:3, :3])[0], predicted[:3, 3], k, None
        )
        errors.extend(
            np.linalg.norm(
                projected.reshape(-1, 2) - points.reshape(-1, 2), axis=1
            ).tolist()
        )
    rms = float(np.sqrt(np.mean(np.square(errors))))
    if not np.isfinite(rms):
        raise ValueError(f"{side}: invalid initialization residual")
    config = {
        "target_finder": finder,
        "intrinsics": intrinsics,
        "static_camera": True,
        "camera_mount_to_camera_guess": to_pose(camera_guess),
        "target_mount_to_target_guess": to_pose(target_guess),
        "homography_threshold": 2.0,  # Existing app default, in pixels.
    }
    report = {
        "side": side,
        "observations": len(rows),
        "initial_reprojection_rms_px": rms,
        "pose_parent_frame": context["pose_parent_frame"],
        "pose_child_frame": context["pose_child_frame"],
        "camera_frame": context["camera_frame"],
        "input_files": hashes,
        "note": "Initial guess fit on training data, not independent accuracy validation",
    }
    return config, report


def prepare(session, output=None):
    session = Path(session).expanduser().resolve()
    metadata = json.loads((session / "session.json").read_text())
    if metadata["settings"]["mounting_mode"] != "static":
        raise ValueError("Expected a static-camera capture session")
    target = Path(metadata["settings"]["target_config"])
    if digest(target) != metadata["board_sha256"]:
        raise ValueError("Board configuration changed after capture")
    finder = yaml.safe_load(target.read_text())["target_finder"]
    pointer = json.loads((session / "latest_export.json").read_text())
    export = Path(pointer["directory"]).resolve()
    pairs = json.loads((export / "pairs.json").read_text())["pairs"]
    if (
        pointer["pair_count"] != len(pairs)
        or pairs != json.loads((session / "pairs.json").read_text())["pairs"]
    ):
        raise ValueError("Export is not the complete current session; press Save again")
    prepared = {side: prepare_side(export, side, pairs, finder) for side in SIDES}
    output = (
        Path(output).expanduser().resolve()
        if output
        else session / ("app_inputs_" + uuid.uuid4().hex[:10])
    )
    output.mkdir(parents=True, exist_ok=False)
    manifest = {
        "session": str(session),
        "export": str(export),
        "board_sha256": digest(target),
        "cameras": {},
    }
    for side, (config, report) in prepared.items():
        config_path = output / f"{side}_config.yaml"
        config_path.write_text(yaml.safe_dump(config, sort_keys=False))
        command = [
            "ros2",
            "run",
            "industrial_calibration",
            APP,
            str(config_path),
            str(export / side / "cal_data.yaml"),
        ]
        manifest["cameras"][side] = {
            **report,
            "config": str(config_path),
            "open_command": command,
            "solve_command": [*command, str(output / f"{side}_result.yaml")],
        }
    (output / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    return output, manifest


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session", type=Path)
    parser.add_argument(
        "--output",
        type=Path,
        help="New directory; existing files are never overwritten",
    )
    parser.add_argument("--side", choices=["left", "right", "both"], default="both")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument(
        "--open",
        action="store_true",
        help="Open the app with every input preloaded; click OK on its configuration notice",
    )
    mode.add_argument(
        "--solve",
        action="store_true",
        help="Also run the official solver and save results; app asks whether to view results",
    )
    args = parser.parse_args()
    output, manifest = prepare(args.session, args.output)
    print(f"Prepared app inputs: {output}", flush=True)
    for side, report in manifest["cameras"].items():
        print(
            f"{side}: {report['observations']} observations; initial fit RMS {report['initial_reprojection_rms_px']:.3f} px"
        )
        print(shlex.join(report["open_command"]))
    if args.open or args.solve:
        if not os.environ.get("DISPLAY") and not os.environ.get("WAYLAND_DISPLAY"):
            parser.error(
                "Inputs saved, but no desktop display is available; run the printed commands in a desktop terminal"
            )
        for side in SIDES if args.side == "both" else (args.side,):
            subprocess.Popen(
                manifest["cameras"][side][
                    "solve_command" if args.solve else "open_command"
                ]
            )


if __name__ == "__main__":
    main()
