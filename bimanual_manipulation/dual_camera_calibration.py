"""Paired fixed- or wrist-camera capture using the official collector's callbacks.

Both views are validated before collection. Only pairs with verified image/pose
files enter the session manifest and solver export. No robot commands are sent.
"""

import hashlib
import importlib.util
import json
import shutil
import uuid
import xml.etree.ElementTree as ET
from copy import deepcopy
from pathlib import Path

import cv2
import message_filters
import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from cv_bridge import CvBridge
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

from .fixed_camera_calibration_input import (
    check_target,
    make_board,
    rectified_image,
    stamp_ns,
)

SIDES = ("left", "right")
POSE_FIELDS = ("x", "y", "z", "qx", "qy", "qz", "qw")


def digest(path: Path) -> str:
    """Hash an exact collected file for later export verification."""
    return hashlib.sha256(path.read_bytes()).hexdigest()


def write_json(path: Path, value: dict) -> None:
    """Atomically publish a manifest only after all referenced files exist."""
    temporary = path.with_suffix(".tmp")
    temporary.write_text(json.dumps(value, indent=2, allow_nan=False) + "\n")
    temporary.replace(path)


def load_collector(script: Path | None = None) -> type:
    """Load installed ROS-Industrial 1.2.0; explicit source is for isolated tests."""
    if script is None:
        try:
            share = Path(get_package_share_directory("industrial_calibration_ros"))
            if ET.parse(share / "package.xml").findtext("version") != "1.2.0":
                raise RuntimeError(
                    "Paired collection requires the checked ROS-Industrial version 1.2.0"
                )
            script = (
                Path(get_package_prefix("industrial_calibration_ros"))
                / "lib/industrial_calibration_ros/data_collection_node.py"
            )
        except LookupError as error:
            raise RuntimeError(
                "Source the calibration workspace containing industrial_calibration_ros 1.2.0"
            ) from error
    spec = importlib.util.spec_from_file_location("paired_official_collector", script)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.DataCollector


def pose_values(pose: object) -> list[float]:
    """Return the official collector's metre / XYZW pose order."""
    t, q = pose.transform.translation, pose.transform.rotation
    return [t.x, t.y, t.z, q.x, q.y, q.z, q.w]


class CollectorBuffer:
    """Per-camera state for the unmodified official img_cb and save_cb methods.

    The upstream callbacks use these attributes only. Calling them directly
    avoids an unacknowledged inter-process image submission and lets us inspect
    both buffer lengths and the actual saved files before accepting a pair.
    """

    def __init__(
        self, owner: Node, buffer: Buffer, base: str, mount: str, parent: Path
    ) -> None:
        self.buffer, self.base_frame, self.tool_frame = buffer, base, mount
        self.cvb, self.images, self.poses = CvBridge(), [], []
        self.parent_path = str(parent)
        self.img_subdir, self.pose_subdir = "images", "poses"
        self.get_logger = owner.get_logger


def save_observation(
    official: type, state: CollectorBuffer, rect: Image, expected_pose: object
) -> dict:
    """Require real upstream append and verified disk data, never trigger receipt alone."""
    official.img_cb(state, rect)
    if len(state.images) != 1 or len(state.poses) != 1:
        raise RuntimeError("Official collector did not append the observation")
    if not np.allclose(
        pose_values(state.poses[0]), pose_values(expected_pose), atol=1e-12, rtol=0
    ):
        raise RuntimeError("Collector pose differs from the checked image-time TF")
    response = official.save_cb(state, Trigger.Request(), Trigger.Response())
    if not response.success:
        raise RuntimeError(f"Official save failed: {response.message}")
    directory = Path(response.message).resolve()
    parent = Path(state.parent_path).resolve()
    if not directory.is_relative_to(parent):
        raise RuntimeError(
            "Collector returned a save directory outside its camera transaction"
        )
    rows = yaml.safe_load((directory / "cal_data.yaml").read_text())["data"]
    if len(rows) != 1:
        raise RuntimeError("Expected exactly one saved observation for this camera")
    paths = {key: (directory / rows[0][key]).resolve() for key in ("image", "pose")}
    if any(not path.is_relative_to(directory) for path in paths.values()):
        raise RuntimeError("Saved observation path escapes its directory")
    pixels = cv2.imread(str(paths["image"]), cv2.IMREAD_UNCHANGED)
    if pixels is None or not np.array_equal(pixels, state.images[0]):
        raise RuntimeError("Saved image is missing or differs from the collected image")
    saved_pose = yaml.safe_load(paths["pose"].read_text())
    values = np.array([saved_pose[key] for key in POSE_FIELDS], dtype=float)
    if not np.isfinite(values).all() or not np.allclose(
        values, pose_values(expected_pose), atol=1e-12, rtol=0
    ):
        raise RuntimeError("Saved pose is invalid or differs from image-time TF")
    return {
        key: {"path": str(path), "sha256": digest(path)} for key, path in paths.items()
    }


def export_pairs(root: Path, pairs: list[dict]) -> Path:
    """Export only complete pairs to two ordinary official solver datasets."""
    if not pairs:
        raise ValueError("No complete pairs to export")
    destination = root / "exports" / uuid.uuid4().hex
    for side in SIDES:
        camera = destination / side
        (camera / "images").mkdir(parents=True)
        (camera / "poses").mkdir()
        rows = []
        for index, pair in enumerate(pairs):
            row = {}
            for kind, folder, suffix in (
                ("image", "images", ".png"),
                ("pose", "poses", ".yaml"),
            ):
                source = pair["cameras"][side]["files"][kind]
                path = Path(source["path"])
                if digest(path) != source["sha256"]:
                    raise ValueError(f"Collected {side}/{kind} changed: {path}")
                relative = f"{folder}/{index:04d}{suffix}"
                shutil.copyfile(path, camera / relative)
                row[kind] = relative
            rows.append(row)
        (camera / "cal_data.yaml").write_text(yaml.safe_dump({"data": rows}))
        observation = pairs[0]["cameras"][side]
        if "calibration" in observation:
            write_json(
                camera / "calibration_context.json",
                {
                    **observation["calibration"],
                    "camera_frame": observation["frame_id"],
                    "intrinsics": observation["intrinsics"],
                },
            )
    write_json(destination / "pairs.json", {"schema_version": 1, "pairs": pairs})
    # This pointer is the export commit marker; partial exports are never advertised.
    write_json(
        root / "latest_export.json",
        {"directory": str(destination), "pair_count": len(pairs)},
    )
    return destination


class DualCameraCalibration(Node):
    """One passive owner for two image streams and transactional paired records."""

    def __init__(
        self, *, collector_class: type | None = None, **kwargs: object
    ) -> None:
        super().__init__("dual_camera_calibration", **kwargs)
        defaults = {
            "target_config": "",
            "save_path": "",
            "mounting_mode": "static",
            "reference_frame": "left_base_link",
            "camera_mount_frame": "left_base_link",
            "target_mount_frame": "right_ee_mount",
            "max_image_age": 0.5,
            "max_pair_skew_s": 0.1,
            "tf_wait_timeout": 0.25,
        }
        for side in SIDES:
            defaults.update(
                {
                    f"{side}_image_topic": f"/camera/wrist_{side}/color/image_raw",
                    f"{side}_camera_info_topic": f"/camera/wrist_{side}/color/camera_info",
                    f"{side}_camera_frame": f"wrist_{side}_color_optical_frame",
                    f"{side}_camera_mount_frame": f"{side}_ee_mount",
                }
            )
        self.settings = {
            key: self.declare_parameter(key, value).value
            for key, value in defaults.items()
        }
        mode = self.settings["mounting_mode"]
        if mode not in ("static", "wrist"):
            raise ValueError("mounting_mode must be static or wrist")
        frame_keys = (
            ("camera_mount_frame", "target_mount_frame")
            if mode == "static"
            else (
                "reference_frame",
                "left_camera_mount_frame",
                "right_camera_mount_frame",
            )
        )
        if not all(
            self.settings[key] for key in ("target_config", "save_path", *frame_keys)
        ):
            raise ValueError(
                "Measured target_config, new save_path and actual base/mount frames are required"
            )
        self.geometry = {}
        for side in SIDES:
            parent, child = (
                (
                    self.settings["camera_mount_frame"],
                    self.settings["target_mount_frame"],
                )
                if mode == "static"
                else (
                    self.settings["reference_frame"],
                    self.settings[f"{side}_camera_mount_frame"],
                )
            )
            self.geometry[side] = {
                "mounting_mode": mode,
                "static_camera": mode == "static",
                "pose_parent_frame": parent,
                "pose_child_frame": child,
                "camera_mount_frame": parent if mode == "static" else child,
                "target_mount_frame": child if mode == "static" else parent,
            }
        if (
            not 0 < self.settings["max_image_age"] <= 2
            or not 0 < self.settings["max_pair_skew_s"] <= 2
        ):
            raise ValueError(
                "Image age and pair skew must be finite positive seconds, at most 2"
            )
        if not 0 < self.settings["tf_wait_timeout"] <= 2:
            raise ValueError("tf_wait_timeout must be positive seconds, at most 2")
        for key in ("image_topic", "camera_info_topic", "camera_frame"):
            values = [self.settings[f"{side}_{key}"] for side in SIDES]
            if not all(values) or len(set(values)) != 2:
                raise ValueError(f"Two distinct camera {key} values are required")
        self.official = collector_class or load_collector()
        self.config = yaml.safe_load(Path(self.settings["target_config"]).read_text())
        self.board, self.bridge = make_board(self.config), CvBridge()
        self.root = Path(self.settings["save_path"]).expanduser().resolve()
        self.root.mkdir(parents=True, exist_ok=False)
        self.latest, self.signatures, self.last_stamps = {}, {}, {}
        self.pairs, self.attempt = [], 0
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.subscribers, self.synchronizers, self.previews = [], [], {}
        for side in SIDES:
            self.previews[side] = self.create_publisher(
                Image, f"~/{side}/image_rect", 1
            )
            image = message_filters.Subscriber(
                self,
                Image,
                self.settings[f"{side}_image_topic"],
                qos_profile=qos_profile_sensor_data,
            )
            info = message_filters.Subscriber(
                self,
                CameraInfo,
                self.settings[f"{side}_camera_info_topic"],
                qos_profile=qos_profile_sensor_data,
            )
            sync = message_filters.TimeSynchronizer([image, info], 10)
            sync.registerCallback(
                lambda image, info, side=side: self.receive(side, image, info)
            )
            self.subscribers.extend([image, info])
            self.synchronizers.append(sync)
        self.create_service(Trigger, "~/trigger", self.capture)
        self.create_service(Trigger, "~/save", self.save)
        write_json(
            self.root / "session.json",
            {
                "schema_version": 1,
                "settings": self.settings,
                "camera_geometry": self.geometry,
                "board_sha256": digest(Path(self.settings["target_config"])),
                "robot_commands": False,
                "collector": "ROS-Industrial 1.2.0 img_cb/save_cb",
            },
        )
        write_json(self.root / "pairs.json", {"schema_version": 1, "pairs": []})
        self.get_logger().info(
            f"Ready ({mode}): stop both cameras and board for Trigger; Save exports solver datasets. "
            + "; ".join(
                f"{side}: {geometry['pose_parent_frame']} -> {geometry['pose_child_frame']}"
                for side, geometry in self.geometry.items()
            )
        )

    def receive(self, side: str, image: Image, info: CameraInfo) -> None:
        """Retain the latest matched pair, including invalid pairs that must fail capture."""
        self.latest[side] = (image, info)
        try:
            rect, _ = self.prepare(side, image, info)
            self.previews[side].publish(rect)
        except Exception as error:  # noqa: BLE001 - Report foreign ROS/OpenCV/I/O failures at callback boundaries.
            self.get_logger().warning(f"{side}: {error}", throttle_duration_sec=3.0)

    def prepare(self, side: str, image: Image, info: CameraInfo) -> tuple[Image, tuple]:
        """Reuse single-camera rectification and reject changed intrinsics."""
        pixels = rectified_image(
            image,
            info,
            self.settings[f"{side}_camera_frame"],
            self.get_clock().now().nanoseconds,
            self.settings["max_image_age"],
            self.bridge,
        )
        signature = (
            info.width,
            info.height,
            tuple(info.k),
            tuple(info.d),
            info.distortion_model,
        )
        if side in self.signatures and signature != self.signatures[side]:
            raise ValueError(f"{side}: CameraInfo changed; start a new session")
        rect = self.bridge.cv2_to_imgmsg(pixels, encoding="bgr8")
        rect.header = deepcopy(image.header)
        return rect, signature

    def capture(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        """Commit a pair only after both official captures and disk readbacks succeed."""
        self.attempt += 1
        transaction = self.root / "captures" / f"{self.attempt:04d}"
        transaction.mkdir(parents=True)
        record = {"attempt": self.attempt, "status": "rejected", "cameras": {}}
        try:
            prepared = {}
            for side in SIDES:
                if side not in self.latest:
                    raise ValueError(f"{side}: no matched Image/CameraInfo received")
                image, info = self.latest[side]
                rect, signature = self.prepare(side, image, info)
                stamp = stamp_ns(rect.header.stamp)
                if stamp <= self.last_stamps.get(side, 0):
                    raise ValueError(
                        f"{side}: image was already collected or timestamp went backwards"
                    )
                check_target(self.bridge.imgmsg_to_cv2(rect, "bgr8"), self.board)
                pose = self.buffer.lookup_transform(
                    self.geometry[side]["pose_parent_frame"],
                    self.geometry[side]["pose_child_frame"],
                    Time.from_msg(rect.header.stamp),
                    timeout=Duration(seconds=self.settings["tf_wait_timeout"]),
                )
                prepared[side] = (rect, pose, signature)
                record["cameras"][side] = {
                    "calibration": self.geometry[side].copy(),
                    "image_stamp_ns": stamp,
                    "frame_id": rect.header.frame_id,
                    "intrinsics": dict(
                        zip(
                            ("fx", "fy", "cx", "cy"),
                            [float(info.k[i]) for i in (0, 4, 2, 5)],
                        )
                    ),
                    "raw_k": list(map(float, info.k)),
                    "raw_d": list(map(float, info.d)),
                    "width": info.width,
                    "height": info.height,
                    "T_base_mount": dict(zip(POSE_FIELDS, pose_values(pose))),
                }
            skew = (
                abs(
                    record["cameras"]["left"]["image_stamp_ns"]
                    - record["cameras"]["right"]["image_stamp_ns"]
                )
                / 1e9
            )
            if skew > self.settings["max_pair_skew_s"]:
                raise ValueError(
                    f"Camera timestamp skew {skew:.6f}s exceeds max_pair_skew_s"
                )
            record["pair_skew_s"] = skew
            # Upstream catches callback failures internally; inspect the append and
            # disk contents instead of treating a returned callback as success.
            for side in SIDES:
                rect, pose, _ = prepared[side]
                state = CollectorBuffer(
                    self,
                    self.buffer,
                    self.geometry[side]["pose_parent_frame"],
                    self.geometry[side]["pose_child_frame"],
                    transaction / side,
                )
                record["cameras"][side]["files"] = save_observation(
                    self.official, state, rect, pose
                )
            record.update(status="complete", pair_index=len(self.pairs))
            write_json(transaction / "pair.json", record)
            write_json(
                self.root / "pairs.json",
                {"schema_version": 1, "pairs": [*self.pairs, record]},
            )
            self.pairs.append(record)
            for side in SIDES:
                self.last_stamps[side] = record["cameras"][side]["image_stamp_ns"]
                self.signatures[side] = prepared[side][2]
            response.success = True
            response.message = f"Both cameras saved and verified; pair {len(self.pairs)}: {transaction / 'pair.json'}"
            self.get_logger().info(response.message)
        except Exception as error:  # noqa: BLE001 - Report foreign ROS/OpenCV/I/O failures at callback boundaries.
            record.update(status="rejected", error=str(error))
            write_json(transaction / "pair.json", record)
            response.success = False
            response.message = (
                f"Pair rejected; complete pair count remains {len(self.pairs)}: {error}"
            )
            self.get_logger().warning(response.message)
        return response

    def save(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        """Publish separate solver datasets with exactly the same complete pair IDs."""
        try:
            path = export_pairs(self.root, self.pairs)
            response.success, response.message = True, str(path)
            self.get_logger().info(
                f"Exported {len(self.pairs)} paired observations: {path}"
            )
        except Exception as error:  # noqa: BLE001 - Report foreign ROS/OpenCV/I/O failures at callback boundaries.
            response.success, response.message = False, str(error)
        return response


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = None
    executor = MultiThreadedExecutor(num_threads=2)
    try:
        node = DualCameraCalibration()
        # Images and services share the default mutually exclusive callback group.
        # TF has its own reentrant group, so it can arrive during a capture wait.
        executor.add_node(node)
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
