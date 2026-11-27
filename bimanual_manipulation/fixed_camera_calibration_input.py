"""Small input adapter: raw RGB + matching CameraInfo -> rectified observations.

Official ROS-Industrial nodes provide the live overlay, collector and solver.
This adapter adds the CameraInfo and fresh-target checks absent from their trigger.
It publishes images only; it never publishes TF or robot commands.
"""

from pathlib import Path
import math

import cv2
from cv_bridge import CvBridge
import message_filters
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener
import yaml


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def rectified_image(image, info, frame, now_ns, max_age, bridge):
    """Undistort raw pixels into an explicitly selected K (same output size).

    R/P describe a different rectified stream; this path starts from raw K/D and
    chooses newCameraMatrix=K, so its output pinhole intrinsics are exactly K.
    """
    stamp = stamp_ns(image.header.stamp)
    if stamp <= 0 or not 0 <= (now_ns - stamp) / 1e9 <= max_age:
        raise ValueError('Image is stale, future-dated or has a zero timestamp')
    if image.header.stamp != info.header.stamp:
        raise ValueError('Image and CameraInfo timestamps do not match')
    if image.header.frame_id != frame or info.header.frame_id != frame:
        raise ValueError('Image/CameraInfo frame differs from camera_frame')
    if (image.width, image.height) != (info.width, info.height):
        raise ValueError('Image and CameraInfo resolutions do not match')
    if info.binning_x > 1 or info.binning_y > 1 or any((
            info.roi.x_offset, info.roi.y_offset, info.roi.width, info.roi.height)):
        raise ValueError('Use full-resolution CameraInfo without ROI/binning')
    k = np.asarray(info.k).reshape(3, 3)
    d = np.asarray(info.d)
    if (not np.isfinite(k).all() or not np.isfinite(d).all()
            or k[0, 0] <= 0 or k[1, 1] <= 0
            or not np.allclose(k[2], [0, 0, 1]) or k[0, 1] != 0 or k[1, 0] != 0):
        raise ValueError('Invalid or unsupported CameraInfo intrinsics')
    expected_lengths = {'plumb_bob': (4, 5), 'rational_polynomial': (8, 12, 14)}
    if info.distortion_model not in expected_lengths or len(d) not in expected_lengths[info.distortion_model]:
        raise ValueError('Expected raw plumb_bob/rational_polynomial CameraInfo with K/D')
    pixels = bridge.imgmsg_to_cv2(image, desired_encoding='bgr8')
    return cv2.undistort(pixels, k, d, None, k)


def make_board(config):
    finder = config['target_finder']
    if finder['type'] != 'CharucoGridTargetFinder':
        raise ValueError('Expected CharucoGridTargetFinder')
    rows, cols = finder['rows'], finder['cols']
    square, marker = finder['chessboard_dim'], finder['aruco_marker_dim']
    if (not isinstance(rows, int) or not isinstance(cols, int) or min(rows, cols) < 3
            or not 0 < marker < square or not math.isfinite(square)):
        raise ValueError('Invalid ChArUco dimensions (metres)')
    # Match official 1.2.0: CharucoBoard::create(cols, rows, ...).
    return cv2.aruco.CharucoBoard_create(
        cols, rows, square, marker, cv2.aruco.getPredefinedDictionary(finder['dictionary']))


def check_target(pixels, board):
    corners, ids, _ = cv2.aruco.detectMarkers(pixels, board.dictionary)
    if ids is None:
        raise ValueError('No ChArUco markers in the current image')
    count, points, _ = cv2.aruco.interpolateCornersCharuco(corners, ids, pixels, board)
    if count < 4 or np.linalg.matrix_rank(points.reshape(-1, 2) - points[0]) < 2:
        raise ValueError('Need at least four non-collinear ChArUco corners')


class CalibrationInput(Node):
    def __init__(self):
        super().__init__('fixed_camera_calibration_input')
        defaults = {'camera_frame': '', 'camera_mount_frame': 'world',
                    'target_mount_frame': 'right_ee_mount', 'target_config': '',
                    'save_path': '', 'max_image_age': 0.5}
        settings = {key: self.declare_parameter(key, val).value for key, val in defaults.items()}
        self.frame = settings['camera_frame']
        self.base = settings['camera_mount_frame']
        self.mount = settings['target_mount_frame']
        self.max_age = settings['max_image_age']
        if not all((self.frame, self.base, self.mount)) or not 0 < self.max_age <= 2:
            raise ValueError('Frames must be nonempty and max_image_age must be in (0, 2] seconds')
        self.config = yaml.safe_load(Path(settings['target_config']).read_text())
        self.board = make_board(self.config)
        self.audit_dir = Path(settings['save_path']) / 'input_records'
        self.audit_dir.mkdir(parents=True, exist_ok=True)
        self.bridge = CvBridge()
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.latest = None
        self.last_submitted = None
        self.intrinsics_signature = None
        self.preview = self.create_publisher(Image, '/fixed_camera_calibration/image_rect', 1)
        self.observation = self.create_publisher(Image, '/fixed_camera_calibration/observation', 10)
        self.image_sub = message_filters.Subscriber(self, Image, 'image', qos_profile=qos_profile_sensor_data)
        self.info_sub = message_filters.Subscriber(self, CameraInfo, 'camera_info', qos_profile=qos_profile_sensor_data)
        self.sync = message_filters.TimeSynchronizer([self.image_sub, self.info_sub], 10)
        self.sync.registerCallback(self.receive)
        self.create_service(Trigger, '/fixed_camera_calibration/trigger', self.trigger)
        self.get_logger().info('Ready: exact Image/CameraInfo matching; static camera; no motion commands')

    def receive(self, image, info):
        # Keep invalid latest pairs too: a new bad frame must invalidate an old good one.
        self.latest = (image, info)
        try:
            rect = self.prepare(image, info)
            self.preview.publish(rect)
        except Exception as error:
            self.get_logger().warning(str(error), throttle_duration_sec=3.0)

    def prepare(self, image, info):
        pixels = rectified_image(image, info, self.frame, self.get_clock().now().nanoseconds,
                                 self.max_age, self.bridge)
        signature = (info.width, info.height, tuple(info.k), tuple(info.d), info.distortion_model)
        if self.intrinsics_signature is not None and signature != self.intrinsics_signature:
            raise ValueError('CameraInfo changed during collection; start a new calibration session')
        rect = self.bridge.cv2_to_imgmsg(pixels, encoding='bgr8')
        rect.header = image.header
        return rect

    def trigger(self, _request, response):
        try:
            if self.latest is None:
                raise ValueError('No exactly matched Image/CameraInfo pair received')
            image, info = self.latest
            rect = self.prepare(image, info)
            stamp = stamp_ns(image.header.stamp)
            if stamp == self.last_submitted:
                raise ValueError('This image was already submitted; wait for a new image')
            check_target(self.bridge.imgmsg_to_cv2(rect, 'bgr8'), self.board)
            # No latest-TF fallback or blocking wait: the official collector repeats
            # this exact timestamp lookup with its own buffer (one-second timeout).
            self.buffer.lookup_transform(self.base, self.mount, Time.from_msg(image.header.stamp))
            if self.observation.get_subscription_count() == 0:
                raise ValueError('Official data collector is not subscribed yet')
            record = {
                'status': 'submitted_not_confirmed_saved', 'image_stamp_ns': stamp,
                'camera_frame': self.frame, 'camera_mount_frame': self.base,
                'target_mount_frame': self.mount, 'static_camera': True,
                'width': info.width, 'height': info.height,
                'raw_k': [float(x) for x in info.k], 'raw_d': [float(x) for x in info.d],
                'distortion_model': info.distortion_model,
                'intrinsics': dict(zip(('fx', 'fy', 'cx', 'cy'),
                                       [float(info.k[i]) for i in (0, 4, 2, 5)])),
                'rectification': 'cv2.undistort(raw, K, D, newCameraMatrix=K)',
                'target_finder': self.config['target_finder'],
            }
            (self.audit_dir / f'{stamp}.yaml').write_text(yaml.safe_dump(record))
            self.observation.publish(rect)
            self.last_submitted = stamp
            self.intrinsics_signature = (info.width, info.height, tuple(info.k), tuple(info.d), info.distortion_model)
            response.success = True
            response.message = 'Submitted rectified image; confirm collector "Observation added", then Save and inspect cal_data.yaml'
        except Exception as error:
            response.success = False
            response.message = str(error)
            self.get_logger().warning(f'Observation rejected: {error}')
        return response


def main(args=None):
    rclpy.init(args=args)
    node = CalibrationInput()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
