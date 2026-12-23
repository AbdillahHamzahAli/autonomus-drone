"""Kamera -> YOLO-pose -> posisi 3D gate. Dijalankan dengan Python di /opt/yolo."""
from collections import deque

import cv2
from geometry_msgs.msg import PoseStamped
import numpy as np
from px4_msgs.msg import VehicleOdometry
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection3DArray

from .gate_pose import estimate_gate, load_camera
from .geometry import matrix_to_quat, ned_enu, px4_quat_to_enu_matrix, slerp
from .messages import gates_to_msg, px4_topic

GATE_INNER = 1.5
IMAGE_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
ODOM_QOS = QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)


class PoseHistory:
    """Riwayat pose supaya gambar dipasangkan dengan pose pada saat gambar diambil."""

    def __init__(self, length=200):
        self.items = deque(maxlen=length)

    def add(self, t, position, quaternion):
        if self.items and t <= self.items[-1][0]:
            self.items.clear()
        self.items.append((t, np.array(position, dtype=float), np.array(quaternion, dtype=float)))

    def at(self, t):
        items = list(self.items)
        if len(items) < 2 or not items[0][0] <= t <= items[-1][0] + 0.03:
            return None
        k = min(max(int(np.searchsorted([i[0] for i in items], t)), 1), len(items) - 1)
        (t0, p0, q0), (t1, p1, q1) = items[k - 1], items[k]
        w = (t - t0) / (t1 - t0)
        return p0 + w * (p1 - p0), slerp(q0, q1, min(w, 1.0))


class GateDetector(Node):
    def __init__(self):
        super().__init__('gate_detector')
        from ultralytics import YOLO
        self.camera = load_camera(self.declare_parameter('camera', '').value)
        self.min_conf = self.declare_parameter('min_confidence', 0.6).value
        self.model = YOLO(self.declare_parameter('weights', '').value)
        for _ in range(3):   # pemanasan: inferensi pertama jauh lebih lambat
            result = self.model.predict(np.zeros((self.camera.height, self.camera.width, 3), np.uint8), verbose=False)[0]
        self.history = PoseHistory()
        self.pub = self.create_publisher(Detection3DArray, 'gate_detections', 10)
        self.pose_pub = self.create_publisher(PoseStamped, 'camera/pose', 10)
        self.debug_pub = self.create_publisher(Image, 'camera/detections', 1)
        self.odometry = self.create_subscription(
            VehicleOdometry, px4_topic('out', 'vehicle_odometry', VehicleOdometry), self.on_odometry, ODOM_QOS)
        self.create_subscription(Image, 'camera/image', self.on_image, IMAGE_QOS)
        self.get_logger().info(f'YOLO siap di {self.model.predictor.device}, '
                               f'{sum(result.speed.values()):.0f} ms per gambar')

    def on_odometry(self, msg):
        self.history.add(msg.timestamp_sample * 1e-6, msg.position, msg.q)

    def read_pending_odometry(self):
        """Executor hanya mengambil satu odometri per gambar; tanpa ini pose tertinggal saat inferensi lambat."""
        with self.odometry.handle:
            while (taken := self.odometry.handle.take_message(VehicleOdometry, False)) is not None:
                self.on_odometry(taken[0])

    def on_image(self, msg):
        frame = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)[:, :, ::-1]   # RGB -> BGR
        result = self.model.predict(frame, conf=self.min_conf, verbose=False)[0]
        found = []
        if result.keypoints is not None and len(result.boxes):
            found = list(zip(result.keypoints.xy.cpu().numpy(), result.keypoints.conf.cpu().numpy(),
                             result.boxes.conf.cpu().numpy()))
        self.read_pending_odometry()
        pose = self.history.at(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)
        estimates, scores = {}, {}
        if pose is not None:
            cam_pos, cam_rot = self.camera.pose_in_world(ned_enu(pose[0]), px4_quat_to_enu_matrix(pose[1]))
            for corners, visible, score in found:
                if visible.min() < 0.5 or not self.camera.inside(corners, margin=3).all():
                    continue
                # Galat sudut wajar membesar bersama ukuran gate di gambar
                size = float(np.ptp(corners, axis=0).max())
                est = estimate_gate(corners, self.camera, cam_pos, cam_rot, GATE_INNER, max(1.5, 0.015 * size))
                if est and est.rms < max(4.0, 0.06 * size):
                    estimates[len(estimates)] = est
                    scores[len(scores)] = score
            out = gates_to_msg({i: e.gate for i, e in estimates.items()}, msg.header.stamp, scores)
            for det, est in zip(out.detections, estimates.values()):
                cov = np.zeros((6, 6))
                keep = [0, 1, 2, 5]
                cov[np.ix_(keep, keep)] = est.covariance
                det.results[0].pose.pose = det.bbox.center
                det.results[0].pose.covariance = cov.ravel().tolist()
                det.bbox.size.x = float(np.linalg.norm(est.gate.center - cam_pos))
            self.publish_camera_pose(out.header, cam_pos, cam_rot)
            self.pub.publish(out)
        if self.debug_pub.get_subscription_count():
            self.publish_debug(msg, frame, found)

    def publish_camera_pose(self, header, position, rotation):
        msg = PoseStamped(header=header)
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = map(float, position)
        q = msg.pose.orientation
        q.w, q.x, q.y, q.z = map(float, matrix_to_quat(rotation))
        self.pose_pub.publish(msg)

    def publish_debug(self, msg, frame, found):
        canvas = frame.copy()
        for corners, visible, score in found:
            pts = corners.astype(int)
            cv2.polylines(canvas, [pts.reshape(-1, 1, 2)], True, (0, 255, 0), 2)
            for p, v, color in zip(pts, visible, ((0, 0, 255), (255, 0, 0), (255, 255, 0), (0, 255, 255))):
                if v > 0.5:
                    cv2.circle(canvas, tuple(map(int, p)), 4, color, -1)
            cv2.putText(canvas, f'{score:.2f}', tuple(map(int, pts[0] - [0, 8])), 0, 0.5, (0, 255, 0), 1)
        out = Image(header=msg.header, height=msg.height, width=msg.width, encoding='bgr8', step=msg.width * 3)
        out.data = canvas.tobytes()
        self.debug_pub.publish(out)


def main():
    rclpy.init()
    try:
        rclpy.spin(GateDetector())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
