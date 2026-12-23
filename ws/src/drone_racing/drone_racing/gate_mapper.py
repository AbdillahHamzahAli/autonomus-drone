"""Node pemeta: deteksi per-gambar -> peta gate yang stabil di topik /gates."""
from geometry_msgs.msg import PoseStamped
import numpy as np
import rclpy
from rclpy.node import Node
from vision_msgs.msg import Detection3DArray

from .gate_map import GateMap
from .gate_pose import load_camera
from .geometry import quat_to_matrix
from .messages import LATCHED, gates_to_msg, msg_to_gates

GATE_INNER = 1.5
MIN_OVERLAP = 0.1   # IoU di gambar; dua gate asli yang berbeda hampir selalu di bawah 0.15


class GateMapper(Node):
    def __init__(self):
        super().__init__('gate_mapper')
        self.map = GateMap()
        self.camera = load_camera(self.declare_parameter('camera', '').value)
        self.camera_pose = None
        self.known = set()
        self.pub = self.create_publisher(Detection3DArray, 'gates', LATCHED)
        self.create_subscription(PoseStamped, 'camera/pose', self.on_camera_pose, 10)
        self.create_subscription(Detection3DArray, 'gate_detections', self.on_detections, 10)

    def on_camera_pose(self, msg):
        p, q = msg.pose.position, msg.pose.orientation
        self.camera_pose = np.array([p.x, p.y, p.z]), quat_to_matrix([q.w, q.x, q.y, q.z])

    def clearly_visible(self, gate):
        """Gate cukup dekat, menghadap kamera, dan utuh di dalam gambar."""
        if self.camera_pose is None:
            return False
        offset = gate.center - self.camera_pose[0]
        distance = np.linalg.norm(offset)
        if not 2.5 < distance < 9.0 or abs(offset @ gate.normal) < 0.5 * distance:
            return False
        return bool(self.camera.inside(self.camera.project(gate.corners(2.2), *self.camera_pose), margin=15).all())

    def overlap(self, a, b):
        """Apakah lubang kedua gate saling menindih di gambar (IoU kotak pembatasnya)."""
        if self.camera_pose is None:
            return False
        a, b = (self.camera.project(gate.corners(GATE_INNER), *self.camera_pose) for gate in (a, b))
        width_height = np.minimum(a.max(0), b.max(0)) - np.maximum(a.min(0), b.min(0))
        if not (width_height > 0).all():   # terpisah, atau di belakang kamera (NaN)
            return False
        shared = width_height.prod()
        return bool(shared > MIN_OVERLAP * (np.ptp(a, axis=0).prod() + np.ptp(b, axis=0).prod() - shared))

    def on_detections(self, msg):
        observations = []
        keep = [0, 1, 2, 5]
        for det, gate in zip(msg.detections, msg_to_gates(msg).values()):
            cov = np.array(det.results[0].pose.covariance).reshape(6, 6)[np.ix_(keep, keep)]
            observations.append((gate, cov, det.bbox.size.x))   # bbox.size.x = jarak kamera ke gate
        self.map.update(observations, self.clearly_visible, self.overlap)
        gates = self.map.confirmed()
        for gate_id in sorted(set(gates) - self.known):
            x, y, z = gates[gate_id].center
            self.get_logger().info(f'gate #{gate_id} ditemukan di ({x:.1f}, {y:.1f}, {z:.1f})')
        self.known = set(gates)
        self.pub.publish(gates_to_msg(gates, msg.header.stamp))


def main():
    rclpy.init()
    try:
        rclpy.spin(GateMapper())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
