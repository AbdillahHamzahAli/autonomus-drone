import sys
import threading
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from px4_msgs.msg import VehicleOdometry
import rclpy
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection3DArray

from drone_racing import gate_detector
from drone_racing.messages import PX4_QOS, px4_topic

CAMERA = Path(__file__).parents[1] / 'config' / 'camera.yaml'
INFERENCE = 0.05   # detik per gambar, lebih lama dari jarak antar-gambar (30 fps)


class SlowYOLO:
    """Pengganti YOLO: tidak menemukan apa pun, tetapi selambat GPU yang dayanya dibatasi."""

    def __init__(self, weights):
        self.predictor = SimpleNamespace(device='palsu')

    def predict(self, frame, **kwargs):
        time.sleep(INFERENCE)
        return [SimpleNamespace(keypoints=None, boxes=[], speed={'inference': INFERENCE * 1000})]


def test_slow_inference_does_not_discard_images(monkeypatch):
    """Kasus nyata: di GPU yang lambat 98% gambar dibuang karena pose drone tertinggal di antrean."""
    monkeypatch.setenv('ROS_DOMAIN_ID', '77')   # terpisah dari simulasi yang mungkin sedang berjalan
    monkeypatch.setitem(sys.modules, 'ultralytics', SimpleNamespace(YOLO=SlowYOLO))
    monkeypatch.setattr(sys, 'argv', ['gate_detector', '--ros-args', '-p', f'camera:={CAMERA}'])
    context = rclpy.Context()
    rclpy.init(args=[], context=context)
    node = rclpy.create_node('fake_drone', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    received = []
    node.create_subscription(Detection3DArray, 'gate_detections', lambda m: received.append(time.monotonic()), 10)
    odometry = node.create_publisher(VehicleOdometry, px4_topic('out', 'vehicle_odometry', VehicleOdometry), PX4_QOS)
    images = node.create_publisher(Image, 'camera/image', 1)
    pixels = np.zeros((480, 640, 3), np.uint8).tobytes()

    def send_odometry():
        odometry.publish(VehicleOdometry(timestamp_sample=time.monotonic_ns() // 1000, q=[1.0, 0.0, 0.0, 0.0]))

    def send_image():
        msg = Image(height=480, width=640, step=1920, encoding='rgb8', data=pixels)
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(time.monotonic_ns(), 10 ** 9)
        images.publish(msg)

    node.create_timer(1 / 100, send_odometry)
    camera_timer = node.create_timer(1 / 30, send_image)
    detector = threading.Thread(target=gate_detector.main)
    detector.start()
    try:
        deadline = time.monotonic() + 10
        while images.get_subscription_count() == 0 and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.1)
        start = time.monotonic()
        while time.monotonic() < start + 4:
            executor.spin_once(timeout_sec=0.1)
        camera_timer.cancel()
        time.sleep(3 * INFERENCE)   # biarkan gambar terakhir selesai diproses
    finally:
        rclpy.shutdown()
        detector.join()
        executor.shutdown()
        rclpy.shutdown(context=context)
    settled = [t for t in received if t > start + 2]
    assert len(settled) > 0.5 * 2 / INFERENCE
