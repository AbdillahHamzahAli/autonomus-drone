"""Wasit: menilai lomba dari posisi asli drone di Gazebo, terpisah dari sistem yang dinilai."""
import json

from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Empty, String

from .course import crossing_offset
from .geometry import quat_to_matrix
from .messages import LATCHED
from .track import load_track

BODY_HALF_WIDTH = 0.36   # rotor x500: 0.174 m + jari-jari baling-baling, sedikit pembulatan
BODY_HALF_HEIGHT = 0.15


class Referee(Node):
    def __init__(self):
        super().__init__('referee')
        self.track = load_track(self.declare_parameter('track', '').value)
        self.laps = self.declare_parameter('laps', 1).value
        self.report_path = self.declare_parameter('report', '').value
        self.previous = None
        self.crossings = []
        self.misses = []
        self.top_speed = 0.0
        self.reported = False
        self.pub = self.create_publisher(String, 'race_result', LATCHED)
        self.create_subscription(Odometry, 'ground_truth', self.on_pose, 50)
        self.create_subscription(Empty, 'race_finished', lambda _: self.report(), LATCHED)

    def on_pose(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        # Titik asal model ada di permukaan tanah; badan drone 0.24 m di atasnya
        pos = np.array([p.x, p.y, p.z]) + quat_to_matrix([q.w, q.x, q.y, q.z]) @ [0, 0, 0.24]
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        v = msg.twist.twist.linear
        self.top_speed = max(self.top_speed, float(np.linalg.norm([v.x, v.y, v.z])))
        if self.previous and t > self.previous[0]:
            self.check(*self.previous, t, pos)
        self.previous = (t, pos)

    def check(self, t0, p0, t, pos):
        total = len(self.track.gates) * self.laps
        if len(self.crossings) >= total:
            return
        index = len(self.crossings) % len(self.track.gates)
        offset = crossing_offset(self.track.gates[index], p0, pos)
        if offset is None or max(map(abs, offset)) > 3.0:
            return
        half = self.track.inner / 2
        margin = min(half - BODY_HALF_WIDTH - abs(offset[0]), half - BODY_HALF_HEIGHT - abs(offset[1]))
        inside = abs(offset[0]) < half and abs(offset[1]) < half
        if not inside:
            self.misses.append({'gate': index, 'offset': [round(v, 3) for v in offset]})
            self.get_logger().warn(f'gate {index} MELESET, offset {offset[0]:+.2f} {offset[1]:+.2f} m')
            return
        self.crossings.append({'gate': index, 'time': round(t, 3), 'offset': [round(v, 3) for v in offset],
                               'margin': round(margin, 3)})
        self.get_logger().info(f'gate {index} LOLOS, offset {offset[0]:+.2f} {offset[1]:+.2f} m, '
                               f'sisa ruang {margin:.2f} m')
        if len(self.crossings) == total:
            self.report()

    def report(self):
        if self.reported:
            return
        self.reported = True
        n = len(self.track.gates)
        times = [c['time'] for c in self.crossings]
        result = {
            'passed': len(self.crossings), 'total': n * self.laps, 'missed': self.misses,
            'first_to_last_gate_s': round(times[-1] - times[0], 2) if len(times) > 1 else None,
            'lap_times_s': [round(times[i + n] - times[i], 2) for i in range(0, len(times) - n, n)],
            'top_speed_mps': round(self.top_speed, 2),
            'min_margin_m': min((c['margin'] for c in self.crossings), default=None),
            'crossings': self.crossings,
        }
        self.pub.publish(String(data=json.dumps(result)))
        self.get_logger().info('HASIL: ' + json.dumps({k: v for k, v in result.items() if k != 'crossings'}))
        if self.report_path:
            with open(self.report_path, 'w') as f:
                json.dump(result, f, indent=2)


def main():
    rclpy.init()
    try:
        rclpy.spin(Referee())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
