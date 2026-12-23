"""Jembatan PX4 <-> OpenVINS: IMU PX4 masuk ke VIO, pose VIO kembali ke EKF2 sebagai external vision.

PX4 hanya memakai pose ini kalau EKF2_EV_CTRL menyala (nav:=vio).
"""
import math

from nav_msgs.msg import Odometry
import numpy as np
from px4_msgs.msg import SensorCombined, VehicleOdometry
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Imu

from .geometry import enu_matrix_to_px4_quat, ned_enu, quat_to_matrix, yaw_matrix
from .messages import px4_topic

QOS = QoSProfile(depth=200, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
PERIOD = 0.02           # detik; EKF2 cukup diberi 50 Hz
MAX_VELOCITY_STD = 0.5  # m/s; di atas ini VIO dianggap hilang jejak (saat normal di bawah 0.11)


def to_imu(msg):
    """FRD -> FLU"""
    out = Imu()
    out.header.frame_id = 'base_link'
    out.header.stamp.sec, micros = divmod(msg.timestamp, 1_000_000)
    out.header.stamp.nanosec = micros * 1000
    w, a = out.angular_velocity, out.linear_acceleration
    w.x, w.y, w.z = float(msg.gyro_rad[0]), -float(msg.gyro_rad[1]), -float(msg.gyro_rad[2])
    a.x, a.y, a.z = (float(msg.accelerometer_m_s2[0]), -float(msg.accelerometer_m_s2[1]),
                     -float(msg.accelerometer_m_s2[2]))
    return out


def heading(msg):
    q = msg.pose.pose.orientation
    R = quat_to_matrix([q.w, q.x, q.y, q.z])
    return math.atan2(R[1, 0], R[0, 0])


def to_px4(msg, start_heading=0.0):
    """Odometri OpenVINS -> VehicleOdometry, atau None kalau VIO tidak bisa dipercaya.

    Arah nol OpenVINS sembarang, jadi peta diputar supaya drone mulai menghadap timur (+x), seperti di Gazebo.
    Tanpa magnetometer arah utara tidak diketahui, dan lomba memang hanya butuh posisi relatif.
    """
    turn = yaw_matrix(-start_heading)
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    v = msg.twist.twist.linear   # OpenVINS menulis kecepatan di frame badan (FLU)
    position, velocity = turn @ [p.x, p.y, p.z], np.array([v.x, v.y, v.z])
    pose_cov = np.reshape(msg.pose.covariance, (6, 6))
    pose_var = np.array([*np.diag(turn @ pose_cov[:3, :3] @ turn.T), *np.diag(pose_cov)[3:]])
    vel_var = np.diag(np.reshape(msg.twist.covariance, (6, 6)))[:3]
    if not np.isfinite([*position, *velocity, *pose_var, *vel_var]).all() \
            or pose_var.min() < 0 or not 0 <= vel_var.max() <= MAX_VELOCITY_STD ** 2:
        return None
    stamp = msg.header.stamp.sec * 1_000_000 + msg.header.stamp.nanosec // 1000
    out = VehicleOdometry(timestamp=stamp, timestamp_sample=stamp)
    out.pose_frame = VehicleOdometry.POSE_FRAME_NED
    out.position = ned_enu(position).astype(np.float32)
    out.q = enu_matrix_to_px4_quat(turn @ quat_to_matrix([q.w, q.x, q.y, q.z])).astype(np.float32)
    out.velocity_frame = VehicleOdometry.VELOCITY_FRAME_BODY_FRD
    out.velocity = (velocity * [1, -1, -1]).astype(np.float32)
    out.angular_velocity = np.full(3, math.nan, dtype=np.float32)
    out.position_variance = pose_var[[1, 0, 2]].astype(np.float32)
    out.orientation_variance = pose_var[3:].astype(np.float32)
    out.velocity_variance = vel_var.astype(np.float32)
    return out


class VioBridge(Node):
    def __init__(self):
        super().__init__('vio_bridge')
        self.last_stamp = 0
        self.lost = False
        self.start_heading = None
        self.imu_pub = self.create_publisher(Imu, 'vio/imu', qos_profile_sensor_data)
        self.px4_pub = self.create_publisher(
            VehicleOdometry, px4_topic('in', 'vehicle_visual_odometry', VehicleOdometry), 10)
        self.create_subscription(SensorCombined, px4_topic('out', 'sensor_combined', SensorCombined),
                                 lambda msg: self.imu_pub.publish(to_imu(msg)), QOS)
        self.create_subscription(Odometry, 'vio/odometry', self.on_vio, QOS)

    def on_vio(self, msg):
        if self.start_heading is None:
            self.start_heading = heading(msg)
        out = to_px4(msg, self.start_heading)
        if (out is None) != self.lost:
            self.lost = out is None
            self.get_logger().error('VIO hilang jejak, pose tidak dikirim ke PX4' if self.lost else 'VIO pulih')
        if out is not None and out.timestamp - self.last_stamp >= PERIOD * 1e6:
            self.last_stamp = out.timestamp
            self.px4_pub.publish(out)


def main():
    rclpy.init()
    try:
        rclpy.spin(VioBridge())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
