from pathlib import Path
import xml.etree.ElementTree as ET

from nav_msgs.msg import Odometry
import numpy as np
from px4_msgs.msg import SensorCombined
import yaml

from drone_racing.drone import model_sdf
from drone_racing.gate_pose import load_camera
from drone_racing.geometry import matrix_to_quat, ned_enu, px4_quat_to_enu_matrix, yaw_matrix
from drone_racing.vio_bridge import heading, to_imu, to_px4

CONFIG = Path(__file__).parents[1] / 'config'


def load_opencv_yaml(name):
    return yaml.safe_load((CONFIG / 'openvins' / name).read_text().replace('%YAML:1.0', ''))


def test_openvins_camera_matches_camera_config():
    camera, cam0 = load_camera(CONFIG / 'camera.yaml'), load_opencv_yaml('kalibr_imucam_chain.yaml')['cam0']
    T = np.array(cam0['T_imu_cam'])
    assert np.allclose(T[:3, :3], camera.body_from_optical, atol=1e-5) and np.allclose(T[:3, 3], camera.offset)
    assert np.allclose(cam0['intrinsics'], [camera.focal, camera.focal, 320, 240], atol=1e-3)
    assert cam0['resolution'] == [camera.width, camera.height]


def test_openvins_does_not_skip_camera_frames():
    assert load_opencv_yaml('estimator_config.yaml')['track_frequency'] > 30


def test_imu_at_rest_points_up_in_flu():
    """Di FRD, akselerometer drone yang diam membaca -g pada sumbu bawah."""
    imu = to_imu(SensorCombined(timestamp=12_345_678, gyro_rad=[0.1, 0.2, 0.3], accelerometer_m_s2=[0.0, 0.0, -9.8]))
    assert np.isclose(imu.linear_acceleration.z, 9.8)
    w = imu.angular_velocity
    assert np.allclose([w.x, w.y, w.z], [0.1, -0.2, -0.3])
    assert (imu.header.stamp.sec, imu.header.stamp.nanosec) == (12, 345_678_000)


def vio_odometry(position, rotation, body_velocity, velocity_std=0.05):
    msg = Odometry()
    msg.header.stamp.sec, msg.header.stamp.nanosec = 12, 340_000_000
    p, q, v = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist.linear
    p.x, p.y, p.z = map(float, position)
    q.w, q.x, q.y, q.z = map(float, matrix_to_quat(rotation))
    v.x, v.y, v.z = map(float, body_velocity)
    msg.pose.covariance = np.diag([0.01, 0.02, 0.03, 1e-4, 1e-4, 1e-4]).ravel().tolist()
    msg.twist.covariance = (np.eye(6) * velocity_std ** 2).ravel().tolist()
    return msg


def test_vio_pose_survives_the_trip_to_px4():
    rotation = yaw_matrix(0.7) @ np.array([[1, 0, 0], [0, 0.96, -0.28], [0, 0.28, 0.96]])
    out = to_px4(vio_odometry([3, -2, 1.5], rotation, [4, 1, -0.5]))
    assert np.allclose(ned_enu(out.position), [3, -2, 1.5])
    assert np.allclose(px4_quat_to_enu_matrix(out.q), rotation, atol=1e-6)
    assert np.allclose(out.velocity, [4, -1, 0.5])
    assert np.allclose(out.position_variance, [0.02, 0.01, 0.03])   # utara, timur, bawah
    assert out.timestamp_sample == 12_340_000


def test_lost_vio_is_not_sent_to_px4():
    assert to_px4(vio_odometry([0, 0, 1], np.eye(3), [0, 0, 0], velocity_std=2.0)) is None
    assert to_px4(vio_odometry([float('nan'), 0, 1], np.eye(3), [0, 0, 0])) is None


def test_start_heading_becomes_east():
    """OpenVINS pernah mulai dengan yaw -90 derajat; bagi PX4 drone tetap harus mulai menghadap +x."""
    start = heading(vio_odometry([0, 0, 0], yaw_matrix(-np.pi / 2), [0, 0, 0]))
    out = to_px4(vio_odometry([0, -5, 1], yaw_matrix(-np.pi / 2), [2, 0, 0]), start)   # 5 m ke depan
    assert np.allclose(ned_enu(out.position), [5, 0, 1], atol=1e-6)
    assert np.allclose(px4_quat_to_enu_matrix(out.q), np.eye(3), atol=1e-6)


def test_ground_truth_does_not_reach_px4():
    """GZBridge meneruskan /model/<nama>/odometry_with_covariance ke EKF2 sebagai external vision."""
    model = ET.fromstring(model_sdf(yaml.safe_load((CONFIG / 'camera.yaml').read_text()), ''))
    for plugin in model.iterfind('.//plugin[@name="gz::sim::systems::OdometryPublisher"]'):
        topic = plugin.findtext('odom_covariance_topic')
        assert topic and not topic.endswith('/odometry_with_covariance')
