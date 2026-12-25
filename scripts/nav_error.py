#!/usr/bin/env python3
"""Galat navigasi dari rosbag: odometri PX4 dan VIO dibandingkan dengan posisi asli Gazebo.

Pemakaian: ./dronectl python3 /project/scripts/nav_error.py /project/runs/trial/bag
Tiap estimasi disejajarkan (x, y, z, yaw) dengan posisi asli pada saat pertama saja, jadi angkanya adalah drift.
"""
import math
import sys

import numpy as np
from rclpy.serialization import deserialize_message
import rosbag2_py
from rosidl_runtime_py.utilities import get_message

from drone_racing.drone import BASE_HEIGHT
from drone_racing.geometry import ned_enu, px4_quat_to_enu_matrix, quat_to_matrix


def read_bag(path, topics):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    reader.set_filter(rosbag2_py.StorageFilter(topics=[t for t in topics if t in types]))
    while reader.has_next():
        topic, data, _ = reader.read_next()
        yield topic, deserialize_message(data, get_message(types[topic]))


def yaw_of(R):
    return math.atan2(R[1, 0], R[0, 0])


def rot_z(a):
    return np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])


def pose_of(topic, msg):
    """(t, posisi ENU badan drone, rotasi FLU->ENU)"""
    if topic == '/fmu/out/vehicle_odometry':
        return msg.timestamp_sample * 1e-6, ned_enu(msg.position), px4_quat_to_enu_matrix(msg.q)
    t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    R = quat_to_matrix([q.w, q.x, q.y, q.z])
    pos = np.array([p.x, p.y, p.z])   # titik asal model Gazebo ada di tanah, badan drone di atasnya
    return t, pos + R @ [0, 0, BASE_HEIGHT] if topic == '/ground_truth' else pos, R


def load_poses(path):
    out = {'/ground_truth': [], '/fmu/out/vehicle_odometry': [], '/vio/odometry': []}
    for topic, msg in read_bag(path, list(out)):
        out[topic].append(pose_of(topic, msg))
    return {k: v for k, v in out.items() if len(v) > 10}


def compare(truth, estimate):
    t_true = np.array([p[0] for p in truth])
    p_true = np.array([p[1] for p in truth])
    yaw_true = np.unwrap([yaw_of(p[2]) for p in truth])
    est = [p for p in estimate if t_true[0] <= p[0] <= t_true[-1] and np.isfinite(p[1]).all()]
    t = np.array([p[0] for p in est])
    ref = np.stack([np.interp(t, t_true, p_true[:, i]) for i in range(3)], axis=1)
    ref_yaw = np.interp(t, t_true, yaw_true)
    yaw = np.unwrap([yaw_of(p[2]) for p in est])
    turn = rot_z(ref_yaw[0] - yaw[0])
    pos = (np.array([p[1] for p in est]) - est[0][1]) @ turn.T + ref[0]
    error = np.linalg.norm(pos - ref, axis=1)
    yaw_error = np.degrees(np.abs((yaw - yaw[0]) - (ref_yaw - ref_yaw[0])))
    length = np.linalg.norm(np.diff(p_true[(t_true >= t[0]) & (t_true <= t[-1])], axis=0), axis=1).sum()
    return {'mulai_s': t[0], 'n': len(t), 'jarak_m': length, 'rms_m': math.sqrt((error ** 2).mean()), 'p95_m': np.percentile(error, 95),
            'maks_m': error.max(), 'akhir_m': error[-1], 'drift_%': 100 * error[-1] / max(length, 1e-6),
            'yaw_maks_deg': yaw_error.max(), 'celah_maks_s': np.diff(t).max()}


if __name__ == '__main__':
    poses = load_poses(sys.argv[1])
    truth = poses.pop('/ground_truth')
    for topic, estimate in poses.items():
        print(topic, ' '.join(f'{k}={v:.3g}' for k, v in compare(truth, estimate).items()))
    if len(poses) == 2:   # nav:=vio: harus kecil, karena VIO satu-satunya sumber posisi PX4
        result = compare(poses['/vio/odometry'], poses['/fmu/out/vehicle_odometry'])
        print('PX4 terhadap VIO', ' '.join(f'{k}={result[k]:.3g}' for k in ('rms_m', 'maks_m', 'yaw_maks_deg')))
