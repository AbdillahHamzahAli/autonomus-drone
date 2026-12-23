"""Konversi frame. Semua kode proyek memakai ENU/FLU; NED/FRD hanya di batas dengan PX4."""
import math

import numpy as np


def wrap(angle):
    return (angle + math.pi) % (2 * math.pi) - math.pi


def ned_enu(v):
    """NED -> ENU dan sebaliknya (operasinya sama)."""
    return np.array([v[1], v[0], -v[2]], dtype=float)


def yaw_ned_enu(yaw):
    """Yaw NED -> ENU dan sebaliknya (operasinya sama)."""
    return wrap(math.pi / 2 - yaw)


def yaw_matrix(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def quat_to_matrix(q):
    """q = [w, x, y, z]"""
    w, x, y, z = np.asarray(q, dtype=float) / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def matrix_to_quat(R):
    """Matriks rotasi -> [w, x, y, z]"""
    K = np.array([
        [R[0, 0] - R[1, 1] - R[2, 2], 0, 0, 0],
        [R[0, 1] + R[1, 0], R[1, 1] - R[0, 0] - R[2, 2], 0, 0],
        [R[0, 2] + R[2, 0], R[1, 2] + R[2, 1], R[2, 2] - R[0, 0] - R[1, 1], 0],
        [R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1], np.trace(R)]])
    x, y, z, w = np.linalg.eigh(K)[1][:, -1]   # eigh hanya membaca segitiga bawah
    return np.array([w, x, y, z])


_NED_TO_ENU = np.array([[0.0, 1, 0], [1, 0, 0], [0, 0, -1]])
_FLU_TO_FRD = np.diag([1.0, -1, -1])


def px4_quat_to_enu_matrix(q):
    """Quaternion PX4 (FRD -> NED) menjadi matriks rotasi FLU -> ENU."""
    return _NED_TO_ENU @ quat_to_matrix(q) @ _FLU_TO_FRD


def enu_matrix_to_px4_quat(R):
    """Kebalikan px4_quat_to_enu_matrix: rotasi FLU -> ENU menjadi quaternion FRD -> NED."""
    return matrix_to_quat(_NED_TO_ENU.T @ R @ _FLU_TO_FRD.T)


def slerp(q0, q1, t):
    q0, q1 = np.asarray(q0, dtype=float), np.asarray(q1, dtype=float)
    dot = float(q0 @ q1)
    if dot < 0:
        q1, dot = -q1, -dot
    if dot > 0.9995:
        q = q0 + t * (q1 - q0)
        return q / np.linalg.norm(q)
    theta = math.acos(min(1.0, dot))
    return (math.sin((1 - t) * theta) * q0 + math.sin(t * theta) * q1) / math.sin(theta)
