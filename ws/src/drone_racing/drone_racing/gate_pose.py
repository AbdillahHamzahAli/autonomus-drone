"""Posisi 3D gate dari 4 sudut di gambar.

Gate selalu berdiri tegak dan sikap drone diketahui, jadi cukup 4 variabel: x, y, z, yaw. Ini jauh
lebih stabil untuk gate yang jauh daripada PnP 6 variabel.
"""
from dataclasses import dataclass
import math

import numpy as np
import yaml

from .geometry import wrap
from .track import Gate


@dataclass(frozen=True)
class Camera:
    width: int
    height: int
    focal: float
    offset: np.ndarray      # posisi di base_link
    body_from_optical: np.ndarray

    @classmethod
    def from_params(cls, width, height, hfov, position, pitch_up):
        c, s = math.cos(pitch_up), math.sin(pitch_up)
        body_from_camera = np.array([[c, 0, -s], [0, 1, 0], [s, 0, c]])   # FLU, mendongak
        camera_from_optical = np.array([[0.0, 0, 1], [-1, 0, 0], [0, -1, 0]])
        return cls(width, height, width / 2 / math.tan(hfov / 2), np.array(position, dtype=float),
                   body_from_camera @ camera_from_optical)

    def pose_in_world(self, position, rotation):
        """Posisi kamera dan rotasi optik->dunia dari pose base_link."""
        return position + rotation @ self.offset, rotation @ self.body_from_optical

    def project(self, points, cam_pos, cam_rot):
        """Titik dunia -> piksel. Titik di belakang kamera menjadi NaN."""
        p = (np.asarray(points) - cam_pos) @ cam_rot
        z = np.where(p[:, 2] > 0.05, p[:, 2], np.nan)
        return np.stack([self.focal * p[:, 0] / z + self.width / 2,
                         self.focal * p[:, 1] / z + self.height / 2], axis=1)

    def inside(self, pixels, margin=0.0):
        with np.errstate(invalid='ignore'):
            return ((pixels[:, 0] >= margin) & (pixels[:, 0] < self.width - margin) &
                    (pixels[:, 1] >= margin) & (pixels[:, 1] < self.height - margin))


def load_camera(path):
    with open(path) as f:
        return Camera.from_params(**yaml.safe_load(f))


@dataclass
class GateEstimate:
    gate: Gate
    covariance: np.ndarray   # 4x4: x, y, z, yaw
    rms: float               # galat proyeksi, piksel


def estimate_gate(corners, camera, cam_pos, cam_rot, inner, pixel_sigma=1.5):
    """corners: piksel (4, 2), urutan kiri-atas, kanan-atas, kanan-bawah, kiri-bawah."""
    corners = np.asarray(corners, float)
    rays = np.column_stack([(corners[:, 0] - camera.width / 2) / camera.focal,
                            (corners[:, 1] - camera.height / 2) / camera.focal, np.ones(4)])
    left = np.linalg.norm(rays[0] - rays[3])
    right = np.linalg.norm(rays[1] - rays[2])
    if min(left, right) < 1e-3:
        return None
    depth = inner / max((left + right) / 2, 1e-3)
    start = cam_pos + cam_rot @ (rays.mean(axis=0) * depth)
    bearing = math.atan2(*(start - cam_pos)[[1, 0]])

    best = None
    for delta in (-0.7, 0.0, 0.7):   # kemiringan bisa ambigu, coba beberapa titik awal
        x = np.array([*start, bearing + delta])
        cost = math.inf
        for _ in range(12):
            r = _residual(x, corners, camera, cam_pos, cam_rot, inner)
            if not np.all(np.isfinite(r)):
                break
            J = _jacobian(x, r, corners, camera, cam_pos, cam_rot, inner)
            if not np.all(np.isfinite(J)):
                break
            step = np.linalg.solve(J.T @ J + 1e-3 * np.eye(4), J.T @ r)
            step[3] = np.clip(step[3], -0.4, 0.4)
            x = x - step
            cost = float(r @ r)
            if np.abs(step).max() < 1e-4:
                break
        if not math.isfinite(cost) or abs(wrap(x[3] - bearing)) > math.pi / 2:
            continue
        if best is None or cost < best[0]:
            best = (cost, x, J)
    if best is None:
        return None
    cost, x, J = best
    covariance = np.linalg.inv(J.T @ J + 1e-6 * np.eye(4)) * pixel_sigma ** 2
    return GateEstimate(Gate(x[:3].copy(), wrap(x[3])), covariance, math.sqrt(cost / 4))


def _residual(x, corners, camera, cam_pos, cam_rot, inner):
    return (camera.project(Gate(x[:3], x[3]).corners(inner), cam_pos, cam_rot) - corners).ravel()


def _jacobian(x, r, *args):
    J = np.empty((8, 4))
    for i in range(4):
        d = np.zeros(4)
        d[i] = 1e-5
        J[:, i] = (_residual(x + d, *args) - r) / 1e-5
    return J
