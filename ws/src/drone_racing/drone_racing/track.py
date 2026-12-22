"""Data lintasan: posisi gate dibaca dari YAML."""
from dataclasses import dataclass
import math

import numpy as np
import yaml


@dataclass(frozen=True)
class Gate:
    center: np.ndarray   # ENU, meter
    yaw: float           # arah terbang, rad

    @property
    def normal(self):
        return np.array([math.cos(self.yaw), math.sin(self.yaw), 0.0])

    @property
    def right(self):
        """Arah kanan bila gate dilihat dari sisi masuk."""
        return np.array([math.sin(self.yaw), -math.cos(self.yaw), 0.0])

    def corners(self, inner):
        """Sudut lubang dilihat dari sisi masuk: kiri-atas, kanan-atas, kanan-bawah, kiri-bawah."""
        h = inner / 2
        up = np.array([0.0, 0.0, 1.0])
        return np.array([self.center + h * (sx * self.right + sz * up)
                         for sx, sz in ((-1, 1), (1, 1), (1, -1), (-1, -1))])


@dataclass(frozen=True)
class Track:
    name: str
    inner: float
    bar: float
    depth: float
    gates: tuple


def load_track(path):
    with open(path) as f:
        data = yaml.safe_load(f)
    gates = tuple(Gate(np.array(g['pos'], dtype=float), math.radians(g['yaw'])) for g in data['gates'])
    return Track(data['name'], data['gate']['inner'], data['gate']['bar'], data['gate']['depth'], gates)
