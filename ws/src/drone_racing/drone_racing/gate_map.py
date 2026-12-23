"""Peta gate: menggabungkan banyak pengamatan menjadi satu posisi per gate (filter Kalman)."""
import math

import numpy as np

from .geometry import wrap
from .track import Gate

# Galat gambar yang berurutan mirip satu sama lain, jadi mengulang pengamatan dari tempat yang sama
# hanya menambah informasi sampai batas ini (bagian dari varians satu pengamatan).
CORRELATED = 0.1
REJECT_LIMIT = 8     # pengamatan berturut-turut yang tidak cocok sebelum posisi di peta diganti
UNSEEN_LIMIT = 20    # gambar berturut-turut tanpa deteksi, padahal gate seharusnya terlihat


class _Entry:
    def __init__(self, state, cov):
        self.state, self.cov = state, cov
        self.hits = 1
        self.flips = self.rejected = self.unseen = 0

    @property
    def gate(self):
        return Gate(self.state[:3].copy(), float(self.state[3]))

    @property
    def position_sigma(self):
        return math.sqrt(np.linalg.eigvalsh(self.cov[:3, :3])[-1])


class GateMap:
    def __init__(self, match_distance=2.5, merge_distance=1.5, min_hits=4, drift=0.01):
        self.match_distance = match_distance   # pengamatan sejauh ini masih dianggap gate yang sama
        self.merge_distance = merge_distance   # dua gate asli harus lebih jauh dari ini (gate bertumpuk: 2 m)
        self.min_hits = min_hits
        self.drift = drift                     # peta boleh ikut bergeser bersama drift EKF
        self.entries = {}
        self.next_id = 0

    def update(self, observations, visible=lambda gate: False, overlap=lambda a, b: False):
        """Proses satu gambar.

        observations: daftar (Gate, kovarians 4x4, jarak kamera-gate).
        visible(gate): apakah gate ini seharusnya jelas terlihat di gambar yang sama.
        overlap(a, b): apakah lubang kedua gate saling menindih di gambar yang sama.
        """
        seen = set()
        # Yang paling dekat dulu, karena paling akurat
        for gate, cov, distance in sorted(observations, key=lambda o: o[2]):
            seen.add(self._observe(gate, cov, distance, seen, overlap))
        for gate_id in list(self.entries):
            entry = self.entries[gate_id]
            if gate_id in seen:
                entry.unseen = 0
            elif visible(entry.gate):
                entry.unseen += 1
                if entry.unseen >= UNSEEN_LIMIT:
                    del self.entries[gate_id]
        self._merge_duplicates()

    def _observe(self, gate, cov, distance, taken, overlap):
        z = np.array([*gate.center, gate.yaw])
        # Galat yang tidak tampak di piksel: sikap drone, waktu, kalibrasi
        noise = cov + np.diag([(0.03 + 0.015 * distance) ** 2] * 3 + [0.05 ** 2])
        match = self._closest(z[:3], noise, taken)
        if match is None:
            if self._explained(_Entry(z, noise), taken, overlap):
                return None
            self.entries[self.next_id] = _Entry(z, noise)
            self.next_id += 1
            return self.next_id - 1
        entry = self.entries[match]
        entry.hits += 1
        innovation = z - entry.state
        innovation[3] = wrap(innovation[3])
        if abs(innovation[3]) > math.radians(110):
            # Terlihat dari sisi belakang. Balik arah hanya jika konsisten.
            entry.flips += 1
            if entry.flips >= 8:
                entry.state[3] = wrap(entry.state[3] + math.pi)
                entry.flips = 0
            innovation[3] = wrap(innovation[3] + math.pi)
        else:
            entry.flips = 0

        prior = entry.cov + np.eye(4) * self.drift ** 2
        S = prior + noise
        if innovation @ np.linalg.solve(S, innovation) > 20.0:
            entry.rejected += 1
            if entry.rejected >= REJECT_LIMIT:
                entry.state, entry.cov, entry.rejected = z, noise, 0
            return match
        entry.rejected = 0
        floor = CORRELATED * np.diag(noise)
        if np.all(np.diag(prior) <= floor):
            return match     # peta sudah lebih akurat daripada pengamatan ini
        K = prior @ np.linalg.inv(S)
        entry.state = entry.state + K @ innovation
        entry.state[3] = wrap(entry.state[3])
        posterior = (np.eye(4) - K) @ prior
        keep = np.minimum(floor, np.diag(prior))
        entry.cov = posterior + np.diag(np.maximum(0.0, keep - np.diag(posterior)))
        return match

    def _explained(self, new, taken, overlap):
        """Gate yang terhalang (batang gate lain, lengan drone) terukur salah dan tampak seperti gate baru.

        Tandanya: di arah yang sama sudah ada gate lain yang posisinya lebih akurat.
        """
        return any((gate_id in taken or entry.hits >= self.min_hits)
                   and entry.position_sigma < new.position_sigma and overlap(entry.gate, new.gate)
                   for gate_id, entry in self.entries.items())

    def _closest(self, center, noise, taken):
        best = None
        spread = math.sqrt(np.linalg.eigvalsh(noise[:3, :3])[-1])
        for gate_id, entry in self.entries.items():
            if gate_id in taken:
                continue
            d = np.linalg.norm(entry.state[:3] - center)
            limit = self.match_distance + min(1.5 * math.hypot(entry.position_sigma, spread), 2.5)
            if d < limit and (best is None or d < best[0]):
                best = (d, gate_id)
        return best and best[1]

    def _merge_duplicates(self):
        """Gabungkan dua entri untuk gate yang sama. Id lama dipertahankan, posisi terbaik dipakai."""
        ids = sorted(self.entries)
        for i, old in enumerate(ids):
            for new in ids[i + 1:]:
                if old not in self.entries or new not in self.entries:
                    continue
                a, b = self.entries[old], self.entries[new]
                if np.linalg.norm(a.state[:3] - b.state[:3]) < self.merge_distance:
                    if b.position_sigma < a.position_sigma:
                        if abs(wrap(b.state[3] - a.state[3])) > math.pi / 2:
                            b.state[3] = wrap(b.state[3] + math.pi)
                        a.state, a.cov = b.state, b.cov
                    a.hits += b.hits
                    del self.entries[new]

    def confirmed(self):
        return {i: e.gate for i, e in self.entries.items() if e.hits >= self.min_hits and e.position_sigma < 0.6}
