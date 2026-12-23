"""Urutan gate: memilih gate berikutnya dan mendeteksi gate yang sudah dilewati."""
import numpy as np

STACK_RADIUS = 1.0   # gate sedekat ini secara mendatar dianggap satu tumpukan, meter


class Course:
    """Lap pertama: gate terdekat di depan. Lap berikutnya: urutan yang sama seperti lap pertama."""

    def __init__(self, gate_count, laps):
        self.gate_count = gate_count
        self.laps = laps
        self.passed = []   # id gate sesuai urutan dilewati

    @property
    def finished(self):
        return len(self.passed) >= self.gate_count * self.laps

    def upcoming(self, gates, position, heading, count=3, committed=None):
        """Daftar id gate berikutnya, paling banyak `count`. `committed` = target yang tidak boleh diganti."""
        remaining = self.gate_count * self.laps - len(self.passed)
        result = []
        if committed in gates and remaining:
            result.append(committed)
            position, heading = gates[committed].center, gates[committed].normal
        origin = np.asarray(position, float)
        forward = np.asarray(heading, float)
        while len(result) < min(count, remaining):
            sequence = self.passed + result
            if len(sequence) >= self.gate_count:
                nxt = sequence[len(sequence) - self.gate_count]
                if nxt not in gates:
                    break
            else:
                nxt = self._nearest_in_front(gates, sequence, origin, forward)
                if nxt is None:
                    break
            result.append(nxt)
            origin, forward = gates[nxt].center, gates[nxt].normal
        return result

    @staticmethod
    def _nearest_in_front(gates, exclude, origin, forward):
        ahead = {}
        for gate_id, gate in gates.items():
            offset = gate.center - origin
            # Jarak 3D: gate tepat di atas atau di bawah (bertumpuk) tidak dihitung ada di depan
            if gate_id not in exclude and offset[:2] @ forward[:2] >= 0.2 * np.linalg.norm(offset):
                ahead[gate_id] = offset
        if not ahead:
            return None
        nearest = min(ahead.values(), key=lambda offset: np.linalg.norm(offset[:2]))
        # Gate bertumpuk sama jauhnya, jadi pilih yang ketinggiannya paling dekat
        stack = [i for i, offset in ahead.items() if np.linalg.norm((offset - nearest)[:2]) < STACK_RADIUS]
        return min(stack, key=lambda i: abs(ahead[i][2]))


def crossing_offset(gate, before, after):
    """Jika before->after menembus bidang gate searah, kembalikan (offset kanan, offset atas) dari pusat."""
    d0, d1 = ((np.asarray(p) - gate.center) @ gate.normal for p in (before, after))
    if not (d0 < 0 <= d1):
        return None
    hit = np.asarray(before) + (np.asarray(after) - before) * (-d0 / (d1 - d0)) - gate.center
    return float(hit @ gate.right), float(hit[2])
