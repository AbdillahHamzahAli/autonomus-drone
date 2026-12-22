import math
from pathlib import Path

import numpy as np
import pytest

from drone_racing.planner import min_jerk, plan_through_gates
from drone_racing.track import Gate, load_track

TRACK = load_track(Path(__file__).parents[1] / 'config' / 'track_oval.yaml')


def crossing(traj, gate):
    """Titik lintasan yang paling dekat dengan pusat gate."""
    ts = np.linspace(0, traj.duration, 4000)
    pts = np.array([traj.sample(t)[0] for t in ts])
    i = np.argmin(np.linalg.norm(pts - gate.center, axis=1))
    return traj.sample(ts[i])


def test_passes_every_gate_perpendicular():
    traj = plan_through_gates([0, 0, 1.8], [0, 0, 0], [0, 0, 0], TRACK.gates, v_max=5.0, a_max=6.0)
    for gate in TRACK.gates:
        pos, vel, _ = crossing(traj, gate)
        assert np.linalg.norm(pos - gate.center) < 0.02
        assert vel @ gate.normal / np.linalg.norm(vel) > 0.999


@pytest.mark.parametrize('v_max', [2.0, 4.0, 6.0])
def test_respects_acceleration_limit(v_max):
    traj = plan_through_gates([0, 0, 1.8], [0, 0, 0], [0, 0, 0], TRACK.gates, v_max=v_max, a_max=6.0)
    assert traj.max_acceleration() <= 6.0


def test_faster_limit_gives_shorter_lap():
    slow, fast = (plan_through_gates([0, 0, 1.8], np.zeros(3), np.zeros(3), TRACK.gates, v, 6.0).duration
                  for v in (2.0, 5.0))
    assert fast < 0.7 * slow


def test_continuous_at_segment_boundaries():
    traj = plan_through_gates([0, 0, 1.8], [0, 0, 0], [0, 0, 0], TRACK.gates, v_max=5.0, a_max=6.0)
    for t in traj.times[1:-1]:
        before, after = traj.sample(t - 1e-7), traj.sample(t + 1e-7)
        for a, b in zip(before, after):
            assert np.allclose(a, b, atol=1e-3)


def test_replanning_starts_from_current_state():
    p, v, a = np.array([1.0, 2, 3]), np.array([2.0, 1, 0]), np.array([0.5, -0.5, 0.2])
    traj = plan_through_gates(p, v, a, [Gate(np.array([6.0, 3, 2]), 0.3)], 4.0, 6.0)
    for got, want in zip(traj.sample(0.0), (p, v, a)):
        assert np.allclose(got, want)


def test_single_segment_matches_boundaries():
    traj = min_jerk([[0, 0, 0], [1, 0, 0]], [[0, 0, 0], [0, 0, 0]], [2.0], np.zeros(3))
    pos, vel, acc = traj.sample(2.0)
    assert np.allclose(pos, [1, 0, 0]) and np.allclose(vel, 0) and np.allclose(acc, 0)
    assert math.isclose(traj.sample(1.0)[0][0], 0.5)
