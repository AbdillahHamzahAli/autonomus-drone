from pathlib import Path

import numpy as np

from drone_racing.course import Course, crossing_offset
from drone_racing.track import load_track

GATES = dict(enumerate(load_track(Path(__file__).parents[1] / 'config' / 'track_oval.yaml').gates))
STACKED = dict(enumerate(load_track(Path(__file__).parents[1] / 'config' / 'track_stacked.yaml').gates))
START, EAST = np.array([0, 0, 1.8]), np.array([1.0, 0, 0])


def test_order_from_nearest_gate_in_front():
    assert Course(6, 1).upcoming(GATES, START, EAST, count=6) == [0, 1, 2, 3, 4, 5]


def test_second_lap_repeats_first():
    course = Course(6, 2)
    course.passed = [0, 1, 2, 3, 4, 5]
    assert course.upcoming(GATES, GATES[5].center, GATES[5].normal, count=8) == [0, 1, 2, 3, 4, 5]


def test_stops_when_next_gate_unknown():
    known = {0: GATES[0]}
    assert Course(6, 1).upcoming(known, START, EAST) == [0]


def test_does_not_close_lap_early():
    course = Course(6, 1)
    course.passed = [0, 1, 2]
    known = {i: GATES[i] for i in (0, 1, 2)}
    assert course.upcoming(known, GATES[2].center, GATES[2].normal) == []


def test_crossing_offset():
    gate = GATES[0]
    assert np.allclose(crossing_offset(gate, [5.9, 0.2, 1.9], [6.1, 0.2, 1.9]), (-0.2, 0.1))
    assert crossing_offset(gate, [6.1, 0, 1.8], [5.9, 0, 1.8]) is None


def test_committed_target_is_kept_even_when_no_longer_in_front():
    behind_heading = -EAST
    ids = Course(6, 1).upcoming(GATES, GATES[0].center - [0.2, 0, 0], behind_heading, committed=0)
    assert ids[:2] == [0, 1]


def test_stacked_gates_are_passed_on_separate_visits():
    """Gate bawah dulu, lalu gate atas baru setelah memutar balik."""
    assert Course(8, 1).upcoming(STACKED, START, EAST, count=8) == [0, 1, 2, 3, 4, 5, 6, 7]
