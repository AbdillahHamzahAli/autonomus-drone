import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import yaml

from drone_racing.gate_map import GateMap
from drone_racing.gate_pose import estimate_gate, load_camera
from drone_racing.geometry import matrix_to_quat, px4_quat_to_enu_matrix, quat_to_matrix, wrap
from drone_racing.track import Gate

ROOT = Path(__file__).parents[4]
CONFIG = Path(__file__).parents[1] / 'config' / 'camera.yaml'
CAMERA = load_camera(CONFIG)


def camera_pose(yaw=0.0, pitch=0.0):
    cy, sy, cp, sp = math.cos(yaw), math.sin(yaw), math.cos(pitch), math.sin(pitch)
    rot = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]) @ np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    return CAMERA.pose_in_world(np.array([0, 0, 2.0]), rot)


def test_camera_config_matches_model():
    cfg = yaml.safe_load(CONFIG.read_text())
    link = ET.parse(ROOT / 'sim/models/x500_racer/model.sdf').find('.//link[@name="camera_link"]')
    pose = [float(v) for v in link.find('pose').text.split()]
    assert pose[:3] == cfg['position'] and pose[4] == -cfg['pitch_up']
    cam = link.find('.//camera')
    assert float(cam.find('horizontal_fov').text) == cfg['hfov']
    assert int(cam.find('image/width').text) == cfg['width'] and int(cam.find('image/height').text) == cfg['height']


def test_projection_directions():
    pos, rot = CAMERA.pose_in_world(np.zeros(3), np.eye(3))
    ahead, left, above = CAMERA.project([[10, 0, 0], [10, 1, 0], [10, 0, 1]], pos, rot)
    assert left[0] < ahead[0] and above[1] < ahead[1]
    assert ahead[1] > CAMERA.height / 2     # kamera mendongak, jadi titik sejajar tampak di bawah tengah


def test_px4_quaternion_identity_faces_north():
    assert np.allclose(px4_quat_to_enu_matrix([1, 0, 0, 0]) @ [1, 0, 0], [0, 1, 0])


@pytest.mark.parametrize('gate', [Gate(np.array([4.0, 0.5, 2.0]), 0.3), Gate(np.array([10.0, -3, 1.5]), -0.6),
                                  Gate(np.array([14.0, 4, 2.8]), 0.8)])
def test_recovers_gate_from_exact_corners(gate):
    pos, rot = camera_pose(yaw=0.1, pitch=0.15)
    est = estimate_gate(CAMERA.project(gate.corners(1.5), pos, rot), CAMERA, pos, rot, 1.5)
    assert np.allclose(est.gate.center, gate.center, atol=0.01)
    assert abs(wrap(est.gate.yaw - gate.yaw)) < 0.01


def test_map_converges_with_noisy_corners():
    rng = np.random.default_rng(0)
    gate, gate_map = Gate(np.array([8.0, 1, 2]), 0.4), GateMap()
    pos, rot = camera_pose()
    exact = CAMERA.project(gate.corners(1.5), pos, rot)
    for _ in range(30):
        est = estimate_gate(exact + rng.normal(0, 1.0, (4, 2)), CAMERA, pos, rot, 1.5)
        gate_map.update([(est.gate, est.covariance, 8.0)])
    (found,) = gate_map.confirmed().values()
    assert np.linalg.norm(found.center - gate.center) < 0.2
    assert abs(wrap(found.yaw - gate.yaw)) < 0.15


def seen(x, y, yaw=0.0, distance=5.0, sigma=0.1):
    return Gate(np.array([x, y, 2.0]), yaw), np.eye(4) * sigma ** 2, distance


def test_map_keeps_separate_gates_and_ignores_single_false_positive():
    gate_map = GateMap()
    for _ in range(5):
        gate_map.update([seen(5, 0), seen(10, 3, 0.5)])
    gate_map.update([seen(-8, 3)])
    assert len(gate_map.confirmed()) == 2


@pytest.mark.parametrize('distance', [7.0, 18.0])
def test_map_keeps_stacked_gates_separate(distance):
    """Bingkai gate bertumpuk saling menempel, jadi pusatnya hanya berjarak 2 m."""
    rng = np.random.default_rng(0)
    pos, rot = camera_pose()
    gates = [Gate(np.array([distance, 0, z]), 0.0) for z in (1.3, 3.3)]
    gate_map = GateMap()
    for _ in range(60):
        observations = []
        for gate in gates:
            corners = CAMERA.project(gate.corners(1.5), pos, rot) + rng.normal(0, 1.0, (4, 2))
            est = estimate_gate(corners, CAMERA, pos, rot, 1.5)
            observations.append((est.gate, est.covariance, np.linalg.norm(est.gate.center - pos)))
        gate_map.update(observations)
    heights = sorted(gate.center[2] for gate in gate_map.confirmed().values())
    assert len(heights) == 2 and np.allclose(heights, [1.3, 3.3], atol=0.3)


def far_view(x, y, sigma):
    return Gate(np.array([x, y, 2.0]), 0.0), np.diag([sigma, 0.1, 0.1, 0.1]) ** 2, x


@pytest.mark.parametrize('overlap, expected', [(True, 1), (False, 2)])
def test_occluded_gate_is_not_mapped_twice(overlap, expected):
    """Kasus nyata: batang gate dekat membelah gate jauh, YOLO melihatnya sebagai dua gate."""
    gate_map = GateMap()
    for _ in range(6):
        gate_map.update([far_view(17.5, 0, 1.0), far_view(23.5, 0, 2.0)], overlap=lambda a, b: overlap)
    assert len(gate_map.entries) == expected


def test_accurate_view_beats_wrong_far_estimate():
    """Perkiraan awal yang buruk tidak boleh menghalangi gate asli yang kemudian terukur akurat."""
    gate_map = GateMap()
    for _ in range(6):
        gate_map.update([far_view(24.0, 0, 1.5)], overlap=lambda a, b: True)
    for _ in range(6):
        gate_map.update([far_view(9.0, 0, 0.1)], overlap=lambda a, b: True)
    assert any(abs(g.center[0] - 9.0) < 0.2 for g in gate_map.confirmed().values())


def test_close_view_corrects_biased_far_view():
    """Kasus nyata di lintasan slalom: ratusan pengamatan jauh yang bias tidak boleh mengunci peta."""
    gate_map = GateMap()
    for _ in range(300):
        gate_map.update([seen(22.9, 8.4, distance=24, sigma=1.4)])
    for _ in range(10):
        gate_map.update([seen(24.9, 9.5, distance=6, sigma=0.1)])
    (found,) = gate_map.confirmed().values()
    assert np.linalg.norm(found.center[:2] - [24.9, 9.5]) < 0.2


def test_far_view_does_not_degrade_accurate_gate():
    gate_map = GateMap()
    for _ in range(20):
        gate_map.update([seen(10, 0, distance=3, sigma=0.03)])
    for _ in range(300):
        gate_map.update([seen(11, 0.5, distance=20, sigma=1.0)])
    (found,) = gate_map.confirmed().values()
    assert np.linalg.norm(found.center[:2] - [10, 0]) < 0.1


def test_phantom_gate_is_removed_when_it_should_be_visible():
    gate_map = GateMap()
    for _ in range(10):
        gate_map.update([seen(8, 0)])
    for _ in range(30):
        gate_map.update([], visible=lambda gate: True)
    assert not gate_map.confirmed()


def test_quaternion_round_trip():
    q = np.array([0.5, -0.1, 0.7, 0.3])
    q /= np.linalg.norm(q)
    assert np.allclose(quat_to_matrix(matrix_to_quat(quat_to_matrix(q))), quat_to_matrix(q))
