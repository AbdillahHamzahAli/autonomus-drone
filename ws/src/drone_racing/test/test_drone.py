from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import yaml

from drone_racing import drone

CAMERA = yaml.safe_load((Path(__file__).parents[1] / 'config/camera.yaml').read_text())


@pytest.fixture
def model():
    return ET.fromstring(drone.model_sdf(CAMERA)).find('model')


def floats(element):
    return [float(v) for v in element.text.split()]


def test_model_mass_matches_the_parts_table(model):
    assert sum(float(m.text) for m in model.iter('mass')) == pytest.approx(drone.MASS, abs=1e-4)


def test_weight_is_balanced_between_the_motors():
    com = drone.whole()[1]
    assert np.abs(com[:2]).max() < 0.005


def test_inertia_of_a_known_box():
    box = drone.Part('box', (0.1, 0.2, 0.3), (0, 0, 0), 12.0, drone.BLACK)
    assert np.allclose(box.inertia(), np.diag([0.13, 0.10, 0.05]))
    turned = drone.Part('box', (0.1, 0.2, 0.3), (0, 0, 0), 12.0, drone.BLACK, np.pi / 2)
    assert np.allclose(turned.inertia(), np.diag([0.10, 0.13, 0.05]))


def test_motors_reach_the_measured_thrust(model):
    for motor in model.iterfind('plugin[motorConstant]'):
        thrust = float(motor.findtext('motorConstant')) * float(motor.findtext('maxRotVelocity')) ** 2
        assert thrust == pytest.approx(1.359 * 9.81, rel=1e-3)


def test_px4_and_gazebo_agree_on_every_motor(model):
    params = drone.px4_params()
    for i in range(4):
        x, y, _ = floats(model.find(f'link[@name="rotor_{i}"]/pose'))[:3]
        assert float(params[f'PX4_PARAM_CA_ROTOR{i}_PX']) == pytest.approx(x)
        assert float(params[f'PX4_PARAM_CA_ROTOR{i}_PY']) == pytest.approx(-y)     # PX4: y ke kanan
        motor = next(p for p in model.iterfind('plugin[motorNumber]') if p.findtext('motorNumber') == str(i))
        ccw = motor.findtext('turningDirection') == 'ccw'
        assert (float(params[f'PX4_PARAM_CA_ROTOR{i}_KM']) > 0) == ccw


def test_drone_stands_on_the_ground(model):
    base = model.find('link[@name="base_link"]')
    height = floats(base.find('pose'))[2]
    bottoms = [floats(c.find('pose'))[2] - floats(c.find('geometry/box/size'))[2] / 2 for c in base.iterfind('collision')]
    assert height + min(bottoms) == pytest.approx(0, abs=1e-6)
