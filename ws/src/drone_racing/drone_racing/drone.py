"""Drone balap 5 inci. Ukuran, massa, dan tenaga drone hanya ditulis di sini.

Dari tabel ini diturunkan model Gazebo, parameter PX4, dan ukuran badan yang dipakai wasit.
Sumbu: x depan, y kiri, z atas, titik nol di pelat bawah tempat IMU.
"""
from dataclasses import dataclass
import math

import numpy as np

MODEL = 'racer5'
GRAVITY = 9.81

ARM = 0.078                # jarak motor dari pusat pada x dan y (jarak diagonal antarmotor 220 mm)
PROP_RADIUS = 0.0635       # 5 inci
PROP_Z = 0.026
PROP_MASS = 0.0045
BASE_HEIGHT = 0.026        # tinggi titik nol dari tanah saat drone mendarat

# Uji motor 2207 1950KV + Gemfan 51433 pada 6S: 1359 gf pada 31268 RPM
MAX_SPEED = 31268 * 2 * math.pi / 60        # rad/s
MAX_THRUST = 1.359 * GRAVITY                # newton per motor
IDLE_SPEED = 150.0
MOMENT_CONSTANT = 0.013                     # torsi / dorong, meter; perkiraan untuk baling-baling 5 inci

# Dari segala arah hadap, termasuk baling-baling
BODY_HALF_WIDTH = math.hypot(ARM, ARM) + PROP_RADIUS
BODY_HALF_HEIGHT = 0.12    # termasuk saat miring sekitar 35 derajat

# Urutan motor PX4: kanan depan, kiri belakang, kiri depan, kanan belakang. +1 = berputar ccw
ROTORS = ((1, -1, 1), (-1, 1, 1), (1, 1, -1), (-1, -1, -1))

CARBON, METAL, BLACK = (0.06, 0.06, 0.07), (0.45, 0.45, 0.5), (0.02, 0.02, 0.02)
BATTERY, BOARD, PROP = (0.1, 0.12, 0.45), (0.05, 0.25, 0.1), (0.1, 0.7, 0.75)


@dataclass(frozen=True)
class Part:
    name: str
    size: tuple        # kotak: (x, y, z); silinder tegak: (jari-jari, tinggi)
    pos: tuple
    mass: float        # kg
    color: tuple
    yaw: float = 0.0

    @property
    def geometry(self):
        if len(self.size) == 2:
            return f'<cylinder><radius>{self.size[0]}</radius><length>{self.size[1]}</length></cylinder>'
        return f'<box><size>{" ".join(map(str, self.size))}</size></box>'

    def inertia(self):
        """Matriks inersia terhadap pusat massa bagian ini, pada sumbu badan."""
        if len(self.size) == 2:
            r, h = self.size
            side = (3 * r * r + h * h) / 12
            return self.mass * np.diag([side, side, r * r / 2])
        x, y, z = (v * v / 12 for v in self.size)
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        rot = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
        return self.mass * rot @ np.diag([y + z, x + z, x + y]) @ rot.T


def _parts():
    parts = [
        Part('plate_bottom', (0.17, 0.040, 0.003), (0.0, 0, 0), 0.032, CARBON),
        Part('plate_top', (0.15, 0.036, 0.002), (0.0, 0, 0.030), 0.014, CARBON),
        Part('stack', (0.036, 0.036, 0.018), (-0.030, 0, 0.013), 0.045, BOARD),            # FC, ESC, kabel
        Part('computer', (0.060, 0.038, 0.020), (0.030, 0, 0.014), 0.120, METAL),          # komputer untuk YOLO
        Part('battery', (0.076, 0.038, 0.040), (-0.013, 0, 0.051), 0.195, BATTERY),        # 6S 1100 mAh
        Part('gps', (0.018, 0.018, 0.006), (-0.066, 0, 0.034), 0.010, BLACK),
        Part('antenna', (0.003, 0.050), (-0.080, 0, 0.050), 0.008, BLACK),
    ]
    for i, (sx, sy, _) in enumerate(ROTORS):
        x, y = sx * ARM, sy * ARM
        parts += [
            Part(f'arm_{i}', (0.110, 0.013, 0.005), (x / 2, y / 2, 0.0), 0.011, CARBON, math.atan2(y, x)),
            Part(f'motor_{i}', (0.0145, 0.018), (x, y, 0.0115), 0.034, METAL),
            Part(f'foot_{i}', (0.005, 0.0235), (x, y, -0.01425), 0.002, BLACK),
        ]
    return tuple(parts)


PARTS = _parts()
CAMERA_MASS = 0.010
MASS = sum(p.mass for p in PARTS) + CAMERA_MASS + len(ROTORS) * PROP_MASS
THRUST_TO_WEIGHT = len(ROTORS) * MAX_THRUST / (MASS * GRAVITY)


def combine(bodies):
    """Massa, pusat massa, dan inersia gabungan dari [(massa, posisi, inersia), ...]."""
    mass = sum(m for m, _, _ in bodies)
    com = sum(m * np.asarray(p, float) for m, p, _ in bodies) / mass
    inertia = np.zeros((3, 3))
    for m, p, own in bodies:
        d = np.asarray(p, float) - com
        inertia += own + m * (d @ d * np.eye(3) - np.outer(d, d))
    return mass, com, inertia


def airframe():
    """Badan tanpa kamera dan baling-baling, keduanya link sendiri di Gazebo."""
    return combine([(p.mass, p.pos, p.inertia()) for p in PARTS])


def whole():
    props = [(PROP_MASS, (sx * ARM, sy * ARM, PROP_Z), np.zeros((3, 3))) for sx, sy, _ in ROTORS]
    return combine([airframe(), *props])


def px4_params():
    """Parameter PX4 yang bergantung pada fisika drone, dengan airframe x500 bawaan PX4 (4001) sebagai dasar."""
    inertia = whole()[2]
    torque = len(ROTORS) * MAX_THRUST * np.array([ARM, ARM, MOMENT_CONSTANT])
    # PID bawaan PX4 cocok untuk x500. K mengecilkannya sebanding dengan percepatan sudut per satuan perintah.
    x500 = 4 * 11.3 * np.array([0.174, 0.174, 0.016]) / [0.0217, 0.0217, 0.040]
    gain = x500 / (torque / np.diag(inertia))
    params = {
        'MC_ROLLRATE_K': gain[0], 'MC_PITCHRATE_K': gain[1],
        'MC_YAWRATE_K': 2.5 * gain[2],     # yaw x500 terlalu lambat untuk menoleh ke gate berikutnya
        'MC_YAW_TQ_CUTOFF': 10.0,          # Hz, bawaan 2
        'THR_MDL_FAC': 1.0,       # dorong sebanding kuadrat putaran
        'MPC_THR_HOVER': 1 / THRUST_TO_WEIGHT,
        'MPC_THR_MIN': 0.02,      # bawaan 0.12 hampir sama dengan gaya melayang drone ini
    }
    for i, (sx, sy, spin) in enumerate(ROTORS):
        params |= {f'CA_ROTOR{i}_PX': sx * ARM, f'CA_ROTOR{i}_PY': -sy * ARM,
                   f'CA_ROTOR{i}_KM': spin * MOMENT_CONSTANT,
                   f'SIM_GZ_EC_MIN{i + 1}': int(IDLE_SPEED), f'SIM_GZ_EC_MAX{i + 1}': int(MAX_SPEED)}
    return {f'PX4_PARAM_{k}': str(v if isinstance(v, int) else round(float(v), 5)) for k, v in params.items()}


# --- Model Gazebo ---

def _pose(xyz, yaw=0.0):
    return f'<pose>{" ".join(f"{v:.5f}" for v in xyz)} 0 0 {yaw:.5f}</pose>'


def _inertial(mass, com, inertia):
    names = (('ixx', 0, 0), ('iyy', 1, 1), ('izz', 2, 2), ('ixy', 0, 1), ('ixz', 0, 2), ('iyz', 1, 2))
    terms = ''.join(f'<{n}>{inertia[i, j]:.4e}</{n}>' for n, i, j in names)
    return f'<inertial>{_pose(com)}<mass>{mass:.5f}</mass><inertia>{terms}</inertia></inertial>'


def _visual(part):
    rgb = ' '.join(map(str, part.color))
    return f'<visual name="{part.name}">{_pose(part.pos, part.yaw)}<geometry>{part.geometry}</geometry>' \
           f'<material><ambient>{rgb} 1</ambient><diffuse>{rgb} 1</diffuse>' \
           f'<specular>0.3 0.3 0.3 1</specular></material></visual>'


def _noise(axes, stddev):
    return ''.join(f'<{a}><noise type="gaussian"><mean>0</mean><stddev>{stddev}</stddev></noise></{a}>' for a in axes)


def _sensors():
    """Sensor dan deraunya sama dengan x500 bawaan PX4. Namanya dicari oleh PX4."""
    def sensor(name, kind, rate, body=''):
        return f'<sensor name="{name}" type="{kind}"><gz_frame_id>base_link</gz_frame_id>' \
               f'<always_on>1</always_on><update_rate>{rate}</update_rate>{body}</sensor>'
    return (
        sensor('air_pressure_sensor', 'air_pressure', 50,
               f'<air_pressure>{_noise(["pressure"], 3)}</air_pressure>')
        + sensor('magnetometer_sensor', 'magnetometer', 100, f'<magnetometer>{_noise("xyz", 0.0001)}</magnetometer>')
        + sensor('imu_sensor', 'imu', 250,
                 f'<imu><angular_velocity>{_noise("xyz", 0.0008726646)}</angular_velocity>'
                 f'<linear_acceleration>{_noise("xy", 0.00637)}{_noise("z", 0.00686)}</linear_acceleration></imu>')
        + sensor('navsat_sensor', 'navsat', 30))


def _camera(camera):
    x, y, z = camera['position']
    size = 0.019
    housing = Part('housing', (size, size, size), (-size / 2 - 0.002, 0, 0), CAMERA_MASS, BLACK)
    return f'''
    <link name="camera_link">
      <pose relative_to="base_link">{x} {y} {z} 0 {-camera['pitch_up']} 0</pose>
      {_inertial(CAMERA_MASS, housing.pos, housing.inertia())}
      {_visual(housing)}
      <sensor name="fpv" type="camera">
        <topic>/camera/image</topic>
        <always_on>1</always_on>
        <update_rate>30</update_rate>
        <camera>
          <horizontal_fov>{camera['hfov']}</horizontal_fov>
          <image><width>{camera['width']}</width><height>{camera['height']}</height></image>
          <clip><near>0.02</near><far>200</far></clip>
        </camera>
      </sensor>
    </link>
    <joint name="camera_joint" type="fixed"><parent>base_link</parent><child>camera_link</child></joint>'''


def _rotor(i, sx, sy, spin):
    disc = Part('disc', (PROP_RADIUS, 0.005), (0, 0, 0), PROP_MASS, PROP)
    blades = ''.join(
        _visual(Part(f'blade_{k}', (PROP_RADIUS, 0.012, 0.0015),
                     (PROP_RADIUS / 2 * math.cos(a), PROP_RADIUS / 2 * math.sin(a), 0), 0, PROP, a))
        for k, a in enumerate(np.arange(3) * 2 * math.pi / 3))
    return f'''
    <link name="rotor_{i}">
      <pose relative_to="base_link">{sx * ARM} {sy * ARM} {PROP_Z} 0 0 0</pose>
      {_inertial(PROP_MASS, disc.pos, disc.inertia())}
      {blades}
      <collision name="collision"><geometry>{disc.geometry}</geometry></collision>
    </link>
    <joint name="rotor_{i}_joint" type="revolute">
      <parent>base_link</parent><child>rotor_{i}</child>
      <axis><xyz>0 0 1</xyz><limit><lower>-1e+16</lower><upper>1e+16</upper></limit></axis>
    </joint>
    <plugin filename="gz-sim-multicopter-motor-model-system" name="gz::sim::systems::MulticopterMotorModel">
      <jointName>rotor_{i}_joint</jointName>
      <linkName>rotor_{i}</linkName>
      <turningDirection>{'ccw' if spin > 0 else 'cw'}</turningDirection>
      <timeConstantUp>0.02</timeConstantUp>
      <timeConstantDown>0.03</timeConstantDown>
      <maxRotVelocity>{MAX_SPEED:.1f}</maxRotVelocity>
      <motorConstant>{MAX_THRUST / MAX_SPEED ** 2:.5e}</motorConstant>
      <momentConstant>{MOMENT_CONSTANT}</momentConstant>
      <commandSubTopic>command/motor_speed</commandSubTopic>
      <motorNumber>{i}</motorNumber>
      <rotorDragCoefficient>2.5e-05</rotorDragCoefficient>
      <rollingMomentCoefficient>1e-07</rollingMomentCoefficient>
      <rotorVelocitySlowdownSim>10</rotorVelocitySlowdownSim>
      <motorType>velocity</motorType>
    </plugin>'''


def model_sdf(camera):
    """camera = isi config/camera.yaml."""
    foot = Part('feet', (2 * ARM, 2 * ARM, 0.004), (0, 0, 0.002 - BASE_HEIGHT), 0, BLACK)
    body = Part('body', (0.17, 0.04, 0.074), (0, 0, 0.035), 0, BLACK)
    collisions = ''.join(f'<collision name="{p.name}">{_pose(p.pos)}<geometry>{p.geometry}</geometry></collision>'
                         for p in (foot, body))
    return f'''<?xml version="1.0" encoding="UTF-8"?>
<!-- Dibuat oleh drone.py. Jangan diedit langsung. -->
<sdf version="1.9">
  <model name="{MODEL}">
    <link name="base_link">
      <pose>0 0 {BASE_HEIGHT} 0 0 0</pose>
      {_inertial(*airframe())}
      {''.join(map(_visual, PARTS))}
      {collisions}
      {_sensors()}
    </link>{_camera(camera)}{''.join(_rotor(i, *r) for i, r in enumerate(ROTORS))}
    <!-- Posisi asli untuk wasit. Tidak dipakai oleh sistem terbang. -->
    <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
      <dimensions>3</dimensions>
      <odom_publish_frequency>100</odom_publish_frequency>
      <odom_topic>/ground_truth</odom_topic>
      <!-- Jangan dihapus: topik bawaannya dibaca PX4 sebagai external vision, jadi posisi asli bocor ke EKF2 -->
      <odom_covariance_topic>/ground_truth_covariance</odom_covariance_topic>
      <odom_frame>world</odom_frame>
      <robot_base_frame>{MODEL}</robot_base_frame>
    </plugin>
  </model>
</sdf>
'''


def write_model(models_dir, camera):
    folder = models_dir / MODEL
    folder.mkdir(parents=True, exist_ok=True)
    (folder / 'model.sdf').write_text(model_sdf(camera))
    (folder / 'model.config').write_text(
        f'<?xml version="1.0"?>\n<model><name>{MODEL}</name><version>1.0</version>'
        f'<sdf version="1.9">model.sdf</sdf><description>Drone balap 5 inci</description></model>\n')
