"""Membuat world Gazebo dari file lintasan YAML."""
import argparse
import math
from pathlib import Path

import cv2
import numpy as np

from .track import load_track

ORANGE = (1.0, 0.33, 0.02)
GROUND = (0.35, 0.4, 0.36)
FLOOR_SIZE = 70.0   # sisi lantai bertekstur, meter; sekitar 1.7 cm per piksel


def texture(rng, size, color, contrast=0.3):
    """Bercak acak dari kasar sampai halus (gambar BGR), supaya VIO punya titik untuk dilacak dari segala jarak."""
    noise = np.zeros((size, size), np.float32)
    cells = 16
    while cells <= size:
        layer = rng.uniform(-1, 1, (cells, cells)).astype(np.float32)
        noise += cv2.resize(layer, (size, size), interpolation=cv2.INTER_CUBIC)
        cells *= 4
    noise *= contrast / noise.std()
    return (np.clip((1 + noise)[:, :, None] * np.array(color[::-1]), 0, 1) * 255).astype(np.uint8)


def _textured(path):
    return f'<material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse><specular>0 0 0 1</specular>' \
           f'<pbr><metal><albedo_map>{path}</albedo_map><roughness>1</roughness><metalness>0</metalness>' \
           f'</metal></pbr></material>'


def floor_sdf(center, path):
    """Lapisan bertekstur sedikit di atas lantai polos, hanya untuk dilihat kamera."""
    return f'<model name="floor"><static>true</static><pose>{center[0]:.2f} {center[1]:.2f} 0.005 0 0 0</pose>' \
           f'<link name="link"><visual name="visual"><geometry><plane><normal>0 0 1</normal>' \
           f'<size>{FLOOR_SIZE} {FLOOR_SIZE}</size></plane></geometry>{_textured(path)}</visual></link></model>'


def _box(name, xyz, size, color, emissive=0.0, collision=True, texture_path=None):
    pose = ' '.join(f'{v:.4f}' for v in xyz)
    dims = ' '.join(f'{v:.4f}' for v in size)
    rgb = ' '.join(f'{c:.3f}' for c in color)
    glow = ' '.join(f'{c * emissive:.3f}' for c in color)
    geometry = f'<geometry><box><size>{dims}</size></box></geometry>'
    material = _textured(texture_path) if texture_path else \
        f'<material><ambient>{rgb} 1</ambient><diffuse>{rgb} 1</diffuse>' \
        f'<specular>0.1 0.1 0.1 1</specular><emissive>{glow} 1</emissive></material>'
    body = f'<visual name="{name}_v"><pose>{pose} 0 0 0</pose>{geometry}{material}</visual>'
    if collision:
        body += f'<collision name="{name}_c"><pose>{pose} 0 0 0</pose>{geometry}</collision>'
    return body


def gate_sdf(name, gate, inner, bar, depth, color=ORANGE):
    """Bingkai kotak dengan dua kaki sampai ke tanah."""
    x, y, z = gate.center
    offset, outer = (inner + bar) / 2, inner + 2 * bar
    leg = z - outer / 2
    parts = [
        _box('top', (0, 0, offset), (depth, outer, bar), color, 0.25),
        _box('bottom', (0, 0, -offset), (depth, outer, bar), color, 0.25),
        _box('left', (0, offset, 0), (depth, bar, inner), color, 0.25),
        _box('right', (0, -offset, 0), (depth, bar, inner), color, 0.25),
    ]
    if leg > 0.02:
        for side, sy in (('leg_l', offset), ('leg_r', -offset)):
            parts.append(_box(side, (0, sy, -outer / 2 - leg / 2), (0.05, 0.05, leg), (0.15, 0.15, 0.15)))
    return f'<model name="{name}"><static>true</static>' \
           f'<pose>{x:.4f} {y:.4f} {z:.4f} 0 0 {gate.yaw:.5f}</pose>' \
           f'<link name="link">{"".join(parts)}</link></model>'


def scenery_sdf(gates, rng, count=14, textures=None):
    """Kotak-kotak di luar lintasan supaya latar kamera tidak polos."""
    centers = np.array([g.center[:2] for g in gates])
    middle, reach = centers.mean(axis=0), np.ptp(centers, axis=0).max() / 2
    out = []
    for i in range(count):
        angle = 2 * math.pi * (i + rng.uniform(-0.3, 0.3)) / count
        r = reach + rng.uniform(9, 18)
        size = rng.uniform([1, 1, 1], [4, 4, 5])
        color = rng.uniform(0.15, 0.75, 3)
        path = textures[i % len(textures)] if textures else None
        x, y = middle + r * np.array([math.cos(angle), math.sin(angle)])
        out.append(f'<model name="scenery_{i}"><static>true</static>'
                   f'<pose>{x:.2f} {y:.2f} {size[2] / 2:.2f} 0 0 {rng.uniform(0, 3.14):.2f}</pose>'
                   f'<link name="link">{_box("box", (0, 0, 0), size, color, texture_path=path)}</link></model>')
    return ''.join(out)


def world_sdf(body, ground=GROUND, sky=(0.6, 0.75, 0.9), ambient=0.5, sun=0.9,
              sun_dir=(0.3, 0.5, -0.8), name='race'):
    g, s = (' '.join(f'{c:.3f}' for c in v) for v in (ground, sky))
    d = ' '.join(f'{v:.3f}' for v in sun_dir)
    return f'''<?xml version="1.0" encoding="UTF-8"?>
<!-- Dibuat oleh make_world.py dari file lintasan. Jangan diedit langsung. -->
<sdf version="1.9">
  <world name="{name}">
    <physics type="ode">
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>250</real_time_update_rate>
    </physics>
    <gravity>0 0 -9.8</gravity>
    <magnetic_field>6e-06 2.3e-05 -4.2e-05</magnetic_field>
    <atmosphere type="adiabatic"/>
    <scene>
      <grid>false</grid>
      <ambient>{ambient} {ambient} {ambient} 1</ambient>
      <background>{s} 1</background>
      <shadows>true</shadows>
    </scene>
    <light name="sun" type="directional">
      <pose>0 0 100 0 0 0</pose>
      <cast_shadows>true</cast_shadows>
      <direction>{d}</direction>
      <diffuse>{sun} {sun} {sun} 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
    </light>
    <!-- Jakarta: deklinasi magnet hampir nol, jadi arah hadap PX4 cocok dengan Gazebo -->
    <spherical_coordinates>
      <surface_model>EARTH_WGS84</surface_model>
      <world_frame_orientation>ENU</world_frame_orientation>
      <latitude_deg>-6.1754</latitude_deg>
      <longitude_deg>106.8272</longitude_deg>
      <elevation>10</elevation>
    </spherical_coordinates>
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision"><geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry></collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry>
          <material><ambient>{g} 1</ambient><diffuse>{g} 1</diffuse><specular>0 0 0 1</specular></material>
        </visual>
      </link>
    </model>
    {body}
  </world>
</sdf>
'''


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('track')
    parser.add_argument('output')
    args = parser.parse_args()
    track = load_track(args.track)
    body = ''.join(gate_sdf(f'gate_{i}', g, track.inner, track.bar, track.depth)
                   for i, g in enumerate(track.gates))
    folder = Path(args.output).resolve().parent / 'textures'
    folder.mkdir(exist_ok=True)
    rng = np.random.default_rng(3)
    walls = []
    for i in range(4):
        walls.append(folder / f'wall_{i}.png')
        # Abu-abu: kotak kecokelatan bertekstur terdeteksi YOLO sebagai gate
        cv2.imwrite(str(walls[-1]), texture(rng, 512, np.full(3, rng.uniform(0.3, 0.7))))
    cv2.imwrite(str(folder / 'floor.png'), texture(rng, 4096, GROUND))
    body += floor_sdf(np.mean([g.center[:2] for g in track.gates], axis=0), folder / 'floor.png')
    body += scenery_sdf(track.gates, np.random.default_rng(7), textures=walls)
    with open(args.output, 'w') as f:
        f.write(world_sdf(body))
    print(f'{args.output}: {len(track.gates)} gate')


if __name__ == '__main__':
    main()
