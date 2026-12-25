"""Memotong model 3D drone menjadi badan dan empat baling-baling, supaya baling-baling bisa berputar di Gazebo.

File asli berisi satu mesh menyatu dengan sumbu glTF (y ke atas, z ke depan). Hasilnya satu GLB berisi mesh
`body` dan `prop_0` sampai `prop_3` pada sumbu badan (x depan, y kiri, z atas) dalam meter.
"""
import json
import struct

import numpy as np

# Diukur pada file asli, dalam satuannya sendiri
MOTOR = np.array([0.559, 0.631])   # jarak sumbu motor dari pusat: depan, kiri
PROP_REACH = 0.42                  # semua bilah berada dalam jarak ini dari sumbunya
PROP_BOTTOM = -0.088               # di atas ini baling-baling, di bawahnya motor
PROP_HEIGHT = -0.045               # bidang bilah
BELLY = -0.279

DTYPES = {5123: '<u2', 5125: '<u4', 5126: '<f4'}
WIDTHS = {'SCALAR': 1, 'VEC2': 2, 'VEC3': 3}


def read_glb(path):
    data = path.read_bytes()
    length = struct.unpack('<I', data[12:16])[0]
    doc, binary = json.loads(data[20:20 + length]), data[28 + length:]

    def accessor(index):
        a = doc['accessors'][index]
        view, width = doc['bufferViews'][a['bufferView']], WIDTHS[a['type']]
        start = view.get('byteOffset', 0) + a.get('byteOffset', 0)
        return np.frombuffer(binary, DTYPES[a['componentType']], a['count'] * width, start).reshape(-1, width)

    primitive = doc['meshes'][0]['primitives'][0]
    vertices = {name: accessor(i) for name, i in primitive['attributes'].items()}
    images = []
    for image in doc['images']:
        view = doc['bufferViews'][image['bufferView']]
        start = view.get('byteOffset', 0)
        images.append(binary[start:start + view['byteLength']])
    return doc, vertices, accessor(primitive['indices']).reshape(-1, 3).astype(np.int64), images


def write_glb(path, doc, meshes, images):
    """meshes = {nama: (vertices, faces)}; semuanya memakai material pertama dari `doc`."""
    chunks, views, accessors, out = [], [], [], []

    def add_view(data, **extra):
        views.append({'buffer': 0, 'byteOffset': sum(map(len, chunks)), 'byteLength': len(data), **extra})
        chunks.append(data + b'\0' * (-len(data) % 4))
        return len(views) - 1

    def add(array, kind, component, target, **extra):
        accessors.append({'bufferView': add_view(array.tobytes(), target=target), 'componentType': component,
                          'count': len(array), 'type': kind, **extra})
        return len(accessors) - 1

    for name, (vertices, faces) in meshes.items():
        attributes = {}
        for key, values in vertices.items():
            limits = {'min': values.min(0).tolist(), 'max': values.max(0).tolist()} if key == 'POSITION' else {}
            attributes[key] = add(values.astype('<f4'), f'VEC{values.shape[1]}', 5126, 34962, **limits)
        indices = add(faces.astype('<u4').ravel(), 'SCALAR', 5125, 34963)
        out.append({'name': name, 'primitives': [{'attributes': attributes, 'indices': indices, 'material': 0}]})
    doc_images = [{'name': i['name'], 'mimeType': i['mimeType'], 'bufferView': add_view(data)}
                  for i, data in zip(doc['images'], images)]
    binary = b''.join(chunks)
    text = json.dumps({
        'asset': {'version': '2.0'}, 'scene': 0, 'scenes': [{'nodes': list(range(len(out)))}],
        'nodes': [{'name': m['name'], 'mesh': i} for i, m in enumerate(out)], 'meshes': out,
        'materials': doc['materials'], 'textures': doc['textures'], 'images': doc_images,
        **({'samplers': doc['samplers']} if 'samplers' in doc else {}),
        'accessors': accessors, 'bufferViews': views, 'buffers': [{'byteLength': len(binary)}]}).encode()
    text += b' ' * (-len(text) % 4)
    path.write_bytes(struct.pack('<III', 0x46546C67, 2, 28 + len(text) + len(binary))
                     + struct.pack('<II', len(text), 0x4E4F534A) + text
                     + struct.pack('<II', len(binary), 0x004E4942) + binary)


def split(vertices, faces, scale, prop_radius, base_height, rotors):
    """{nama: (vertices, faces)}. Baling-baling berpusat di sumbunya sendiri dan disesuaikan ke `prop_radius`."""
    vertices = {k: v[:, [2, 0, 1]] if k in ('POSITION', 'NORMAL') else v for k, v in vertices.items()}
    position = vertices['POSITION']
    center = position[faces].mean(axis=1)

    def pick(mask, origin, factor):
        used, renumbered = np.unique(faces[mask], return_inverse=True)
        part = {k: v[used] for k, v in vertices.items()}
        part['POSITION'] = (part['POSITION'] - origin) * factor
        return part, renumbered.reshape(-1, 3)

    out, body = {}, np.ones(len(faces), bool)
    for i, (sx, sy, _) in enumerate(rotors):
        axis = MOTOR * [sx, sy]
        prop = (np.hypot(*(center[:, :2] - axis).T) < PROP_REACH) & (center[:, 2] > PROP_BOTTOM)
        body &= ~prop
        reach = np.hypot(*(position[faces[prop]].reshape(-1, 3)[:, :2] - axis).T).max()
        out[f'prop_{i}'] = pick(prop, [*axis, PROP_HEIGHT], [prop_radius / reach, prop_radius / reach, scale])
    out['body'] = pick(body, [0, 0, BELLY + base_height / scale], scale)
    return out
