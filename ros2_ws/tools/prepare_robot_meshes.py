#!/usr/bin/env python3
"""Split the supplied assembled STL into ROS link visuals; standard library only.

Input files stay untouched. Generated binary STLs use metres, X forward (towards
the camera), Y left, Z up, with vertices local to their respective URDF links.
"""
import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path
import struct

RECORD = struct.Struct('<12fH')


def read_stl(path):
    data = path.read_bytes()
    if len(data) < 84 or len(data) != 84 + 50 * struct.unpack_from('<I', data, 80)[0]:
        raise ValueError(f'Expected binary STL: {path}')
    faces = [tuple(tuple(row[i:i+3]) for i in (3, 6, 9))
             for row in RECORD.iter_unpack(data[84:])]
    return data, faces


def bounds(faces):
    return [[min(v[k] for f in faces for v in f) for k in range(3)],
            [max(v[k] for f in faces for v in f) for k in range(3)]]


def components(faces):
    vertices, parent, face_ids = {}, [], []

    def root(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    for face in faces:
        ids = []
        for vertex in face:
            key = tuple(round(x, 4) for x in vertex)  # 0.1 micrometre, in mm.
            if key not in vertices:
                vertices[key] = len(parent)
                parent.append(len(parent))
            ids.append(vertices[key])
        a = root(ids[0])
        for i in ids[1:]:
            parent[root(i)] = a
        face_ids.append(ids[0])
    groups = {}
    for face, i in zip(faces, face_ids):
        groups.setdefault(root(i), []).append(face)
    return sorted(groups.values(), key=len, reverse=True)


def write_mesh(path, faces, transform, origin):
    records, dropped = [], 0
    for face in faces:
        v = [tuple(transform(p)[k] - origin[k] for k in range(3)) for p in face]
        a, b = ([v[1][k]-v[0][k] for k in range(3)],
                [v[2][k]-v[0][k] for k in range(3)])
        n = (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])
        length = math.sqrt(sum(x*x for x in n))
        if length < 1e-16:
            dropped += 1
            continue
        records.append(RECORD.pack(*(x/length for x in n), *(x for p in v for x in p), 0))
    path.write_bytes(b'ROS metres; X forward Y left Z up'.ljust(80, b'\0') +
                     struct.pack('<I', len(records)) + b''.join(records))
    return {'triangles': len(records), 'removed_degenerate': dropped,
            'origin_in_base_link_m': origin}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    project = Path(__file__).resolve().parents[2]
    parser.add_argument('--input-dir', type=Path, default=project/'file in')
    parser.add_argument('--package-dir', type=Path,
                        default=project/'ros2_ws/src/robot_description')
    args = parser.parse_args()
    source_report = {}
    for path in sorted(args.input_dir.glob('*.stl')):
        data, faces = read_stl(path)
        lo, hi = bounds(faces)
        source_report[path.name] = {'sha256': hashlib.sha256(data).hexdigest(),
                                   'triangles': len(faces), 'min_mm': lo, 'max_mm': hi,
                                   'size_mm': [hi[i]-lo[i] for i in range(3)]}
    _, faces = read_stl(args.input_dir/'Robot_hoanchinh.stl')
    parts = components(faces)
    descriptors = []
    for part in parts:
        lo, hi = bounds(part)
        descriptors.append(([hi[i]-lo[i] for i in range(3)],
                            [(hi[i]+lo[i])/2 for i in range(3)]))
    tyres = [c for size, c in descriptors
             if abs(size[0]-65) < .01 and abs(size[1]-65) < .01 and abs(size[2]-27) < .01]
    if len(tyres) != 2:
        raise ValueError('Expected two 65 x 65 x 27 mm tyres; inspect the assembly first')
    axle = [sum(c[i] for c in tyres)/2 for i in range(3)]

    def transform(p):
        return ((axle[0]-p[0])*.001, (p[2]-axle[2])*.001, (p[1]-axle[1])*.001)

    origins = {'chassis': (0., 0., 0.), 'left_wheel': (0., .1365, 0.),
               'right_wheel': (0., -.1365, 0.), 'caster': (.195, 0., -.0175),
               'camera_mount': (.180, 0., .0508), 'd435i': (.2125, 0., .13080085)}
    grouped = {name: [] for name in origins}
    assignments = []
    for part, (size, center) in zip(parts, descriptors):
        name = 'chassis'
        if abs(size[0]-25) < .01 and abs(size[2]-90) < .01:
            name = 'd435i'
        elif abs(size[0]-40) < .01 and abs(size[1]-88) < .01:
            name = 'camera_mount'
        elif abs(size[0]-57) < .01 and abs(size[1]-40) < .01:
            name = 'caster'
        elif (abs(center[0]-axle[0]) < .02 and abs(center[1]-axle[1]) < .02
              and abs(abs(center[2]-axle[2])-136.5) < 12):
            name = 'left_wheel' if center[2] > axle[2] else 'right_wheel'
        grouped[name].extend(part)
        assignments.append({'link_visual': name, 'triangles': len(part),
                            'size_mm': size, 'center_cad_mm': center})
    if any(not part for part in grouped.values()):
        raise ValueError('A required link visual was not identified')
    meshes = args.package_dir/'meshes'
    meshes.mkdir(parents=True, exist_ok=True)
    generated = {name: write_mesh(meshes/f'{name}.stl', part, transform, origins[name])
                 for name, part in grouped.items()}
    config = args.package_dir/'config'
    config.mkdir(parents=True, exist_ok=True)
    report = {'source_units': 'mm (confirmed by owner)', 'mesh_units': 'm',
              'axis_mapping': 'ROS = (-CAD_X, +CAD_Z, +CAD_Y), translated to axle midpoint',
              'cad_axle_midpoint_mm': axle, 'wheel_radius_m': .0325,
              'wheel_width_m': .027, 'wheel_track_m': .273,
              'caster_ball_radius_m': .015, 'ground_below_base_link_m': .0325,
              'sources': source_report, 'components': assignments, 'generated': generated}
    (config/'mesh_measurements.json').write_text(json.dumps(report, indent=2, ensure_ascii=False)+'\n')
    for name, info in generated.items():
        print(f'{name}: {info["triangles"]} triangles, origin {info["origin_in_base_link_m"]} m')


if __name__ == '__main__':
    main()
