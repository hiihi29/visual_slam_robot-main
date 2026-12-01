#!/usr/bin/env python3
"""Reconstruct and score an RTAB-Map RGB-D cloud from a saved database."""

import argparse
from collections import defaultdict
from io import BytesIO
import itertools
import json
import math
from pathlib import Path
import sqlite3
import struct
import xml.etree.ElementTree as ET
import zlib

from PIL import Image

from evaluate_saved_map import compose, pose


VOXEL_M = 0.05
SURFACE_SAMPLE_M = 0.10
MATCH_M = 0.10
PIXEL_STEP = 8
DEPTH_M = (0.15, 4.0)
ROOM_XY_M = 3.10
ROOM_Z_M = (0.0, 2.0)


def transform(point, matrix):
    x, y, z = point
    return tuple(matrix[i]*x + matrix[i+1]*y + matrix[i+2]*z + matrix[i+3]
                 for i in (0, 4, 8))


def calibration(blob):
    _, _, _, kind, width, height, nk, nd, nr, np, nt = struct.unpack_from('<11i', blob)
    if kind != 0 or nk != 9 or np != 12 or nt != 12 or len(blob) != 44 + 8*(nk+nd+nr+np) + 48:
        raise ValueError('Expected one rectified camera with K, P and a local transform')
    projection = struct.unpack_from('<12d', blob, 44 + 8*(nk+nd+nr))
    local = struct.unpack_from('<12f', blob, len(blob)-48)
    return width, height, projection[0], projection[5], projection[2], projection[6], local


def optimized_poses(connection):
    ids, poses = connection.execute(
        'SELECT opt_ids, opt_poses FROM Admin WHERE length(opt_poses)>12 ORDER BY rowid DESC LIMIT 1'
    ).fetchone()
    raw_ids, raw_poses = zlib.decompress(ids[:-12]), zlib.decompress(poses[:-12])
    node_ids = [value for value, in struct.iter_unpack('<i', raw_ids)]
    matrices = list(struct.iter_unpack('<12f', raw_poses))
    if not node_ids or len(node_ids) != len(matrices):
        raise ValueError('Optimized graph IDs and transforms differ')
    return dict(zip(node_ids, matrices))


def depth_image(blob):
    with Image.open(BytesIO(blob)) as image:
        if image.mode == 'RGBA':
            # RTAB-Map encodes float32 bytes as OpenCV BGRA, so reverse
            # Pillow's RGB channel order before reading the metric depth.
            red, green, blue, alpha = image.split()
            data = Image.merge('RGBA', (blue, green, red, alpha)).tobytes()
            return image.size, struct.iter_unpack('<f', data)
        if image.mode in ('I', 'I;16'):
            return image.size, ((value * 0.001,) for value in list(image.getdata()))
        raise ValueError(f'Unsupported depth format: {image.mode}')


def voxel(point, size):
    return tuple(math.floor(value/size) for value in point)


def reconstruct(connection, registration):
    poses = optimized_poses(connection)
    voxels = defaultdict(lambda: [0., 0., 0., 0., 0., 0., 0])
    frames = 0
    tx, ty, yaw = registration
    c, s = math.cos(yaw), math.sin(yaw)
    for node_id, depth, model, color in connection.execute(
        'SELECT id, depth, calibration, image FROM Data WHERE length(depth)>0 ORDER BY id'
    ):
        if node_id not in poses:
            continue
        w, h, fx, fy, cx, cy, local = calibration(model)
        size, depths = depth_image(depth)
        with Image.open(BytesIO(color)) as image:
            rgb = image.convert('RGB')
        if size != (w, h) or rgb.size != size or min(fx, fy) <= 0:
            raise ValueError(f'RGB-D dimensions or camera intrinsics invalid at node {node_id}')
        frames += 1
        colors = rgb.load()
        for index, (z,) in enumerate(depths):
            v, u = divmod(index, w)
            if u % PIXEL_STEP or v % PIXEL_STEP or not DEPTH_M[0] <= z <= DEPTH_M[1]:
                continue
            point = ((u-cx)*z/fx, (v-cy)*z/fy, z)
            x, y, z = transform(transform(point, local), poses[node_id])
            point = (tx+c*x-s*y, ty+s*x+c*y, z)
            if max(abs(point[0]), abs(point[1])) > ROOM_XY_M or not -0.15 <= z <= 2.15:
                continue
            cell = voxels[voxel(point, VOXEL_M)]
            for i, value in enumerate((*point, *colors[u, v])):
                cell[i] += value
            cell[6] += 1
    if not voxels:
        raise RuntimeError('No RGB-D points reconstructed from the optimized graph')
    return frames, [tuple(v/n for v in (x,y,z)) + tuple(round(v/n) for v in (r,g,b))
                    for x,y,z,r,g,b,n in voxels.values()]


def reference_boxes(world):
    boxes = []
    for model in ET.parse(world).getroot().findall('world/model'):
        for link in model.findall('link'):
            for collision in link.findall('collision'):
                geometry = collision.find('geometry')
                if geometry.find('plane') is not None:
                    continue
                size = geometry.findtext('box/size')
                if size is None:
                    raise ValueError('The reference must contain box collisions and a floor plane')
                x, y, z, yaw = compose(compose(pose(model), pose(link)), pose(collision))
                half_sizes = tuple(float(value)/2 for value in size.split())
                # Ignore the paper-thin start marker.
                if half_sizes[2] < 0.002:
                    continue
                boxes.append(((x,y,z), math.cos(yaw), math.sin(yaw), half_sizes,
                              'walls' if model.get('name').endswith('_wall') else 'furniture'))
    return boxes


def box_distance(point, box):
    (x,y,z), c, s, (hx,hy,hz), _ = box
    dx,dy,dz = point[0]-x,point[1]-y,point[2]-z
    delta = (abs(c*dx+s*dy)-hx, abs(-s*dx+c*dy)-hy, abs(dz)-hz)
    if max(delta) <= 0:
        return -max(delta)
    return math.sqrt(sum(max(0., value)**2 for value in delta))


def sample_axis(half_size):
    count = max(1, math.ceil(2*half_size/SURFACE_SAMPLE_M))
    return [2*half_size*(i+0.5)/count-half_size for i in range(count)]


def reference_samples(boxes):
    surfaces = defaultdict(set)
    surfaces['floor'].update((x,y,0.) for x,y in itertools.product(sample_axis(2.94), repeat=2))
    for (x,y,z), c, s, half_sizes, label in boxes:
        samples = [sample_axis(length) for length in half_sizes]
        for axis in range(3):
            faces = list(samples)
            faces[axis] = [-half_sizes[axis], half_sizes[axis]]
            for lx,ly,lz in itertools.product(*faces):
                point = (x+c*lx-s*ly,y+s*lx+c*ly,z+lz)
                if max(abs(point[0]),abs(point[1])) <= 2.941 and ROOM_Z_M[0] <= point[2] <= ROOM_Z_M[1]:
                    surfaces[label].add(point)
    return surfaces


def volumetric_ssim(reference, estimate, shape):
    # Extend the Gaussian SSIM window to three axes with the same weights.
    radius, sigma = 5, 1.5
    weights = [math.exp(-i*i/(2*sigma*sigma)) for i in range(-radius, radius+1)]
    total_weight = sum(weights)
    kernel = [w/total_weight for w in weights]

    def window_mean(values):
        nx, ny, nz = shape
        # Convolve only where the full window is in bounds, along each axis.
        vx, vy, vz = nx-2*radius, ny-2*radius, nz-2*radius
        rows = [
            sum(w*values[start+i] for i, w in enumerate(kernel))
            for start in (row*nx+x for row in range(ny*nz) for x in range(vx))
        ]
        planes = [
            sum(w*rows[start+i*vx] for i, w in enumerate(kernel))
            for start in ((z*ny+y)*vx+x for z in range(nz) for y in range(vy) for x in range(vx))
        ]
        stride = vx*vy
        return [
            sum(w*planes[start+i*stride] for i, w in enumerate(kernel))
            for start in range(vz*stride)
        ]

    mean_ref, mean_est = window_mean(reference), window_mean(estimate)
    # Masks are binary, so E[x²] = E[x] and E[y²] = E[y].
    mean_product = window_mean([x and y for x, y in zip(reference, estimate)])
    c1, c2 = 0.01**2, 0.03**2
    scores = [
        (2*x*y+c1)*(2*(xy-x*y)+c2) /
        ((x*x+y*y+c1)*(max(0., x-x*x)+max(0., y-y*y)+c2))
        for x, y, xy in zip(mean_ref, mean_est, mean_product)
    ]
    return sum(scores)/len(scores)


def voxel_metrics(points, surfaces):
    # Center-aligned 10 cm voxels include the floor at z=0 and cover the room.
    step = 0.10
    lower, shape = (-3.15, -3.15, -0.15), (63, 63, 24)

    def mask_index(point):
        indices = tuple(math.floor((v-origin)/step) for v, origin in zip(point, lower))
        if any(not 0 <= index < count for index, count in zip(indices, shape)):
            return None
        x, y, z = indices
        return (z*shape[1]+y)*shape[0]+x

    def occupied(source):
        return {index for point in source if (index := mask_index(point)) is not None}

    reference = occupied(itertools.chain.from_iterable(surfaces.values()))
    estimate = occupied(points)
    tp = len(reference & estimate)
    fp = len(estimate - reference)
    fn = len(reference - estimate)
    total = math.prod(shape)
    ref_mask = bytearray(total)
    est_mask = bytearray(total)
    for index in reference:
        ref_mask[index] = 1
    for index in estimate:
        est_mask[index] = 1
    return {
        'evaluation_voxel_m': step, 'origin_m': lower, 'shape_xyz': shape,
        'accuracy': (total-fp-fn)/total,
        'iou': tp/(tp+fp+fn) if tp+fp+fn else None,
        'precision': tp/(tp+fp) if tp+fp else None,
        'recall': tp/(tp+fn) if tp+fn else None,
        'f1': 2*tp/(2*tp+fp+fn) if 2*tp+fp+fn else None,
        'ssim_3d': volumetric_ssim(ref_mask, est_mask, shape),
        'ssim_window': 'Gaussian 11x11x11, sigma 1.5 voxels; empty=0, sampled surface=1.',
        'counts': {'true_positive': tp, 'false_positive': fp, 'false_negative': fn,
                   'true_negative': total-tp-fp-fn},
        'note': 'Binary surface masks. Empty denotes no sampled surface; it does not certify traversable space.',
    }


def measure(cloud, boxes):
    points = [point[:3] for point in cloud]
    errors = sorted(min(abs(point[2]), *(box_distance(point, box) for box in boxes)) for point in points)
    index = defaultdict(list)
    for point in points:
        index[voxel(point, MATCH_M)].append(point)

    def covered(point):
        i,j,k = voxel(point, MATCH_M)
        return any(math.dist(point, candidate) <= MATCH_M
                   for dx,dy,dz in itertools.product((-1,0,1), repeat=3)
                   for candidate in index.get((i+dx,j+dy,k+dz), ()))

    surfaces = reference_samples(boxes)
    coverage = {group: {'reference_samples': len(samples), 'within_0_10m': sum(map(covered, samples))}
                for group, samples in surfaces.items()}
    for entry in coverage.values():
        entry['fraction'] = entry['within_0_10m']/entry['reference_samples']
    return {
        'point_to_surface_rmse_m': math.sqrt(sum(error**2 for error in errors)/len(errors)),
        'point_to_surface_mae_m': sum(errors)/len(errors),
        'point_to_surface_p95_m': errors[math.ceil(0.95*len(errors))-1],
        'cloud_fraction_within_0_10m': sum(error <= MATCH_M for error in errors)/len(errors),
        'reference_fraction_within_0_10m': sum(x['within_0_10m'] for x in coverage.values())
        / sum(x['reference_samples'] for x in coverage.values()),
        'reference_coverage': coverage,
        'voxel_metrics': voxel_metrics(points, surfaces),
    }


def evaluate(database, output, world, registration):
    with sqlite3.connect(database.resolve().as_uri()+'?mode=ro', uri=True) as connection:
        frames, cloud = reconstruct(connection, registration)
        first, last = connection.execute('SELECT min(nullif(stamp,0)), max(nullif(stamp,0)) FROM Node').fetchone()
    report = {
        'method': 'Offline cloud from RGB-D keyframes and optimized poses, scored against simulated box surfaces and floor.',
        'world_from_map_xy_yaw': registration,
        'mapping_node_span_sim_s': last-first if first is not None and last > first else None,
        'mapping_time_note': 'Simulation timestamp span of saved graph nodes, excluding startup and database flush.',
        'frames': frames, 'points': len(cloud), 'depth_range_m': DEPTH_M,
        'pixel_step': PIXEL_STEP, 'voxel_m': VOXEL_M, 'reference_sample_m': SURFACE_SAMPLE_M,
        **measure(cloud, reference_boxes(world)),
    }
    output.mkdir(parents=True, exist_ok=True)
    (output/'cloud_metrics.json').write_text(json.dumps(report, indent=2)+'\n')
    with (output/'cloud_3d.ply').open('w') as f:
        f.write(f'ply\nformat ascii 1.0\nelement vertex {len(cloud)}\n'
                'property float x\nproperty float y\nproperty float z\n'
                'property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n')
        f.writelines(f'{x:.5f} {y:.5f} {z:.5f} {r} {g} {b}\n' for x,y,z,r,g,b in cloud)
    print(json.dumps(report, indent=2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('database', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--world', type=Path, required=True)
    parser.add_argument('--world-from-map', type=float, nargs=3, default=(0.,0.,0.))
    args = parser.parse_args()
    evaluate(args.database, args.output, args.world, args.world_from_map)


if __name__ == '__main__':
    main()
