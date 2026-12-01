#!/usr/bin/env python3
"""Inspect the final RTAB-Map occupancy grid stored in a simulation database."""

import argparse
from collections import Counter
from io import BytesIO
import json
import math
from pathlib import Path
import sqlite3
import struct
import zlib
import xml.etree.ElementTree as ET

from PIL import Image


def pose(element):
    entry = element.find('pose')
    values = [0.0] * 6 if entry is None else [float(value) for value in entry.text.split()]
    if len(values) != 6 or any(values[3:5]) or (entry is not None and entry.attrib):
        raise ValueError('Reference world must use local poses with yaw only')
    return values[0], values[1], values[2], values[5]


def compose(parent, local):
    x, y, z, yaw = parent
    dx, dy, dz, dyaw = local
    c, s = math.cos(yaw), math.sin(yaw)
    return x + c*dx - s*dy, y + s*dx + c*dy, z + dz, yaw + dyaw


def reference_geometry(world_path):
    world = ET.parse(world_path).getroot().find('world')
    boxes = []
    for model in world.findall('model'):
        for link in model.findall('link'):
            for collision in link.findall('collision'):
                geometry = collision.find('geometry')
                if geometry.find('plane') is not None:
                    continue
                shape = geometry.find('box/size')
                if shape is None:
                    raise ValueError('Reference evaluation expects box collisions and a ground plane')
                x, y, z, yaw = compose(compose(pose(model), pose(link)), pose(collision))
                dx, dy, dz = map(float, shape.text.split())
                # Use the same height band for every benchmark, regardless of
                # the mapper's own height filters.
                if z + dz/2 >= 0.02 and z - dz/2 <= 0.45:
                    boxes.append((x, y, math.cos(yaw), math.sin(yaw), dx/2, dy/2))
    return boxes


def structural_similarity(reference, estimate, side):
    # Wang et al. (2004), local Gaussian 11×11, sigma 1.5, valid windows.
    kernel = [math.exp(-offset**2 / (2 * 1.5**2)) for offset in range(-5, 6)]
    weight = sum(kernel)
    kernel = [value / weight for value in kernel]
    valid = side - len(kernel) + 1

    def blur(values):
        horizontal = [
            sum(weight * values[row*side + col + i] for i, weight in enumerate(kernel))
            for row in range(side) for col in range(valid)
        ]
        return [
            sum(weight * horizontal[(row+i)*valid + col] for i, weight in enumerate(kernel))
            for row in range(valid) for col in range(valid)
        ]

    means_ref, means_est = blur(reference), blur(estimate)
    squares_ref = blur([value**2 for value in reference])
    squares_est = blur([value**2 for value in estimate])
    products = blur([x*y for x, y in zip(reference, estimate)])
    c1, c2 = 0.01**2, 0.03**2
    scores = []
    for x, y, xx, yy, xy in zip(means_ref, means_est, squares_ref, squares_est, products):
        variance = max(0.0, xx-x*x) + max(0.0, yy-y*y)
        scores.append((2*x*y+c1)*(2*(xy-x*y)+c2) / ((x*x+y*y+c1)*(variance+c2)))
    return sum(scores)/len(scores) if scores else None


def obstacle_distances(reference, estimate, step):
    if not reference or not estimate:
        return None, None
    distances = [
        math.sqrt(min((x-u)**2 + (y-v)**2 for u, v in target))*step
        for source, target in ((reference, estimate), (estimate, reference))
        for x, y in source
    ]
    return math.sqrt(sum(value**2 for value in distances)/len(distances)), sum(distances)/len(distances)


def compare_to_world(world, grid, width, height, resolution, origin, world_from_map):
    boxes = reference_geometry(world)
    tx, ty, yaw = world_from_map
    c, s = math.cos(yaw), math.sin(yaw)
    # Fixed world ROI encompasses the interior and all four walls in
    # indoor_mapping.sdf. It is independent of the map rectangle.
    lower, upper, step = -3.05, 3.05, 0.05
    side = round((upper - lower) / step)
    counts = Counter()
    colors = {
        ('free', 'free'): (245, 245, 245), ('occupied', 'occupied'): (30, 30, 30),
        ('free', 'occupied'): (240, 155, 45), ('occupied', 'free'): (200, 31, 42),
        ('free', 'unknown'): (160, 200, 223), ('occupied', 'unknown'): (64, 107, 148),
    }
    pixels = []
    reference, estimate = [], []
    reference_obstacles, estimated_obstacles = [], []
    for iy in reversed(range(side)):
        y = lower + (iy + 0.5)*step
        for ix in range(side):
            x = lower + (ix + 0.5)*step
            occupied = any(
                abs(cb*(x-bx) + sb*(y-by)) <= hx and abs(-sb*(x-bx) + cb*(y-by)) <= hy
                for bx, by, cb, sb, hx, hy in boxes
            )
            expected = 'occupied' if occupied else 'free'
            dx, dy = x-tx, y-ty
            col = math.floor((c*dx + s*dy - origin[0]) / resolution)
            row = math.floor((-s*dx + c*dy - origin[1]) / resolution)
            value = grid[row*width + col] if 0 <= col < width and 0 <= row < height else 255
            actual = 'unknown' if value == 255 else 'occupied' if value >= 50 else 'free'
            counts[expected, actual] += 1
            pixels.extend(colors[expected, actual])
            reference.append(float(occupied))
            estimate.append(0.5 if actual == 'unknown' else float(actual == 'occupied'))
            if occupied:
                reference_obstacles.append((ix, iy))
            if actual == 'occupied':
                estimated_obstacles.append((ix, iy))

    hit = counts['occupied', 'occupied']
    false_obstacle = counts['free', 'occupied']
    false_free = counts['occupied', 'free']
    unknown_obstacle = counts['occupied', 'unknown']
    union = hit + false_obstacle + false_free + unknown_obstacle
    total = side**2
    rmse, mae = obstacle_distances(reference_obstacles, estimated_obstacles, step)
    f1_denominator = 2*hit + false_obstacle + false_free + unknown_obstacle
    return {
        'accuracy_on_full_roi': (hit + counts['free', 'free']) / total,
        'accuracy_note': 'Unknown cells count as incorrect over the fixed ROI.',
        'obstacle_distance_rmse_m': rmse,
        'obstacle_distance_mae_m': mae,
        'obstacle_distance_note': 'Nearest occupied cell in both directions, pooled per cell.',
        'ssim': structural_similarity(reference, estimate, side),
        'ssim_note': 'Free=0, occupied=1, unknown=0.5; Gaussian 11x11, sigma=1.5.',
        'obstacle_f1': 2*hit / f1_denominator if f1_denominator else None,
        'registration_world_from_map_xy_yaw': list(world_from_map),
        'registration_note': 'Fixed transform; default identity assumes the nominal Gazebo spawn.',
        'roi_world_xy_m': [lower, upper], 'sample_resolution_m': step, 'reference_z_m': [0.02, 0.45],
        'reference_geometry': 'SDF model box collisions intersecting the height band, projected onto XY.',
        'confusion': {ref: {value: counts[ref, value] for value in ('free', 'occupied', 'unknown')}
                      for ref in ('free', 'occupied')},
        'known_fraction_in_roi': 1 - sum(counts[ref, 'unknown'] for ref in ('free', 'occupied')) / side**2,
        'obstacle_precision': hit / (hit + false_obstacle) if hit + false_obstacle else None,
        'obstacle_recall': hit / (hit + false_free + unknown_obstacle)
        if hit + false_free + unknown_obstacle else None,
        'obstacle_iou_counting_unknown_as_missed': hit / union if union else None,
        'incorrect_free_obstacle_area_m2': false_free*step**2,
        'incorrect_occupied_free_area_m2': false_obstacle*step**2,
        'unknown_obstacle_area_m2': unknown_obstacle*step**2,
    }, f'P6\n{side} {side}\n255\n'.encode() + bytes(pixels)


def save_png(encoded, path):
    with Image.open(BytesIO(encoded)) as image:
        # Scale without smoothing so that each occupancy cell stays crisp.
        scale = max(1, 900 // max(image.size))
        image.resize((image.width*scale, image.height*scale), Image.NEAREST).save(path)


def evaluate(database, output, *, world=None, world_from_map=(0.0, 0.0, 0.0)):
    with sqlite3.connect(database.resolve().as_uri() + '?mode=ro', uri=True) as connection:
        integrity = connection.execute('PRAGMA integrity_check').fetchone()[0]
        nodes, first_stamp, last_stamp = connection.execute(
            'SELECT count(*), min(nullif(stamp, 0)), max(nullif(stamp, 0)) FROM Node'
        ).fetchone()
        row = connection.execute(
            'SELECT opt_map, opt_map_x_min, opt_map_y_min, opt_map_resolution FROM Admin '
            'WHERE length(opt_map) > 12 ORDER BY rowid DESC LIMIT 1'
        ).fetchone()
    if integrity != 'ok' or row is None:
        raise RuntimeError(f'No usable saved occupancy grid (integrity: {integrity})')
    encoded, origin_x, origin_y, resolution = row
    height, width, cv_type = struct.unpack('<iii', encoded[-12:])
    if cv_type != 1 or min(width, height) < 1 or not math.isfinite(resolution) or resolution <= 0:
        raise ValueError('Unexpected RTAB-Map occupancy matrix format')
    grid = zlib.decompress(encoded[:-12])
    if len(grid) != width * height or any(value not in (*range(101), 255) for value in set(grid)):
        raise ValueError('Invalid occupancy grid size or cell values')
    categories = Counter('unknown' if value == 255 else 'occupied' if value >= 50 else 'free'
                         for value in grid)
    known = categories['free'] + categories['occupied']
    report = {
        'database_integrity': integrity, 'database_nodes': nodes,
        'mapping_node_span_sim_s': last_stamp - first_stamp
        if first_stamp is not None and last_stamp > first_stamp else None,
        'mapping_time_note': 'Simulation timestamp span of saved nodes, excluding startup and database flush.',
        'resolution_m': resolution, 'width_cells': width, 'height_cells': height,
        'origin_map_m': [origin_x, origin_y],
        'cells': {key: categories[key] for key in ('free', 'occupied', 'unknown')},
        'known_fraction_of_grid_rectangle': known / len(grid),
        'area_m2': {key: categories[key] * resolution**2 for key in ('free', 'occupied', 'unknown')},
    }
    output.mkdir(parents=True, exist_ok=True)
    if world is not None:
        geometry, overlay = compare_to_world(
            world, grid, width, height, resolution, (origin_x, origin_y), world_from_map)
        report['indoor_mapping_reference'] = geometry
        (output / 'map_reference_overlay.ppm').write_bytes(overlay)
        save_png(overlay, output / 'map_reference_overlay.png')
    (output / 'map_metrics.json').write_text(json.dumps(report, indent=2) + '\n')
    # Portable grayscale map with map +Y up. Occupied is dark, free white.
    colors = bytes(155 if value == 255 else 25 if value >= 50 else 255 for value in grid)
    rows = (colors[start:start+width] for start in range(len(grid)-width, -1, -width))
    occupancy = f'P5\n{width} {height}\n255\n'.encode() + b''.join(rows)
    (output / 'occupancy.pgm').write_bytes(occupancy)
    save_png(occupancy, output / 'occupancy.png')
    print(json.dumps(report, indent=2))
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('database', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--world', type=Path, help='indoor_mapping.sdf reference geometry')
    parser.add_argument('--world-from-map', type=float, nargs=3, default=(0.0, 0.0, 0.0),
                        metavar=('X', 'Y', 'YAW'), help='Fixed registration in meters and radians')
    args = parser.parse_args()
    evaluate(args.database, args.output, world=args.world, world_from_map=args.world_from_map)


if __name__ == '__main__':
    main()
