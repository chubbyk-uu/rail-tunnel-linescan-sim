#!/usr/bin/env python3
"""Headless OptiX geometry samples from a verified curve dynamics run."""
import argparse
import json
from pathlib import Path
import subprocess
import tempfile

import numpy as np
from PIL import Image
import yaml
from ament_index_python.packages import get_package_prefix
from ssb_tools.planar_alignment import PlanarAlignment
from ssb_tools.session import sha256_file
from ssb_tools.validate_curve_dynamics import project, read_csv


def load_mesh(path):
    vertices, coordinates, triangles, indices = [], [], [], []
    with path.open() as stream:
        for line in stream:
            fields = line.split()
            if not fields:
                continue
            if fields[0] == 'v':
                vertices.append([float(value) for value in fields[1:]])
            elif fields[0] == 'vt':
                coordinates.append([float(value) for value in fields[1:]])
            elif fields[0] == 'f':
                face = np.array([part.split('/')[:2] for part in fields[1:]], dtype=int) - 1
                if face.shape != (3, 2) or np.any(face < 0):
                    raise ValueError('probe requires positive triangular OBJ vertex and UV indices')
                triangles.append(face[:, 0])
                indices.append(face[:, 1])
    return tuple(np.asarray(values) for values in (vertices, coordinates, triangles, indices))


def reference_hit(origin, direction, start, first, second):
    normal = np.cross(direction, second)
    determinant = np.einsum('ij,ij->i', first, normal)
    relative = origin - start
    cross = np.cross(relative, first)
    with np.errstate(divide='ignore', invalid='ignore'):
        u = np.einsum('ij,ij->i', relative, normal) / determinant
        v = np.einsum('ij,j->i', cross, direction) / determinant
        distance = np.einsum('ij,ij->i', second, cross) / determinant
    valid = (np.abs(determinant) > 1e-12) & (u >= 0) & (v >= 0) & (u + v <= 1) & (distance > 0)
    return float(np.min(distance[valid], initial=np.inf))


def probe(directory, wall, output):
    capture = directory / 'evaluation/physical/capture.yaml'
    summary = json.loads((directory / 'summary.json').read_text())
    if not summary['complete'] or summary['config']['sha256'] != sha256_file(capture):
        raise ValueError('dynamics summary and archived capture configuration do not match')
    config = yaml.safe_load(capture.read_text())
    alignment = PlanarAlignment(config['motion']['curve_dynamics']['curvature_knots'])
    trace = directory / 'evaluation/contact.csv'
    dynamics = read_csv(trace)
    dynamics = dynamics[dynamics['t'] >= 0]
    fields = ('x', 'y', 'z', 'roll', 'pitch', 'yaw', 'scan')
    body = np.column_stack([dynamics[field] for field in fields])
    stations = project(alignment, body[:, :2])[0]
    phase, unique_rows = np.unique(np.maximum.accumulate(body[:, -1]), return_index=True)
    sections = (('entry', 1.), ('left', 12.), ('reversal', 20.), ('right', 27.), ('exit', 39.))
    # Two turns per window, with identical angular sampling on the two turns.
    rows_per_turn = 360
    rows_per_window = 2 * rows_per_turn
    angles, camera = [], []
    for _, centre in sections:
        near = np.argmin(abs(stations - centre))
        turn = round(body[near, -1] / (2 * np.pi))
        sample = 2 * np.pi * (turn - 1 + np.arange(rows_per_window) / rows_per_turn)
        if sample[0] < phase[0] or sample[-1] > phase[-1]:
            raise ValueError(f'camera trace does not cover two turns near {centre} m')
        camera.extend(np.column_stack([np.interp(sample, phase, body[unique_rows, i]) for i in range(6)]
                                      + [sample]))
        angles.append(sample)
    camera = np.asarray(camera)
    columns = np.unique(np.rint(np.linspace(0, config['camera']['width'] - 1, 129)).astype('<u4'))
    vertices, uv, triangles, uv_indices = load_mesh(wall)
    core = Path(get_package_prefix('ssb_core'))
    executable = core / 'lib/ssb_core/ssb_mesh_probe'
    ptx = core / 'share/ssb_core/ptx/ssb_mesh_probe.ptx'
    output.mkdir(parents=True, exist_ok=False)
    with tempfile.TemporaryDirectory(dir=output) as temp:
        folder = Path(temp)
        for name, data in [('vertices', vertices.astype('<f4')), ('triangles', triangles.astype('<u4')),
                           ('camera_rows', camera.astype('<f8')), ('columns', columns)]:
            data.tofile(folder / f'{name}.bin')
        subprocess.run([str(executable), str(folder), str(capture), str(ptx)], check=True)
        rays = np.fromfile(folder / 'rays.bin', dtype='<f4').reshape(-1, 2, 3).astype(float)
        dtype = [('distance', '<f4'), ('u', '<f4'), ('v', '<f4'), ('triangle', '<u4')]
        hits = np.fromfile(folder / 'hits.bin', dtype=dtype)

    expected_count = len(camera) * len(columns)
    if len(hits) != expected_count or len(rays) != expected_count:
        raise ValueError('incomplete GPU output')
    distance = hits['distance'].reshape(len(sections), rows_per_window, len(columns))
    mesh_points = vertices[triangles]
    start = mesh_points[:, 0]
    first, second = mesh_points[:, 1] - start, mesh_points[:, 2] - start
    radius = config['tunnel']['radius_m']
    axis_z = config['tunnel']['axis_z_m']
    period = 2 * np.pi * radius
    checks = []
    for i, (name, centre) in enumerate(sections):
        block_start = i * rows_per_window * len(columns)
        # Fixed grid spans both turns, the periodic seam, and both detector edges.
        sample_rows = np.arange(0, rows_per_window, 30)
        sample = (block_start + sample_rows[:, None] * len(columns)
                  + np.array([0, len(columns) // 2, len(columns) - 1])).ravel()
        reference = np.array([reference_hit(*rays[j], start, first, second) for j in sample])
        measured = hits[sample]
        misses = int(np.count_nonzero(distance[i] <= 0))
        if misses or not np.isfinite(reference).all() or not np.isfinite(distance[i]).all():
            checks.append(dict(section=name, centre_m=centre, gpu_misses=misses,
                               cpu_misses=int(np.count_nonzero(~np.isfinite(reference))), passed=False))
            continue
        error = np.abs(reference - measured['distance']).max()
        point = rays[sample, 0] + measured['distance'][:, None] * rays[sample, 1]
        station, _, _, lateral = project(alignment, point[:, :2])
        q = radius * np.arctan2(lateral, point[:, 2] - axis_z)
        block = hits[block_start:block_start + distance[i].size]
        uv_triangles = uv[uv_indices[block['triangle']]]
        weights = np.column_stack((1 - block['u'] - block['v'], block['u'], block['v']))
        mapped = np.einsum('ij,ijk->ik', weights, uv_triangles).reshape(*distance[i].shape, 2)
        sampled = mapped.reshape(-1, 2)[sample - block_start]
        s_error = float(np.max(abs(sampled[:, 0] - station)))
        q_error = float(np.max(abs((sampled[:, 1] * period - np.pi * radius - q + period / 2)
                                   % period - period / 2)))
        radial_error = float(np.max(abs(np.hypot(lateral, point[:, 2] - axis_z) - radius)))
        # Grayscale maps the same distance interval in each sample. Row zero is the crown.
        image = np.clip(np.rint((distance[i] - (radius - .1)) * 255 / .2), 0, 255).astype(np.uint8)
        Image.fromarray(image).save(output / f'{name}_range.png')
        station_grid, phase_grid = mapped.transpose(2, 0, 1)
        phase_grid %= 1.
        ds = np.diff(station_grid, axis=1)
        dq = (np.diff(phase_grid, axis=0) + .5) % 1. - .5
        increasing = bool(np.all(ds > 0) and np.all(dq > 0))
        # Mark the welded bottom seam in red and the crown in green. The
        # stepped blue band gives the longitudinal grid a direction.
        pattern = np.empty((*station_grid.shape, 3), dtype=np.uint8)
        pattern[..., 0] = np.where((phase_grid < .006) | (phase_grid > .994), 255, 64)
        pattern[..., 1] = np.where(abs(phase_grid - .5) < .006, 255, 64)
        pattern[..., 2] = np.floor((station_grid % .25) / .25 * 8) * 24 + 48
        Image.fromarray(pattern).save(output / f'{name}_coordinates.png')
        checks.append(dict(section=name, centre_m=centre, rays=int(distance[i].size), gpu_misses=misses,
                           cpu_rays=len(sample), cpu_misses=0, hit_distance_error_m=float(error),
                           station_error_m=s_error, circumferential_error_m=q_error,
                           radial_error_m=radial_error,
                           increasing_wall_coordinates=increasing,
                           covered_phase_deg=720., camera_phase_start_deg=float(np.degrees(angles[i][0])),
                           passed=bool(increasing and error < 5e-6 and max(s_error, q_error, radial_error) < .0002)))
    result = dict(schema='ssb.curve_mesh_probe.v1', passed=all(check['passed'] for check in checks),
                  scope='smooth lining first-hit range images from archived vehicle poses',
                  inputs={path.name: sha256_file(path) for path in
                          (capture, wall, trace if trace.exists() else trace.with_suffix('.csv.gz'), executable, ptx)},
                  rays=expected_count, detector_columns=columns.tolist(), rows_per_turn=rows_per_turn,
                  hit_threshold_m=5e-6, wall_coordinate_threshold_m=.0002,
                  png_range_m=[radius - .1, radius + .1], sections=checks)
    report = output / 'report.json'
    report.write_text(json.dumps(result, indent=2) + '\n')
    print(f'{report}: {expected_count} rays, {sum(check["passed"] for check in checks)}/{len(checks)} windows passed')
    return result['passed']


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dynamics', type=Path, required=True)
    parser.add_argument('--wall', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    raise SystemExit(0 if probe(args.dynamics, args.wall, args.output) else 1)
