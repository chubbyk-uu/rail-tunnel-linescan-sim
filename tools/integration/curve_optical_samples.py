#!/usr/bin/env python3
"""Render short, textured curve windows at archived vehicle poses."""
import argparse
import json
from pathlib import Path
import subprocess

from ament_index_python.packages import get_package_prefix
import numpy as np
from PIL import Image
import yaml

from ssb_tools.planar_alignment import PlanarAlignment
from ssb_tools.session import sha256_file
from ssb_tools.validate_curve_dynamics import project, read_csv


def prepare(dynamics, demo, out, batch_rows):
    archived_path = dynamics / 'evaluation/physical/capture.yaml'
    summary = json.loads((dynamics / 'summary.json').read_text())
    if not summary['complete'] or summary['config']['sha256'] != sha256_file(archived_path):
        raise ValueError('archived dynamics configuration does not match the completed run')
    config = yaml.safe_load(archived_path.read_text())
    alignment = PlanarAlignment(config['motion']['curve_dynamics']['curvature_knots'])
    source = yaml.safe_load((demo / 'capture.yaml').read_text())
    # Reuse the 25 m optical materials and keep their longitudinal origin. They
    # occupy stations [5.5, 30.5] on the bend, including the three probe windows.
    offset = 8.
    config['tunnel'] = source['tunnel']
    config['mission'] = source['mission']
    lo, hi = [config['tunnel'][f'x_{edge}_m'] for edge in ('min', 'max')]
    stations = np.linspace(lo, hi, round((hi - lo) / .01) + 1)
    xy, heading, curvature = alignment.frame(stations + offset)
    scene_path = (demo / source['render']['optical_scene']).resolve()
    scene = json.loads(scene_path.read_text())
    for entry in [scene[key] for key in ('surface', 'defects', 'filler')] + scene['meshes']:
        entry['file'] = str((scene_path.parent / entry['file']).resolve())
    scene['sampling']['integrated_cracks'] = False
    scene['sampling']['adaptive_area'] = False
    scene['convex_panel_visibility'] = False
    scene['curve_frames'] = dict(step_m=float(stations[1] - stations[0]),
                                 frames=np.column_stack((xy, heading, curvature)).tolist())
    out.mkdir(parents=True, exist_ok=False)
    (out / 'scene.json').write_text(json.dumps(scene) + '\n')
    config['render']['optical_scene'] = 'scene.json'
    config['render']['debug_column_stride'] = 32
    config['render']['batch_rows'] = batch_rows
    # The probe directly renders posed rows and does not exercise distance-stop acceptance.
    config['motion'].pop('distance_stop', None)
    config['motion']['start_x_m'] = 0.
    config['acceptance']['valid_x_m'] = [lo, hi]
    (out / 'capture.yaml').write_text(yaml.safe_dump(config, sort_keys=False))
    return alignment, offset, config


def render(dynamics, demo, out, batch_rows):
    alignment, offset, config = prepare(dynamics, demo, out, batch_rows)
    trace = dynamics / 'evaluation/contact.csv'
    data = read_csv(trace)
    data = data[data['t'] >= 0]
    stations = project(alignment, np.column_stack((data['x'], data['y'])))[0]
    phase, unique_rows = np.unique(np.maximum.accumulate(data['scan']), return_index=True)
    time = data['t']
    angular_rates = [np.gradient(np.unwrap(data[name]), time) for name in ('roll', 'pitch', 'yaw')]
    fields = ('t', 'x', 'vx', 'scan', 'scan_rate', 'left_angle', 'left_rate', 'y', 'z',
              'roll', 'pitch', 'yaw', 'vy', 'vz')
    values = [data[field] for field in fields] + angular_rates + [
        np.ones(len(data)), data['right_angle'], data['right_rate']]
    sections = (('left', 12.), ('reversal', 20.), ('right', 27.))
    rows_per_turn = 360
    detail_rows = 384
    turns = {}
    samples = []
    details = []
    scene = json.loads((out / 'scene.json').read_text())
    defects = json.loads(Path(scene['defects']['file']).read_text())
    radius = config['tunnel']['radius_m']
    enc, scaler = config['scan_encoder'], config['rescaler']
    step = 2 * np.pi * scaler['divide'] / (enc['ppr'] * enc['edges_per_cycle'] * scaler['multiply'])
    for label, centre in sections:
        scan = data['scan'][np.argmin(abs(stations - centre))]
        turn = round(scan / (2 * np.pi))
        turns[label] = turn
        theta = np.deg2rad(np.tile(np.linspace(-120, 120, rows_per_turn), 2))
        theta += np.repeat(2 * np.pi * np.array([turn - 1, turn]), rows_per_turn)
        if theta.min() < phase[0] or theta.max() > phase[-1]:
            raise ValueError(f'archived scan does not cover both turns near {centre} m')
        row = np.column_stack([np.interp(theta, phase, value[unique_rows]) for value in values])
        row[:, 3] = theta
        samples.append(row)
        candidates = []
        for defect in defects['instances']:
            path = defect['paths_xq_m'][0]
            x, q = path[len(path) // 2]
            for revolution in (turn - 1, turn):
                at = q / radius + 2 * np.pi * revolution
                if abs(q / radius) >= np.deg2rad(119):
                    continue
                distance = abs(np.interp(at, phase, stations[unique_rows]) - offset - x)
                candidates.append((distance, at, x, q, defect['id']))
        distance, at, x, q, identity = min(candidates)
        if distance > .30:
            raise ValueError(f'no authored crack reaches the detector near {centre} m')
        theta = at + step * (np.arange(detail_rows) - detail_rows // 2)
        rows = np.column_stack([np.interp(theta, phase, value[unique_rows]) for value in values])
        rows[:, 3] = theta
        details.append((rows, x, q, identity))
    samples.extend(item[0] for item in details)
    np.concatenate(samples).astype('<f8').tofile(out / 'poses.bin')
    core = Path(get_package_prefix('ssb_core'))
    tool = core / 'lib/ssb_core/ssb_probe'
    subprocess.run([str(tool), '--config', str(out / 'capture.yaml'), '--pose-rows', str(out / 'poses.bin'),
                    '--output', str(out / 'render')], check=True)
    result = json.loads((out / 'render/probe.json').read_text())
    pixels = np.asarray(Image.open(out / 'render/image.pgm'))
    columns = result['describe']['debug_columns']
    hits = np.fromfile(out / 'render/hits.bin', dtype='<f8').reshape(len(pixels), len(columns), 2)
    checks = []
    for i, (label, centre) in enumerate(sections):
        sl = slice(i * 2 * rows_per_turn, (i + 1) * 2 * rows_per_turn)
        image = pixels[sl]
        wall = hits[sl]
        overlap = (np.minimum(wall[:rows_per_turn, -1, 0], wall[rows_per_turn:, -1, 0])
                   - np.maximum(wall[:rows_per_turn, 0, 0], wall[rows_per_turn:, 0, 0]))
        if not np.isfinite(wall).all():
            raise ValueError(f'invalid wall hits in {label} window')
        Image.fromarray(image).save(out / f'{label}.png')
        _, x, q, identity = details[i]
        detail_start = len(sections) * 2 * rows_per_turn + i * detail_rows
        detail = slice(detail_start, detail_start + detail_rows)
        delta = hits[detail] - (x, q)
        nearest = np.unravel_index(np.argmin(np.linalg.norm(delta, axis=2)), delta.shape[:2])
        column = columns[nearest[1]]
        crop = slice(max(0, column - 512), min(image.shape[1], column + 512))
        Image.fromarray(pixels[detail, crop]).save(out / f'{label}_detail.png')
        checks.append(dict(section=label, target_station_m=centre, second_turn=turns[label],
                           station_range_m=(wall[..., 0].min() + offset, wall[..., 0].max() + offset),
                           pixel_range=[int(image.min()), int(image.max())],
                           clipped_low_fraction=float(np.mean(image == 0)),
                           clipped_high_fraction=float(np.mean(image == 255)),
                           sampled_axial_overlap_min_m=float(overlap.min()),
                           wall_s_increases_across_detector=bool(np.all(np.diff(wall[..., 0], axis=1) > 0)),
                           detail_crack=identity, detail_rows=detail_rows,
                           detail_nearest_debug_hit_m=float(np.linalg.norm(delta[nearest])),
                           detail_image_sha256=sha256_file(out / f'{label}_detail.png'),
                           image_sha256=sha256_file(out / f'{label}.png')))
    result['sample_windows'] = checks
    result['trace_sha256'] = sha256_file(trace if trace.exists() else trace.with_suffix('.csv.gz'))
    result['station_offset_m'] = offset
    result['passed'] = result['self_check']['passed'] and all(
        row['wall_s_increases_across_detector'] and row['pixel_range'][0] < row['pixel_range'][1]
        and row['detail_nearest_debug_hit_m'] < .01
        for row in checks)
    (out / 'report.json').write_text(json.dumps(result, indent=2) + '\n')
    return result['passed']


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dynamics', type=Path, required=True)
    parser.add_argument('--demo', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--batch-rows', type=int, default=64)
    args = parser.parse_args()
    raise SystemExit(0 if render(args.dynamics, args.demo, args.output, args.batch_rows) else 1)
