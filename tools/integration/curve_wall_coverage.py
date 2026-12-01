#!/usr/bin/env python3
"""Headless sampled coverage on a fixed (station, wall angle) grid."""
import argparse
import json
from pathlib import Path
import subprocess
import tempfile

from ament_index_python.packages import get_package_prefix
import numpy as np
import yaml

from curve_mesh_probe import load_mesh
from ssb_tools.planar_alignment import PlanarAlignment
from ssb_tools.session import sha256_file
from ssb_tools.validate_curve_dynamics import project, read_csv


def detector_groups(calibration, width):
    geometry, flat = calibration['geometry'], calibration['flat']
    lookup = np.asarray(geometry['lookup'], float)
    usable = np.asarray(geometry['valid'], bool)
    flat_valid = np.asarray(flat['valid'], bool)
    if (lookup.shape != (width,) or usable.shape != (width,) or flat_valid.shape != (width,)
            or not np.isfinite(lookup).all() or np.any(np.diff(lookup) < 0)
            or lookup[0] < 0 or lookup[-1] > width - 1):
        raise ValueError('invalid detector calibration')
    left = np.floor(lookup).astype(int)
    usable = usable & flat_valid[left] & flat_valid[np.minimum(left + 1, width - 1)]
    indices = np.flatnonzero(usable)
    groups = []
    for group in np.split(indices, np.flatnonzero(np.diff(indices) > 1) + 1):
        if not len(group):
            continue
        first, last = int(np.ceil(lookup[group[0]])), int(np.floor(lookup[group[-1]]))
        if last > first:
            groups.append(np.unique(np.rint(np.linspace(first, last, 17)).astype('<u4')))
    if not groups:
        raise ValueError('no usable detector intervals')
    return groups


def raycast(folder, capture, wall, cameras, columns, tangents):
    vertices, uv, triangles, uv_indices = load_mesh(wall)
    core = Path(get_package_prefix('ssb_core'))
    tool = core / 'lib/ssb_core/ssb_mesh_probe'
    ptx = core / 'share/ssb_core/ptx/ssb_mesh_probe.ptx'
    for name, array in [('vertices', vertices.astype('<f4')), ('triangles', triangles.astype('<u4')),
                        ('camera_rows', cameras.astype('<f8')), ('columns', columns),
                        ('tangents', tangents.astype('<f8'))]:
        array.tofile(folder / f'{name}.bin')
    subprocess.run([str(tool), str(folder), str(capture), str(ptx)], check=True)
    dtype = [('distance', '<f4'), ('u', '<f4'), ('v', '<f4'), ('triangle', '<u4')]
    hits = np.fromfile(folder / 'hits.bin', dtype=dtype)
    if len(hits) != len(cameras)*len(columns) or not np.isfinite(hits['distance']).all():
        raise ValueError('invalid GPU coverage results')
    valid = hits['distance'] > 0
    mapped = np.full((len(hits), 2), np.nan)
    live = hits[valid]
    w = np.column_stack((1 - live['u'] - live['v'], live['u'], live['v']))
    mapped[valid] = np.einsum('ij,ijk->ik', w, uv[uv_indices[live['triangle']]])
    mapped[:, 1] = (mapped[:, 1] - .5) * 360.
    return mapped.reshape(len(cameras), len(columns), 2), sha256_file(tool), sha256_file(ptx)


def summarize(intervals, turn_station, grid_deg):
    n_x = 20000
    x = (np.arange(n_x) + .5) * .002
    count = np.zeros((len(grid_deg), n_x), dtype=np.uint8)
    min_overlap = np.inf
    region_overlap = {}
    inner_gap = 0.
    start_gap, end_gap = [], []
    pre_needed, post_needed = [], []
    for i, entries in enumerate(intervals):
        # Entries are (revolution, lower station, upper station, detector group, body station).
        for turn, lo, hi, group, body in entries:
            j = np.searchsorted(x, [lo, hi], side='left')
            count[i, j[0]:j[1]] += 1
        ordered = sorted((lo, hi) for _, lo, hi, _, _ in entries if hi > 0 and lo < 40)
        if not ordered:
            start_gap.append(40.)
            end_gap.append(40.)
            continue
        start_gap.append(max(0., ordered[0][0]))
        end_gap.append(max(0., 40. - max(hi for _, hi in ordered)))
        last = ordered[0][1]
        for lo, hi in ordered[1:]:
            inner_gap = max(inner_gap, lo - last)
            last = max(last, hi)
        by_pair = {(turn, group): (lo, hi) for turn, lo, hi, group, _ in entries}
        for (turn, group), (lo, hi) in by_pair.items():
            following = by_pair.get((turn + 1, group))
            centre = turn_station[turn]
            if following is not None and 0 < centre < 40:
                overlap = min(hi, following[1]) - max(lo, following[0])
                if max(lo, following[0]) >= 0 and min(hi, following[1]) <= 40:
                    min_overlap = min(min_overlap, overlap)
                    if 8 <= centre < 17 and grid_deg[i] < 0:
                        region = 'left_outer'
                    elif 23 <= centre < 32 and grid_deg[i] > 0:
                        region = 'right_outer'
                    elif 17 <= centre < 23:
                        region = 'reversal'
                    else:
                        region = 'other'
                    region_overlap[region] = min(region_overlap.get(region, np.inf), overlap)
        first = [body for _, lo, hi, _, body in entries if lo <= 0 <= hi]
        last = [body for _, lo, hi, _, body in entries if lo <= 40 <= hi]
        if first:
            pre_needed.append(max(0., -max(first)))
        if last:
            post_needed.append(max(0., min(last) - 40))
    summary = dict(missing_cells=int(np.count_nonzero(count == 0)),
                   rows_with_missing_cells=int(np.count_nonzero(np.any(count == 0, axis=1))),
                   worst_start_gap_m=max(start_gap), worst_end_gap_m=max(end_gap), worst_internal_gap_m=inner_gap,
                   min_adjacent_turn_overlap_m=None if not np.isfinite(min_overlap) else float(min_overlap),
                   min_overlap_by_region_m=region_overlap,
                   edge_pretravel_observed_m=max(pre_needed) if len(pre_needed) == len(grid_deg) else None,
                   edge_posttravel_observed_m=max(post_needed) if len(post_needed) == len(grid_deg) else None)
    return summary, count


def run(dynamics, wall, calibration_path, out, optical_config=None):
    capture = dynamics / 'evaluation/physical/capture.yaml'
    summary = json.loads((dynamics / 'summary.json').read_text())
    if not summary['complete'] or summary['config']['sha256'] != sha256_file(capture):
        raise ValueError('archived dynamics is incomplete or has a different configuration')
    config = yaml.safe_load(capture.read_text())
    calibration = json.loads(calibration_path.read_text())
    calibration_signature = None
    if optical_config:
        from ssb_tools.optical_identity import check_calibration
        optics = yaml.safe_load(optical_config.read_text())
        if (optics['camera'] != config['camera'] or optics['robot'] != config['robot']
                or any(optics['truth'][key] != config['truth'][key] for key in ('mount', 'head_mount_x_m', 'lens_k1'))):
            raise ValueError('optical configuration does not match the archived camera and mount')
        calibration_signature = check_calibration(optical_config, calibration_path)
    columns_by_group = detector_groups(calibration, config['camera']['width'])
    columns = np.unique(np.concatenate(columns_by_group))
    width = config['camera']['width']
    distorted = (columns.astype(float) - (width - 1)/2) / (width/2)
    coefficients = np.asarray(calibration['geometry']['coefficients'], float)
    if coefficients.shape != (4,) or not np.isfinite(coefficients).all():
        raise ValueError('invalid measured detector inverse')
    tangents = np.polynomial.polynomial.polyval(distorted, coefficients) / config['camera']['nominal_distance_m']
    if np.any(np.diff(tangents) <= 0):
        raise ValueError('measured detector rays must increase along the line')
    trace = dynamics / 'evaluation/contact.csv'
    poses = read_csv(trace)
    poses = poses[poses['t'] >= 0]
    heading = np.rad2deg(poses['scan'])
    phase, index = np.unique(np.maximum.accumulate(heading), return_index=True)
    if np.max(np.maximum.accumulate(heading) - heading) > .01:
        raise ValueError('non-monotonic archived scanner phase')
    alignment = PlanarAlignment(config['motion']['curve_dynamics']['curvature_knots'])
    stations = project(alignment, np.column_stack([poses['x'], poses['y']]))[0]
    camera_fields = ('x', 'y', 'z', 'roll', 'pitch', 'yaw')
    truth = config['truth']
    gate_start = config['gate']['start_deg'] + truth['gate_start_offset_deg']
    gate_end = config['gate']['end_deg'] + truth['gate_end_offset_deg']
    exposures, revolutions = [], []
    for turn in range(int(np.floor(phase[0]/360)) - 1, int(np.ceil(phase[-1]/360)) + 1):
        lo, hi = max(phase[0], 360 * turn + gate_start), min(phase[-1], 360 * turn + gate_end)
        if hi <= lo:
            continue
        rows = np.linspace(lo, hi, int(np.ceil((hi-lo)/.25)) + 1)
        exposures.append(rows)
        revolutions.append(turn)
    phases = np.concatenate(exposures)
    cameras = np.column_stack([np.interp(phases, phase, poses[name][index]) for name in camera_fields]
                              + [np.deg2rad(phases)])
    camera_station = np.interp(phases, phase, stations[index])
    out.mkdir(parents=True, exist_ok=False)
    with tempfile.TemporaryDirectory(dir=out) as work:
        hits, tool_hash, ptx_hash = raycast(Path(work), capture, wall, cameras, columns, tangents)
    misses = int(np.count_nonzero(~np.isfinite(hits[..., 0])))
    if misses:
        raise ValueError(f'{misses} sampled scan rays missed the nominal curved wall')
    grid_deg = np.linspace(-120, 120, 961)
    intervals = [[] for _ in grid_deg]
    begin = 0
    turn_station = {}
    for turn, exposure in zip(revolutions, exposures):
        end = begin + len(exposure)
        block = hits[begin:end]
        middle = camera_station[(begin + end)//2]
        turn_station[turn] = middle
        for group_index, group in enumerate(columns_by_group):
            sensors = np.searchsorted(columns, group)
            station = block[:, sensors, 0]
            angle = block[:, sensors, 1]
            if np.any(np.diff(angle, axis=0) <= 0):
                raise ValueError(f'non-monotonic wall angle during revolution {turn}')
            bounds = (grid_deg >= angle[0].max()) & (grid_deg <= angle[-1].min())
            # At fixed wall angle, interpolate each detector ray through the turn.
            q = grid_deg[bounds]
            cross = np.stack([np.interp(q, angle[:, j], station[:, j]) for j in range(len(sensors))], axis=1)
            if np.any(np.diff(cross, axis=1) <= 0):
                raise ValueError(f'detector footprint folds in revolution {turn}')
            body = np.interp(q, angle[:, len(sensors)//2], camera_station[begin:end])
            for i, lo, hi, s in zip(np.flatnonzero(bounds), cross.min(axis=1), cross.max(axis=1), body):
                intervals[i].append((turn, float(lo), float(hi), group_index, float(s)))
        begin = end
    metrics, counts = summarize(intervals, turn_station, grid_deg)
    np.savez_compressed(out / 'coverage_counts.npz', count=counts, wall_angle_deg=grid_deg)
    report = dict(schema='ssb.curve_wall_coverage_preflight.v1', **metrics,
                  target_m=[0., 40.], wall_angles_deg=[-120., 120.],
                  grid_longitudinal_m=.002, grid_angular_deg=.25,
                  candidate_sampling_deg=.25, rays=int(hits.shape[0]*hits.shape[1]), ray_misses=misses,
                  detector_groups=[group.tolist() for group in columns_by_group],
                  pose_station_range_m=[float(stations[0]), float(stations[-1])],
                  calibration_scope='matched optical rig' if calibration_signature else 'transferred detector mask',
                  detector_rays='fitted inverse from measured bar targets',
                  calibration_signature=calibration_signature,
                  inputs=dict(capture=sha256_file(capture), wall=sha256_file(wall),
                              contact=sha256_file(trace if trace.exists() else trace.with_suffix('.csv.gz')),
                              calibration=sha256_file(calibration_path), executable=tool_hash, ptx=ptx_hash))
    (out / 'report.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(metrics))
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('dynamics', 'wall', 'calibration', 'output'):
        parser.add_argument('--' + name, type=Path, required=True)
    parser.add_argument('--optical-config', type=Path)
    args = parser.parse_args()
    run(args.dynamics, args.wall, args.calibration, args.output, args.optical_config)
