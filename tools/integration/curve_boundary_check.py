#!/usr/bin/env python3
"""Check short encoder captures at the outer bends and the fixed 40 m boundaries."""
import argparse
import json
from pathlib import Path

import numpy as np
import yaml

from curve_two_turn_check import dense_hits, observe
from ssb_tools.session import Session, read_json, sha256_file
from ssb_tools.validate_stage_a import verify_hashes


def detector_mask(calibration, width):
    lookup = np.asarray(calibration['geometry']['lookup'], float)
    valid = np.asarray(calibration['geometry']['valid'], bool)
    flat = np.asarray(calibration['flat']['valid'], bool)
    if (lookup.shape != (width,) or valid.shape != (width,) or flat.shape != (width,)
            or not np.isfinite(lookup).all() or np.any(np.diff(lookup) < 0)
            or lookup[0] < 0 or lookup[-1] > width-1):
        raise ValueError('invalid detector calibration')
    usable = np.flatnonzero(valid)
    raw = np.zeros(width, dtype=bool)
    for group in np.split(usable, np.flatnonzero(np.diff(usable) > 1)+1):
        if len(group):
            left, right = int(np.ceil(lookup[group[0]])), int(np.floor(lookup[group[-1]]))
            raw[left:right+1] = True
    raw &= flat
    if not raw.any():
        raise ValueError('no usable detector columns')
    return raw


def load_capture(root, protocol, zone, calibration):
    session = Session(root)
    summary = session.summary
    if (summary['status'] != 'complete' or not summary['motion']['complete']
            or summary['pose_source'] != 'gazebo_contact'):
        raise ValueError('requires a completed Gazebo encoder capture')
    if summary['performance']['backend_final']['optical_scene_sha256'] != protocol['scene_sha256']:
        raise ValueError('captured optical scene differs from the frozen protocol')
    config = yaml.safe_load((root / 'evaluation/config_source.yaml').read_text())
    motion = config['motion']
    if motion['start_x_m'] != zone['start'] or motion['distance_stop']['target_m'] != zone['travel']:
        raise ValueError('captured journey differs from the frozen protocol')
    if session.config()['camera']['optical_signature'] != calibration['optical_signature']:
        raise ValueError('capture and calibration optical identities differ')
    files, mismatches = verify_hashes(session)
    if not files or mismatches:
        raise ValueError(f'capture manifest validation failed: {mismatches}')
    rows = session.metadata('rows')
    truth = session.evaluation('row_truth')
    hits = session.evaluation('debug_hits')
    if (not len(rows) or not np.array_equal(rows['sequence'], truth['sequence'])
            or not np.array_equal(rows['sequence'], hits['sequence']) or not np.isfinite(hits['hits']).all()):
        raise ValueError('captured rays and rows have inconsistent identity or missing hits')
    drops = int(np.count_nonzero(session.metadata('dropped_rows')['gated']))
    gates = session.metadata('gate_events')
    if drops or not len(gates) or np.any(gates['dir'] != 1):
        raise ValueError(f'capture dropped {drops} gated lines or lacks forward gate events')
    cols = np.asarray(read_json(root / 'evaluation/manifest.json')['debug_hits']['columns'])
    return session, config, rows, truth, hits['hits'], cols, gates


def outer_check(session, config, rows, truth, hits, columns, gates, detector, zone, protocol, out):
    turns = np.unique(rows['segment'])
    if (len(turns) != 2 or turns[1] != turns[0]+1 or len(gates) != 4
            or not np.array_equal(gates['kind'], [0, 1, 0, 1])
            or not np.array_equal(gates['revolution'], np.repeat(turns, 2))):
        raise ValueError('outer bend check requires two consecutive complete gate passes')
    radius = config['tunnel']['radius_m']
    centre = np.array([zone['wall_station'], radius * np.deg2rad(zone['wall_angle'])])
    ny, nx = protocol['patch_grid_shape']
    pitch = protocol['patch_grid_pitch_m']
    points = centre + pitch*np.stack(np.meshgrid(np.arange(nx)-(nx-1)/2, np.arange(ny)-(ny-1)/2), -1)
    points = points.reshape(-1, 2)
    archive = session.root / 'evaluation/config_source.yaml'
    config['render']['optical_scene'] = str((archive.parent / config['render']['optical_scene']).resolve())
    config['render']['debug_column_stride'] = 1
    dense_config = out / 'capture.yaml'
    dense_config.write_text(yaml.safe_dump(config, sort_keys=False))
    counts = np.zeros(len(points), np.uint8)
    residuals, intervals = [], []
    for turn in turns:
        ids = np.flatnonzero(rows['segment'] == turn)
        middle = np.argmin(np.min(np.abs(hits[ids, :, 1]-centre[1]), axis=1))
        window = ids[max(0, middle-96):middle+97]
        dense = dense_hits(dense_config, out, truth[window], f'turn_{turn}')
        delta = float(np.max(np.abs(dense[:, columns] - hits[window])))
        if not np.isfinite(delta) or delta > 5e-6:
            raise ValueError(f'dense probe differs from archived exposure rays by {delta:g} m')
        seq = rows['sequence'][window]
        raw = session.raw_rows(seq)
        evidence = [observe(dense, raw, detector, point, seq) for point in points]
        counts += np.array([v['state'] == 'valid' for v in evidence])
        residuals.append(delta)
        intervals.append([int(seq[0]), int(seq[-1])])
    np.savez_compressed(out / 'support.npz', wall_points_m=points, valid_turn_counts=counts)
    return dict(passed=bool(np.all(counts == 2)), required_valid_turns=2,
                point_count=len(points), valid_turn_histogram=np.bincount(counts, minlength=3).tolist(),
                station_m=zone['wall_station'], angle_deg=zone['wall_angle'],
                pitch_m=pitch, probe_max_hit_error_m=max(residuals), probe_sequence_ranges=intervals)


def edge_check(session, rows, hits, columns, detector, zone, protocol, radius, out):
    # Require every raw column between the two sparse rays on both bracketing rows.
    s = zone['wall_station']
    lo, hi = protocol['edge_wall_angles_deg']
    step = protocol['edge_angle_step_deg']
    angles = np.linspace(lo, hi, round((hi-lo)/step)+1)
    q = radius*np.deg2rad(angles)
    x0, x1 = hits[:, :-1, 0], hits[:, 1:, 0]
    mask = np.array([np.all(detector[a:b+1]) for a, b in zip(columns[:-1], columns[1:])])
    crossing = (x0 <= s) & (s < x1) & mask
    row_ids, intervals = np.where(crossing & (crossing.sum(axis=1) == 1)[:, None])
    low, high = hits[row_ids, intervals], hits[row_ids, intervals+1]
    fraction = (s-low[:, 0])/(high[:, 0]-low[:, 0])
    q_at_s = np.full(len(rows), np.nan)
    q_at_s[row_ids] = (1-fraction)*low[:, 1]+fraction*high[:, 1]
    slot = np.full(len(rows), -1)
    slot[row_ids] = intervals
    q_lo = np.searchsorted(q, q_at_s[:-1])
    q_hi = np.searchsorted(q, q_at_s[1:])
    candidates = np.flatnonzero((slot[:-1] >= 0) & (slot[1:] >= 0) & (q_lo < q_hi)
                                & (rows['segment'][:-1] == rows['segment'][1:])
                                & (np.diff(rows['row']) == 1))
    selected = np.unique(np.r_[candidates, candidates+1])
    raw = session.raw_rows(rows['sequence'][selected])
    valid_rows = np.zeros(len(rows), bool)
    for i, raw_row in zip(selected, raw):
        l, r = columns[slot[i]:slot[i]+2]
        codes = raw_row[l:r+1]
        valid_rows[i] = np.all((codes > 0) & (codes < 255))
    turns = np.unique(rows['segment'])
    valid = np.zeros((len(turns), len(angles)), bool)
    margin = np.full(len(angles), np.nan)
    starts = np.flatnonzero(mask & ~np.r_[False, mask[:-1]])
    stops = np.flatnonzero(mask & ~np.r_[mask[1:], False])+1
    low_bound, high_bound = np.zeros(len(mask), int), np.zeros(len(mask), int)
    for start, end in zip(starts, stops):
        low_bound[start:end] = start
        high_bound[start:end] = end
    for i in candidates[valid_rows[candidates] & valid_rows[candidates+1]]:
        turn = np.searchsorted(turns, rows['segment'][i])
        a, b = int(q_lo[i]), int(q_hi[i])
        valid[turn, a:b] = True
        pair = np.arange(i, i+2)
        distance = min(float((s-hits[pair, low_bound[slot[pair]], 0]).min()),
                       float((hits[pair, high_bound[slot[pair]], 0]-s).min()))
        margin[a:b] = np.fmax(margin[a:b], distance)
    counts = valid.sum(axis=0)
    np.savez_compressed(out / 'support.npz', wall_angles_deg=angles, valid_turn_counts=counts, margin_m=margin)
    return dict(passed=bool(np.all(counts >= 1)), required_valid_turns=1, point_count=len(angles),
                station_m=s, angle_step_deg=step, debug_columns=columns.tolist(),
                valid_turn_histogram=np.bincount(counts, minlength=len(turns)+1).tolist(),
                unsupported_angles_deg=angles[counts == 0].tolist(),
                min_calibrated_station_margin_m=float(np.min(margin)) if np.isfinite(margin).all() else None)


def raw_statistics(session):
    counts = np.zeros(256, np.int64)
    index = session.raw_index()
    for block in index['blocks']:
        data = np.memmap(session.root / 'raw' / block['file'], dtype=np.uint8, mode='r')
        counts += np.bincount(data, minlength=256)
    if counts.sum() != session.summary['rows'] * index['width']:
        raise ValueError('unexpected raw pixel count')
    lo, hi = np.flatnonzero(counts)[[0, -1]]
    return dict(pixel_count=int(counts.sum()), zero_codes=int(counts[0]), saturated_codes=int(counts[-1]),
                min_code=int(lo), max_code=int(hi))


def run(root, zone_name, calibration_path):
    plan = root / 'protocol.json'
    protocol = read_json(plan)
    if sha256_file(calibration_path) != protocol['calibration_sha256']:
        raise ValueError('calibration differs from the frozen protocol')
    zone = next(z for z in protocol['zones'] if z['name'] == zone_name)
    calibration = read_json(calibration_path)
    session, config, rows, truth, hits, columns, gates = load_capture(root / zone_name / 'capture',
                                                                     protocol, zone, calibration)
    detector = detector_mask(calibration, config['camera']['width'])
    out = root / zone_name / 'evaluation'
    out.mkdir(exist_ok=False)
    if zone['kind'] == 'outer':
        result = outer_check(session, config, rows, truth, hits, columns, gates, detector, zone, protocol, out)
    else:
        result = edge_check(session, rows, hits, columns, detector, zone, protocol, config['tunnel']['radius_m'], out)
    unique, row_counts = np.unique(rows['segment'], return_counts=True)
    result.update(schema='ssb.curve_boundary_check.v1', zone=zone, captured_rows=len(rows), gated_drops=0,
                  rows_per_turn={int(turn): int(count) for turn, count in zip(unique, row_counts)},
                  raw=raw_statistics(session), protocol_sha256=sha256_file(plan),
                  session_sha256=sha256_file(session.root / 'session.json'),
                  source_matches_binary=read_json(session.root / 'config/provenance.json')['binary_matches_source'])
    (out / 'report.json').write_text(json.dumps(result, indent=2)+'\n')
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', required=True, type=Path)
    parser.add_argument('--zone', required=True)
    parser.add_argument('--calibration', required=True, type=Path)
    args = parser.parse_args()
    measured = run(args.root, args.zone, args.calibration)
    print(json.dumps(measured))
    raise SystemExit(0 if measured['passed'] else 1)
