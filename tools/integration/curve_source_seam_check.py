#!/usr/bin/env python3
"""Trace both source bands at sampled switches recorded by a curved CUDA mosaic."""
import argparse
import json
from pathlib import Path

import numpy as np
import yaml

from curve_two_turn_check import dense_hits
from ssb_tools.curved_relief_product import load as load_relief
from ssb_tools.evaluate_global_geometry import match_membership, sources_at, verify_session
from ssb_tools.initial_unroll import grid_axes
from ssb_tools.match_bands import verified_bands
from ssb_tools.mosaic_source_seams import SEAM_DTYPE
from ssb_tools.optimize_bands import verified_matches
from ssb_tools.public_capture import confined_file
from ssb_tools.quality_targets import SEAM_P95_PX
from ssb_tools.segmented_reconstruction import load
from ssb_tools.session import Session, read_json, sha256_file


def sampled_edges(records, limit, labels):
    observed = (records['count_before'] >= 2).astype(int) + (records['count_after'] >= 2)
    for axis in (0, 1):
        for count in (0, 1, 2):
            candidates = (records['axis'] == axis) & (observed == count)
            for within in np.unique(labels):
                group = np.flatnonzero(candidates & (labels == within))
                if len(group):
                    yield from group[np.linspace(0, len(group)-1, min(limit, len(group)), dtype=int)]


def training_labels(records, windows, grid):
    angles, xs = grid_axes(grid)
    qs = angles*grid['radius_m']
    labels = np.empty((len(records), 2), dtype='U24')
    band_pairs = np.sort(np.column_stack((records['before'], records['after'])), axis=1)
    for pair in np.unique(band_pairs, axis=0):
        chosen = (band_pairs == pair).all(axis=1)
        q, x, axis = (records[field][chosen] for field in ('q_bin', 'x_bin', 'axis'))
        for endpoint in (0, 1):
            labels[chosen, endpoint] = match_membership(
                xs[x+endpoint*(axis == 0)], qs[q+endpoint*(axis == 1)], pair.tolist(), windows, grid)
    return labels


def native_queries(segments, grid, edges, relief):
    angles, xs = grid_axes(grid)
    qs = angles*grid['radius_m']
    for segment in segments:
        segment.model.relief = relief
    for edge in edges:
        q, x, axis, a, b = (int(edge[key]) for key in ('q_bin', 'x_bin', 'axis', 'before', 'after'))
        endpoints = []
        for row, col in ((q, x), (q+(axis == 1), x+(axis == 0))):
            segment = next(s for s in segments if s.columns[0] <= col < s.columns[1])
            pair = []
            for band in (a, b):
                local = band-segment.bands[0]
                source = None
                if 0 <= local < len(segment.model.sampler.bounds):
                    rows, valid, _ = sources_at(segment.model, segment.coefficients, local, xs[[col]], qs[[row]])
                    if valid[0]:
                        source = rows[0]
                pair.append(source)
            endpoints.append(pair)
        yield [q, x, axis, a, b], endpoints


def traced_point(row, sequences, hits):
    point = np.zeros(2)
    angular = row['a_angular_weight']
    for side, weight in (('lower', 1-angular), ('upper', angular)):
        index = np.searchsorted(sequences, row['a_'+side+'_sequence'])
        column = row['a_'+side+'_column']
        lo = int(column)
        hi = min(lo+1, hits.shape[1]-1)
        fraction = column-lo
        point += weight*((1-fraction)*hits[index, lo]+fraction*hits[index, hi])
    return point


def run(session_root, unroll, trajectory, mosaic, output, raw=None, limit=144, matches=None):
    mosaic, trajectory, output = (Path(p).resolve() for p in (mosaic, trajectory, output))
    inputs = (session_root, unroll, trajectory, mosaic, raw, matches)
    if limit < 1 or output.exists() or any(output.is_relative_to(Path(p).resolve()) for p in inputs if p):
        raise ValueError('a positive sample budget and a fresh separate output are required')
    record_path = confined_file(mosaic, 'provenance.json')
    record = read_json(record_path)
    report_path = confined_file(mosaic, 'report.json')
    seams = confined_file(mosaic, 'optimized/source_seams.bin')
    if record.get('stage') != 'global_mosaic' or any(
            record['outputs'].get(str(p)) != sha256_file(p) for p in (report_path, seams)):
        raise ValueError('mosaic report or source seam record differs from its provenance')
    report = read_json(report_path)
    stats = report['products']['optimized']['coverage']['source_seams']
    if seams.stat().st_size != stats['probes']*SEAM_DTYPE.itemsize:
        raise ValueError('source seam file differs from its declared record count')
    records = np.fromfile(seams, SEAM_DTYPE)
    grid = report['grid']
    nq, nx = grid['shape']
    if (np.any(records['axis'] > 1) or np.any(records['q_bin'] < 0) or np.any(records['x_bin'] < 0)
            or np.any(records['q_bin']+(records['axis'] == 1) >= nq)
            or np.any(records['x_bin']+(records['axis'] == 0) >= nx)
            or np.any(records['before'] < 0) or np.any(records['after'] < 0)
            or np.any(records['before'] == records['after'])
            or np.any(records['count_before'] == 0) or np.any(records['count_after'] == 0)):
        raise ValueError('invalid source seam record')
    sampler, upstream, inputs = verified_bands(unroll, raw, verify_raw=False)
    segments = []
    labels = np.full((len(records), 2), 'unclassified')
    try:
        segments, fit_paths = load(trajectory, sampler, upstream, unroll)
        if grid != upstream['grid'] or report['segmented']['column_ranges'] != [list(s.columns) for s in segments]:
            raise ValueError('mosaic grid or segment ownership differs from the trajectory')
        native = {sampler.native.raw_dir/b['file']: b['sha256'] for b in getattr(sampler.native, 'blocks', ())}
        for path in inputs+fit_paths:
            if record['inputs'].get(str(path)) != (native.get(path) or sha256_file(path)):
                raise ValueError('mosaic belongs to different public inputs: '+path.name)
        relief_dir = report['segmented'].get('curved_relief')
        relief = None
        if relief_dir:
            relief, _ = load_relief(relief_dir, trajectory/'provenance.json', expected_inputs=record['inputs'])
        if matches is not None:
            table, windows, paths = verified_matches(matches, unroll, upstream, sampler)
            fit = read_json(trajectory/'provenance.json')
            if any(fit['inputs'].get(str(p)) != sha256_file(p) for p in paths):
                raise ValueError('training rectangles differ from the verified fit inputs')
            ids = set(np.unique(table['window'][(table['holdout'] == 0) & (table['inlier'] != 0)]))
            labels = training_labels(records, [{'source_window': w} for w in windows if w['id'] in ids], grid)
        indices = list(sampled_edges(records, limit, (labels == 'within_match_window').sum(axis=1)))
        work = list(native_queries(segments, grid, records[indices], relief))
    finally:
        for segment in segments:
            segment.model.sampler.native.close()
        sampler.native.close()
    sequences = np.unique(np.asarray([int(row['a_'+side+'_sequence'])
                                     for _, endpoints in work for pair in endpoints for row in pair
                                     if row is not None for side in ('lower', 'upper')], dtype=int))
    session = Session(session_root)
    verify_session(session, upstream)
    output.mkdir(exist_ok=False)
    identity = None
    if sequences.size:
        truth = session.evaluation('row_truth')
        if not np.array_equal(truth['sequence'][sequences], sequences):
            raise ValueError('source rows do not match archived exposure sequence')
        original = session.root/'evaluation/config_source.yaml'
        config = yaml.safe_load(original.read_text())
        config['render']['optical_scene'] = str((original.parent/config['render']['optical_scene']).resolve())
        config['render']['debug_column_stride'] = 1
        probe = output/'probe.yaml'
        probe.write_text(yaml.safe_dump(config))
        hits = dense_hits(probe, output, truth[sequences], 'hits')
        columns = read_json(session.root/'evaluation/manifest.json')['debug_hits']['columns']
        identity = float(np.max(abs(hits[:, columns]-session.evaluation('debug_hits')['hits'][sequences])))
        if not identity < 5e-6:
            raise ValueError('dense optical hits differ from archived sparse rays')
    pitch = np.array([grid['dx_m'], grid['dq_m']])
    details, errors = [], []
    for index, (edge, endpoints) in zip(indices, work):
        pair_errors = []
        for a, b in endpoints:
            error = None
            if a is not None and b is not None:
                delta = (traced_point(a, sequences, hits)-traced_point(b, sequences, hits))/pitch
                if np.isfinite(delta).all():
                    error = float(np.linalg.norm(delta))
                    errors.append(error)
            pair_errors.append(error)
        details.append(dict(edge=edge, errors_px=pair_errors, labels=labels[index].tolist()))
    summary = dict(edges=len(details), missing_endpoints=2*len(details)-len(errors),
                   p95_px=float(np.percentile(errors, 95)) if errors else None,
                   maximum_px=max(errors, default=None), endpoints_over_1_px=sum(v > 1 for v in errors))
    if matches is not None:
        groups = {}
        for name in ('within_match_window', 'between_match_windows'):
            selected = [v for row in details for label, v in zip(row['labels'], row['errors_px']) if label == name]
            valid = [value for value in selected if value is not None]
            groups[name] = dict(endpoints=len(selected), missing_endpoints=len(selected)-len(valid),
                                p95_px=float(np.percentile(valid, 95)) if valid else None,
                                maximum_px=max(valid, default=None))
        status = 'unmeasurable'
        if all(group['p95_px'] is not None for group in groups.values()):
            good = all(not group['missing_endpoints'] and group['p95_px'] <= SEAM_P95_PX for group in groups.values())
            switch_counts = stats['switches_by_multi_observed_endpoints']
            all_overlapped = all(not sum(counts[:2]) for counts in switch_counts.values())
            status = 'pass' if good and all_overlapped and report['coverage_gate']['status'] == 'pass' else 'fail'
        summary.update(geometry_gate=status, p95_threshold_px=SEAM_P95_PX, strata=groups)
    result = dict(schema='ssb.curve_source_seam_check.v2', mosaic_provenance_sha256=sha256_file(record_path),
                  source_seams=stats, limit_per_axis_and_overlap_group=limit, optical_identity_m=identity,
                  summary=summary, probes=details)
    (output/'report.json').write_text(json.dumps(result, indent=2)+'\n')
    return summary


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('session', 'unroll', 'trajectory', 'mosaic', 'output'):
        parser.add_argument('--'+name, required=True, type=Path)
    parser.add_argument('--raw', type=Path)
    parser.add_argument('--matches', type=Path)
    parser.add_argument('--samples-per-group', type=int, default=144)
    args = parser.parse_args()
    summary = run(args.session, args.unroll, args.trajectory, args.mosaic, args.output,
                  args.raw, args.samples_per_group, args.matches)
    print(json.dumps(summary))
    if summary.get('geometry_gate', 'pass') != 'pass':
        raise SystemExit(2)
