#!/usr/bin/env python3
"""Check segment boundaries, endpoint drift and a long crack on a saved S-curve mosaic."""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.interpolate import LinearNDInterpolator
import yaml

from curve_source_seam_check import traced_point
from curve_two_turn_check import dense_hits
from ssb_tools.curved_relief_product import load as load_relief
from ssb_tools.evaluate_defect_preservation import intensity_width, locate, path_samples, saved_samples
from ssb_tools.evaluate_global_geometry import endpoint_drift, select_sources, verify_session
from ssb_tools.evaluate_mosaic_shape import summarize
from ssb_tools.initial_unroll import grid_axes
from ssb_tools.match_bands import verified_bands
from ssb_tools.provenance import stage_record
from ssb_tools.ref_mesh import session_scene
from ssb_tools.segmented_reconstruction import load
from ssb_tools.session import Session, read_json, sha256_file


class OpticalTrace:
    def __init__(self, session, segments, grid, relief, output, scene):
        self.output = output
        self.segments = segments
        self.grid = grid
        self.bounds = np.asarray([s.columns[1] for s in segments[:-1]])
        self.truth = session.evaluation('row_truth')
        self.archive = session.evaluation('debug_hits')['hits']
        self.columns = read_json(session.root/'evaluation/manifest.json')['debug_hits']['columns']
        self.hits = {}
        self.calls = 0
        self.max_identity_m = 0.
        self.config = output/'probe.yaml'
        config = yaml.safe_load((session.root/'evaluation/config_source.yaml').read_text())
        config['render']['optical_scene'] = str(scene.resolve())
        config['render']['debug_column_stride'] = 1
        self.config.write_text(yaml.safe_dump(config))
        for segment in segments:
            segment.model.relief = relief

    def __call__(self, coordinates):
        x0, x1 = self.grid['target_x_m']
        q0, q1 = np.asarray(self.grid['theta_rad'])*self.grid['radius_m']
        x, q = coordinates.T
        inside = (x >= x0) & (x < x1) & (q >= q0) & (q < q1)
        owner = np.searchsorted(self.bounds, (x-x0)/self.grid['dx_m'], side='right')
        points = np.full(coordinates.shape, np.nan)
        bands = np.full(len(x), -1)
        work = []
        for i, segment in enumerate(self.segments):
            index = np.flatnonzero(inside & (owner == i))
            for start in range(0, len(index), 512):
                batch = index[start:start+512]
                sources, band = select_sources(segment.model, segment.coefficients, x[batch], q[batch])
                good = band >= 0
                bands[batch[good]] = band[good]+segment.bands[0]
                work.extend(zip(batch[good], sources[good]))
        sides = ('a_lower_sequence', 'a_upper_sequence')
        new = np.asarray(sorted({int(row[key]) for _, row in work for key in sides}-self.hits.keys()), dtype=int)
        for start in range(0, len(new), 4096):
            sequences = new[start:start+4096]
            if not np.array_equal(self.truth['sequence'][sequences], sequences):
                raise ValueError('source rows do not match archived exposures')
            self.calls += 1
            hits = dense_hits(self.config, self.output, self.truth[sequences], f'hits_{self.calls:02d}')
            delta = float(np.max(np.abs(hits[:, self.columns]-self.archive[sequences])))
            if not delta < 5e-6:
                raise ValueError('dense optical hits differ from archived sparse rays')
            self.max_identity_m = max(self.max_identity_m, delta)
            self.hits.update(zip(sequences, hits))
        for i, row in work:
            # Two stored centre rays suffice for the existing interpolation rule.
            sequence = np.unique([row[key] for key in sides])
            hits = np.stack([self.hits[k] for k in sequence])
            points[i] = traced_point(row, sequence, hits)
        return points, np.full(len(x), -1, dtype=int), bands


def plan_samples(grid, segments, layout):
    angles, xs = grid_axes(grid)
    qs = angles*grid['radius_m']
    stations = xs[np.linspace(0, len(xs)-1, 41, dtype=int)]
    angular = qs[np.linspace(0, len(qs)-1, 49, dtype=int)]
    cut_q = qs[np.linspace(0, len(qs)-1, 97, dtype=int)]
    cut_columns = np.asarray([s.columns[1] for s in segments[:-1]])
    x0, x1 = grid['target_x_m']
    q0, q1 = np.asarray(grid['theta_rad'])*grid['radius_m']
    candidates = []
    for specimen in layout['instances']:
        x, q = np.asarray(specimen['main_path_xq_m']).T
        if np.all((x >= x0) & (x < x1) & (q >= q0) & (q < q1)):
            candidates.append(specimen)
    if not candidates:
        raise ValueError('no full crack path falls within the declared target')
    selected = max(candidates, key=lambda v: v['main_length_m'])
    # The historical diagnostic sampled 1001 points at equal arc distances.
    path, normals, length = path_samples(selected['main_path_xq_m'], np.linspace(.001, .999, 1001))
    plan = dict(stations_m=stations.tolist(), angular_m=angular.tolist(), boundary_angular_m=cut_q.tolist(),
                boundary_columns=cut_columns.tolist(), crack_id=selected['id'], complete_paths=len(candidates),
                crack_length_m=length, alternate_paths=len(layout['instances'])-len(candidates),
                crack_targets_xq_m=path.tolist(), crack_normals=normals.tolist())
    return plan, xs


def check_mapping(plan, xs, trace, pitch):
    station, angular = (np.asarray(plan[k]) for k in ('stations_m', 'angular_m'))
    cut_columns = np.asarray(plan['boundary_columns'])
    cut_q = np.asarray(plan['boundary_angular_m'])
    mapping = np.stack(np.meshgrid(station, angular), axis=-1)
    sides = np.stack(np.meshgrid(xs[np.ravel(np.column_stack((cut_columns-1, cut_columns)))], cut_q), axis=-1)
    flat_mapping = mapping.reshape(-1, 2)
    hits, _, band = trace(np.vstack((flat_mapping, sides.reshape(-1, 2))))
    shape = mapping.shape[:2]
    mapped = hits[:len(flat_mapping)].reshape(mapping.shape)
    drift_band = band[:len(flat_mapping)].reshape(shape)
    valid = np.isfinite(mapped).all(axis=-1) & (drift_band >= 0)
    drift = endpoint_drift(mapped, valid, station, angular)
    if valid.all():
        drift['shape'] = summarize(mapped, drift_band, station, angular, trace.grid['radius_m'])
    drift.update(planned=int(valid.size), missing=int(np.count_nonzero(~valid)))
    split = hits[len(flat_mapping):].reshape(len(cut_q), len(cut_columns), 2, 2)
    source = band[len(flat_mapping):].reshape(split.shape[:-1])
    delta = (split[:, :, 1]-split[:, :, 0]-np.array([pitch[0], 0.]))/pitch
    norm = np.linalg.norm(delta, axis=-1)
    boundaries = []
    for i, column in enumerate(cut_columns):
        good = np.isfinite(norm[:, i])
        pace = norm[good, i]
        record = dict(station_m=float(xs[column]-.5*pitch[0]), planned=len(cut_q), missing=int((~good).sum()),
                      different_exposure_bands=int(np.sum(good & (source[:, i, 0] != source[:, i, 1]))),
                      p95_px=float(np.percentile(pace, 95)) if len(pace) else None,
                      maximum_px=float(pace.max()) if len(pace) else None)
        boundaries.append(record)
    return drift, boundaries, (mapping, mapped, valid, drift_band, split, source, delta)


def check_crack(plan, trace, image, grid, mapping):
    source, truth, valid, *_ = mapping
    target = np.asarray(plan['crack_targets_xq_m'])
    if np.count_nonzero(valid) < 3:
        raise ValueError('insufficient verified geometry for crack localization')
    seed = LinearNDInterpolator(truth[valid], source[valid])(target)
    located, ok, residual, _, band = locate(target, seed, trace)
    normal = np.asarray(plan['crack_normals'])
    offsets = np.linspace(-.002, .002, 81)
    profiles = saved_samples(image, grid, located[:, None, :]+offsets[None, :, None]*normal[:, None, :])
    profiles[~ok] = np.nan
    measured = [intensity_width(offsets, values) if good else
                dict(status='unmeasurable', reason='not located in the saved mosaic')
                for good, values in zip(ok, profiles)]
    accepted = np.array([m['status'] == 'measured' for m in measured])
    reasons = {}
    for profile in measured:
        if 'reason' in profile:
            key = profile['reason']
            reasons[key] = reasons.get(key, 0)+1
    valid_pair = ok[:-1] & ok[1:]
    result = dict(id=plan['crack_id'], length_m=plan['crack_length_m'], planned=len(ok), located=int(ok.sum()),
                  measured=int(accepted.sum()), unmeasurable=int((~accepted).sum()), reasons=reasons,
                  observed_band_changes=int(np.sum(valid_pair & (band[:-1] != band[1:]))), profiles=measured)
    return result, (target, located, ok, residual, band, offsets, profiles)


def run(session_root, offline, output):
    session_root, offline, output = (Path(p).resolve() for p in (session_root, offline, output))
    if any(output.is_relative_to(path) for path in (session_root, offline)):
        raise ValueError('fresh evaluation output must be separate from reconstruction inputs')
    output.mkdir(parents=True, exist_ok=False)
    session = Session(session_root)
    reconstruction = offline/'reconstruction'
    public = reconstruction/'public_run/public'
    trajectory = reconstruction/'fit'
    mosaic = offline/'mosaic'
    mosaic_provenance = mosaic/'provenance.json'
    image_path = mosaic/'optimized/mosaic_u16.npy'
    report_path = mosaic/'report.json'
    record = read_json(mosaic_provenance)
    if (record.get('stage') != 'global_mosaic' or any(
            record['outputs'].get(str(path)) != sha256_file(path) for path in (image_path, report_path))):
        raise ValueError('mosaic image or report differs from its provenance')
    report = read_json(report_path)
    sampler, upstream, inputs = verified_bands(public/'d1', public/'raw', verify_raw=False)
    segments = []
    try:
        verify_session(session, upstream)
        segments, fit_paths = load(trajectory, sampler, upstream, public/'d1')
        image = np.load(image_path, mmap_mode='r', allow_pickle=False)
        grid = report['grid']
        if (report.get('fusion') is not None or grid != upstream['grid']
                or image.dtype != np.uint16 or image.shape != tuple(grid['shape'])
                or report['segmented']['column_ranges'] != [list(s.columns) for s in segments]):
            raise ValueError('verified full unblended curved mosaic required')
        native = {sampler.native.raw_dir/b['file']: b['sha256'] for b in sampler.native.blocks}
        for path in inputs+fit_paths:
            if record['inputs'].get(str(path)) != (native.get(path) or sha256_file(path)):
                raise ValueError(f'mosaic input differs: {path}')
        for segment in segments:
            segment.model.sampler.native.verified = sampler.native.verified
        relief, depth_paths = load_relief(report['segmented']['curved_relief'], trajectory/'provenance.json',
                                         expected_inputs=record['inputs'])
        scene_path, scene = session_scene(session)
        defects = (scene_path.parent/scene['defects']['file']).resolve()
        if sha256_file(defects) != scene['defects']['sha256']:
            raise ValueError('crack layout differs from archived scene')
        plan, xs = plan_samples(grid, segments, read_json(defects))
        plan_path = output/'sampling_plan.json'
        plan_path.write_text(json.dumps(plan, indent=2)+'\n')
        trace = OpticalTrace(session, segments, grid, relief, output, scene_path)
        drift, cuts, mapping = check_mapping(plan, xs, trace, np.array([grid['dx_m'], grid['dq_m']]))
        crack, profiles = check_crack(plan, trace, image, grid, mapping)
    finally:
        for segment in segments:
            segment.model.sampler.native.close()
        sampler.native.close()
    details_path = output/'samples.npz'
    np.savez_compressed(details_path, output_grid=mapping[0], traced_grid=mapping[1], grid_valid=mapping[2],
                        grid_bands=mapping[3], cut_hits=mapping[4], cut_bands=mapping[5], cut_error_px=mapping[6],
                        crack_target=profiles[0], crack_location=profiles[1], crack_located=profiles[2],
                        crack_residual_m=profiles[3], crack_source_band=profiles[4], profile_offsets_m=profiles[5],
                        profile_values_dn=profiles[6])
    result = dict(schema='ssb.curve_mosaic_diagnostics.v1', scope='evaluation only',
                  drift=drift, segment_boundaries=cuts, crack=crack, optical_identity_m=trace.max_identity_m)
    path = output/'report.json'
    path.write_text(json.dumps(result, indent=2, allow_nan=False)+'\n')
    proof_paths = [session.root/'session.json', session.root/'evaluation/manifest.json', scene_path, defects,
                   mosaic_provenance, report_path, *fit_paths, *depth_paths]
    parameters = dict(native_hit_spacing='every detector column',
                      verified_mosaic_sha256=record['outputs'][str(image_path)])
    record = stage_record('curve_mosaic_diagnostics', proof_paths, [plan_path, details_path, path], parameters)
    (output/'provenance.json').write_text(json.dumps(record, indent=2)+'\n')
    return dict(drift={key: value for key, value in drift.items() if key != 'shape'}, segment_boundaries=cuts,
                crack={key: value for key, value in crack.items() if key != 'profiles'})


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('session', 'offline', 'output'):
        parser.add_argument('--'+name, required=True, type=Path)
    args = parser.parse_args()
    print(json.dumps(run(args.session, args.offline, args.output)))
