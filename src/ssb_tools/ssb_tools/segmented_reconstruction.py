"""Overlapping curved fits on one public knot lattice and one output grid."""
from copy import copy
from dataclasses import asdict, dataclass
import json
from pathlib import Path
import time
from types import SimpleNamespace

import numpy as np
from scipy.sparse import coo_matrix, csr_matrix

from .fast_geometry import numeric_scope
from .global_geometry import MAX_COEFFICIENTS, GeometrySettings, Trajectory, trajectory_knots
from .initial_unroll import CurveBandSampler
from .match_bands import graph_components, verified_bands
from .native_rows import NativeRows
from .optimize_bands import (IRLS_WEIGHT_TOLERANCE, FixedJacobian, PreparedFit, damped_solve, normal_equations,
                             public_robot, regularizer, residual_summary, robust_window_weights, verified_matches)
from .provenance import stage_record
from .public_capture import confined_file
from .quality_targets import SEAM_P95_PX
from .reconstruction_support import correction_reach_m
from .session import read_json, sha256_file
from .stage_b_scene import peak_rss_bytes


@dataclass
class Segment:
    model: Trajectory
    controls: np.ndarray
    columns: tuple[int, int]
    bands: tuple[int, int]
    coefficients: np.ndarray | None = None


def local_basis(knots, domain, degree):
    """Retain the original basis functions, including their support knots."""
    n = len(knots) - degree - 1
    span = np.minimum(n - 1, np.searchsorted(knots, domain, side='right') - 1)
    first, last = int(span[0] - degree), int(span[1] + 1)
    if not 0 <= first < last <= n:
        raise ValueError('segment progress outside the shared spline lattice')
    return knots[first:last + degree + 1], np.arange(first, last)


def subset(sampler, first, last):
    a, b = sampler.bounds[first][0], sampler.bounds[last - 1][1]
    rows = sampler.projection[a:b]
    raw = sampler.native
    start, end = rows['sequence'][[0, -1]]
    blocks = [entry for entry in raw.blocks if entry['first_sequence'] <= end and
              entry['first_sequence'] + entry['rows'] > start]
    native = NativeRows(raw.raw_dir, blocks, rows['sequence'], raw.width,
                        dict(offset=raw.offset, gain=raw.gain, valid=raw.valid), verified=raw.verified)
    return CurveBandSampler(rows, native, sampler.offsets, sampler.output_offsets, sampler.geometry_valid,
                            sampler.footprint, sampler.wall.alignment, sampler.wall.radius)


def plan(sampler, grid, height, settings, cuts, overlap_m, body_heading=None):
    if (not isinstance(sampler, CurveBandSampler) or not settings.fit_axis_yaw or
            settings.relative_encoder_scale or settings.adaptive_attitude):
        raise ValueError('segmented curve fitting requires a shared fixed scale, constant yaw and fixed knot layout')
    x0, x1 = grid['target_x_m']
    dx = grid['dx_m']
    nx = grid['shape'][1]
    cuts = np.asarray(cuts, float)
    if (cuts.ndim != 1 or not len(cuts) or not np.isfinite(np.r_[cuts, overlap_m]).all() or
            not np.all(np.diff(np.r_[x0, cuts, x1]) > 0)):
        raise ValueError('ordered cuts must lie strictly inside the declared output')
    # Coverage auditing probes both sides of a cut, including the correction
    # margin used by the normal CPU/CUDA raster band selection.
    guard = .10
    reach = correction_reach_m(grid['radius_m'], height)
    if overlap_m < reach + guard:
        raise ValueError('overlap must contain the native source reach and seam probe strip')
    edges = np.r_[0, np.rint((cuts - x0) / dx).astype(int), nx]
    if np.any(np.diff(edges) <= 0):
        raise ValueError('each segment must own at least one grid column')
    axis = sampler.projection['x_axis_m']
    lattice = trajectory_knots(sampler, [float(axis.min()), float(axis.max())], settings)
    degrees = [3] * (len(lattice) - 1) + [0]
    starts = np.r_[0, np.cumsum([len(k) - d - 1 for k, d in zip(lattice, degrees)])]
    span = np.asarray(sampler.band_x)

    def bands_for(lower, upper):
        return np.flatnonzero((span[:, 0] <= upper) & (span[:, 1] >= lower))

    result = []
    for c0, c1 in zip(edges[:-1], edges[1:]):
        bands = bands_for(x0 + c0 * dx - overlap_m, x0 + c1 * dx + overlap_m)
        if len(bands) < 2 or not np.all(np.diff(bands) == 1):
            raise ValueError('each segment needs contiguous native scans and matching support')
        first, last = int(bands[0]), int(bands[-1] + 1)
        local = subset(sampler, first, last)
        progress = local.projection['x_axis_m']
        domain = [float(progress.min()), float(progress.max())]
        knots, controls = [], []
        for k, degree, start in zip(lattice, degrees, starts):
            if degree == 0:
                knots.append(domain)
                controls.append(np.array([start]))
            else:
                local_knots, indices = local_basis(k, domain, degree)
                knots.append(local_knots)
                controls.append(start + indices)
        heading = None if body_heading is None else body_heading[sampler.bounds[first][0]:sampler.bounds[last-1][1]]
        model = Trajectory(local, grid['radius_m'], height, settings, knots, heading)
        result.append(Segment(model, np.concatenate(controls), (int(c0), int(c1)), (first, last)))
    for left, right, i in zip(result[:-1], result[1:], edges[1:-1]):
        cut = x0 + i * dx
        required = bands_for(cut - guard - reach, cut + guard + reach)
        first, last = max(left.bands[0], right.bands[0]), min(left.bands[1], right.bands[1])
        if last - first < 2 or len(required) == 0 or not np.all((first <= required) & (required < last)):
            raise ValueError('segment boundary lacks shared recorded source bands')
    return result, lattice


def partition_matches(table, windows, segments, grid):
    """Each window contributes once, including windows in the shared native bands."""
    owners = {}
    for window in windows:
        if window['status'] != 'accepted':
            continue
        first, last = window['bands']
        column = (window['x_first_m'] - grid['target_x_m'][0]) / grid['dx_m'] + (window['shape'][1] - 1) / 2
        candidates = [i for i, s in enumerate(segments) if s.bands[0] <= first and last < s.bands[1]]
        if not candidates:
            raise ValueError('a native matching window crosses an unsupported segment interface')
        owner = next((i for i in candidates if segments[i].columns[0] <= column < segments[i].columns[1]),
                     candidates[0])
        owners[window['id']] = owner
    groups = np.array([owners[int(w)] for w in table['window']])
    subsets = []
    for i, segment in enumerate(segments):
        first, last = segment.bands
        usable = [{**w, 'bands': [v - first for v in w['bands']]} for w in windows
                  if first <= w['bands'][0] and w['bands'][-1] < last and w['status'] == 'accepted']
        if len(graph_components(last - first, usable)) != 1:
            raise ValueError('a segment has disconnected public image constraints')
        local = table[groups == i].copy()
        local['band_a'] -= first
        local['band_b'] -= first
        subsets.append(local)
    return subsets


def joint_fit(segments, lattice, local_tables, parent, grid, settings):
    degrees = [3] * (len(lattice) - 1) + [0]
    sizes = [len(k) - d - 1 for k, d in zip(lattice, degrees)]
    starts = np.r_[0, np.cumsum(sizes)]
    axis = parent.projection['x_axis_m']
    common = SimpleNamespace(settings=settings, knots=lattice, sizes=sizes, starts=starts, scale_index=None,
                             scale=Trajectory.scale, domain=[float(axis.min()), float(axis.max())],
                             size=int(starts[-1]), fields=segments[0].model.fields)
    prior = regularizer(common)
    prior_normal = (prior.T @ prior).tocsc()
    bounds = np.zeros(common.size)
    pitch = np.array([grid['dx_m'], grid['dq_m']])
    history = []
    with numeric_scope():
        parts = []
        graphs = [set(), set()]
        for segment, table in zip(segments, local_tables):
            m, ids = segment.model, segment.controls
            bounds[ids] = m.coefficient_bounds()
            prepared = PreparedFit.prepare(m, table, grid, require_connected=False)
            for edges, mask in zip(graphs, (prepared.train, prepared.holdout)):
                pairs = np.unique(np.column_stack((table['band_a'][mask], table['band_b'][mask])), axis=0)
                edges.update(tuple(pair) for pair in pairs.astype(int) + segment.bands[0])
            empty_prior = csr_matrix((0, m.size))
            a, b = (m.native_side(prepared.training, side) for side in ('a', 'b'))
            assembly = FixedJacobian(a, b, empty_prior)
            parts.append(SimpleNamespace(ids=ids, prepared=prepared, current=prepared.base.copy(), assembly=assembly))
        if not np.all(bounds > 0):
            raise ValueError('global spline controls lack an owning segment')
        for edges in graphs:
            public_edges = [dict(status='accepted', bands=list(pair)) for pair in sorted(edges)]
            if len(graph_components(len(parent.segments), public_edges)) != 1:
                raise ValueError('joint training or held-out match graph is disconnected')
        ends = np.r_[0, np.cumsum([2 * p.assembly.n for p in parts])]

        def objective(c):
            data = [(p.assembly.difference(c[p.ids]) / pitch * p.current).ravel() for p in parts]
            return np.concatenate(data + [prior @ c])

        def linearize(c, residual):
            normal = prior_normal.copy()
            gradient = np.asarray(prior.T @ residual[ends[-1]:]).ravel()
            for p, first, last in zip(parts, ends[:-1], ends[1:]):
                jac = p.assembly(c[p.ids], p.current, pitch)
                block, local_gradient = normal_equations(jac, residual[first:last], settings.coarse_translation)
                block = block.tocoo()
                normal += coo_matrix((block.data, (p.ids[block.row], p.ids[block.col])), shape=normal.shape).tocsc()
                gradient[p.ids] += local_gradient
            return normal, gradient

        c = np.zeros(common.size)
        for iteration in range(settings.max_irls):
            c, solver = damped_solve(objective, None, c, bounds, linearize=linearize)
            change = 0.
            for p in parts:
                base = p.prepared.base
                residual = p.assembly.difference(c[p.ids]) / pitch
                robust = robust_window_weights(residual, p.prepared.descriptions, p.prepared.members)
                updated = base * robust[:, None]
                change = max(change, float(np.max(abs(updated-p.current) / np.maximum(base, 1e-12))))
                p.current = updated
            history.append(dict(solver, iteration=iteration, max_relative_weight_change=change))
            if change < IRLS_WEIGHT_TOLERANCE:
                break
        backends = [p.assembly.numeric.describe() if p.assembly.numeric else None for p in parts]
    for segment in segments:
        segment.coefficients = c[segment.controls]
    return history, backends, common.size


def verify_interfaces(segments, parent, grid):
    checks = []
    for left, right in zip(segments[:-1], segments[1:]):
        first, last = max(left.bands[0], right.bands[0]), min(left.bands[1], right.bands[1])
        begin, end = parent.bounds[first][0], parent.bounds[last - 1][1]
        le = begin - parent.bounds[left.bands[0]][0]
        ri = begin - parent.bounds[right.bands[0]][0]
        maximum = 0.
        for start in range(0, end - begin, 16384):
            ids = np.arange(start, min(start + 16384, end - begin))
            a = left.model.ray_parameters(le + ids, left.coefficients)
            b = right.model.ray_parameters(ri + ids, right.coefficients)
            maximum = max(maximum, float(np.max(abs(a - b))))
            if left.model.body_heading is not None:
                ha = left.model.body_heading[le + ids]
                hb = right.model.body_heading[ri + ids]
                maximum = max(maximum, float(np.max(abs(ha - hb))))
        if maximum > 1e-12:
            raise ValueError('shared exposure poses differ at the segment interface')
        checks.append(dict(cut_station_m=grid['target_x_m'][0] + right.columns[0] * grid['dx_m'],
                           shared_bands=parent.segments[first:last].tolist(), shared_exposures=end-begin,
                           max_pose_delta=maximum, units='m or rad by field'))
    return checks


def optimize(unroll, matches, observable, output, settings, raw_root, cuts, overlap_m,
             measuring_wheel_span_m=None):
    started = time.monotonic()
    sampler, upstream, inputs = verified_bands(unroll, raw_root)
    table, windows, match_inputs = verified_matches(matches, unroll, upstream, sampler)
    grid = upstream['grid']
    height, observable_path = public_robot(observable,
        upstream['source_observation_hashes'].get('config/observable_config.json'), grid['radius_m'])
    body_heading = None
    if measuring_wheel_span_m is not None:
        from .encoder_heading import measured_headings
        body_heading, metadata = measured_headings(sampler.native.raw_dir.parent/'metadata', observable_path, sampler,
            upstream['source_observation_hashes'].get('metadata/manifest.json'), measuring_wheel_span_m)
        inputs += metadata
    segments, lattice = plan(sampler, grid, height, settings, cuts, overlap_m, body_heading)
    local_tables = partition_matches(table, windows, segments, grid)
    interface_matches = []
    for index, segment in enumerate(segments):
        count = 0
        if index:
            left = segments[index - 1]
            first, last = max(left.bands[0], segment.bands[0]), min(left.bands[1], segment.bands[1])
            shared = table[(table['band_a'] >= first) & (table['band_b'] < last) & table['inlier'].astype(bool)]
            if not len(shared) or len(np.unique(shared['holdout'])) != 2:
                raise ValueError('interface requires shared training and held-out native correspondences')
            count = len(shared)
        interface_matches.append(count)
    history, backends, coefficient_count = joint_fit(segments, lattice, local_tables, sampler, grid, settings)
    reports = []
    heldout_residuals = []
    pitch = [grid['dx_m'], grid['dq_m']]
    seen = set()
    for segment, local, count, backend in zip(segments, local_tables, interface_matches, backends):
        shared_controls = len(seen.intersection(segment.controls))
        seen.update(segment.controls)
        inlier = local['inlier'].astype(bool)
        holdout = local['holdout'].astype(bool)
        model = segment.model
        a, b = (model.native_side(local[inlier], side) for side in ('a', 'b'))
        delta = b.hits(segment.coefficients) - a.hits(segment.coefficients)
        heldout_residuals.append(delta[holdout[inlier]])
        scores = dict(training_after=residual_summary(delta[~holdout[inlier]], pitch),
                      heldout_after=residual_summary(heldout_residuals[-1], pitch))
        reports.append(dict(columns=list(segment.columns), bands=sampler.segments[slice(*segment.bands)].tolist(),
                            matches=len(local), coefficients=model.size, shared_controls=shared_controls,
                            shared_native_matches=count, image_consistency=scores, backend=backend))
    interfaces = verify_interfaces(segments, sampler, grid)
    threshold = max(s['image_consistency']['heldout_after']['norm_px']['p95'] for s in reports)
    output = Path(output)
    output.mkdir(exist_ok=False)
    record = dict(schema='ssb.segmented_curved_trajectory.v1', cuts_m=list(cuts), overlap_m=overlap_m,
                  coefficients=[s.coefficients.tolist() for s in segments], support_height_m=height)
    if body_heading is not None:
        record['measuring_wheel_span_m'] = measuring_wheel_span_m
        np.save(output/'body_heading_rad.npy', body_heading)
    (output/'segments.json').write_text(json.dumps(record, indent=2)+'\n')
    report = dict(schema='ssb.segmented_curved_optimization.v1', status='complete', grid=grid,
                  optical_signature=upstream['optical_signature'], wall_geometry=upstream['wall_geometry'],
                  source_observation_hashes=upstream['source_observation_hashes'], settings=asdict(settings),
                  segments=reports, interfaces=interfaces, coefficient_budget_per_segment=MAX_COEFFICIENTS,
                  global_coefficients=coefficient_count, solver=history,
                  global_heldout=residual_summary(np.concatenate(heldout_residuals), pitch),
                  irls_all_passes_converged=history[-1]['max_relative_weight_change'] < IRLS_WEIGHT_TOLERANCE,
                  image_consistency_gate=dict(status='pass' if threshold <= SEAM_P95_PX else 'fail',
                                              worst_segment_p95_px=threshold, threshold_p95_px=SEAM_P95_PX),
                  performance=dict(wall_s=time.monotonic()-started, peak_rss_bytes=peak_rss_bytes()),
                  anchoring='one public gauge and shared spline lattice; jointly summed per-segment normal equations')
    if body_heading is not None:
        report['body_heading'] = dict(source='public dual measuring-wheel encoders by native exposure',
                                      measuring_wheel_span_m=measuring_wheel_span_m)
    (output/'report.json').write_text(json.dumps(report, indent=2)+'\n')
    provenance = stage_record('segmented_curved_fit', inputs+match_inputs+[observable_path],
                              sorted(output.iterdir()), dict(cuts_m=list(cuts), overlap_m=overlap_m))
    (output/'provenance.json').write_text(json.dumps(provenance, indent=2)+'\n')
    for segment in segments:
        segment.model.sampler.native.close()
    sampler.native.close()
    return report


def load(root, sampler, upstream, unroll):
    root = Path(root).resolve()
    report_path, record_path, provenance_path = [confined_file(root, name) for name in
                                                 ('report.json', 'segments.json', 'provenance.json')]
    provenance = read_json(provenance_path)
    if provenance.get('stage') != 'segmented_curved_fit':
        raise ValueError('expected a verified segmented trajectory')
    for key, paths in [('inputs', [Path(unroll)/name for name in ('projection.npy', 'mapping.npz', 'bands.json')]),
                       ('outputs', [report_path, record_path])]:
        for path in paths:
            identities = [digest for filename, digest in provenance[key].items() if Path(filename).name == path.name]
            if identities != [sha256_file(path)]:
                raise ValueError('segmented trajectory identity mismatch: '+path.name)
    record, report = read_json(record_path), read_json(report_path)
    if record.get('schema') != 'ssb.segmented_curved_trajectory.v1' or any(
            report[key] != upstream[key] for key in ('grid', 'optical_signature', 'wall_geometry',
                                                     'source_observation_hashes')):
        raise ValueError('segmented trajectory uses different public geometry')
    settings = GeometrySettings(**report['settings'])
    body_heading = None
    span = record.get('measuring_wheel_span_m')
    if span is not None:
        if report.get('body_heading', {}).get('measuring_wheel_span_m') != span:
            raise ValueError('segmented encoder heading declaration differs from report')
        path = confined_file(root, 'body_heading_rad.npy')
        hashes = [digest for filename, digest in provenance['outputs'].items() if Path(filename).name == path.name]
        if hashes != [sha256_file(path)]:
            raise ValueError('segmented encoder heading identity mismatch')
        body_heading = np.load(path, mmap_mode='r', allow_pickle=False)
        if body_heading.dtype != np.float64 or body_heading.shape != (len(sampler.projection),):
            raise ValueError('segmented encoder heading rows differ from D1')
    elif 'body_heading' in report:
        raise ValueError('missing segmented encoder heading declaration')
    segments, _ = plan(sampler, upstream['grid'], record['support_height_m'], settings,
                       record['cuts_m'], record['overlap_m'], body_heading)
    if len(segments) != len(record['coefficients']):
        raise ValueError('segmented trajectory missing a coefficient vector')
    fitted = {}
    for segment, value in zip(segments, record['coefficients']):
        coefficients = np.asarray(value, float)
        if (coefficients.shape != (segment.model.size,) or not np.isfinite(coefficients).all() or
                np.any(abs(coefficients) > segment.model.coefficient_bounds()) or
                any(fitted.get(k, v) != v for k, v in zip(segment.controls, coefficients))):
            raise ValueError('invalid or discontinuous segmented coefficient vector')
        fitted.update(zip(segment.controls, coefficients))
        segment.coefficients = coefficients
        segment.model.prepare_ray_cache(coefficients)
    if verify_interfaces(segments, sampler, upstream['grid']) != report['interfaces']:
        raise ValueError('serialized interface evidence differs from the shared trajectory')
    return segments, [report_path, record_path, provenance_path] + ([path] if body_heading is not None else [])


class SegmentedRaster:
    """Render each grid column with its declared owner, using the shared exposure poses."""
    def __init__(self, segments, grid, backend, *, shared_relief=None):
        from .global_cuda import GlobalCudaRaster
        from .global_mosaic import CpuGlobalRaster

        self.segments = segments
        self.edges = [grid['target_x_m'][0] + s.columns[1] * grid['dx_m'] for s in segments[:-1]]
        self.backend = backend
        self.engines = []
        engine = GlobalCudaRaster if backend == 'cuda' else CpuGlobalRaster
        options = {'cache_native': True} if backend == 'cuda' and grid['shape'][1] >= 8192 else {}
        try:
            for s in segments:
                model = s.model
                if shared_relief is not None:
                    model = copy(model)
                    model.relief = shared_relief
                self.engines.append(engine(model, s.coefficients, **options))
        except BaseException:
            self.close()
            raise

    def tile(self, angles, xs, bands=None):
        shape = len(angles), len(xs)
        image, counts = np.empty(shape, np.float32), np.empty(shape, np.uint16)
        source = np.full(shape, -1, np.int16)
        columns = np.r_[0, np.searchsorted(xs, self.edges), len(xs)]
        for index, engine in enumerate(self.engines):
            left, right = columns[index:index + 2]
            if left == right:
                continue
            region = slice(left, right)
            values, number, selected = engine.tile(angles, xs[region])
            image[:, region], counts[:, region] = values, number
            if selected is not None:
                source[:, region] = np.where(selected >= 0, selected + self.segments[index].bands[0], -1)
        return image, counts, source

    def close(self):
        for engine in self.engines:
            engine.close()
        for segment in self.segments:
            segment.model.sampler.native.close()

    def describe(self):
        info = [engine.describe() for engine in self.engines]
        return dict(name=self.backend, segment_count=len(info), engines=info, cut_stations_m=self.edges,
                    combined_allocation_upper_bound_bytes=sum(p.get('allocated_peak_bytes', 0) for p in info))
