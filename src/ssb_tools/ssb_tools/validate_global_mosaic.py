#!/usr/bin/env python3
"""Audit every stored mask/count/run and fixed CPU native samples; no private truth."""
import argparse
import json
from pathlib import Path
import time
import numpy as np
from ssb_tools.global_resample import load_global, corrected_tile
from ssb_tools.initial_unroll import accumulate_run_histogram, grid_axes, release_pages, MOSAIC_INVALID, MOSAIC_SCALE
from ssb_tools.match_bands import verified_bands
from ssb_tools.public_capture import confined_file
from ssb_tools.session import read_json, sha256_file
from ssb_tools.wall_coverage import RUN_DTYPE
from ssb_tools.provenance import stage_record


def verify_stored_rows(values, count, runs, first_row):
    """Check every pixel against already validated, contiguous coverage runs."""
    rows = runs['q_bin']-first_row
    columns = runs['x_begin']
    first_counts = count[rows, columns]
    if (not np.array_equal(first_counts, np.minimum(runs['count'], 255)) or
            not np.array_equal(count[rows, runs['x_end']-1], first_counts)):
        raise ValueError('stored image/count/run disagree')
    # Once both ends of every run match, changes at run boundaries are
    # guaranteed. Any additional change must be inside a run and is invalid.
    boundary_changes = np.count_nonzero((columns[1:] != 0) & (first_counts[1:] != first_counts[:-1]))
    if (np.count_nonzero(count[:, 1:] != count[:, :-1]) != boundary_changes or
            not np.array_equal(count == 0, values == MOSAIC_INVALID)):
        raise ValueError('stored image/count/run disagree')


def relief_reference_positions(model, angles, xs, patches=None):
    """Fixed public-depth rule, evaluated before reading output values/errors.

    Random probes can miss every narrow groove. Probe up to 16 evenly spaced
    positive patch samples inside the declared output cell centres, too.
    This checks CPU/CUDA depth sampling, not independent geometric accuracy.
    """
    if model.relief is None: return set()
    qs = angles*model.radius
    candidates = []
    for patch in (model.relief.patches if patches is None else patches):
        x0, q0, dx, dq = patch['grid']; data = patch['depth']
        xa = int(np.searchsorted(xs, x0-1e-12))
        xb = int(np.searchsorted(xs, x0+(data.shape[1]-1)*dx+1e-12, side='right'))
        qa = int(np.searchsorted(qs, q0-1e-12))
        qb = int(np.searchsorted(qs, q0+(data.shape[0]-1)*dq+1e-12, side='right'))
        if xa >= xb or qa >= qb: continue
        # Every positive bilinear basis has a positive vertex. Its nearest
        # in-domain output centre witnesses that basis if any centre can hit it.
        # Include vertices just outside the ROI whose interpolation reaches it.
        rows, columns = np.nonzero(data > 0)
        keep = ((x0+columns*dx >= xs[xa]-dx) & (x0+columns*dx <= xs[xb-1]+dx) &
                (q0+rows*dq >= qs[qa]-dq) & (q0+rows*dq <= qs[qb-1]+dq))
        rows, columns = rows[keep], columns[keep]
        if not len(rows): continue
        xi = np.rint((x0+columns*dx-xs[0])/(xs[1]-xs[0])).astype(int) if len(xs)>1 else np.zeros(len(rows), int)
        qi = np.rint((q0+rows*dq-qs[0])/(qs[1]-qs[0])).astype(int) if len(qs)>1 else np.zeros(len(rows), int)
        indices = np.unique(np.clip(qi, qa, qb-1)*len(xs)+np.clip(xi, xa, xb-1))
        best = None; maximum = 0.
        for first in range(0, len(indices), 4096):
            part = indices[first:first+4096]
            q_bins, x_bins = np.divmod(part, len(xs))
            depth = model.relief.depth(xs[x_bins], qs[q_bins])
            chosen = int(np.argmax(depth))
            if depth[chosen] > maximum:
                maximum = float(depth[chosen]); best = (int(q_bins[chosen]), int(x_bins[chosen]))
        if best is not None: candidates.append(best)
    if not candidates: return set()
    indices = np.unique(np.rint(np.linspace(0, len(candidates)-1, min(16, len(candidates)))).astype(int))
    return {candidates[i] for i in indices}


def validate(unroll, trajectory, mosaic, output, raw=None):
    started = time.monotonic()
    mosaic = Path(mosaic).resolve(); output = Path(output).resolve()
    if any(output.is_relative_to(Path(p).resolve()) for p in (unroll, trajectory, mosaic)):
        raise ValueError('validation output must be separate from production inputs')
    report = read_json(confined_file(mosaic, 'report.json'))
    record_path = confined_file(mosaic, 'provenance.json'); record = read_json(record_path)
    if record.get('stage') != 'global_mosaic' or report.get('schema') != 'ssb.global_mosaic.v1':
        raise ValueError('verified full-resolution D3 output required')
    for name, digest in record['outputs'].items():
        path = confined_file(mosaic, str(Path(name).relative_to(mosaic)))
        if sha256_file(path) != digest:
            raise ValueError('mosaic product hash mismatch: '+path.name)
    sampler, upstream, inputs = verified_bands(unroll, raw)
    segmented_reference = shared = None
    segments = None
    try:
        if 'segmented' in report:
            from .segmented_reconstruction import SegmentedRaster, load
            segments, trajectory_inputs = load(trajectory, sampler, upstream, unroll)
            if report['segmented']['column_ranges'] != [list(s.columns) for s in segments]:
                raise ValueError('mosaic segment ownership differs from the trajectory')
            relief_dir = report['segmented'].get('curved_relief')
            if bool(relief_dir) != report.get('surface_relief', False):
                raise ValueError('mosaic shared depth declaration differs from its report')
            if relief_dir:
                from .curved_relief_product import load as load_relief
                shared, depth_inputs = load_relief(relief_dir, Path(trajectory).resolve()/'provenance.json',
                                                   expected_inputs=record['inputs'])
                trajectory_inputs.extend(depth_inputs)
            segmented_reference = SegmentedRaster(segments, upstream['grid'], 'cpu', shared_relief=shared)
        else:
            model, coefficients, _, trajectory_inputs = load_global(trajectory, sampler, upstream, unroll)
        public_paths = inputs+trajectory_inputs
        # verified_bands has already matched every raw block to its D1 hash.
        native_digests = {sampler.native.raw_dir/block['file']: block['sha256']
                          for block in getattr(sampler.native, 'blocks', ())}
        verified_inputs = {}
        for path in public_paths:
            digest = native_digests.get(path) or sha256_file(path)
            if record['inputs'].get(str(path)) != digest:
                raise ValueError('mosaic belongs to different verified public inputs')
            verified_inputs[str(path)] = digest
        if report['grid'] != upstream['grid']:
            raise ValueError('mosaic grid differs from declared target')
        fusion_reference = None
        if report.get('fusion') is not None:
            from .seam_fusion import CpuFusionRaster
            fusion_reference = CpuFusionRaster(model, coefficients, report['fusion'])
        grid = report['grid']; nq, nx = grid['shape']; angles, xs = grid_axes(grid)
        values = np.load(confined_file(mosaic, 'optimized/mosaic_u16.npy'), mmap_mode='r')
        count = np.load(confined_file(mosaic, 'optimized/mosaic_count.npy'), mmap_mode='r')
        runs = np.fromfile(confined_file(mosaic, 'optimized/coverage_runs.bin'), RUN_DTYPE)
        try:
            if values.dtype != np.uint16 or count.dtype != np.uint8 or values.shape != (nq, nx) or count.shape != (nq, nx):
                raise ValueError('mosaic dimensions or storage type differ from declared grid')
            if (not len(runs) or np.any(runs['q_bin'] < 0) or np.any(runs['q_bin'] >= nq) or
                np.any(runs['x_begin'] < 0) or np.any(runs['x_end'] > nx) or
                np.any(runs['x_end'] <= runs['x_begin']) or np.any(runs['count'] < 0)):
                raise ValueError('invalid coverage runs')
            new_row = np.r_[True, runs['q_bin'][1:] != runs['q_bin'][:-1]]
            end_row = np.r_[new_row[1:], True]
            if (not np.array_equal(runs['q_bin'][new_row], np.arange(nq)) or
                    np.any(runs['x_begin'][new_row] != 0) or np.any(runs['x_end'][end_row] != nx) or
                    np.any(runs['x_begin'][1:][~new_row[1:]] != runs['x_end'][:-1][~new_row[1:]])):
                raise ValueError('coverage runs contain a gap, overlap or missing row')
            # The row column of a structured array is strided. Searching it for
            # every batch would repeatedly copy it in NumPy.
            row_offsets = np.r_[np.flatnonzero(new_row), len(runs)]
            histogram = {}
            row_batch = max(1, min(64, (1 << 23)//nx))
            for a in range(0, nq, row_batch):
                b = min(nq, a+row_batch)
                part = runs[row_offsets[a]:row_offsets[b]]
                verify_stored_rows(values[a:b], count[a:b], part, a)
                accumulate_run_histogram(histogram, part)
                release_pages(values); release_pages(count)
            stats = report['products']['optimized']['coverage']
            expected = {str(k): int(n) for k, n in sorted(histogram.items())}
            if (stats['count_histogram'] != expected or stats['total_pixels'] != nq*nx or
                    stats['missing_pixels'] != histogram.get(0, 0)):
                raise ValueError('reported coverage differs from stored pixels')
            # Fixed positions are declared here before inspecting images or errors.
            rng = np.random.default_rng(20261003)
            positions = {(0, 0), (0, nx-1), (nq-1, 0), (nq-1, nx-1)}
            positions.update(zip(rng.integers(0, nq, 64).tolist(), rng.integers(0, nx, 64).tolist()))
            relief_positions = set() if segmented_reference else relief_reference_positions(model, angles, xs)
            if shared is not None:
                patches = sorted((p for layer in shared.layers for p in layer.patches),
                                 key=lambda p: (p['grid'][0], p['grid'][1]))
                indices = np.unique(np.linspace(0, len(patches)-1, min(16, len(patches)), dtype=int))
                reference = segmented_reference.engines[0].model
                relief_positions = relief_reference_positions(reference, angles, xs, [patches[i] for i in indices])
                if not relief_positions:
                    raise ValueError('curved depth has no positive reference probes in the mosaic')
            positions.update(relief_positions)
            if segmented_reference:
                rows = np.linspace(0, nq-1, 17, dtype=int)
                for _, cut in report['segmented']['column_ranges'][:-1]:
                    positions.update((int(q), column) for q in rows for column in (cut-1, cut))
            fusion_positions = set()
            if fusion_reference is not None:
                from .seam_fusion import reference_positions
                fusion_positions = reference_positions(model, coefficients, grid)
                if not fusion_positions:
                    raise ValueError('no measurable narrow-feather reference probes')
                positions.update(fusion_positions)
            maximum = 0; probes = []
            for q, x in sorted(positions):
                if segmented_reference:
                    v, n, _ = segmented_reference.tile(angles[q:q+1], xs[x:x+1])
                elif fusion_reference is None:
                    v, n = corrected_tile(model, coefficients, np.array([angles[q]*model.radius]), np.array([xs[x]]))
                else:
                    v, n, primary, secondary, weights = fusion_reference.components(np.array([angles[q]]), np.array([xs[x]]))
                actual = int(values[q, x]); valid = int(n[0, 0]) > 0
                expected_code = int(np.clip(np.rint(float(v[0, 0])*MOSAIC_SCALE), 0, MOSAIC_INVALID-1)) if valid else MOSAIC_INVALID
                error = abs(actual-expected_code)
                if int(count[q, x]) != min(int(n[0, 0]), 255) or ((actual != MOSAIC_INVALID) != valid) or error > 1:
                    raise ValueError(f'CPU native reference differs at ({q}, {x})')
                maximum = max(maximum, error)
                probes.append(dict(q_bin=q, x_bin=x, count=int(n[0, 0]), code_error=error,
                                   relief_probe=(q, x) in relief_positions, fusion_probe=(q, x) in fusion_positions))
                if fusion_reference is not None:
                    probes[-1]['fusion_sources'] = dict(primary_band=int(primary[0,0]),
                        secondary_band=int(secondary[0,0]), primary_weight=float(weights[0,0]))
        finally:
            values._mmap.close(); count._mmap.close()
        result = dict(schema='ssb.global_mosaic_validation.v2',
            status='pass' if not histogram.get(0, 0) else 'fail',
            fusion_reference=report.get('fusion') is not None, full_pixel_consistency=True, total_pixels=nq*nx, missing_pixels=histogram.get(0, 0),
            coverage_gate='pass' if not histogram.get(0, 0) else 'fail',
            cpu_reference=dict(seed=20261003, probes=probes, maximum_code_error=maximum,
                               relief_probes=len(relief_positions), fusion_probes=len(fusion_positions),
                               tolerance_code=1, role='independent NumPy resampling, not true-geometry evaluation'),
            wall_s=time.monotonic()-started)
        output.mkdir(parents=True, exist_ok=False)
        (output/'report.json').write_text(json.dumps(result, indent=2)+'\n')
        validation_record = stage_record('global_mosaic_validation',
            public_paths+[record_path, mosaic/'report.json'], [output/'report.json'],
            dict(seed=20261003, full_pixel_consistency=True,
                 relief_probe_rule='up to 16 evenly spaced positive public patch samples within output cell centres'))
        if any(validation_record['inputs'][path] != digest for path, digest in verified_inputs.items()):
            raise ValueError('mosaic public inputs changed during validation')
        (output/'provenance.json').write_text(json.dumps(validation_record, indent=2)+'\n')
        return result
    finally:
        if segmented_reference is not None:
            segmented_reference.close()
        elif segments is not None:
            for segment in segments:
                segment.model.sampler.native.close()
        if hasattr(sampler.native, 'close'):
            sampler.native.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for arg in ('unroll', 'trajectory', 'mosaic', 'output'):
        parser.add_argument('--'+arg, required=True)
    parser.add_argument('--raw', help='relocated public raw directory used for the mosaic')
    result = validate(**vars(parser.parse_args()))
    print(json.dumps({k: result[k] for k in ('status', 'total_pixels', 'missing_pixels', 'coverage_gate', 'wall_s')}))
    raise SystemExit(0 if result['coverage_gate'] == 'pass' else 1)


if __name__ == '__main__':
    main()
