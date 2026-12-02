"""Estimate public, shared radial depth in planned curved-wall stereo windows."""

import argparse
from collections import deque
from contextlib import nullcontext
from functools import partial
import hashlib
import json
import multiprocessing
from pathlib import Path
import time

import cv2
import numpy as np

from . import public_audit, unroll_cuda
from . import curved_relief_longitudinal as longitudinal
from .global_cuda import GlobalCudaRaster
from .global_resample import inverse_points
from .match_bands import verified_bands
from .matching_structures import long_dark_mask
from .parallel_budget import resolve_workers
from .segmented_reconstruction import load
from .session import sha256_file
from .stage_b_scene import peak_rss_bytes
from .surface_relief import SurfaceRelief, stereo_flow


def radial_slope(model, coefficients, band, qs, xs):
    x, q = np.meshgrid(xs, qs)
    u, v, valid = inverse_points(model, coefficients, band, x, q, use_relief=False)
    if not valid.all():
        return None
    moved, supported = model.forward(band, u, v, coefficients, radial_depth=.01)
    if not supported.all():
        return None
    return (moved-np.stack((x, q), axis=-1))/.01


def remap_depth(xs, depth, slope, support):
    """Map supported monotone brackets to wall coordinates, rejecting ambiguous brackets."""
    mapped = xs + slope*depth
    monotone = (np.diff(mapped, axis=1) > 0).all(axis=1)
    data = np.zeros(depth.shape, np.float32)
    for i, (row_x, row_depth, row_support) in enumerate(zip(mapped, depth, support)):
        good = row_support[:-1] & row_support[1:] & (np.diff(row_x) > 0)
        starts = np.flatnonzero(good & ~np.r_[False, good[:-1]])
        stops = np.flatnonzero(good & ~np.r_[good[1:], False])+1
        weights = np.zeros(len(xs), int)
        for lo, hi in zip(starts, stops):
            indices = (xs >= row_x[lo]) & (xs <= row_x[hi])
            data[i, indices] += np.interp(xs[indices], row_x[lo:hi+1], row_depth[lo:hi+1])
            weights[indices] += 1
        data[i, weights != 1] = 0
    return data, monotone


def stereo_at_structure(a, b, mask):
    """Double the axial sampling only for the narrow structure and its context."""
    _, xs = np.nonzero(mask)
    lo, hi = max(0, int(xs.min())-30), min(a.shape[1], int(xs.max())+31)
    expanded = [cv2.resize(value[:, lo:hi], None, fx=2, fy=1, interpolation=cv2.INTER_LINEAR)
                for value in (a, b)]
    field = stereo_flow(*expanded)
    result = stereo_flow(a, b)
    patch = cv2.resize(field, (hi-lo, a.shape[0]), interpolation=cv2.INTER_LINEAR)
    patch[..., 0] /= 2
    result[:, lo+12:hi-12] = patch[:, 12:-12]
    return result


def estimate_crop(point, model, coefficients, bands, xs, qs, images, counts, dx, dq):
    # GPU sampling and mutable native mappings belong to the producer thread.
    # The worker uses owned samples and the verified, read-only ray model.
    da, db = images
    na, nb = counts
    if np.any(na > 1) or np.any(nb > 1):
        raise RuntimeError('one source band per stereo crop is required')
    if point.get('longitudinal'):
        return longitudinal.estimate(point, model, coefficients, bands, xs, qs, images, counts, dx, dq,
                                     radial_slope, remap_depth)
    ma, mb = na == 1, nb == 1
    mask, detection = long_dark_mask(da, ma, dx)
    padding = int(np.ceil(.003/dx))
    mask = cv2.dilate(mask.astype(np.uint8), np.ones((1, 2*padding+1), np.uint8)).astype(bool)
    detected = bool(mask.any())
    seed = point.get('seed', False)
    overlap = point.get('overlap', False)
    if not seed:
        station_mask = abs(xs[None, :]-point['station']) <= (.012 if overlap else .008)
        mask &= station_mask
        if not detected:
            mask = np.broadcast_to(station_mask, ma.shape)
    evidence = dict(point, detected=detection['bands_px'], station_guided=not seed and not detected,
                    observed=float((ma & mb).mean()))
    if not mask.any():
        return None, dict(evidence, reason='no structure near planned station')

    image_a, image_b = np.where(ma, da, 128), np.where(mb, db, 128)
    flow = stereo_at_structure(image_a, image_b, mask)
    back = stereo_at_structure(image_b, image_a, mask)
    yy, xx = np.indices(ma.shape, dtype=np.float32)
    xx += flow[..., 0]
    yy += flow[..., 1]
    reverse = cv2.remap(back, xx, yy, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=1000)
    closure = reverse+flow
    cycle = np.hypot(closure[..., 0], 4*closure[..., 1])
    other_valid = cv2.remap(mb.astype(np.float32), xx, yy, cv2.INTER_LINEAR)
    support = ma & (other_valid >= 1-1e-6) & (cycle <= 1)
    background_width = 41 if seed or overlap else 17
    background = ma & mb & ~cv2.dilate(mask.astype(np.uint8), np.ones((1, background_width), np.uint8)).astype(bool)
    if background.sum() < 128:
        return None, dict(evidence, reason='insufficient observed flat reference')

    core_lo = point['station']+dx*point['lo']
    core_hi = point['station']+dx*point['hi']
    core = (xs >= core_lo-1e-12) & (xs <= core_hi+1e-12)
    axis = xs[core]
    anchors = axis[[0, len(axis)//2, -1]]
    slopes = [radial_slope(model, coefficients, band, qs, anchors) for band in bands]
    if any(side is None for side in slopes):
        return None, dict(evidence, reason='one band lacks local stereo anchors')
    slope_a, slope_b = [np.array([np.interp(xs, anchors, row) for row in side[..., 0]]) for side in slopes]
    gain = slope_a-slope_b
    if np.min(gain) <= .02:
        raise ValueError('stereo baseline too small for radial depth')
    flow[..., 0] -= .5 * closure[..., 0]
    bias = np.median(flow[..., 0][background])
    depth = np.clip((flow[..., 0]-bias)*dx/gain, 0, .03)
    depth[~(support & mask)] = 0
    data, monotone = remap_depth(xs, depth, slope_a, support & mask)
    # Context contributes source matches and remapping brackets. Emit depths
    # only in the planned window; absent observations still remain absent.
    data[:, ~core] = 0.
    evidence.update(support=float(support[mask].mean()), rejected_rows=int((~monotone).sum()),
                    bias_px=float(bias), gain=float(np.median(gain)), depth_max_mm=float(data.max())*1000)
    columns = np.flatnonzero(np.any(data > 0, axis=0))
    if not len(columns):
        return None, dict(evidence, reason='no positive depth with stereo support')
    lo, hi = max(0, int(columns[0])-1), min(len(xs), int(columns[-1])+2)
    return dict(grid=[float(xs[lo]), float(qs[0]), dx, 4*dq], depth=data[:, lo:hi].copy()), evidence


def crop_stations(point, dx, domain):
    lo, hi = point['lo'], point['hi']
    # Adaptive and gap crops can end inside a dark structure. Leave the
    # 12-column stereo boundary plus half an 8-pixel DIS patch as context.
    halo = 0 if any(point.get(key) for key in ('seed', 'overlap', 'longitudinal')) else 12+4
    offsets = np.arange(lo-halo, hi+halo+1)
    axis = point['station']+dx*offsets
    core = (offsets >= lo) & (offsets <= hi)
    return axis[core | ((axis >= domain[0]) & (axis <= domain[-1]))]


def read_crop(point, segments, rasters, grid, raster_factory):
    station, q = point['station'], point['q']
    first, last = point['pair']
    lo, hi, angular = (point[name] for name in ('lo', 'hi', 'angular'))
    seed = point.get('seed', False)
    overlap = point.get('overlap', False)
    along = point.get('longitudinal', False)
    if (any(type(value) is not int for value in (lo, hi, angular, first, last)) or
            any(type(value) is not bool for value in (seed, overlap, along)) or sum((seed, overlap, along)) > 1 or
            not np.isfinite([station, q]).all() or last != first+1):
        raise ValueError('invalid stereo crop plan')
    if along:
        bounds_ok = (lo, hi, angular) == (-longitudinal.AXIAL, longitudinal.AXIAL, longitudinal.ANGULAR)
    elif seed or overlap:
        bounds_ok = (lo, hi, angular) == ((-165, 165, 70) if seed else (-100, 100, 56))
    else:
        bounds_ok = -112 <= lo <= -12 and 12 <= hi <= 112 and hi-lo >= 80 and angular in (16, 24, 32)
    if not bounds_ok:
        raise ValueError('invalid stereo crop plan')
    dx, dq = grid['dx_m'], grid['dq_m']
    x_index = (station-grid['target_x_m'][0])/dx
    support = [segment for segment in segments if segment.bands[0] <= first < last < segment.bands[1]]
    if not support:
        raise ValueError('stereo pair is absent from the verified trajectory')
    segment = next((s for s in support if s.columns[0] <= x_index < s.columns[1]), support[0])
    model, coefficients = segment.model, segment.coefficients
    bands = first-segment.bands[0], last-segment.bands[0]
    xs = crop_stations(point, dx, model.wall.alignment.stations)
    qs = q+(1 if along else 4)*dq*np.arange(-angular, angular+1)
    if model not in rasters:
        rasters[model] = raster_factory(model, coefficients)
    raster = rasters[model]
    da, na, _ = raster.tile(qs/model.radius, xs, [bands[0]])
    db, nb, _ = raster.tile(qs/model.radius, xs, [bands[1]])
    return point, model, coefficients, bands, xs, qs, (da, db), (na, nb), dx, dq


_worker_models = _worker_audit = _worker_trajectory = None


def install_worker(models, trajectory, digest):
    global _worker_models, _worker_audit, _worker_trajectory
    _worker_models = models
    _worker_audit = public_audit.install_from_environment()
    _worker_trajectory = trajectory, digest


def estimate_worker(model_index, point, args):
    global _worker_trajectory
    if _worker_trajectory is not None:
        trajectory, digest = _worker_trajectory
        if sha256_file(trajectory) != digest:
            raise ValueError('worker trajectory differs from the verified geometry')
        _worker_trajectory = None
    model, coefficients = _worker_models[model_index]
    return estimate_crop(point, model, coefficients, *args), dict(_worker_audit)


def estimate_plan(plan, segments, rasters, grid, raster_factory, pool, workers):
    patches, evidence = [], []
    audits = {}
    used = 0

    def collect(result):
        nonlocal used
        patch, record = result
        evidence.append(record)
        if patch is not None:
            used += patch['depth'].nbytes+32
            if used > 128 << 20:
                raise ValueError('curved radial depth exceeds the 128 MiB bound')
            patches.append(patch)

    pending = deque()
    model_indices = {segment.model: i for i, segment in enumerate(segments)}

    def receive():
        value, state = pending.popleft().get()
        audits[state['pid']] = state
        collect(value)

    for point in plan:
        args = read_crop(point, segments, rasters, grid, raster_factory)
        if pool is None:
            collect(estimate_crop(*args))
            continue
        point, model, _, *samples = args
        pending.append(pool.apply_async(estimate_worker, (model_indices[model], point, samples)))
        if len(pending) >= 2*workers:
            receive()
    while pending:
        receive()
    return SurfaceRelief(patches), evidence, used, audits


def run(root, plan_paths, output, *, workers=None):
    started = time.monotonic()
    workers = min(6, resolve_workers()) if workers is None else resolve_workers(workers)
    root, output = Path(root).resolve(), Path(output).resolve()
    automatic = plan_paths is None
    plans = ([output/f'plan_{i:02d}.json' for i in range(1, 6)] if automatic else
             [Path(path).resolve() for path in plan_paths])
    if not plans:
        raise ValueError('at least one stereo plan is required')
    public = root/'public_run/public'
    output.mkdir(exist_ok=False)
    library_path = unroll_cuda.cuda_library_path().resolve()
    raster_factory = partial(GlobalCudaRaster, library_path=library_path)
    recorded = [root/'fit', output, library_path] + ([root/'matches'] if automatic else plans)
    audit = public_audit.install(public, public/'raw', recorded=recorded)
    library_hash = sha256_file(library_path)
    sampler, upstream, _ = verified_bands(public/'d1', public/'raw', verify_raw=False)
    segments = []
    rasters = {}
    original_threads = cv2.getNumThreads()
    cv2.setNumThreads(1)
    results = []
    try:
        fit = root/'fit'
        trajectory = fit/'provenance.json'
        digest = sha256_file(trajectory)
        segments, _ = load(fit, sampler, upstream, public/'d1')
        models = [(segment.model, segment.coefficients) for segment in segments]
        for model, _ in models:
            native = model.sampler.native
            native.verified = sampler.native.verified
            # Reuse adjacent native crops without holding the whole run mapped.
            native.max_open_blocks = min(16, native.max_open_blocks)
        layers = []
        if automatic:
            from .curved_relief_plan import make_plan
            from .optimize_bands import verified_matches
            windows = verified_matches(root/'matches', public/'d1', upstream, sampler)[1]
        audits = {}
        # Start CPU workers before the producer opens any CUDA raster context.
        context = (multiprocessing.get_context('fork').Pool(workers, install_worker, (models, trajectory, digest))
                   if workers > 1 else nullcontext(None))
        with context as pool:
            for index, path in enumerate(plans, 1):
                planning = None
                if automatic:
                    planning_start = time.monotonic()
                    if index == 5:
                        plan = longitudinal.plan_crops(sampler, segments, upstream['grid'])
                        planning = dict(longitudinal=True, supported_crops=len(plan))
                    else:
                        plan, planning = make_plan(windows, segments, layers, upstream['grid'], seed=index == 1,
                                                   overlap=index == 2, narrow_gaps=index == 4)
                    path.write_text(json.dumps(plan, indent=2)+'\n')
                    planning.update(seconds=time.monotonic()-planning_start,
                                    depth_sha256=[row['sha256'] for row in results])
                start = time.monotonic()
                raw_plan = path.read_bytes()
                plan = json.loads(raw_plan)
                depth, evidence, used, states = estimate_plan(plan, segments, rasters, upstream['grid'],
                                                              raster_factory, pool, workers)
                audits.update(states)
                product = output/f'relief_{index:02d}.npz'
                depth.save(product)
                results.append(dict(plan=str(path), plan_sha256=hashlib.sha256(raw_plan).hexdigest(),
                                    output=product.name, sha256=sha256_file(product), patches=len(depth.patches),
                                    depth_uncompressed_bytes=used, seconds=time.monotonic()-start, estimates=evidence))
                if automatic:
                    results[-1]['planning'] = planning
                    layers.append(depth)
                del depth
        worker_audits = [audits[pid] for pid in sorted(audits)]
        if workers > 1 and not worker_audits:
            raise RuntimeError('parallel curved relief requires audited worker results')
        public_audit.verified_states(audit, worker_audits)
        schema = 'ssb.curved_relief_estimate.v2' if len(plans) == 5 else 'ssb.curved_relief_estimate.v1'
        report = dict(schema=schema, audit=audit, workers=workers,
                      worker_audits=worker_audits, execution='processes' if workers > 1 else 'serial',
                      cuda_library_sha256=library_hash, passes=results, trajectory_sha256=digest,
                      wall_s=time.monotonic()-started, peak_rss_bytes=peak_rss_bytes())
        (output/'report.json').write_text(json.dumps(report, indent=2)+'\n')
        return report
    finally:
        cv2.setNumThreads(original_threads)
        for raster in rasters.values():
            raster.close()
        for segment in segments:
            segment.model.sampler.native.close()
        sampler.native.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--reconstruction', required=True)
    planning = parser.add_mutually_exclusive_group(required=True)
    planning.add_argument('--plan', action='append')
    planning.add_argument('--auto-plan', action='store_true', help='compute ordered relief plans from public inputs')
    parser.add_argument('--output', required=True)
    parser.add_argument('--workers', type=int, help='CPU estimation processes; default up to six, 1 runs serially')
    args = parser.parse_args()
    report = run(args.reconstruction, args.plan, args.output, workers=args.workers)
    print(json.dumps({k: report[k] for k in ('workers', 'wall_s', 'peak_rss_bytes', 'audit')}))


if __name__ == '__main__':
    main()
