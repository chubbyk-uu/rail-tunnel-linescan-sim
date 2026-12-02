"""Automatically plan bounded stereo crops for gaps in public curved-wall relief."""

import argparse
import json
from pathlib import Path
import time

import numpy as np
from scipy.signal import find_peaks

from . import public_audit
from .evaluate_global_geometry import sources_at
from .match_bands import verified_bands
from .optimize_bands import verified_matches
from .segmented_reconstruction import load
from .session import sha256_file
from .surface_relief import SurfaceRelief


def seed_crops(windows, grid):
    """Start stereo estimation at public structure centres in accepted D2 windows."""
    dx = grid['dx_m']
    left, right = grid['target_x_m']
    q_min, q_max = np.asarray(grid['theta_rad'])*grid['radius_m']
    seeds = {}
    for window in windows:
        if window['status'] != 'accepted':
            continue
        x_first = window['x_first_m']
        width = window['shape'][1]
        x_last = x_first+(width-1)*dx
        detections = sorted(
            x_first+.5*(lo+hi-1)*dx
            for side in window.get('structure_masks', [])
            for lo, hi in side['bands_px'] if 0 < lo < hi < width
        )
        groups = []
        for station in detections:
            if not groups or station-groups[-1][-1] >= .025:
                groups.append([])
            groups[-1].append(station)
        pair = tuple(window['bands'])
        for group in groups:
            station = float(np.mean(group))
            if not left-.033 <= station <= right+.033 or not x_first+.032 < station < x_last-.032:
                continue
            for offset in (-.05, .05):
                q = float(np.clip(window['q_center_m']+offset, q_min+.064, q_max-.064))
                key = round(q, 8), pair, round(station/.021)
                seeds[key] = dict(station=station, q=q, pair=list(pair), lo=-165, hi=165, angular=70, seed=True)
    return list(seeds.values())


def overlap_crops(windows, segments, initial, grid):
    """Recover side-by-side stereo support beyond the original D2 windows."""
    seeds = np.asarray([crop['station'] for crop in seed_crops(windows, grid)])
    left, right = grid['target_x_m']
    edges = np.arange(left, right+.021, .020)
    counts, _ = np.histogram(seeds, bins=edges)
    peaks, _ = find_peaks(counts, distance=15, prominence=8)
    stations = [float(np.median(seeds[abs(seeds-(edges[peak]+.01)) < .023])) for peak in peaks]
    q_min, q_max = np.asarray(grid['theta_rad'])*grid['radius_m']
    angles = np.arange(q_min+.063, q_max-.060, .098)
    cells = []
    for station in stations:
        samples = initial.depth((station+np.linspace(-.006, .006, 9))[:, None], angles[None, :])
        cells.extend((station, q) for q in angles[np.count_nonzero(samples > 0., axis=0) < 5])
    if not cells:
        return [], len(stations), 0
    centres = np.asarray(cells)
    searched = set()
    choices = {}
    x_offsets = np.repeat([-.020, 0., .020], 3)
    q_offsets = 4*grid['dq_m']*np.tile([-56, 0, 56], 3)
    for segment in segments:
        model, coefficients = segment.model, segment.coefficients
        intervals = model.band_extents(coefficients)
        for band, ((a0, a1), (b0, b1)) in enumerate(zip(intervals[:-1], intervals[1:])):
            absolute = segment.bands[0]+band
            if absolute in searched:
                continue
            searched.add(absolute)
            indices = np.flatnonzero((centres[:, 0] >= max(a0, b0)-.1) &
                                     (centres[:, 0] <= min(a1, b1)+.1))
            for start in range(0, len(indices), 200):
                batch = indices[start:start+200]
                x, q = centres[batch].T
                x = x[:, None]+x_offsets
                q = q[:, None]+q_offsets
                supported = np.ones(len(batch), bool)
                score = np.full(len(batch), np.inf)
                for side in (band, band+1):
                    _, valid, margin = sources_at(model, coefficients, side, x.ravel(), q.ravel(), use_relief=False)
                    supported &= valid.reshape(x.shape).all(axis=1)
                    score = np.minimum(score, margin.reshape(x.shape).min(axis=1))
                for key, merit in zip(batch[supported], score[supported]):
                    if key not in choices or choices[key]['margin_score'] < merit:
                        station, q_centre = centres[key]
                        choices[key] = dict(station=float(station), q=float(q_centre), pair=[absolute, absolute+1],
                                            margin_score=float(merit), lo=-100, hi=100, angular=56, overlap=True)
    return list(choices.values()), len(stations), len(cells)


def ring_stations(windows, layers, grid):
    """Find persistent axial structures in D2 and recenter on observed stereo depth."""
    pitch = grid['dx_m']
    left, right = grid['target_x_m']
    detections = []
    for w in windows:
        if w['status'] != 'accepted':
            continue
        for side in w.get('structure_masks', []):
            detections.extend(w['x_first_m'] + (a+b-1)*pitch/2 for a, b in side['bands_px']
                              if 0 < a < b < w['shape'][1])
    edges = np.arange(left, right+.040, .020)
    counts, _ = np.histogram(detections, bins=edges)
    peaks, _ = find_peaks(counts, distance=15, prominence=8)
    observed = []
    for patch in layers[0].patches:
        x0, _, dx, _ = patch['grid']
        weights = patch['depth'].sum(axis=0, dtype=np.float64)
        if weights.sum() > 0:
            observed.append(x0 + dx * (np.arange(len(weights)) @ weights) / weights.sum())
    observed = np.asarray(observed)
    stations = []
    for peak in peaks:
        centre = (edges[peak]+edges[peak+1])/2
        neighbours = observed[np.abs(observed-centre) <= .045]
        if len(neighbours) >= 4:
            stations.append(float(np.median(neighbours)))
    return stations


def narrow_angular_gaps(stations, layers, q_min, q_max):
    """Choose observed ring gaps for new stereo work, without interpolating depth."""
    q = np.arange(q_min+.026, q_max-.026, .0016)
    centres = []
    for station in stations:
        x = station + np.array([-.002, 0., .002])
        observed = np.zeros((len(x), len(q)), bool)
        for layer in layers:
            patches = [p for p in layer.patches if p['grid'][0] <= x[-1] and
                       p['grid'][0]+(p['depth'].shape[1]-1)*p['grid'][2] >= x[0]]
            if patches:
                observed |= SurfaceRelief(patches).depth(x[:, None], q[None, :]) > 0.
        # An entire axial probe has dropped out. Confirm that both adjacent
        # angular intervals actually have stereo depth before rescheduling it.
        gap = ~observed.any(axis=0)
        edges = np.flatnonzero(np.diff(np.r_[False, gap, False]))
        for lo, hi in edges.reshape(-1, 2):
            if lo >= 3 and hi+3 <= len(q) and hi-lo <= 23 and not gap[lo-3:lo].any() and not gap[hi:hi+3].any():
                centres.append((station, float((q[lo]+q[hi-1])/2.)))
    return centres


def paired_support(segment, band, centres, axial_offsets, angular_offsets):
    x0, q0 = centres.T
    x, q = np.broadcast_arrays(x0[:, None, None]+axial_offsets[None, None, :],
                               q0[:, None, None]+angular_offsets[None, :, None])
    overlap = np.ones((len(centres), len(axial_offsets)), bool)
    for side in (band, band+1):
        _, valid, _ = sources_at(segment.model, segment.coefficients, side, x.ravel(), q.ravel(),
                                 use_relief=False)
        overlap &= valid.reshape(x.shape).all(axis=1)
    return overlap


def find_crops(segments, stations, layers, grid, *, narrow_gaps=False):
    dx, dq = grid['dx_m'], grid['dq_m']
    q_min, q_max = np.asarray(grid['theta_rad']) * grid['radius_m']
    if narrow_gaps:
        centres = np.asarray(narrow_angular_gaps(stations, layers, q_min, q_max))
    else:
        centres = np.asarray([(x, q) for x in stations for q in np.arange(q_min+.026, q_max-.026, .038)])
    if not len(centres):
        return [], 0
    pending = centres
    if not narrow_gaps:
        gap = np.ones(len(centres), bool)
        for layer in layers:
            # A zero is an unsupported prior for estimating depth, never a missing image pixel.
            gap &= layer.depth(*centres.T) <= 0.
        pending = centres[gap]
    # Coarse probe reduced by two native columns of guard on each crop edge.
    offsets = np.arange(-112, 113, 8)
    mid = len(offsets)//2
    choices = {}
    for segment in segments:
        model, coeff = segment.model, segment.coefficients
        intervals = model.band_extents(coeff)
        for band, ((a0, a1), (b0, b1)) in enumerate(zip(intervals[:-1], intervals[1:])):
            index = np.flatnonzero((pending[:, 0] >= max(a0, b0)-.035) &
                                   (pending[:, 0] <= min(a1, b1)+.035))
            for angular in (32, 24, 16):
                remaining = np.asarray([i for i in index if i not in choices or choices[i][0][0] <= angular],
                                       dtype=int)
                angular_offsets = np.array([-angular, 0, angular])*4*dq
                for start in range(0, len(remaining), 682):
                    batch = remaining[start:start+682]
                    centre_valid = paired_support(segment, band, pending[batch], np.zeros(1), angular_offsets)
                    eligible = batch[centre_valid[:, 0]]
                    for start_crop in range(0, len(eligible), 22):
                        chunk = eligible[start_crop:start_crop+22]
                        masks = paired_support(segment, band, pending[chunk], offsets*dx, angular_offsets)
                        for key, mask in zip(chunk, masks):
                            if not mask[mid]:
                                continue
                            left = np.flatnonzero(~mask[:mid])
                            right = np.flatnonzero(~mask[mid+1:])
                            lo = int(offsets[left[-1]+1] if len(left) else offsets[0])+2
                            hi = int(offsets[mid+right[0]] if len(right) else offsets[-1])-2
                            if hi-lo < 80 or lo > -12 or hi < 12:
                                continue
                            absolute = segment.bands[0]+band
                            merit = (angular, hi-lo, -absolute)
                            if key not in choices or choices[key][0] < merit:
                                station, q = pending[key]
                                choices[key] = merit, dict(station=station, q=q, pair=[absolute, absolute+1],
                                                           lo=lo, hi=hi, angular=angular)
    return [choices[key][1] for key in sorted(choices)], len(pending)


def make_plan(windows, segments, layers, grid, *, narrow_gaps=False, seed=False, overlap=False):
    if seed:
        plan = seed_crops(windows, grid)
        return plan, dict(seed=True, seed_crops=len(plan))
    if overlap:
        plan, rings, examined = overlap_crops(windows, segments, layers[0], grid)
    else:
        stations = ring_stations(windows, layers, grid)
        plan, examined = find_crops(segments, stations, layers, grid, narrow_gaps=narrow_gaps)
        rings = len(stations)
    return plan, dict(public_rings=rings, absent_depth_centres=examined, supported_crops=len(plan),
                      narrow_gaps=narrow_gaps, overlap=overlap)


def run(root, depth_paths, output, *, narrow_gaps=False, seed=False, overlap=False):
    root, output = Path(root).resolve(), Path(output).resolve()
    depth_paths = [Path(p).resolve() for p in depth_paths]
    if (seed and depth_paths) or (not seed and not depth_paths) or (overlap and len(depth_paths) != 1):
        raise ValueError('seed planning requires no depth, overlap one layer, and gap planning at least one layer')
    if sum((seed, overlap, narrow_gaps)) > 1:
        raise ValueError('stereo planning modes are mutually exclusive')
    public = root/'public_run/public'
    output.mkdir(exist_ok=False)
    start = time.monotonic()
    audit = public_audit.install(public, public/'raw', recorded=[root/'fit', root/'matches', output, *depth_paths])
    sampler, upstream, _ = verified_bands(public/'d1', public/'raw', verify_raw=False)
    segments = []
    try:
        _, windows, _ = verified_matches(root/'matches', public/'d1', upstream, sampler)
        if not seed:
            segments, _ = load(root/'fit', sampler, upstream, public/'d1')
        layers = [SurfaceRelief.load(path, budget=128 << 20) for path in depth_paths]
        plan, report = make_plan(windows, segments, layers, upstream['grid'], narrow_gaps=narrow_gaps,
                                 seed=seed, overlap=overlap)
        (output/'plan.json').write_text(json.dumps(plan, indent=2)+'\n')
        if audit['blocked_reads']:
            raise ValueError('curved relief plan opened a nonpublic input')
        report.update(wall_s=time.monotonic()-start, audit=audit,
                      depth_sha256=[sha256_file(path) for path in depth_paths])
        (output/'report.json').write_text(json.dumps(report, indent=2)+'\n')
        return report
    finally:
        for s in segments:
            s.model.sampler.native.close()
        sampler.native.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--reconstruction', required=True)
    parser.add_argument('--depth', action='append', default=[])
    parser.add_argument('--output', required=True)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument('--seed', action='store_true', help='plan initial stereo crops from public D2 structures')
    modes.add_argument('--overlap', action='store_true', help='plan second-layer crops from public native overlap')
    modes.add_argument('--narrow-gaps', action='store_true', help='revisit narrow gaps between observed depths')
    args = parser.parse_args()
    print(json.dumps(run(args.reconstruction, args.depth, args.output, narrow_gaps=args.narrow_gaps,
                         seed=args.seed, overlap=args.overlap)))


if __name__ == '__main__':
    main()
