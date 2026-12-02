"""Measure longitudinal wall relief from the axial texture of both exposures."""
import numpy as np
from scipy.ndimage import gaussian_filter1d, minimum_filter1d

from .evaluate_global_geometry import sources_at
from .matching_structures import long_dark_mask


# The search crop reads at native output pitch. The emitted patch covers the
# centre of the overlap and each angular row needs its own stereo evidence.
AXIAL = 240
ANGULAR = 160
CORE = 80


def observed_strip(sampler, rows, columns, supported):
    image = sampler.native.gather_strip(rows, columns)
    valid = np.isfinite(image) & supported[:, None] & sampler.geometry_valid[columns]
    return image, valid


def plan_crops(sampler, segments, grid):
    """Screen longitudinal bands near adjacent detector centres using public images."""
    dx, dq, radius = (grid[k] for k in ('dx_m', 'dq_m', 'radius_m'))
    left, right = grid['target_x_m']
    lower, upper = np.asarray(grid['theta_rad'])*radius
    pitch = 6*dq
    qs = np.arange(lower+ANGULAR*dq, upper-ANGULAR*dq, pitch)
    offsets = np.arange(-6, 7)*.006
    plan = []
    for a in range(len(sampler.bounds)-1):
        b = a+1
        if sampler.segments[b] != sampler.segments[a]+1:
            continue
        rows, support = zip(*[(lo, valid) for lo, _, _, valid in
                              (sampler.row_sources(i, qs/radius) for i in (a, b))])
        axes = [sampler.projection['x_axis_m'][i] for i in rows]
        centres = (axes[0]+axes[1])/2
        near = (centres >= left-CORE*dx) & (centres <= right+CORE*dx)
        if not (near & support[0] & support[1]).any():
            continue
        detections = []
        for i in range(2):
            delta = centres[:, None]-axes[i][:, None]+offsets
            columns = np.rint(np.interp(delta, sampler.offsets, sampler.columns)).astype(np.intp)
            valid = near & support[i] & (delta[:, 0] >= sampler.offsets[0]) & (delta[:, -1] <= sampler.offsets[-1])
            image, support_image = observed_strip(sampler, rows[i], columns, valid)
            _, diagnostics = long_dark_mask(image.T, support_image.T, pitch)
            detections.append([.5*(lo+hi-1) for lo, hi in diagnostics['bands_px']])
        q_other = np.asarray(detections[1])
        for first in detections[0]:
            if not len(q_other):
                break
            second = q_other[np.argmin(abs(q_other-first))]
            if abs(first-second)*pitch > .012:
                continue
            j = int(round((first+second)/2))
            x, q = centres[j], qs[j]
            segment = next((s for s in segments if s.columns[0] <= (x-left)/dx < s.columns[1]
                            and s.bands[0] <= a < b < s.bands[1]), None)
            if segment is None:
                continue
            stations = x+np.array([-.045, .045])
            scores = []
            for band in (a, b):
                _, covered, merit = sources_at(segment.model, segment.coefficients, band-segment.bands[0],
                                               stations, np.full(2, q), use_relief=False)
                scores.append(merit if covered.all() else np.full(2, np.nan))
            difference = scores[0]-scores[1]
            if not difference[0] >= 0 >= difference[1] or difference[0] == difference[1]:
                continue
            x = np.interp(0., difference[::-1], stations[::-1])
            plan.append(dict(station=float(x), q=float(q), pair=[a, b],
                             lo=-AXIAL, hi=AXIAL, angular=ANGULAR, longitudinal=True))
    return plan


def profile_disparity(images, valid, centres, half_width=92):
    """Subpixel, zero-mean axial correlation with an explicit ambiguity test."""
    # High pass each row along the epipolar direction. Near groove walls,
    # variations across q are much larger than the texture used by stereo.
    images = np.where(valid, images, 0.)
    smooth = gaussian_filter1d(images, 5., axis=2)
    filtered = images-smooth
    valid = minimum_filter1d(valid, size=41, axis=2, mode='constant', cval=0)
    # All axial windows use the same shift. Compute each product once and
    # recover individual window sums from bounded prefix arrays.
    centres = np.asarray(centres)
    positions = np.arange(centres[0]-half_width, centres[-1]+half_width)
    first = centres-centres[0]
    last = first+2*half_width-1
    before = np.maximum(first-1, 0)

    def sum_windows(values):
        running = np.cumsum(values, axis=1)
        return running[:, last]-running[:, before]*(first != 0)

    shifts = np.arange(-4, 39)
    scores = []
    for shift in shifts:
        lo, hi = positions-shift//2, positions+(shift+1)//2
        a, b = filtered[0][:, lo], filtered[1][:, hi]
        both = valid[0][:, lo] & valid[1][:, hi]
        ea, eb = (sum_windows(np.where(both, img*img, 0.)) for img in (a, b))
        ncc = sum_windows(np.where(both, a*b, 0.))/np.maximum(np.sqrt(np.maximum(ea*eb, 0.)), 1e-6)
        supported = (sum_windows(~both) == 0) & (np.minimum(ea, eb) > 4.)
        scores.append(np.where(supported, ncc, -1.))
    scores = np.asarray(scores)
    best = scores.argmax(axis=0)
    k = best.clip(1, len(shifts)-2)
    a, b, c = (np.take_along_axis(scores, (k+i)[None], axis=0)[0] for i in (-1, 0, 1))
    alternative = np.where(abs(np.arange(len(shifts))[:, None, None]-k)>2, scores, -1.).max(axis=0)
    fraction = (.5*(a-c)/np.minimum(a-2*b+c, -1e-6)).clip(-.5, .5)
    qualified = (k == best) & (b >= .68) & (b-alternative >= .18) & (a > -1) & (c > -1)
    return shifts[k]+fraction, qualified


def estimate(point, model, coefficients, bands, xs, qs, images, counts, dx, dq, radial_slope, remap_depth):
    valid = np.asarray(counts) == 1
    margins = []
    for image, mask in zip(images, valid):
        band, _ = long_dark_mask(image.T, mask.T, dq)
        margins.append(band.any(axis=0))
    # The independent detections must agree. The nominal image screening is
    # only a crop proposal and never creates depth support in this estimator.
    structure = margins[0] & margins[1]
    if not structure.any():
        return None, dict(point, reason='no longitudinal structure confirmed in both images')
    centre = len(xs)//2
    core = np.arange(centre-CORE, centre+CORE+1, 20)
    samples = [radial_slope(model, coefficients, band, qs, xs[core]) for band in bands]
    if any(sample is None for sample in samples):
        return None, dict(point, reason='no stereo ray anchors')
    gain = samples[0][..., 0]-samples[1][..., 0]
    if np.any(gain <= .02):
        return None, dict(point, reason='insufficient stereo baseline')
    disparity, supported = profile_disparity(images, valid, core)
    data = []
    for i, x in enumerate(core):
        depths = np.clip(disparity[:, i]*dx/gain[:, i], 0., .03)
        support = supported[:, i] & structure & valid[:, :, x].all(axis=0)
        depths[~support] = 0.
        slope = .5*(samples[0][:, i, 1]+samples[1][:, i, 1])
        wall, _ = remap_depth(qs, depths[None, :], slope[None, :], support[None, :])
        data.append(wall[0])
    data = np.column_stack(data)
    occupied = np.flatnonzero(data.any(axis=1))
    if not len(occupied):
        return None, dict(point, reason='no reliable positive longitudinal disparity')
    lo, hi = max(0, occupied[0]-1), min(len(qs), occupied[-1]+2)
    return (dict(grid=[float(xs[core[0]]), float(qs[lo]), 20*dx, dq], depth=data[lo:hi].copy()),
            dict(point, supported=float((data > 0.).mean()), depth_max_mm=float(data.max())*1000))
