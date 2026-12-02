#!/usr/bin/env python3
"""Export the S-curve README comparison straight from public reconstruction pixels."""
import argparse
import json
from pathlib import Path

import numpy as np
from PIL import Image

from export_readme_summary import comparison_canvas
from ssb_tools.curved_relief_product import load as load_relief
from ssb_tools.evaluate_global_geometry import select_sources
from ssb_tools.feature_review import raw_band_crop, raw_overview
from ssb_tools.initial_unroll import display, grid_axes
from ssb_tools.match_bands import verified_bands
from ssb_tools.optimize_bands import public_robot
from ssb_tools.provenance import stage_record
from ssb_tools.segmented_reconstruction import load
from ssb_tools.session import read_json, sha256_file


def detail(sampler, segments, xs, qs, offsets, image, scale, x, q):
    col = int(np.argmin(abs(xs-x)))
    row = int(np.argmin(abs(qs-q)))
    segment = next(item for item in segments if item.columns[0] <= col < item.columns[1])
    source, band = select_sources(segment.model, segment.coefficients, xs[[col]], qs[[row]])
    if band[0] < 0:
        raise ValueError('the selected detail has no original observation')
    band = int(band[0])+segment.bands[0]
    side = 'lower' if source['a_angular_weight'][0] <= .5 else 'upper'
    sequence = int(source['a_'+side+'_sequence'][0])
    column = float(source['a_'+side+'_column'][0])
    native = int(np.searchsorted(sampler.projection['sequence'], sequence))
    first, stop = sampler.bounds[band]
    if not first <= native < stop or sampler.projection['sequence'][native] != sequence:
        raise ValueError('the recorded detail observation does not belong to its source band')
    angle = float(sampler.phases[band][native-first])
    radius = segment.model.radius
    raw_x = sampler.projection['x_axis_m'][native]+np.interp(column, sampler.columns, offsets)
    cols, rows = slice(col-256, col+256), slice(row-96, row+96)
    raw, anchor = raw_band_crop(sampler, band, angle+(qs[rows]-qs[row])/radius,
                                raw_x+xs[cols]-xs[col], offsets, angle)
    optimized = image[rows, cols]
    if raw.shape != (192, 512) or optimized.shape != raw.shape or not np.isfinite(raw).all():
        raise ValueError('the detail rectangle must have full original support')
    if anchor['anchor_sequence'] != sequence:
        raise ValueError('the raw rectangle has a different centre exposure')
    if not np.all(optimized < 65535):
        raise ValueError('the detail rectangle must have full optimized support')
    metadata = dict(centre_xq_m=[float(xs[col]), float(qs[row])], band=band, anchor_sequence=sequence,
                    original_column=column, raw_centre_xq_m=[float(raw_x), float(angle*radius)],
                    column_slice=[cols.start, cols.stop], row_slice=[rows.start, rows.stop])
    return (display(raw), display(optimized.astype(np.float32)/scale)), metadata


def export(offline, output):
    offline, output = (Path(p).resolve() for p in (offline, output))
    if output.exists() or output.is_relative_to(offline):
        raise ValueError('fresh export directory must be separate from the frozen offline data')
    reconstruction = offline/'reconstruction'
    public, fit = reconstruction/'public_run/public', reconstruction/'fit'
    observable = public/'config/observable_config.json'
    mosaic = offline/'mosaic'
    image_path, report_path, record_path = (mosaic/name for name in
                                          ('optimized/mosaic_u16.npy', 'report.json', 'provenance.json'))
    record, report = read_json(record_path), read_json(report_path)
    if (record.get('stage') != 'global_mosaic' or report.get('fusion') is not None or
            any(record['outputs'].get(str(path)) != sha256_file(path) for path in (report_path, image_path))):
        raise ValueError('expected the verified original unblended mosaic')
    sampler, upstream, inputs = verified_bands(public/'d1', public/'raw', verify_raw=False)
    segments = []
    try:
        segments, fit_paths = load(fit, sampler, upstream, public/'d1')
        grid, scale = upstream['grid'], report['storage']['scale']
        if report['grid'] != grid or report['segmented']['column_ranges'] != [list(s.columns) for s in segments]:
            raise ValueError('the mosaic does not match the verified trajectory grid')
        native = {sampler.native.raw_dir/b['file']: b['sha256'] for b in sampler.native.blocks}
        for path in inputs+fit_paths:
            if record['inputs'].get(str(path)) != (native.get(path) or sha256_file(path)):
                raise ValueError(f'mosaic input differs: {path}')
        relief, depth_paths = load_relief(report['segmented']['curved_relief'], fit/'provenance.json',
                                         expected_inputs=record['inputs'])
        for segment in segments:
            segment.model.relief = relief
            segment.model.sampler.native.verified = sampler.native.verified
        radius = grid['radius_m']
        _, observable = public_robot(observable, upstream['source_observation_hashes']['config/observable_config.json'],
                                     radius)
        camera = read_json(observable)['camera']
        pitch = camera['pixel_pitch_m']*radius/camera['focal_length_m']
        offsets = (sampler.columns-(len(sampler.columns)-1)/2)*pitch
        angles, xs = grid_axes(grid)
        nx = np.flatnonzero((xs[::32] >= 8.) & (xs[::32] < 11.))*32
        nq = np.flatnonzero(abs(angles[::32]) <= np.deg2rad(30.))*32
        image = np.load(image_path, mmap_mode='r', allow_pickle=False)
        raw, valid, references = raw_overview(sampler, angles[nq], xs[nx], offsets)
        optimized = image[np.ix_(nq, nx)]
        if not valid.all() or not np.all(optimized < report['storage']['invalid']):
            raise ValueError('an overview panel has missing image support')
        panels = [dict(label='8–11 m | top 60 deg | overview, stride 32',
                       images=(raw, display(optimized.astype(np.float32)/scale)))]
        crops = []
        # The locations were chosen from the native-resolution optimized image.
        for label, x, q in (('Ring joint', 9.601, .475), ('Crack', 9.674, .530)):
            pair, metadata = detail(sampler, segments, xs, angles*radius, offsets, image, scale, x, q)
            panels.append(dict(label=label+' | 1:1 pixels, approx 0.2 mm/px', images=pair))
            crops.append(dict(label=label, **metadata))
    finally:
        for segment in segments:
            segment.model.sampler.native.close()
        sampler.native.close()
    output.mkdir(parents=True, exist_ok=False)
    canvas, boxes = comparison_canvas(panels)
    path = output/'s_curve_40m_comparison.png'
    canvas.save(path)
    with Image.open(path) as saved:
        for pixels, box in zip((p for panel in panels for p in panel['images']), boxes):
            expected = np.broadcast_to(pixels[..., None], (*pixels.shape, 3))
            if not np.array_equal(np.asarray(saved.crop(box)), expected):
                raise ValueError('comparison altered a source panel')
    evidence = output/'report.json'
    evidence.write_text(json.dumps(dict(schema='ssb.s_curve_readme_comparison.v1', image=str(path),
        output_sha256=sha256_file(path), overview_x_m=[8, 11], overview_theta_deg=[-30, 30], overview_stride=32,
        overview_raw_references=references, detail=crops, source_mosaic_sha256=record['outputs'][str(image_path)],
        boxes=boxes, source_pixels_identical=True), indent=2)+'\n')
    audit = stage_record('s_curve_readme_comparison', [observable, report_path, record_path, *fit_paths, *depth_paths],
                         [path, evidence], dict(raw_correction=False, within_band_travel_compensation=False))
    (output/'provenance.json').write_text(json.dumps(audit, indent=2)+'\n')
    print(path)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--offline', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    export(**vars(parser.parse_args()))
