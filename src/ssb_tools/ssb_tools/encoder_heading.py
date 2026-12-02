"""Absolute heading from public left/right measuring-wheel observations."""
import math
from pathlib import Path

import numpy as np

from .public_capture import confined_file
from .session import dtype_from, read_json, sha256_file
from .unroll import encoder_position

TABLES = ('rows', 'odometer_edges', 'odometer_right_edges')


def metadata_files(metadata, expected_hash):
    metadata = Path(metadata).resolve()
    manifest_file = confined_file(metadata, 'manifest.json')
    if not expected_hash or sha256_file(manifest_file) != expected_hash:
        raise ValueError('encoder heading metadata manifest differs from D1 input')
    manifest = read_json(manifest_file)
    files = []
    for name in TABLES:
        entry = manifest[name]
        path = confined_file(metadata, entry['file'])
        if sha256_file(path) != entry['sha256'] or path.stat().st_size != entry['count'] * entry['record_size']:
            raise ValueError('encoder heading table differs from public manifest: '+name)
        files.append((path, entry))
    return manifest_file, files


def measured_headings(metadata, observable, sampler, expected_hash, span):
    if not math.isfinite(span) or span <= 0.:
        raise ValueError('positive nominal measuring-wheel span required')
    config = read_json(observable)
    if (sampler.wall is None or not config['contact']['enabled']
            or config['contact']['layout'] != 'front-drive/measuring-wheel-encoders'):
        raise ValueError('encoder heading requires dual measuring wheels and a nominal curved alignment')
    manifest, files = metadata_files(metadata, expected_hash)
    rows, left, right = (np.memmap(path, dtype=dtype_from(entry), mode='r') for path, entry in files)
    native = sampler.projection
    ids = native['sequence']
    if ids.max() >= len(rows) or not np.array_equal(rows['sequence'][ids], ids):
        raise ValueError('encoder heading exposure identities differ from D1')
    times = rows['t_center'][ids]
    odo = config['odometer']
    counts = odo['ppr'] * odo['edges_per_cycle'] * odo['gear_ratio']
    calibration = config['calibration']
    dl, dr = (encoder_position(edges, times, start=(0., 0.)) * (math.pi / counts) *
              calibration[f'odo_{side}_diameter_m'] for side, edges in [('left', left), ('right', right)])
    start = config['motion']['start_x_m']
    axis = start + (dl + dr) / 2 + calibration['head_mount_x_m']
    if not np.allclose(axis, native['x_axis_m'], rtol=0., atol=1e-9):
        raise ValueError('encoder heading metadata disagrees with D1 measured progress')
    start_heading = float(sampler.wall.alignment.frame(start)[1])
    heading = start_heading + (dr - dl) / span
    nominal_heading = sampler.wall.alignment.frame(native['x_axis_m'])[1]
    # Keep the measured yaw plus the fitted pose inside the existing 40 mrad source envelope.
    if not np.isfinite(heading).all() or np.max(abs(heading - nominal_heading)) > .015:
        raise ValueError('encoder heading exceeds the nominal curved source envelope')
    return heading, [manifest, *(path for path, _ in files)]
