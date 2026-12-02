"""Load the ordered, audited depth layers for a verified segmented fit."""

from pathlib import Path

from . import public_audit
from .public_capture import confined_file
from .session import read_json, sha256_file
from .surface_relief import LayeredSurfaceRelief, SurfaceRelief


def load(directory, trajectory_provenance, expected_inputs=None):
    directory = Path(directory).resolve()
    report_path = confined_file(directory, 'report.json')

    def checked(path, expected=None):
        if public_audit.private(path.resolve()):
            raise ValueError('curved relief must come from public reconstruction products')
        digest = sha256_file(path)
        if (expected is not None and digest != expected or
                expected_inputs is not None and expected_inputs.get(str(path)) != digest):
            raise ValueError('curved relief product identity mismatch: '+path.name)

    checked(report_path)
    report = read_json(report_path)
    layer_counts = {'ssb.curved_relief_estimate.v1': 4, 'ssb.curved_relief_estimate.v2': 5}
    layer_count = layer_counts.get(report.get('schema'))
    if (layer_count is None or
            report.get('trajectory_sha256') != sha256_file(trajectory_provenance)):
        raise ValueError('curved relief belongs to a different verified trajectory')
    worker_audits = report.get('worker_audits', [])
    if report.get('execution') == 'processes' and not worker_audits:
        raise ValueError('missing curved relief worker audit')
    public_audit.verified_states(report.get('audit', {}), worker_audits)
    passes = report.get('passes', [])
    names = [f'relief_{i:02d}.npz' for i in range(1, layer_count+1)]
    if [item.get('output') for item in passes] != names:
        count_name = {4: 'four', 5: 'five'}[layer_count]
        raise ValueError(f'curved relief requires {count_name} ordered stereo layers')
    paths = [confined_file(directory, name) for name in names]
    layers = []
    for path, item in zip(paths, passes):
        if not item.get('sha256'):
            raise ValueError('missing curved relief product hash: '+path.name)
        checked(path, item['sha256'])
        layer = SurfaceRelief.load(path, budget=128 << 20)
        if len(layer.patches) != item.get('patches'):
            raise ValueError('curved relief patch count differs from its report')
        layers.append(layer)
    return LayeredSurfaceRelief(layers), [report_path, *paths]
