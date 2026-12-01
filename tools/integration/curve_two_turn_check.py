#!/usr/bin/env python3
"""Evaluate real encoder rows at a fixed curved-wall patch using evaluation-side hits."""
import argparse
import json
from pathlib import Path
import subprocess

from ament_index_python.packages import get_package_prefix
import numpy as np
from PIL import Image
import yaml

from ssb_tools.session import Session, read_json, sha256_file


def source_points(folder, columns):
    report = read_json(folder / 'probe.json')
    hit_file = folder / 'hits.bin'
    image_file = folder / 'image.pgm'
    if (sha256_file(hit_file) != report['hits_sha256'] or sha256_file(image_file) != report['image_sha256']):
        raise ValueError('source probe files differ from their archive')
    image = np.asarray(Image.open(image_file))
    if (image.ndim != 2 or image.shape[0] != 1 or not columns or len(set(columns)) != len(columns)
            or min(columns) < 0 or max(columns) >= image.shape[1] or np.any(image[0, columns] != 0)):
        raise ValueError('source columns must be zero-code pixels in one prior probe row')
    hits = np.fromfile(hit_file, dtype='<f8').reshape(-1, 2)
    if report['describe']['debug_columns'] != list(range(image.shape[1])) or len(hits) != image.shape[1]:
        raise ValueError('source probe must record every column')
    points = hits[columns]
    if not np.isfinite(points).all() or len(points) == 0:
        raise ValueError('missing source point geometry')
    return points, report


def dense_hits(config, output, truth, tag):
    # Reuse the archived exposure centres. The probe image is disregarded: the
    # original capture supplies every DN. Only centre-ray coordinates are used.
    fields = {'t_center': 0, 'x': 1, 'theta': 3, 'y': 7, 'z': 8, 'roll': 9,
              'pitch': 10, 'yaw': 11, 'body_valid': 17}
    poses = np.zeros((len(truth), 20), dtype='<f8')
    for name, index in fields.items():
        poses[:, index] = truth[name]
    rows = output / f'{tag}_poses.bin'
    poses.tofile(rows)
    tool = Path(get_package_prefix('ssb_core')) / 'lib/ssb_core/ssb_probe'
    target = output / tag
    with (output / f'{tag}.log').open('w') as log:
        subprocess.run([str(tool), '--config', str(config), '--pose-rows', str(rows),
                        '--output', str(target)], stdout=log, stderr=subprocess.STDOUT, check=True)
    return np.fromfile(target / 'hits.bin', dtype='<f8').reshape(len(truth), -1, 2)


def bracket(axis, value):
    crossing = np.flatnonzero((axis[:-1] <= value) & (value < axis[1:]))
    if len(crossing) != 1:
        raise ValueError('declared wall target does not have a unique pair of measured neighbours')
    low = int(crossing[0])
    high = low + 1
    return low, high, float((value - axis[low]) / (axis[high] - axis[low]))


def observe(hits, pixels, detector, point, sequences):
    """Interpolate across detector columns, then across rows at fixed s."""
    s, q = point
    stations = hits[:, :, 0]
    close = np.abs(stations - s) < .004
    if not np.isfinite(hits).all() or np.any((np.diff(stations, axis=1) <= 0) & (close[:, :-1] | close[:, 1:])):
        raise ValueError('non-monotonic detector near the declared wall target')
    along = [bracket(axis, s) for axis in stations]
    q_at_s = np.array([(1-f)*hits[i, u, 1]+f*hits[i, v, 1] for i, (u, v, f) in enumerate(along)])
    if np.any(np.diff(q_at_s) <= 0):
        raise ValueError('non-monotonic exposure rows near the declared wall target')
    lo, hi, fraction = bracket(q_at_s, q)
    cols = np.array([along[lo][:2], along[hi][:2]])
    raw = pixels[np.array([lo, hi])[:, None], cols]
    if not detector[cols].all():
        state = 'invalid_detector'
    elif np.any((raw == 0) | (raw == 255)):
        state = 'invalid_codes'
    else:
        state = 'valid'
    f, g = along[lo][2], along[hi][2]
    weights = np.array([[(1-f)*(1-fraction), f*(1-fraction)], [(1-g)*fraction, g*fraction]])
    return dict(state=state, dn=float(np.sum(raw * weights)), raw=raw.tolist(),
                sequences=sequences[[lo, hi]].tolist(), raw_columns=cols.tolist())


def scene_for_comparison(config_path, expected_sha):
    config = yaml.safe_load(config_path.read_text())
    path = config_path.parent / config['render']['optical_scene']
    if sha256_file(path) != expected_sha:
        raise ValueError('optical scene differs from its recorded identity')
    scene = read_json(path)
    defects = scene['defects']
    defect_path = path.parent / defects['file']
    if sha256_file(defect_path) != defects['sha256']:
        raise ValueError('defect manifest differs from its recorded identity')
    defect_content = read_json(defect_path)
    defect_content.pop('preparation_peak_rss_bytes', None)
    for entry in defect_content.get('inputs', {}).values():
        entry.pop('file', None)
    # Index arrays and source snapshot hashes survive regeneration into a new directory.
    defects.pop('sha256')
    defects['content'] = defect_content
    meshes = scene['meshes']
    has_bevels = any(mesh.get('bevel_face_count', 0) > 0 for mesh in meshes)
    for mesh in meshes:
        mesh.pop('bevel_face_count', None)
    for entry in meshes + [scene[name] for name in ('surface', 'defects', 'filler') if name in scene]:
        # The evaluated renderer verified these content hashes when loading.
        entry.pop('file')
    return scene, has_bevels


def run(root, calibration_path, source, columns, out):
    session = Session(root)
    if (session.summary['pose_source'] != 'gazebo_contact' or session.summary['status'] != 'complete'
            or not session.summary['motion']['complete']):
        raise ValueError('requires a completed Gazebo encoder capture')
    calibration = read_json(calibration_path)
    signature = session.config()['camera']['optical_signature']
    points, probe = source_points(source, columns)
    if calibration['optical_signature'] != signature or probe['optical_signature'] != signature:
        raise ValueError('source probe, capture and calibration must share an optical identity')
    archived = root / 'evaluation/config_source.yaml'
    if session.summary['files']['evaluation/config_source.yaml'] != sha256_file(archived):
        raise ValueError('capture configuration archive changed')
    scene = session.summary['performance']['backend_final']['optical_scene_sha256']
    source_scene = probe['describe']['optical_scene_sha256']
    if scene != source_scene:
        probe_config = Path(probe['config_file'])
        if sha256_file(probe_config) != probe['config_sha256']:
            raise ValueError('source probe configuration archive changed')
        baseline, base_bevels = scene_for_comparison(probe_config, source_scene)
        current, new_bevels = scene_for_comparison(archived, scene)
        if baseline != current or base_bevels or not new_bevels:
            raise ValueError('expected identical geometry, optics and textures with only new bevel labels')
    for path in ('metadata/manifest.json', 'evaluation/manifest.json', 'raw/index.json'):
        if session.summary['files'][path] != sha256_file(root / path):
            raise ValueError('capture manifest changed: ' + path)
    truth = session.evaluation('row_truth')
    debug = session.evaluation('debug_hits')
    rows = session.metadata('rows')
    gates = session.metadata('gate_events')
    gated_drops = int(np.count_nonzero(session.metadata('dropped_rows')['gated']))
    if gated_drops:
        raise ValueError(f'capture dropped {gated_drops} gated rows')
    debug_cols = read_json(root / 'evaluation/manifest.json')['debug_hits']['columns']
    if (len(rows) == 0 or not np.array_equal(rows['sequence'], truth['sequence'])
            or not np.array_equal(rows['sequence'], debug['sequence'])):
        raise ValueError('capture rows have inconsistent sequence identities')
    turns = np.floor((truth['theta'] + np.pi) / (2*np.pi)).astype(int)
    unique = np.unique(turns)
    if (len(unique) != 2 or unique[1] != unique[0]+1 or len(gates) != 4
            or not np.all(gates['dir'] == 1) or len(np.unique(gates['revolution'])) != 2
            or not np.array_equal(gates['kind'].reshape(2, 2), [[0, 1], [0, 1]])):
        raise ValueError('requires two adjacent full forward gate passes')
    centre = points.mean(axis=0)
    pitch = .0002
    patch = centre + np.stack(np.meshgrid(np.arange(-10, 11)*pitch, np.arange(-10, 11)*pitch), -1).reshape(-1, 2)
    targets = np.concatenate((points, patch))
    flat = np.asarray(calibration['flat']['valid'], bool)
    lookup = np.asarray(calibration['geometry']['lookup'])
    valid = np.flatnonzero(calibration['geometry']['valid'])
    detector = np.zeros_like(flat)
    for group in np.split(valid, np.flatnonzero(np.diff(valid) > 1)+1):
        if len(group):
            detector[int(np.ceil(lookup[group[0]])):int(np.floor(lookup[group[-1]]))+1] = True
    detector &= flat
    out.mkdir(parents=True, exist_ok=False)
    config = yaml.safe_load(archived.read_text())
    config['render']['optical_scene'] = str((archived.parent / config['render']['optical_scene']).resolve())
    config['render']['debug_column_stride'] = 1
    dense_config = out / 'capture.yaml'
    dense_config.write_text(yaml.safe_dump(config, sort_keys=False))
    evidence = []
    recorded = []
    for turn in unique:
        ids = np.flatnonzero(turns == turn)
        # Pick a window using the archived sparse geometry. The scoring works
        # from dense hits and fails if the declared wall targets aren't bracketed.
        closest = np.argmin(np.min(abs(debug['hits'][ids, :, 1]-centre[1]), axis=1))
        window = ids[max(0, closest-64):closest+65]
        if len(window) < 3 or len(ids) < 50000:
            raise ValueError('insufficient support rows for the declared gate pass')
        dense = dense_hits(dense_config, out, truth[window], f'turn_{turn}')
        delta = float(np.max(np.abs(dense[:, debug_cols] - debug['hits'][window])))
        if not np.isfinite(delta) or delta > 5e-6:
            raise ValueError(f'dense exposure coordinates differ from recorded truth by {delta:g} m')
        sequences = rows['sequence'][window]
        raw = session.raw_rows(sequences)
        evidence.append([observe(dense, raw, detector, point, sequences) for point in targets])
        recorded.append(dict(turn=int(turn), acquired_rows=len(ids), evaluated_rows=len(window),
                             sequence_range=[int(sequences[0]), int(sequences[-1])], max_hit_difference_m=delta))
    counts = np.sum(np.array([[x['state'] == 'valid' for x in turn] for turn in evidence]), axis=0)
    report = dict(schema='ssb.curve_two_turn_check.v1', passed=bool(np.all(counts >= 1)),
                  grid_pitch_m=pitch, grid_shape=[21, 21], gated_drops=gated_drops,
                  patch_support_counts=np.bincount(counts[len(points):], minlength=3).tolist(),
                  focused_points=[dict(source_column=u, sq_m=p.tolist(), observations=[turn[i] for turn in evidence])
                                  for i, (u, p) in enumerate(zip(columns, points))],
                  turns=recorded, optical_signature=signature,
                  source_scene_sha256=source_scene, capture_scene_sha256=scene,
                  input_sha256={name: sha256_file(path) for name, path in (
                      ('capture', root / 'session.json'), ('calibration', calibration_path),
                      ('source_probe', source / 'probe.json'))})
    (out / 'report.json').write_text(json.dumps(report, indent=2) + '\n')
    np.savez_compressed(out / 'patch_support.npz', points=targets, valid_turn_counts=counts)
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('session', 'calibration', 'source-probe', 'output'):
        parser.add_argument('--' + key, required=True, type=Path)
    parser.add_argument('--columns', nargs='+', type=int, required=True)
    args = parser.parse_args()
    result = run(args.session, args.calibration, args.source_probe, args.columns, args.output)
    print(json.dumps(result))
    raise SystemExit(0 if result['passed'] else 1)
