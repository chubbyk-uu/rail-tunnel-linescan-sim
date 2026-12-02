#!/usr/bin/env python3
"""Reproduce the frozen 40 m S-curve reconstruction from a capture and its reimage."""
import argparse
import json
from pathlib import Path
from subprocess import run
import sys
import time

import numpy as np
import yaml

from ssb_tools.provenance import stage_record
from ssb_tools.session import Session, read_json, sha256_file
from ssb_tools.validate_stage_a import compare_sessions, provenance_chain, verify_hashes


REPO = Path(__file__).resolve().parents[2]
ALIGNMENT = REPO/'src/ssb_tools/config/s_curve_40m.yaml'
CUTS = tuple(str(s) for s in range(5, 40, 5))
SAMPLES_PER_GROUP = 144


def check_capture(capture, replay, calibration):
    first, again = Session(capture), Session(replay)
    config = yaml.safe_load((capture/'evaluation/config_source.yaml').read_text())
    motion = config['motion']
    if (capture == replay or first.summary['pose_source'] != 'gazebo_contact'
            or not again.summary['pose_source'].startswith('file:')
            or motion['start_x_m'] != -.6 or motion['distance_stop']['target_m'] != 41.4
            or motion['advance_per_rev_m'] != .6):
        raise ValueError('expected the frozen S-curve journey and its independent replay')
    expected = read_json(calibration)['optical_signature']
    builds = []
    for session in (first, again):
        prov = read_json(session.root/'config/provenance.json')
        backend = read_json(session.root/'config/backend.json')
        chain = provenance_chain(session, session.config(), session.truth(), prov, backend)
        if (session.summary['status'] != 'complete' or not session.summary['motion']['complete']
                or session.summary['rows'] != first.summary['rows']
                or session.config()['camera']['optical_signature'] != expected or chain['state'] != 'pass'
                or prov['binary_matches_source'] is not True):
            raise ValueError(f'incomplete capture or inconsistent build, calibration or inputs: {session.root}')
        builds.append(prov['build']['git_head'])
    pose = capture/'evaluation/pose_stream.bin'
    replay_inputs = read_json(replay/'config/provenance.json')['inputs']
    if (builds[0] != builds[1] or replay_inputs['pose_stream']['sha256'] != sha256_file(pose)
            or replay_inputs['pose_source_session']['sha256'] != sha256_file(capture/'session.json')):
        raise ValueError('replay build or pose-stream identity differs from the capture')
    rows = first.metadata('rows')
    gates = first.metadata('gate_events')
    turns = np.arange(1, 70)
    if (not np.array_equal(np.unique(rows['segment']), turns)
            or not np.array_equal(gates['revolution'], np.repeat(turns, 2))
            or not np.array_equal(gates['kind'], np.tile([0, 1], len(turns)))
            or not np.all(gates['dir'] == 1)
            or not np.array_equal(rows['sequence'], np.arange(len(rows)))
            or np.any(first.metadata('dropped_rows')['gated'])):
        raise ValueError('expected 69 complete forward turns and no gated drops')
    checked, bad = verify_hashes(first)
    if not checked or bad:
        raise ValueError(f'capture manifest validation failed: {bad}')
    if any((capture/'raw'/b['file']).samefile(replay/'raw'/b['file']) for b in first.raw_index()['blocks']):
        raise ValueError('replay raw blocks must be independently recorded files')
    comparison = compare_sessions(capture, replay)
    if comparison['state'] != 'pass':
        raise ValueError(f'independent replay differs: {comparison}')
    return dict(capture_commit=builds[0], rows=len(rows), turns=len(turns), gated_drops=0, replay=comparison)


def commands(capture, calibration, output, offline):
    reconstruction = offline/'reconstruction'
    public = reconstruction/'public_run/public'
    trajectory = reconstruction/'fit'
    paths = ['--unroll', public/'d1', '--raw', public/'raw', '--trajectory', trajectory]
    cuts = [arg for value in CUTS for arg in ('--segment-cut-m', value)]
    return {
        'd1': ['-m', 'ssb_tools.initial_unroll', '--session', capture, '--calibration', calibration,
               '--alignment', ALIGNMENT, '--wall-angles-deg', '-120', '120', '--backend', 'cuda',
               '--angular-tile-rows', '256', '--mosaic', 'none', '--output', offline/'d1'],
        'fit': ['-m', 'ssb_tools.public_reconstruction', '--unroll', offline/'d1',
                '--observable', capture/'config/observable_config.json', '--root', reconstruction,
                '--spacing-m', '.2', '--height', '256', '--max-q-shift-mm', '10', '--matching-halo-m', '.5',
                '--workers', '8', '--geometry-backend', 'cuda', '--attitude-spacing-m', '.02',
                '--slow-translation', '--cuda-matching', *cuts, '--segment-overlap-m', '.65',
                '--measuring-wheel-span-m', '1.508', '--max-irls', '8', '--strict'],
        'depth': ['-m', 'ssb_tools.curved_relief_estimate', '--reconstruction', reconstruction,
                  '--auto-plan', '--workers', '6', '--output', offline/'depth'],
        'mosaic': ['-m', 'ssb_tools.global_mosaic', *paths, '--curved-relief', offline/'depth',
                   '--output', offline/'mosaic', '--backend', 'cuda', '--optimized-only', '--angular-tile-rows',
                   '128', '--source-seams'],
        'coverage': ['-m', 'ssb_tools.validate_global_mosaic', *paths, '--mosaic', offline/'mosaic',
                     '--output', output/'coverage'],
        'geometry': [Path(__file__).with_name('curve_source_seam_check.py').resolve(), '--session', capture, *paths,
                     '--matches', reconstruction/'matches', '--mosaic', offline/'mosaic', '--samples-per-group',
                     str(SAMPLES_PER_GROUP), '--output', output/'geometry'],
    }


def verify_recipe(offline, stages):
    # Older archived argv uses paths relative to the repository. Resolve the
    # path options, then require the exact frozen switches and option values.
    path_options = {'--session', '--calibration', '--alignment', '--unroll', '--observable', '--root',
                    '--reconstruction', '--raw', '--trajectory', '--curved-relief', '--output'}

    def normalized(argv):
        return [str((REPO/value).resolve()) if i and argv[i-1] in path_options else value
                for i, value in enumerate(argv)]

    evidence = {
        'd1': offline/'d1/provenance.json',
        'fit': offline/'reconstruction/fit/provenance.json',
        'mosaic': offline/'mosaic/provenance.json',
    }
    for stage, path in evidence.items():
        actual = read_json(path)['argv'][1:]
        if normalized(actual) != normalized(list(map(str, stages[stage][2:]))):
            raise ValueError(f'{stage} arguments differ from the 40 m recipe')
    d1_inputs = read_json(evidence['d1'])['inputs']
    calibration = Path(stages['d1'][stages['d1'].index('--calibration')+1])
    if any(d1_inputs.get(str(path)) != sha256_file(path) for path in (ALIGNMENT, calibration)):
        raise ValueError('D1 alignment or calibration differs from the frozen inputs')
    depth = read_json(offline/'depth/report.json')
    audit = read_json(offline/'reconstruction/public_run/report.json')
    if (depth['schema'] != 'ssb.curved_relief_estimate.v2' or depth['workers'] != 6 or len(depth['passes']) != 5
            or not all('planning' in item for item in depth['passes']) or audit['audit_status'] != 'pass'
            or audit['private_input_opens'] != 0):
        raise ValueError('expected automatic five-stage depth and a clean public reconstruction audit')
    return [*evidence.values(), offline/'depth/report.json', offline/'reconstruction/public_run/report.json']


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('capture', 'replay', 'calibration', 'output'):
        parser.add_argument('--'+name, required=True, type=Path)
    parser.add_argument('--verify-offline', type=Path, help='verify existing frozen offline products')
    args = parser.parse_args()
    capture, replay, calibration, output = (getattr(args, name).resolve()
                                            for name in ('capture', 'replay', 'calibration', 'output'))
    offline = args.verify_offline.resolve() if args.verify_offline else output/'offline'
    if any(output.is_relative_to(path) for path in (capture, replay, calibration)) or (
            args.verify_offline and output.is_relative_to(offline)):
        raise ValueError('new outputs must be separate from their inputs')
    output.mkdir(parents=True, exist_ok=False)
    stages = {name: list(map(str, argv)) for name, argv in commands(capture, calibration, output, offline).items()}
    manifest = dict(commands=stages, alignment_sha256=sha256_file(ALIGNMENT), mode='verify' if args.verify_offline
                    else 'reprocess')
    (output/'recipe.json').write_text(json.dumps(manifest, indent=2)+'\n')
    acquisition = check_capture(capture, replay, calibration)
    times = {}
    inputs = verify_recipe(offline, stages) if args.verify_offline else []
    for name, command in stages.items():
        if args.verify_offline and name not in ('coverage', 'geometry'):
            continue
        started = time.monotonic()
        with (output/f'{name}.log').open('w') as log:
            run([sys.executable, *command], cwd=REPO, stdout=log, stderr=log, check=True)
        times[name] = time.monotonic()-started
    if not args.verify_offline:
        inputs = verify_recipe(offline, stages)
    report = dict(schema='ssb.curve_40m_reproduction.v1', acquisition=acquisition, wall_s=times,
                  output=str(output), mode=manifest['mode'])
    (output/'report.json').write_text(json.dumps(report, indent=2)+'\n')
    record = stage_record('curve_40m_reproduction',
                          [capture/'session.json', replay/'session.json', ALIGNMENT, calibration, *inputs],
                          [output/p for p in ('recipe.json', 'report.json', 'coverage/report.json',
                                              'geometry/report.json')], {})
    (output/'provenance.json').write_text(json.dumps(record, indent=2)+'\n')
    print(json.dumps(report))


if __name__ == '__main__':
    main()
