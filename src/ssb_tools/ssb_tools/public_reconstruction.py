"""D2 + D3 run once, from staged public inputs only, under the public-input audit.

The production run itself is the isolation evidence, so no second public replay
of D3 is needed. Only copied D1 products, the observable configuration and
hash-checked raw blocks are staged; truth, scene, world and evaluation files are
never staged, and Python opens of them fail in this process and its D2 workers.
"""
import argparse
from dataclasses import replace
import json
import os
from pathlib import Path
import shutil
import sys
import time

from . import public_audit
from .band_matching import MatchSettings
from .global_geometry import GeometrySettings, add_reconstruction_arguments, settings_from_arguments
from .match_bands import run as match
from .optimize_bands import run as optimize
from .session import read_json, sha256_file
from .parallel_budget import resolve_workers

D1_PRODUCTS = ('report.json', 'provenance.json', 'bands.json', 'projection.npy', 'mapping.npz',
               'native_source.json')


def stage(unroll, observable, public, raw_root=None, encoder_heading=False):
    d1, config, raw = public/'d1', public/'config', public/'raw'
    for path in (d1, config, raw):
        path.mkdir(parents=True)
    for name in D1_PRODUCTS:
        shutil.copyfile(Path(unroll)/name, d1/name)
    shutil.copyfile(observable, config/'observable_config.json')
    source = read_json(d1/'native_source.json')
    source_raw = Path(raw_root) if raw_root else Path(source['session_root'])/'raw'
    if encoder_heading:
        from .encoder_heading import metadata_files
        provenance = read_json(d1/'provenance.json')
        manifests = [digest for path, digest in provenance['inputs'].items()
                     if Path(path).as_posix().endswith('/metadata/manifest.json')]
        if len(manifests) != 1:
            raise ValueError('D1 must identify one public encoder metadata manifest')
        manifest, files = metadata_files(Path(observable).resolve().parent.parent/'metadata', manifests[0])
        metadata = public/'metadata'
        metadata.mkdir()
        for path in [manifest, *(path for path, _ in files)]:
            shutil.copyfile(path, metadata/path.name)
    for block in source['blocks']:
        path = source_raw/block['file']
        if not path.resolve().is_relative_to(source_raw.resolve()) or sha256_file(path) != block['sha256']:
            raise ValueError('invalid public raw block before staging')
        # Hard links avoid a second copy of the raw blocks on the same filesystem.
        try:
            os.link(path, raw/block['file'])
        except OSError:
            shutil.copyfile(path, raw/block['file'])
    return d1, config/'observable_config.json', raw, len(source['blocks'])


def run(unroll, observable, root, raw_root=None, workers=None, spacing_m=.2,
        settings=GeometrySettings(attitude_spacing_m=.02, observed_knots=True), height=512, max_q_shift_mm=None,
        surface_relief=False, matching_halo_m=.25, cuda_matching=False, segment_cuts=(), segment_overlap_m=.65,
        measuring_wheel_span_m=None):
    started = time.monotonic()
    workers = resolve_workers(workers)
    root = Path(root).resolve()
    record, matches, fit = root/'public_run', root/'matches', root/'fit'
    pose = root/'pose' if surface_relief else fit
    if type(surface_relief) is not bool:
        raise ValueError('surface_relief must be Boolean')
    if segment_cuts and surface_relief:
        raise ValueError('segmented shared depth is not supported yet')
    if measuring_wheel_span_m is not None and not segment_cuts:
        raise ValueError('encoder heading requires segmented curved reconstruction')
    if any(p.exists() for p in (record, matches, fit, pose)):
        raise ValueError('public reconstruction outputs must be fresh')
    if public_audit.private(root):
        raise ValueError('production outputs must be outside evaluation/')
    if settings.coarse_translation:
        # Resolve the installed implementation and bind its identity before the
        # data-read audit. The cached backend consumes only public arrays later.
        from .fast_normal import backend
        backend()
    if settings.geometry_backend != 'numpy':
        from .fast_geometry import backend
        backend()
        if settings.geometry_backend == 'cuda':
            from .fast_geometry import cuda_backend
            cuda_backend()
    sampling_runtime = None
    if cuda_matching:
        from .unroll_cuda import cuda_library_path
        path = cuda_library_path()
        sampling_runtime = dict(name='cuda', path=str(path), sha256=sha256_file(path))
    d1, config, raw, blocks = stage(unroll, observable, record/'public', raw_root, measuring_wheel_span_m is not None)
    staged_s = time.monotonic()-started
    reads = set()
    audit = public_audit.install(record/'public', raw, reads, recorded=[matches, fit, pose])
    d2 = match(d1, matches, spacing_m, height, 1024, MatchSettings(max_q_shift_mm=max_q_shift_mm),
               matching_halo_m, raw, workers,
               relative_encoder_scale=settings.relative_encoder_scale, sampling_runtime=sampling_runtime)
    if d2['status'] == 'unmeasurable':
        raise ValueError('D2 found no usable matches')
    if segment_cuts:
        from .segmented_reconstruction import optimize as optimize_segments
        d3 = optimize_segments(d1, matches, config, pose, settings, raw, segment_cuts, segment_overlap_m,
                               measuring_wheel_span_m)
    else:
        d3 = optimize(d1, matches, config, pose, settings, raw)
    if surface_relief:
        from .surface_relief import run as estimate_relief
        d3 = estimate_relief(d1, pose, fit, raw)
    outputs = {str(path): sha256_file(path) for directory in (matches, fit)
               for path in sorted(directory.iterdir()) if path.is_file()}
    states = public_audit.verified_states(audit, d2['worker_audits'])
    report = dict(schema='ssb.public_reconstruction.v3', status='complete', audit_status='pass',
        quality_status=d3['image_consistency_gate']['status'],
        quality_scope='pose image-consistency gate only; independent geometry and coverage required separately',
        public_raw_blocks=blocks, public_files_opened=sorted(reads), outputs=outputs,
        private_input_opens=sum(s['blocked_reads'] for s in states), audit_states=states,
        d2=dict(status=d2['status'], windows=d2['windows'], matches=d2['matches']['total']),
        d3=dict(status=d3['status'], image_consistency_gate=d3['image_consistency_gate']['status'],
                irls_converged=d3.get('irls_all_passes_converged'),
                surface_relief=surface_relief),
        performance=dict(staging_s=staged_s, d2_wall_s=d2['performance']['wall_s'],
                         d3_wall_s=d3['performance']['wall_s']+d3['performance'].get('relief_wall_s', 0.),
                         surface_relief_wall_s=d3['performance'].get('relief_wall_s', 0.),
                         wall_s=time.monotonic()-started),
        limitation='audit covers Python opens in this process and D2 workers; hard links retain raw contents')
    (record/'report.json').write_text(json.dumps(report, indent=2)+'\n')
    return report


def main():
    # Ubuntu's optional crash reporter opens unrelated host files on exceptions.
    # Keep the ordinary traceback without weakening the production read audit.
    sys.excepthook=sys.__excepthook__
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--unroll', required=True); parser.add_argument('--observable', required=True)
    parser.add_argument('--root', required=True, help='session root; writes matches/, fit/ and public_run/')
    parser.add_argument('--raw', help='relocated public raw directory of the source capture (hash-checked)')
    parser.add_argument('--workers', type=int, help='default min(8, available CPUs)')
    parser.add_argument('--spacing-m', type=float, default=.2)
    parser.add_argument('--height', type=int, default=512, help='matching window height; 256 with 0.1 m spacing keeps angular gaps')
    parser.add_argument('--max-q-shift-mm', type=float, help='explicit circumferential search prior; otherwise inherits 40 mm axial prior')
    parser.add_argument('--matching-halo-m', type=float, default=.25, help='public source buffer for ROI matching')
    parser.add_argument('--cuda-matching', action='store_true', help='sample D2 windows with the CUDA native raster')
    parser.add_argument('--segment-cut-m', type=float, action='append', default=[], help='output cut in station metres')
    parser.add_argument('--segment-overlap-m', type=float, default=.65,
                        help='native support beyond each output segment')
    parser.add_argument('--measuring-wheel-span-m', type=float, help='enable curved body heading from both encoders')
    parser.add_argument('--max-irls', type=int, help='maximum robust-weight passes for the pose fit')
    add_reconstruction_arguments(parser)
    parser.add_argument('--surface-relief', action='store_true', help='estimate shared radial depth from public stereo images after the pose fit')
    parser.add_argument('--strict', action='store_true', help='exit nonzero if the pose image-consistency gate is not pass')
    args = parser.parse_args()
    settings = settings_from_arguments(args)
    if args.max_irls is not None:
        settings = replace(settings, max_irls=args.max_irls)
    report = run(args.unroll, args.observable, args.root, args.raw, args.workers, args.spacing_m,
                 settings, args.height, args.max_q_shift_mm,
                 args.surface_relief, args.matching_halo_m, args.cuda_matching,
                 args.segment_cut_m, args.segment_overlap_m, args.measuring_wheel_span_m)
    print(json.dumps({k: report[k] for k in ('status', 'audit_status', 'quality_status', 'public_raw_blocks', 'd2', 'd3', 'performance')}))
    if args.strict and report['quality_status'] != 'pass': raise SystemExit(1)


if __name__ == '__main__':
    main()
