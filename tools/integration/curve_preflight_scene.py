#!/usr/bin/env python3
"""Prepare a full-length textured, smooth-lining scene for curve coverage preflight."""
import argparse
import json
from pathlib import Path

import numpy as np
import yaml

from ssb_tools.curve_geometry import write_surface
from ssb_tools.planar_alignment import PlanarAlignment
from ssb_tools.session import sha256_file
from ssb_tools.stage_b_defects import regrid


def prepare(config_path, alignment_path, surface_path, template, output):
    config = yaml.safe_load(config_path.read_text())
    definition = yaml.safe_load(alignment_path.read_text())
    alignment = PlanarAlignment(definition['curvature_knots'])
    tunnel = config['tunnel']
    lo, hi = tunnel['x_min_m'], tunnel['x_max_m']
    radius, axis_z = tunnel['radius_m'], tunnel['axis_z_m']
    if [lo, hi] != alignment.stations[[0, -1]].tolist():
        raise ValueError('optical construction domain must match the entire alignment')
    stations = np.linspace(lo, hi, round((hi-lo)/.01) + 1)
    xy, heading, curvature = alignment.frame(stations)
    source_config = yaml.safe_load((template / 'capture.yaml').read_text())
    source_scene = (template / source_config['render']['optical_scene']).resolve()
    scene = json.loads(source_scene.read_text())
    defect = (source_scene.parent / scene['defects']['file']).resolve()
    output.mkdir(parents=True, exist_ok=False)
    regrid(defect, output / 'defects', .01, config_path)

    # These rings align with the renderer's axial subdivision. The curved,
    # detailed board-joint asset has a separate geometry budget.
    rings = np.linspace(lo, hi, round((hi-lo)/.125) + 1)
    theta = np.deg2rad(np.arange(720) / 2 - 180)
    world = np.empty((len(rings), len(theta), 3))
    world[..., 0] = rings[:, None]
    world[..., 1] = radius * np.sin(theta)
    world[..., 2] = axis_z + radius * np.cos(theta)
    panels = output / 'panels.obj'
    write_surface(panels, world)
    for key in ('runtime_spec', 'filler'):
        scene.pop(key, None)
    scene['sampling'].update(integrated_cracks=False, adaptive_area=False)
    scene['convex_panel_visibility'] = False
    scene['curve_frames'] = dict(step_m=float(stations[1]-stations[0]),
                                 frames=np.column_stack((xy, heading, curvature)).tolist())

    def identity(path):
        return dict(file=str(path.resolve()), sha256=sha256_file(path))

    scene['surface'] = identity(surface_path)
    scene['defects'] = identity(output / 'defects/defects.json')
    scene['meshes'] = [dict(identity(panels), material=0)]
    (output / 'scene.json').write_text(json.dumps(scene) + '\n')
    config['render']['optical_scene'] = 'scene.json'
    (output / 'capture.yaml').write_text(yaml.safe_dump(config, sort_keys=False))
    report = dict(schema='ssb.curve_preflight_scene.v1', assets='smooth full-length textured lining',
                  construction_m=[lo, hi], target_m=definition['target_m'],
                  vertices=int(len(rings)*len(theta)), triangles=int(2*(len(rings)-1)*len(theta)),
                  inputs={p.name: sha256_file(p) for p in (config_path, alignment_path, surface_path, source_scene)},
                  outputs={p.name: sha256_file(p) for p in (panels, output / 'scene.json', output / 'capture.yaml')})
    (output / 'assets.json').write_text(json.dumps(report, indent=2) + '\n')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('config', 'alignment', 'surface', 'template', 'output'):
        parser.add_argument('--' + name, type=Path, required=True)
    a = parser.parse_args()
    prepare(a.config, a.alignment, a.surface, a.template, a.output)
