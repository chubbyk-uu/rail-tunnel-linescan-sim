#!/usr/bin/env python3
"""Prepare a full-length textured lining for headless curve validation."""
import argparse
import json
import os
from pathlib import Path

import numpy as np
import yaml

from ssb_tools.curve_geometry import write_surface
from ssb_tools.planar_alignment import PlanarAlignment
from ssb_tools.session import sha256_file
from ssb_tools.stage_b_defects import regrid
from ssb_tools.stage_b_scene import LINING_MESHES, load_spec, make_meshes


def prepare(config_path, alignment_path, surface_path, template, output, joint_spec=None, angular_step_deg=None,
            fast_optics=False):
    if angular_step_deg is not None and (
            joint_spec is None or not np.isfinite(angular_step_deg) or angular_step_deg <= 0):
        raise ValueError('angular_step_deg must be finite and positive and used with a joint spec')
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

    scene.pop('runtime_spec', None)
    if joint_spec is None:
        # These rings align with the renderer's axial subdivision.
        rings = np.linspace(lo, hi, round((hi-lo)/.125) + 1)
        theta = np.deg2rad(np.arange(720) / 2 - 180)
        world = np.empty((len(rings), len(theta), 3))
        world[..., 0] = rings[:, None]
        world[..., 1] = radius * np.sin(theta)
        world[..., 2] = axis_z + radius * np.cos(theta)
        write_surface(output / 'panels.obj', world)
        counts = dict(vertices=int(len(rings)*len(theta)), triangles=int(2*(len(rings)-1)*len(theta)))
        meshes = ('panels.obj',)
        scene.pop('filler', None)
        assets = 'smooth full-length textured lining'
    else:
        spec = load_spec(joint_spec)
        if angular_step_deg is not None:
            spec['panels']['angular_step_deg'] = angular_step_deg
        # Match the bounded indexed-source loader, independent of the
        # existing straight visual mesh and localized OptiX limits.
        spec['resources']['max_mesh_triangles'] = 1600000
        spec['resources']['max_scene_vertices'] = min(1600000, spec['resources']['max_scene_vertices'])
        geometry = make_meshes(output, config, spec, optical_only=True)
        counts = {key: geometry[key] for key in ('vertices', 'triangles')}
        counts['panel_angular_step_deg'] = spec['panels']['angular_step_deg']
        counts['max_chord_sag_m'] = geometry['max_chord_sag_m']
        meshes = LINING_MESHES
        assets = 'full-length textured lining with detailed joints'
        (output / 'geometry.json').write_text(json.dumps(geometry, indent=2) + '\n')
    scene['sampling'].update(integrated_cracks=fast_optics, adaptive_area=False)
    scene['convex_panel_visibility'] = fast_optics
    scene['curve_frames'] = dict(step_m=float(stations[1]-stations[0]),
                                 frames=np.column_stack((xy, heading, curvature)).tolist())

    def identity(path):
        return dict(file=os.path.relpath(path.resolve(), output.resolve()), sha256=sha256_file(path))

    scene['surface'] = identity(surface_path)
    scene['defects'] = identity(output / 'defects/defects.json')
    scene['meshes'] = [dict(identity(output / name), material=i) for i, name in enumerate(meshes)]
    if joint_spec is not None:
        scene['meshes'][0]['bevel_face_count'] = geometry['bevel_face_count']
        scene['filler'] = identity(source_scene.parent / scene['filler']['file'])
        config['acceptance']['valid_x_m'] = definition['target_m']
    (output / 'scene.json').write_text(json.dumps(scene) + '\n')
    config['render']['optical_scene'] = 'scene.json'
    (output / 'capture.yaml').write_text(yaml.safe_dump(config, sort_keys=False))
    inputs = [config_path, alignment_path, surface_path, source_scene]
    if joint_spec is not None:
        inputs.append(joint_spec)
    report = dict(schema='ssb.curve_preflight_scene.v1', assets=assets,
                  construction_m=[lo, hi], target_m=definition['target_m'],
                  **counts, inputs={p.name: sha256_file(p) for p in inputs},
                  outputs={name: sha256_file(output / name) for name in (*meshes, 'scene.json', 'capture.yaml')})
    (output / 'assets.json').write_text(json.dumps(report, indent=2) + '\n')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('config', 'alignment', 'surface', 'template', 'output'):
        parser.add_argument('--' + name, type=Path, required=True)
    parser.add_argument('--joint-spec', type=Path, help='generate indexed optical panel, groove and mortar meshes')
    parser.add_argument('--angular-step-deg', type=float, help='override the joint spec circumferential sampling')
    parser.add_argument('--fast-optics', action='store_true', help='integrate ordinary curved-wall pixels analytically')
    a = parser.parse_args()
    prepare(a.config, a.alignment, a.surface, a.template, a.output, a.joint_spec, a.angular_step_deg, a.fast_optics)
