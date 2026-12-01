"""Prepare a vehicle journey and optional optical capture on the nominal curve."""
import argparse
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import yaml

from .curve_geometry import finish_curved_track, visual_inputs
from .curve_track_collision import collision_records, track_world
from .mission_plan import nominal_cruise_speed, plan
from .physical_world import spec_for, write_manifest
from .planar_alignment import PlanarAlignment
from .session import sha256_file
from .stage_b_lighting import apply_work_light_environment
from .stage_b_robot import make_robot
from .stage_b_scene import sub


def bind_optics(config, alignment, optical_config):
    optics = yaml.safe_load(optical_config.read_text())
    for key in ('tunnel', 'robot', 'camera', 'scan_encoder', 'rescaler', 'gate'):
        if optics[key] != config[key]:
            raise ValueError(f'curved optics and contact configuration differ in {key}')
    for key in ('mount', 'lens_k1', 'head_mount_x_m', 'sensor_noise'):
        if optics['truth'].get(key) != config['truth'].get(key):
            raise ValueError(f'curved optics and contact configuration differ in truth.{key}')
    scene_path = (optical_config.parent / optics['render']['optical_scene']).resolve()
    frames = json.loads(scene_path.read_text())['curve_frames']
    step = frames['step_m']
    curve = np.asarray(frames['frames'], float)
    if curve.ndim != 2 or curve.shape[1] != 4 or len(curve) < 2 or not 0 < step <= .02:
        raise ValueError('invalid optical alignment table')
    stations = alignment.stations[0] + step * np.arange(len(curve))
    if not math.isclose(stations[-1], alignment.stations[-1], abs_tol=1e-9, rel_tol=0):
        raise ValueError('curved optics and rails differ in construction length')
    xy, heading, curvature = alignment.frame(stations)
    if not np.allclose(curve, np.column_stack((xy, heading, curvature)), atol=1e-10, rtol=0):
        raise ValueError('curved optics and rails differ in alignment')
    config['truth']['optical_key'] = optics['truth']['optical_key']
    config['render']['optical_scene'] = str(scene_path)


def attach_gui_geometry(world, folder, config, spec, knots):
    report = json.loads((folder / 'report.json').read_text())
    if report.get('visual_inputs') != visual_inputs(config, spec, knots):
        raise ValueError('GUI geometry must be generated for the same alignment, tunnel and track')
    rail_meshes = [f'{side}_{part}' for side in ('left', 'right') for part in ('head', 'web', 'foot')]
    assets = ('wall', 'bed', *rail_meshes)
    for name in assets:
        if sha256_file(folder / f'{name}.obj') != report['meshes'][name]['sha256']:
            raise ValueError(f'GUI mesh hash mismatch: {name}')
    world.find('physics/real_time_factor').text = '1'
    for filename, name in (('gz-sim-user-commands-system', 'UserCommands'),
                           ('gz-sim-scene-broadcaster-system', 'SceneBroadcaster')):
        sub(world, 'plugin', filename=filename, name='gz::sim::systems::' + name)
    scene = sub(world, 'scene')
    rgb = spec.get('preview', {}).get('ambient_rgb', [.65, .65, .65])
    sub(scene, 'ambient', ' '.join(map(str, [*rgb, 1])))
    sub(scene, 'background', '0.18 0.20 0.23 1')
    sub(scene, 'shadows', 'false')
    sub(scene, 'grid', 'false')
    for model_name, names in (('tunnel', ('wall',)), ('track_visual', assets[1:])):
        model = sub(world, 'model', name=model_name)
        sub(model, 'static', 'true')
        link = sub(model, 'link', name='mesh')
        for name in names:
            visual = sub(link, 'visual', name=name)
            sub(sub(sub(visual, 'geometry'), 'mesh'), 'uri', str((folder / f'{name}.obj').resolve()))
            material = sub(visual, 'material')
            gray = {'wall': .60, 'bed': .26}.get(name, .54)
            sub(material, 'diffuse', f'{gray} {gray} {gray} 1')
            sub(material, 'ambient', f'{gray} {gray} {gray} 1')
            sub(visual, 'cast_shadows', 'false' if name == 'wall' else 'true')
    apply_work_light_environment(world, spec)


def prepare(definition, template, output, start=None, distance=None, speed=None, optical_config=None,
            gui_geometry=None):
    if definition['schema'] != 'ssb.planar_alignment.v1':
        raise ValueError('unsupported alignment schema')
    knots = definition['curvature_knots']
    alignment = PlanarAlignment(knots)
    lo, hi = definition['target_m']
    start = lo if start is None else start
    distance = hi - start if distance is None else distance
    source = template / 'capture.yaml'
    config = yaml.safe_load(source.read_text())
    spec = spec_for(source)
    if not config.get('contact', {}).get('enabled'):
        raise ValueError('a contact dynamics template is required')
    config['truth'].pop('track_irregularity', None)
    config['render'].pop('optical_scene', None)
    config['tunnel'].update(zip(('x_min_m', 'x_max_m'), alignment.stations[[0, -1]].tolist()))
    if optical_config is not None:
        bind_optics(config, alignment, optical_config)
    config['mission']['inspection_x_m'] = [lo, hi]
    if speed is not None:
        if not math.isfinite(speed) or speed <= 0:
            raise ValueError('speed must be finite and positive')
        config['motion']['line_rate_hz'] *= speed / nominal_cruise_speed(config)
    config, task = plan(config, start, distance)
    xy, yaw, _ = alignment.frame(start)
    track = spec['track']
    curve = dict(curvature_knots=knots, start_xy_yaw=[*xy.tolist(), float(yaw)],
                 drive_half_span_m=(track['gauge_m'] + track['head_width_m']) / 2,
                 measuring_wheel_friction_direction=[0, 1, 0])
    config['motion']['curve_dynamics'] = curve
    records, geometry = collision_records(alignment, spec)
    root = track_world(records, config['motion']['sample_period_s'])
    if gui_geometry is not None:
        attach_gui_geometry(root.find('world'), gui_geometry, config, spec, knots)
    output.mkdir(parents=True, exist_ok=False)
    if gui_geometry is not None:
        finish_curved_track(root.find("./world/model[@name='track_visual']"), alignment, spec,
                            output / 'track_finish')
    car = make_robot(output, config, spec)
    x, y, yaw = curve['start_xy_yaw']
    car.find('pose').text = f'{x} {y} 0 0 0 {yaw}'
    root.find('world').append(car)
    ET.indent(root)
    world = output / 'world.sdf'
    ET.ElementTree(root).write(world, encoding='unicode', xml_declaration=True)
    (output / 'capture.yaml').write_text(yaml.safe_dump(config, sort_keys=False))
    (output / 'spec.yaml').write_text(yaml.safe_dump(spec, sort_keys=False))
    write_manifest(world, config, spec)
    return dict(start_station_m=start, distance_m=distance, speed_m_s=task['speed_m_s'],
                world_bytes=world.stat().st_size, **geometry)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('alignment', 'demo', 'output'):
        parser.add_argument('--' + name, required=True, type=Path)
    parser.add_argument('--start', type=float)
    parser.add_argument('--distance', type=float)
    parser.add_argument('--speed', type=float, help='centreline cruise speed in m/s, preserving scan advance per turn')
    parser.add_argument('--optics', type=Path, help='capture configuration for a matching curved optical scene')
    parser.add_argument('--gui-geometry', type=Path, help='matching visual meshes from ssb_tools.curve_geometry')
    args = parser.parse_args()
    definition = yaml.safe_load(args.alignment.read_text())
    print(json.dumps(prepare(definition, args.demo, args.output, args.start, args.distance, args.speed, args.optics,
                             args.gui_geometry),
                     indent=2))


if __name__ == '__main__':
    main()
