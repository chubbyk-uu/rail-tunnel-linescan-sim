"""Build a collision-only SDF for checking curved rail geometry in Gazebo."""
import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import yaml

from .curve_geometry import station_grid
from .planar_alignment import PlanarAlignment
from .stage_b_scene import sub
from .stage_b_track import friction


def rail_boxes(alignment, gauge, width, chord_limit):
    """Approximate rail heads with horizontal chord boxes and local overlaps."""
    if not np.isfinite([gauge, width, chord_limit]).all() or min(gauge, width, chord_limit) <= 0:
        raise ValueError('rail dimensions and chord limit must be finite and positive')
    offset = (gauge + width) / 2
    stations, bound = station_grid(alignment, offset + width / 2, chord_limit)
    _, station_heading, _ = alignment.frame(stations)
    result = {}
    for name, side in (('left', 1), ('right', -1)):
        xy = alignment.to_world(stations, side * offset, 0.)[:, :2]
        chords = np.diff(xy, axis=0)
        length = np.linalg.norm(chords, axis=1)
        unit = chords / length[:, None]
        heading = np.unwrap(np.arctan2(unit[:, 1], unit[:, 0]))
        # Extend each rectangle to include the bisector at its join. This
        # closes the wedge between chord boxes without adding a top step.
        extension = np.r_[0., width / 2 * np.tan(abs(np.diff(heading)) / 2), 0.]
        # Include the designed cross section even when the adjacent chord
        # lengths differ, and at the two ends where there is no neighbour.
        start = np.maximum(extension[:-1], width / 2 * abs(np.sin(heading - station_heading[:-1])))
        end = np.maximum(extension[1:], width / 2 * abs(np.sin(heading - station_heading[1:])))
        centre = (xy[:-1] + xy[1:]) / 2 + unit * ((end - start) / 2)[:, None]
        result[name] = (centre, heading, length + start + end)
    return stations, bound, result


def check_support(alignment, stations, boxes, gauge, width):
    """Probe nominal wheel support paths, including inside both sides of each join."""
    fraction = np.linspace(0., 1., 9)
    samples = stations[:-1, None] + np.diff(stations)[:, None] * fraction
    missing = 0
    for name, direction in (('left', 1), ('right', -1)):
        centre, heading, length = boxes[name]
        axis = np.column_stack((np.cos(heading), np.sin(heading)))
        normal = np.column_stack((-axis[:, 1], axis[:, 0]))
        for edge in (-.95, 0., .95):
            y = direction * ((gauge + width) / 2 + edge * width / 2)
            xy = alignment.to_world(samples, y, 0.)[..., :2]
            covered = np.zeros(samples.shape, dtype=bool)
            for shift in (-1, 0, 1):
                i = np.clip(np.arange(len(length)) + shift, 0, len(length) - 1)
                delta = xy - centre[i, None, :]
                along = np.sum(delta * axis[i, None, :], axis=-1)
                across = np.sum(delta * normal[i, None, :], axis=-1)
                covered |= (abs(along) <= length[i, None] / 2 + 1e-9) & (abs(across) <= width / 2 + 1e-9)
            missing += int(np.count_nonzero(~covered))
    return dict(samples=int(6 * samples.size), missing=missing)


def collision_records(alignment, spec):
    track = spec['track']
    gauge, width = float(track['gauge_m']), float(track['head_width_m'])
    # Keep lateral approximation comfortably below the default guide clearance.
    max_chord = float(spec['robot'].get('guide_bearing_clearance_m', .0002)) / 4
    chord_limit = float(track.get('curved_rail_chord_limit_m', max_chord))
    if chord_limit > max_chord:
        raise ValueError('curved rail chord limit exceeds one quarter of guide clearance')
    stations, bound, boxes = rail_boxes(alignment, gauge, width, chord_limit)
    support = check_support(alignment, stations, boxes, gauge, width)
    if support['missing']:
        raise ValueError(f'collision rail support check failed: {support}')
    records = []
    for name, (centres, headings, lengths) in boxes.items():
        for i, ((x, y), yaw, length) in enumerate(zip(centres, headings, lengths)):
            records.append(dict(name=f'{name}_head_{i:04d}', shape='box',
                                model_pose=[0.] * 6, link_pose=[0.] * 6,
                                pose=[float(x), float(y), -.019, 0., 0., float(yaw)],
                                size=[float(length), width, .038]))
    return records, dict(collision_boxes=len(records), rail_chord_bound_m=bound, gauge_m=gauge,
                         support_check=support)


def track_world(records, step=.001):
    root = ET.Element('sdf', version='1.9')
    world = sub(root, 'world', name='curve_track_check')
    physics = sub(world, 'physics', name='1ms', type='dart')
    sub(physics, 'max_step_size', step)
    sub(physics, 'real_time_factor', 0)
    sub(world, 'plugin', filename='gz-sim-physics-system', name='gz::sim::systems::Physics')
    model = sub(world, 'model', name='track')
    sub(model, 'static', 'true')
    rails = sub(model, 'link', name='rails')
    for record in records:
        node = sub(rails, 'collision', name=record['name'])
        sub(node, 'pose', ' '.join(map(str, record['pose'])))
        sub(sub(sub(node, 'geometry'), 'box'), 'size', ' '.join(map(str, record['size'])))
        friction(node)
    return root


def generate(alignment_path, spec_path, output):
    spec = yaml.safe_load(spec_path.read_text())
    definition = yaml.safe_load(alignment_path.read_text())
    if definition['schema'] != 'ssb.planar_alignment.v1':
        raise ValueError('unsupported alignment schema')
    records, geometry = collision_records(PlanarAlignment(definition['curvature_knots']), spec)
    root = track_world(records)
    output.mkdir(parents=True, exist_ok=False)
    path = output / 'world.sdf'
    ET.indent(root)
    ET.ElementTree(root).write(path, encoding='unicode', xml_declaration=True)
    report = dict(schema='ssb.curve_track_collision.v1', scope='static rail-head collision and nominal support checks',
                  sdf_bytes=path.stat().st_size, **geometry)
    (output / 'report.json').write_text(json.dumps(report, indent=2) + '\n')
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('alignment', 'spec', 'output'):
        parser.add_argument('--' + name, type=Path, required=True)
    args = parser.parse_args()
    print(json.dumps(generate(args.alignment, args.spec, args.output), indent=2))


if __name__ == '__main__':
    main()
