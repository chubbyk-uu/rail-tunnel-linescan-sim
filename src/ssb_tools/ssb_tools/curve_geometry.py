"""Generate indexed nominal wall and track meshes for a planar alignment."""
import argparse
from contextlib import ExitStack
import json
import math
from pathlib import Path
import time

import numpy as np
import yaml

from .planar_alignment import PlanarAlignment
from .session import sha256_file
from .stage_b_scene import Mesh, sub
from .stage_b_track import RAIL_MATERIALS, rail_profiles, set_visual_material, sleeper_parts


def station_grid(alignment, lateral_extent, chord_m):
    """Bound chord error for every profile point at a constant lateral offset.

    The second derivative of an offset curve has components -y*k' along
    the tangent and k*(1-y*k) along the left normal. The linear interpolation
    error is bounded by h²/8 times the maximum second derivative norm.
    """
    stations = alignment.stations
    guards = 2 * np.arange(math.ceil(stations[0] / 2), math.floor(stations[-1] / 2) + 1)
    boundaries = np.union1d(stations, guards)
    left, right = boundaries[:-1], boundaries[1:]
    k0, k1 = np.interp(left, stations, alignment.curvatures), np.interp(right, stations, alignment.curvatures)
    maximum = np.maximum(abs(k0), abs(k1))
    h = right - left
    second = np.hypot(lateral_extent * abs(k1 - k0) / h, maximum * (1 + lateral_extent * maximum))
    subdivisions = np.maximum(1, np.ceil(h * np.sqrt(second / (8 * chord_m)))).astype(int)
    if subdivisions.sum() > 10_000:
        raise ValueError('along-track mesh exceeds section budget')
    starts = [np.linspace(a, b, n, endpoint=False) for a, b, n in zip(left, right, subdivisions)]
    bound = float(np.max(second * (h / subdivisions)**2 / 8))
    return np.r_[np.concatenate(starts), boundaries[-1]], bound


def _ring_faces(ring, width):
    column = np.arange(width)
    following = (column + 1) % width
    a, b = ring * width + column, (ring + 1) * width + column
    return (np.column_stack((a, ring * width + following, (ring + 1) * width + following)),
            np.column_stack((a, (ring + 1) * width + following, b)))


def _end_faces(rings, width):
    column = np.arange(1, width - 1)
    first, last = np.zeros_like(column), np.full_like(column, (rings - 1) * width)
    return (np.column_stack((first, column + 1, column)),
            np.column_stack((last, last + column, last + column + 1)))


def _normals(xyz, closed_ends):
    vertices = np.asarray(xyz, dtype=float).reshape(-1, 3)
    result = np.zeros_like(vertices)
    rings, width = xyz.shape[:2]
    faces = [_ring_faces(i, width) for i in range(rings - 1)]
    if closed_ends:
        faces.append(_end_faces(rings, width))
    for first, second in faces:
        for triangles in (first, second):
            a, b, c = vertices[triangles].transpose(1, 0, 2)
            normal = np.cross(b - a, c - a)
            normal /= np.linalg.norm(normal, axis=1)[:, None]
            for column in triangles.T:
                np.add.at(result, column, normal)
    return result / np.linalg.norm(result, axis=1)[:, None]


def write_surface(path, xyz, stations=None, *, visual_normals=False):
    """Weld rings through shared position indices; only wall UVs wrap at the bottom."""
    rings, width, _ = xyz.shape
    column = np.arange(width, dtype=np.int64)
    with path.open('x') as stream:
        np.savetxt(stream, xyz.reshape(-1, 3), fmt='v %.9f %.9f %.9f')
        wall = stations is not None
        if wall:
            uv = np.empty((rings, width + 1, 2))
            uv[..., 0] = stations[:, None]
            uv[..., 1] = np.linspace(0, 1, width + 1)
            np.savetxt(stream, uv.reshape(-1, 2), fmt='vt %.9f %.9f')
        if visual_normals:
            np.savetxt(stream, _normals(xyz, closed_ends=not wall), fmt='vn %.8f %.8f %.8f')
        for i in range(rings - 1):
            first, second = (f + 1 for f in _ring_faces(i, width))
            if wall:
                u = i * (width + 1) + 1
                v = u + width + 1
                first_uv = np.column_stack((u + column, u + column + 1, v + column + 1))
                second_uv = np.column_stack((u + column, v + column + 1, v + column))
                for faces, texcoords in ((first, first_uv), (second, second_uv)):
                    indices = np.stack((faces, texcoords, faces) if visual_normals else (faces, texcoords), axis=-1)
                    np.savetxt(stream, indices.reshape(len(faces), -1),
                               fmt='f ' + ' '.join(['%d/%d/%d' if visual_normals else '%d/%d'] * 3))
            else:
                _write_untextured_faces(stream, np.vstack((first, second)), visual_normals)
        if not wall:
            _write_untextured_faces(stream, np.vstack(_end_faces(rings, width)) + 1, visual_normals)


def _write_untextured_faces(stream, faces, visual_normals):
    if visual_normals:
        np.savetxt(stream, np.repeat(faces, 2, axis=1), fmt='f %d//%d %d//%d %d//%d')
    else:
        np.savetxt(stream, faces, fmt='f %d %d %d')


def visual_inputs(config, spec, knots):
    return dict(curvature_knots=knots, tunnel={k: config['tunnel'][k] for k in ('radius_m', 'axis_z_m')},
                track={k: spec['track'][k] for k in ('gauge_m', 'head_width_m', 'bed_width_m')})


def sleeper_faces(part, y, z, size):
    if part == 'bolt':
        radius, height = size
        for i in range(12):
            a, b = (2*np.pi*j/12 for j in (i,i+1))
            x0, y0 = radius*np.cos(a), y+radius*np.sin(a)
            x1, y1 = radius*np.cos(b), y+radius*np.sin(b)
            lo, hi = z-height/2, z+height/2
            p0, p1, p2, p3 = (x0,y0,lo), (x1,y1,lo), (x1,y1,hi), (x0,y0,hi)
            yield p0, p1, p2, p3
            yield (0.,y,lo), p1, p0, p0
            yield (0.,y,hi), p3, p2, p2
        return
    a, b, h = (d/2 for d in size)
    v = [(x, y+dy, z+dz) for dz in (-h,h) for x,dy in ((-a,-b),(a,-b),(a,b),(-a,b))]
    for face in ((3,2,1,0), (4,5,6,7), (0,1,5,4), (1,2,6,5), (2,3,7,6), (3,0,4,7)):
        yield tuple(v[i] for i in face)


def finish_curved_track(model, alignment, spec, output):
    """Colour the continuous rails and batch sleepers by material for Gazebo."""
    if model is None or model.find("link[@name='sleepers']") is not None:
        raise ValueError('expected a curved visual track without sleepers')
    track = spec['track']
    for visual in model.findall('link/visual'):
        name = visual.attrib['name']
        material = ('0.27 0.28 0.27 1',) if name == 'bed' else RAIL_MATERIALS[name.rsplit('_',1)[-1]]
        set_visual_material(visual, *material)
    link = sub(model, 'link', name='sleepers')
    output.mkdir(exist_ok=False)
    head_y = (track['gauge_m'] + track['head_width_m']) / 2
    groups = {}
    counts = dict(vertices=0, triangles=0)
    lo,hi = alignment.stations[[0,-1]]
    with ExitStack() as stack:
        last = None
        for index, station, _, part, y, z, size, color in sleeper_parts(
                lo, hi, track.get('sleeper_spacing_m',.6), head_y):
            if index != last:
                centre, yaw, _ = alignment.frame(station)
                c, s = np.cos(yaw), np.sin(yaw)
                last = index
            name = part
            if part == 'sleeper':
                # Retain the straight track's low-amplitude variation in
                # three material batches instead of one draw per sleeper.
                gray = round(100*float(color.split()[1]))
                name = f'sleeper_{gray}'
                color = f'{gray*.0098:.5f} {gray*.01:.5f} {gray*.0096:.5f} 1'
            if name not in groups:
                path = output / f'{name}.obj'
                mesh = Mesh(path, counts, spec['resources'])
                stack.callback(mesh.close)
                visual = sub(link, 'visual', name=name)
                sub(sub(sub(visual, 'geometry'), 'mesh'), 'uri', str(path.resolve()))
                set_visual_material(visual, color)
                groups[name] = mesh
            for face in sleeper_faces(part, y, z, size):
                world = [(centre[0]+x*c-v*s, centre[1]+x*s+v*c, h) for x,v,h in face]
                groups[name].quad(world)
    return dict(sleepers=0 if last is None else last+1, material_meshes=len(groups), **counts)


def generate(alignment_path, spec_path, capture_path, output):
    started = time.monotonic()
    spec = yaml.safe_load(spec_path.read_text())
    capture = yaml.safe_load(capture_path.read_text())
    definition = yaml.safe_load(alignment_path.read_text())
    if definition['schema'] != 'ssb.planar_alignment.v1':
        raise ValueError('unsupported alignment schema')
    alignment = PlanarAlignment(definition['curvature_knots'])
    alignment.frame(definition['target_m'])
    radius = float(capture['tunnel']['radius_m'])
    axis_z = float(capture['tunnel']['axis_z_m'])
    track = spec['track']
    gauge = float(track['gauge_m'])
    head_width = float(track['head_width_m'])
    head_offset = (gauge + head_width) / 2
    half_bed = float(track['bed_width_m']) / 2
    profiles = {'bed': [(-half_bed, -.735), (half_bed, -.735), (half_bed, -.356), (-half_bed, -.356)]}
    for side, sign in (('left', 1), ('right', -1)):
        for name, profile in rail_profiles(head_width):
            # The source rail sections are clockwise in the (left, height) plane.
            profiles[f'{side}_{name}'] = [(y + sign * head_offset, z) for y, z in reversed(profile)]
    max_curvature = float(np.max(abs(alignment.curvatures)))
    lateral_extent = max(radius, half_bed, head_offset + .075)
    if not math.isfinite(radius) or radius <= 0 or max_curvature * lateral_extent >= 1:
        raise ValueError('invalid wall radius or folded offset geometry')

    # The wall bound includes the extra error of triangulating a bilinear patch.
    chord_m = .000075
    stations, longitudinal = station_grid(alignment, lateral_extent, chord_m)
    count = math.ceil(2 * math.pi / math.sqrt(8 * chord_m / radius))
    delta = 2 * math.pi / count
    curvature_at_stations = np.abs(np.interp(stations, alignment.stations, alignment.curvatures))
    interval_curvature = np.maximum(curvature_at_stations[:-1], curvature_at_stations[1:])
    mixed = float(np.max(np.diff(stations) * interval_curvature)) * delta * radius / 4
    wall_error = longitudinal + radius * delta**2 / 8 + mixed
    rings = len(stations)
    totals = {name: dict(vertices=rings * len(p), triangles=2 * (rings * len(p) - 2))
              for name, p in profiles.items()}
    totals['wall'] = dict(vertices=rings * count, triangles=2 * (rings - 1) * count)
    vertices = sum(p['vertices'] for p in totals.values())
    triangles = sum(p['triangles'] for p in totals.values())
    if vertices > spec['resources']['max_scene_vertices'] or triangles > spec['resources']['max_mesh_triangles']:
        raise ValueError('nominal geometry exceeds scene budget before allocating or writing meshes')
    output.mkdir(parents=True, exist_ok=False)
    centres, headings, _ = alignment.frame(stations)
    normals = np.column_stack((-np.sin(headings), np.cos(headings)))

    def world_profile(y, z):
        xy = centres[:, None, :] + normals[:, None, :] * y[None, :, None]
        return np.concatenate((xy, np.broadcast_to(z[None, :, None], (*xy.shape[:2], 1))), axis=-1)

    theta = -math.pi + delta * np.arange(count)
    wall = world_profile(radius * np.sin(theta), axis_z + radius * np.cos(theta))
    write_surface(output / 'wall.obj', wall, stations, visual_normals=True)
    del wall
    for name, profile in profiles.items():
        yz = np.asarray(profile)
        xyz = world_profile(yz[:, 0], yz[:, 1])
        write_surface(output / f'{name}.obj', xyz, visual_normals=True)
    for name, product in totals.items():
        path = output / f'{name}.obj'
        product.update(bytes=path.stat().st_size, sha256=sha256_file(path))
    report = dict(schema='ssb.curve_geometry.v1', scope='nominal smooth lining and visual track geometry',
                  visual_inputs=visual_inputs(capture, spec, definition['curvature_knots']),
                  input_sha256={p.name: sha256_file(p) for p in (alignment_path, spec_path, capture_path)},
                  mesh_sections=rings, gauge_m=gauge, wall_error_bound_m=wall_error,
                  longitudinal_chord_bound_m=longitudinal, vertices=vertices, triangles=triangles,
                  mesh_bytes=sum(p['bytes'] for p in totals.values()), meshes=totals,
                  wall_s=time.monotonic() - started)
    with (output / 'report.json').open('x') as stream:
        json.dump(report, stream, indent=2)
        stream.write('\n')
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('alignment', 'spec', 'capture', 'output'):
        parser.add_argument('--' + name, type=Path, required=True)
    args = parser.parse_args()
    print(json.dumps(generate(args.alignment, args.spec, args.capture, args.output), indent=2))


if __name__ == '__main__':
    main()
