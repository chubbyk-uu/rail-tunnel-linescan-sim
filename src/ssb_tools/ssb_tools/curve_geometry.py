"""Generate indexed nominal wall and track meshes for a planar alignment."""
import argparse
import json
import math
from pathlib import Path
import time

import numpy as np
import yaml

from .planar_alignment import PlanarAlignment
from .session import sha256_file
from .stage_b_track import rail_profiles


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


def write_surface(path, xyz, stations=None):
    """Weld rings through shared position indices; only wall UVs wrap at the bottom."""
    rings, width, _ = xyz.shape
    column = np.arange(width, dtype=np.int64)
    following = (column + 1) % width
    with path.open('x') as stream:
        np.savetxt(stream, xyz.reshape(-1, 3), fmt='v %.9f %.9f %.9f')
        wall = stations is not None
        if wall:
            uv = np.empty((rings, width + 1, 2))
            uv[..., 0] = stations[:, None]
            uv[..., 1] = np.linspace(0, 1, width + 1)
            np.savetxt(stream, uv.reshape(-1, 2), fmt='vt %.9f %.9f')
        for i in range(rings - 1):
            a = i * width + 1
            b = a + width
            first = np.column_stack((a + column, a + following, b + following))
            second = np.column_stack((a + column, b + following, b + column))
            if wall:
                u = i * (width + 1) + 1
                v = u + width + 1
                first_uv = np.column_stack((u + column, u + column + 1, v + column + 1))
                second_uv = np.column_stack((u + column, v + column + 1, v + column))
                for faces, texcoords in ((first, first_uv), (second, second_uv)):
                    pairs = np.stack((faces, texcoords), axis=-1).reshape(-1, 6)
                    np.savetxt(stream, pairs, fmt='f %d/%d %d/%d %d/%d')
            else:
                np.savetxt(stream, np.vstack((first, second)), fmt='f %d %d %d')
        if not wall:
            last = (rings - 1) * width + 1
            for c in range(1, width - 1):
                stream.write(f'f 1 {c + 2} {c + 1}\nf {last} {last + c} {last + c + 1}\n')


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
    write_surface(output / 'wall.obj', wall, stations)
    del wall
    for name, profile in profiles.items():
        yz = np.asarray(profile)
        xyz = world_profile(yz[:, 0], yz[:, 1])
        write_surface(output / f'{name}.obj', xyz)
    for name, product in totals.items():
        path = output / f'{name}.obj'
        product.update(bytes=path.stat().st_size, sha256=sha256_file(path))
    report = dict(schema='ssb.curve_geometry.v1', scope='nominal smooth lining and visual track geometry',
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
