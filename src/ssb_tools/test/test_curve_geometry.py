from collections import Counter
import json

import numpy as np
import pytest
import yaml

from ssb_tools.curve_dynamics import bind_optics
from ssb_tools.curve_geometry import station_grid, write_surface
from ssb_tools.planar_alignment import PlanarAlignment


def test_station_grid_preserves_chunk_boundaries_and_offset_chord_error():
    alignment = PlanarAlignment([[-2.5, 0.], [0., 0.], [3., 1 / 30], [5., 1 / 30], [8., 0.]])
    stations, bound = station_grid(alignment, 2.75, .000075)
    assert set([-2.5, -2., 0., 2., 3., 4., 5., 6., 8.]) <= set(stations)
    for offset in [-2.75, 2.75]:
        points = alignment.to_world(stations, offset, 0.)
        midpoints = alignment.to_world((stations[:-1] + stations[1:]) / 2, offset, 0.)
        error = np.linalg.norm(midpoints - (points[:-1] + points[1:]) / 2, axis=1)
        assert error.max() <= bound < .000076


def test_wall_uv_wrap_shares_the_same_vertices_and_faces_point_inward(tmp_path):
    xyz = np.array([[[s, y, z] for y, z in [(0, -1), (-1, 0), (0, 1), (1, 0)]] for s in range(3)])
    path = tmp_path / 'wall.obj'
    write_surface(path, xyz, np.arange(3))
    faces = [[tuple(map(int, vertex.split('/'))) for vertex in line.split()[1:]]
             for line in path.read_text().splitlines() if line.startswith('f ')]
    edges = Counter()
    bottom_uv = set()
    for face in faces:
        vertices = [v - 1 for v, _ in face]
        points = xyz.reshape(-1, 3)[vertices]
        normal = np.cross(points[1] - points[0], points[2] - points[0])
        assert np.dot(normal[1:], points.mean(axis=0)[1:]) < 0
        edges.update(tuple(sorted((a, b))) for a, b in zip(vertices, vertices[1:] + vertices[:1]))
        bottom_uv.update(uv for vertex, uv in face if vertex == 5)
    assert bottom_uv == {6, 10}
    assert {edge for edge, count in edges.items() if count == 1} == {
        (0, 1), (1, 2), (2, 3), (0, 3), (8, 9), (9, 10), (10, 11), (8, 11),
    }
    assert max(edges.values()) == 2


def test_curve_capture_rejects_a_displaced_optical_alignment(tmp_path):
    config = {key: {} for key in ('tunnel', 'robot', 'camera', 'scan_encoder', 'rescaler', 'gate')}
    config.update(truth={'optical_key': 'existing'}, render={})
    scene = tmp_path / 'scene.json'
    optics = tmp_path / 'capture.yaml'
    optics.write_text(yaml.safe_dump(dict(config, render={'optical_scene': scene.name},
                                         truth={'optical_key': 'from-optical-rig'})))
    alignment = PlanarAlignment([[-.02, 0.], [.04, 1/30]])
    xy, heading, curvature = alignment.frame(np.linspace(-.02, .04, 7))
    frames = np.column_stack((xy, heading, curvature))
    scene.write_text(json.dumps({'curve_frames': {'step_m': .01, 'frames': frames.tolist()}}))
    bind_optics(config, alignment, optics)
    assert config['render']['optical_scene'] == str(scene)
    assert config['truth']['optical_key'] == 'from-optical-rig'
    frames[:, 1] += .001
    scene.write_text(json.dumps({'curve_frames': {'step_m': .01, 'frames': frames.tolist()}}))
    with pytest.raises(ValueError, match='differ in alignment'):
        bind_optics(config, alignment, optics)
