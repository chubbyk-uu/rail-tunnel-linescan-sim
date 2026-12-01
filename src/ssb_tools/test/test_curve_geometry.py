from collections import Counter
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import yaml

from ssb_tools.curve_dynamics import attach_gui_geometry, bind_optics
from ssb_tools.curve_geometry import finish_curved_track, station_grid, visual_inputs, write_surface
from ssb_tools.planar_alignment import PlanarAlignment
from ssb_tools.session import sha256_file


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
    write_surface(path, xyz, np.arange(3), visual_normals=True)
    normals = np.array([list(map(float, line.split()[1:]))
                        for line in path.read_text().splitlines() if line.startswith('vn ')])
    assert normals.shape == (12, 3)
    assert np.all(np.sum(normals[:, 1:] * xyz.reshape(-1, 3)[:, 1:], axis=1) < 0)
    faces = [[tuple(map(int, vertex.split('/'))) for vertex in line.split()[1:]]
             for line in path.read_text().splitlines() if line.startswith('f ')]
    edges = Counter()
    bottom_uv = set()
    for face in faces:
        assert all(v == n for v, _, n in face)
        vertices = [v - 1 for v, _, _ in face]
        points = xyz.reshape(-1, 3)[vertices]
        normal = np.cross(points[1] - points[0], points[2] - points[0])
        assert np.dot(normal[1:], points.mean(axis=0)[1:]) < 0
        edges.update(tuple(sorted((a, b))) for a, b in zip(vertices, vertices[1:] + vertices[:1]))
        bottom_uv.update(uv for vertex, uv, _ in face if vertex == 5)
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


def test_curved_gui_uses_matching_visuals_without_adding_collisions(tmp_path):
    config = {'tunnel': {'radius_m': 2.75, 'axis_z_m': 2.015}}
    spec = {'track': {'gauge_m': 1.435, 'head_width_m': .073, 'bed_width_m': 2.0}}
    knots = [[0., 0.], [5., .02]]
    names = ['wall', 'bed', *(f'{side}_{part}' for side in ('left', 'right') for part in ('head', 'web', 'foot'))]
    meshes = {}
    for name in names:
        mesh = tmp_path / f'{name}.obj'
        mesh.write_text('v 0 0 0\n')
        meshes[name] = {'sha256': sha256_file(mesh)}
    report = tmp_path / 'report.json'
    report.write_text(json.dumps(dict(visual_inputs=visual_inputs(config, spec, knots), meshes=meshes)))
    world = ET.fromstring('<world><physics><real_time_factor>0</real_time_factor></physics>'
                          '<model name="track"><link><collision name="rail"/></link></model></world>')
    with pytest.raises(ValueError, match='same alignment'):
        attach_gui_geometry(world, tmp_path, config, spec, [[0., 0.], [5., -.02]])
    attach_gui_geometry(world, tmp_path, config, spec, knots)
    assert world.findtext('physics/real_time_factor') == '1'
    assert len(world.findall('.//collision')) == 1
    actual = {node.text for node in world.findall('.//visual/geometry/mesh/uri')}
    assert actual == {str(tmp_path / f'{name}.obj') for name in names}

    spec['resources'] = {'max_scene_vertices': 100000, 'max_mesh_triangles': 100000}
    track = world.find("model[@name='track_visual']")
    stats = finish_curved_track(track, PlanarAlignment(knots), spec, tmp_path / 'finish')
    assert stats['sleepers'] == 8
    assert 5 <= stats['material_meshes'] <= 7
    assert track.findtext(".//visual[@name='left_head']/material/diffuse") == '0.48 0.51 0.54 1'
    assert track.findtext(".//visual[@name='right_foot']/material/pbr/metal/metalness") == '0.4'
    assert len(world.findall('.//collision')) == 1
    for visual in track.findall("link[@name='sleepers']/visual"):
        mesh = Path(visual.findtext('geometry/mesh/uri'))
        assert mesh.read_text().count('\nvn ') > 0
