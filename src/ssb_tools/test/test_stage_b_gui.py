import numpy as np
import pytest

from ssb_tools.planar_alignment import PlanarAlignment
from ssb_tools.stage_b_gui import (
    PreviewRecipe, crack_preview, mesh_plan, read_curved_mesh, read_mesh, write_preview_mesh,
)
from ssb_tools.stage_b_surface import TEXEL


def test_filtered_recipe_preserves_metric_location_and_linear_ramp():
    # Single native patch: physical coordinates, transpose and macro-free filtering
    # must agree with a linear function even after native resolution is reduced.
    r=PreviewRecipe.__new__(PreviewRecipe)
    n=128; pitch=.0001
    source=np.zeros((n,n),TEXEL)
    yy,xx=np.mgrid[:n,:n]
    source['albedo']=np.rint(65535*(.2+.05*(xx+.5)/n+.03*(yy+.5)/n)).astype('u2')
    r.sources=[source];r.filtered={};r.macro=None
    r.alpha=np.full((1,n,n),255,'u1')
    r.recipe=dict(origin_xq_m=[0,0],guide_texel_m=pitch,patch_pixels=n,
        sources=[dict(source_width_m=n*pitch)],
        placements=[dict(left=0,top=0,material=0,source_matrix=[[0,1],[1,0]],source_offset_m=[0,0])])
    xs=np.linspace(.002,.01,21);qs=np.linspace(.003,.009,17)
    expected=.2+.05*qs[:,None]/(n*pitch)+.03*xs[None,:]/(n*pitch)
    np.testing.assert_allclose(r.albedo(xs,qs,.0008),expected,atol=3e-5)


def test_mesh_partition_retains_every_face_and_includes_all_vertices(tmp_path):
    mesh=tmp_path/'mesh.obj'
    mesh.write_text('v 0 0 1\nv 1 0 1\nv 0 1 0\nv 1 1 0\n'+
        'vn 0 0 -1\n'*4+'vt 0 0\nvt 1 0\nvt 0 1\nvt 1 1\n'+
        'f 1/1/1 2/2/2 3/3/3\nf 2/2/2 4/4/4 3/3/3\n')
    vertices,normals,uv,faces=read_mesh(mesh)
    tunnel=dict(x_min_m=0,x_max_m=1,radius_m=.1)
    xq,plan,estimate=mesh_plan(vertices,uv,faces,tunnel,1<<30)
    assert sorted(np.concatenate([p['ids'] for p in plan]))==list(range(len(faces)))
    for p in plan:
        assert np.all(xq[p['used']]>=p['lo']) and np.all(xq[p['used']]<=p['hi'])
    with pytest.raises(ValueError,match='exceeds'):
        mesh_plan(vertices,uv,faces,tunnel,estimate-1)


def test_gui_crack_metric_coverage_depth_and_union():
    wall=np.full((40,80),.2,np.float32)
    # On a 1 mm preview pixel, a 0.5 mm crack must not become a one-pixel ink line.
    seg=np.array([[.005,.020,.075,.020,.00025,.00025]],dtype='f4')
    depth=np.full((1,2),.0003,dtype='f4')
    out=crack_preview(wall,np.array([0.,0.]),.001,seg,depth)
    f=1/(1+2*.0003/.0005);ratio=f/(1-.2*(1-f))
    measured=(1-out[:,10:70]/.2).sum(axis=0).mean()
    assert measured==pytest.approx(.5*(1-ratio),abs=.015)
    duplicated=crack_preview(wall,np.array([0.,0.]),.001,np.repeat(seg,2,axis=0),np.repeat(depth,2,axis=0))
    np.testing.assert_array_equal(out,duplicated)
    shallow=crack_preview(wall,np.array([0.,0.]),.001,seg,depth*.8)
    assert np.all(shallow>=out) and np.any(shallow>out)


def test_curved_preview_subdivides_without_mirroring_and_unwraps_bottom(tmp_path):
    mesh = tmp_path / 'indexed.obj'
    mesh.write_text('v 0 0.01 -1\nv 0.25 0.01 -1\nv 0 -0.01 -1\nf 1 3 2\n')
    alignment = PlanarAlignment([[0., .03], [.25, .03]])
    tunnel = dict(x_min_m=0., x_max_m=.25, radius_m=1., axis_z_m=0.)
    vertices, normals, uv, faces = read_curved_mesh(mesh, alignment, tunnel)
    assert len(faces) == 3
    assert np.all(np.ptp(uv[faces, 0], axis=1) <= .5 + 1e-9)
    assert np.all(np.ptp(uv[faces, 1], axis=1) < .01)
    assert np.all(normals[:, 2] > 0)
    expected = alignment.to_world(.25, .01, -1.)
    endpoint = vertices[np.argmax(uv[:, 0])]
    np.testing.assert_allclose(endpoint, expected, atol=1e-9)

    flat = PlanarAlignment([[0., 0.], [.25, 0.]])
    v, n, coordinates, f = read_curved_mesh(mesh, flat, tunnel)
    assert len(f) == 1
    assert np.all(np.ptp(coordinates[f, 1], axis=1) < .01)
    np.testing.assert_allclose(v[f[0]], [[0., .01, -1.], [0., -.01, -1.], [.25, .01, -1.]])
    out = tmp_path / 'shared_normals.obj'
    write_preview_mesh(out, v, np.repeat(n, 2, axis=0), coordinates, np.repeat(f, 2, axis=0), face_normals=True)
    lines = out.read_text().splitlines()
    assert sum(line.startswith('vn ') for line in lines) == 1
    assert all(part.endswith('/1') for line in lines if line.startswith('f ') for part in line.split()[1:])
