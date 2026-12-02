import numpy as np
from scipy.interpolate import BSpline

from ssb_tools.global_geometry import Trajectory
from ssb_tools.initial_unroll import BandSampler
from ssb_tools.optimize_bands import fit
from ssb_tools.segmented_reconstruction import Segment, SegmentedRaster, joint_fit, local_basis, verify_interfaces
from test_global_optimization import synthetic_matches


def test_local_basis_retains_piecewise_derivatives_on_shared_support():
    knots = np.r_[[0.] * 4, [.3, .8, 1.2, 2., 2.4, 2.6, 3.2], [4.] * 4]
    c = np.cos(np.arange(len(knots) - 4))
    x = np.linspace(.8, 2.4, 231)
    whole = BSpline(knots, c, 3)
    for domain in ([0., 2.4], [.8, 4.]):
        local_knots, indices = local_basis(knots, domain, 3)
        local = BSpline(local_knots, c[indices], 3)
        for derivative in range(3):
            np.testing.assert_allclose(local(x, nu=derivative), whole(x, nu=derivative), atol=1e-12, rtol=0)


def test_joint_normal_system_matches_single_fit_with_one_gauge():
    model, observations, grid = synthetic_matches('fixed', yaw=-.0015)
    parent = model.sampler
    grid.update(target_x_m=[.4, .9])
    local = []
    segments = []
    for first, last in ((0, 2), (1, 3)):
        begin, end = parent.bounds[first][0], parent.bounds[last - 1][1]
        rows = parent.projection[begin:end]
        sampler = BandSampler(rows, parent.image[begin:end], parent.offsets, parent.output_offsets,
                              parent.geometry_valid, parent.footprint)
        domain = rows['x_axis_m'][[0, -1]].tolist()
        sliced, controls = [], []
        for field, (knots, degree) in enumerate(zip(model.knots, model.degrees)):
            if degree:
                k, ids = local_basis(knots, domain, degree)
            else:
                k, ids = domain, np.array([0])
            sliced.append(k)
            controls.extend(ids + model.starts[field])
        segment = Trajectory(sampler, model.radius, model.height, model.settings, sliced)
        segments.append(Segment(segment, np.asarray(controls), (first, first + 1), (first, last)))
        table = observations[observations['band_a'] == first].copy()
        table['band_a'] -= first
        table['band_b'] -= first
        local.append(table)
    expected, *_ = fit(model, observations, grid)
    _, _, n = joint_fit(segments, model.knots, local, parent, grid, model.settings)
    assert n == model.size
    for s in segments:
        np.testing.assert_allclose(s.coefficients, expected[s.controls], atol=2e-5, rtol=0)
    assert verify_interfaces(segments, parent, grid)[0]['max_pose_delta'] < 1e-12


def test_segmented_raster_shares_depth_without_changing_nominal_models(monkeypatch):
    from ssb_tools import global_mosaic

    class Engine:
        def __init__(self, model, _):
            self.model = model

    class Model:
        relief = None

    monkeypatch.setattr(global_mosaic, 'CpuGlobalRaster', Engine)
    models = [Model(), Model()]
    segments = [Segment(model, (), (i, i+1), (i, i+2)) for i, model in enumerate(models)]
    grid = dict(target_x_m=[0., 1.], dx_m=.5)
    depth = object()
    raster = SegmentedRaster(segments, grid, 'cpu', shared_relief=depth)
    assert all(engine.model.relief is depth for engine in raster.engines)
    assert all(model.relief is None for model in models)
