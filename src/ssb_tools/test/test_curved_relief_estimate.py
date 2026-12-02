from concurrent.futures import ThreadPoolExecutor
from threading import Event
from types import SimpleNamespace

import numpy as np

from ssb_tools import curved_relief_estimate as estimator
from ssb_tools.curved_relief_longitudinal import profile_disparity
from ssb_tools.surface_relief import LayeredSurfaceRelief, SurfaceRelief


def test_depth_remap_keeps_unsupported_and_ambiguous_points_empty():
    xs = np.arange(6, dtype=float)
    depth = np.array([[1., 2., 3., 4., 5., 6.], [1., 2., 3., 4., 5., 6.]])
    slope = np.array([[0., 0., 0., 0., 0., 0.], [0., 1., 2/3, -.25, -.2, 0.]])
    support = np.array([[True, True, False, True, True, True], [True]*6])
    mapped, monotone = estimator.remap_depth(xs, depth, slope, support)
    np.testing.assert_array_equal(mapped[0], [1., 2., 0., 4., 5., 6.])
    np.testing.assert_allclose(mapped[1], [1., 4/3, 0., 0., 0., 6.])
    np.testing.assert_array_equal(monotone, [True, False])


def test_adaptive_crop_context_keeps_the_core_and_stops_at_alignment_edges():
    point = dict(station=.08, lo=-110, hi=14)
    base = .08+.0002*np.arange(-110, 15)
    expanded = estimator.crop_stations(point, .0002, [.055, .085])
    np.testing.assert_array_equal(expanded[(expanded >= base[0]) & (expanded <= base[-1])], base)
    assert expanded[0] >= .055 and expanded[-1] <= .085
    assert expanded[0] < base[0] and expanded[-1] > base[-1]
    np.testing.assert_array_equal(estimator.crop_stations(dict(point, seed=True), .0002, [.055, .085]), base)


def test_longitudinal_stereo_resolves_axial_texture_and_rejects_missing_or_ambiguous_rows():
    x = np.arange(481)
    frequencies = np.asarray([.36, .52, .83, 1.16, 1.38])
    left = np.sin(x[:, None]*frequencies).sum(axis=1)
    right = np.sin((x[:, None]-4.2)*frequencies).sum(axis=1)
    images = np.stack([np.stack([row, row, .0*row]) for row in (left, right)]).astype(np.float32)
    valid = np.ones_like(images, dtype=bool)
    valid[1, 1, 239:242] = False
    shift, usable = profile_disparity(images, valid, [220, 240, 260])
    np.testing.assert_allclose(shift[0], 4.2, atol=.13)
    np.testing.assert_array_equal(usable, [[True]*3, [False]*3, [False]*3])


def test_layered_depth_keeps_earlier_observations_and_unsupported_coordinates():
    earlier = SurfaceRelief([dict(grid=[0., 0., 1., 1.],
                                  depth=np.array([[.004, 0.], [.004, 0.]], np.float32))])
    later = SurfaceRelief([dict(grid=[0., 0., 1., 1.], depth=np.full((2, 2), .007, np.float32))])
    relief = LayeredSurfaceRelief([earlier, later])
    np.testing.assert_allclose(relief.depth(np.array([[0., 1., 2.]]), np.array([[0.], [1.]])),
                               [[.004, .007, 0.], [.004, .007, 0.]])
    assert np.isclose(relief.depth(1., 0.), .007)


def test_layered_tile_index_matches_point_interpolation_at_patch_edges():
    layer = SurfaceRelief([
        dict(grid=[0., 0., .001, .002], depth=np.arange(12, dtype=np.float32).reshape(3, 4)*.001),
        dict(grid=[.002, .002, .001, .002], depth=np.full((3, 4), .004, np.float32)),
    ])
    backup = SurfaceRelief([dict(grid=[0., 0., .003, .003], depth=np.full((3, 3), .008, np.float32))])
    relief = LayeredSurfaceRelief([layer, SurfaceRelief([]), backup])
    x = np.array([-.001, -2e-12, 0., .001, .0015, .002, .003+4e-12, .004, .01])
    q = np.array([-.002, -1e-12, 0., .002, .003, .004, .006, .008])
    xx, qq = np.meshgrid(x, q)
    np.testing.assert_array_equal(relief.depth(x[None, :], q[:, None]), relief.depth(xx, qq))


def test_parallel_estimation_preserves_plan_order(monkeypatch):
    second_finished = Event()
    plan = [{'station': x} for x in (1., 2., 3.)]
    model = object()
    segments = [SimpleNamespace(model=model)]
    monkeypatch.setattr(estimator, 'read_crop', lambda point, *_: (point, model, None))

    def estimate(index, point, values):
        assert index == 0 and not values
        station = point['station']
        state = dict(pid=station)
        if station == 1.:
            assert second_finished.wait(timeout=5)
        if station == 2.:
            second_finished.set()
            return (None, point), state
        patch = dict(grid=[station, 0., .001, .001], depth=np.full((2, 2), .004, np.float32))
        return (patch, point), state

    monkeypatch.setattr(estimator, 'estimate_worker', estimate)
    with ThreadPoolExecutor(2) as threads:
        pool = SimpleNamespace(apply_async=lambda f, args: SimpleNamespace(get=threads.submit(f, *args).result))
        depth, evidence, used, audits = estimator.estimate_plan(plan, segments, {}, {}, None, pool, 2)
    assert evidence == plan
    assert [patch['grid'][0] for patch in depth.patches] == [1., 3.]
    assert used == 96
    assert [audits[i]['pid'] for i in range(1, 4)] == [1., 2., 3.]
