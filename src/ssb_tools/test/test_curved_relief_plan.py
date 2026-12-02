from types import SimpleNamespace

import numpy as np

from ssb_tools import curved_relief_plan


def test_seed_crops_merge_public_detections_and_skip_clipped_structures():
    grid = dict(dx_m=.001, theta_rad=[-.2, .2], radius_m=1., target_x_m=[0., 1.])
    window = dict(status='accepted', x_first_m=0., shape=[256, 400], bands=[4, 5], q_center_m=.12,
                  structure_masks=[{'bands_px': [[0, 9], [94, 102]]},
                                   {'bands_px': [[97, 107], [390, 400]]}])
    crops = curved_relief_plan.seed_crops([window, dict(window, status='rejected')], grid)
    assert len(crops) == 2
    np.testing.assert_allclose([crop['station'] for crop in crops], [.0995, .0995])
    np.testing.assert_allclose([crop['q'] for crop in crops], [.07, .136])
    assert all(crop['pair'] == [4, 5] and crop['seed'] for crop in crops)


def test_overlap_crops_only_remeasure_gaps_with_stereo_support(monkeypatch):
    grid = dict(dq_m=.0002, theta_rad=[-.2, .2], radius_m=1., target_x_m=[0., 2.])
    model = SimpleNamespace(band_extents=lambda _: [(0., 2.), (0., 2.)])
    segment = SimpleNamespace(model=model, coefficients=None, bands=(4, 6))
    initial = SimpleNamespace(depth=lambda x, q: np.broadcast_to(np.where(q > 0, .004, 0.), (len(x), q.size)))
    monkeypatch.setattr(curved_relief_plan, 'seed_crops', lambda *_: [{'station': 1.01}]*10)

    def sources(model, coefficients, band, x, q, use_relief):
        assert not use_relief
        return None, (q > -.09) | (band == 0), np.full_like(x, 3.)

    monkeypatch.setattr(curved_relief_plan, 'sources_at', sources)
    plan, rings, gaps = curved_relief_plan.overlap_crops([], [segment], initial, grid)
    assert (rings, gaps) == (1, 2)
    crop, = plan
    assert crop['pair'] == [4, 5] and crop['overlap']
    assert np.isclose(crop['q'], -.039)


def test_adaptive_crop_keeps_asymmetric_native_support(monkeypatch):
    grid = dict(dx_m=.0002, dq_m=.0002, theta_rad=[-.06, .06], radius_m=1.)
    model = SimpleNamespace(band_extents=lambda _: [(0., 2.), (0., 2.)])
    segment = SimpleNamespace(model=model, coefficients=None, bands=(4, 6))

    def sources(model, coefficients, band, x, q, use_relief):
        assert not use_relief
        left = .95 if band == 0 else .992
        right = 1.018 if band == 0 else 1.050
        valid = (x >= left) & (x <= right) & (abs(q) <= .026)
        return None, valid, np.ones_like(x)

    monkeypatch.setattr(curved_relief_plan, 'sources_at', sources)
    crops, candidate_count = curved_relief_plan.find_crops([segment], [1.], [], grid)
    assert candidate_count == 2
    crop, = crops
    assert crop['pair'] == [4, 5]
    assert -.008 <= crop['lo']*grid['dx_m'] <= -.0024
    assert .0024 <= crop['hi']*grid['dx_m'] <= .018
    assert crop['hi'] > -crop['lo']
    assert crop['angular'] == 24


def test_existing_depth_is_not_rescheduled(monkeypatch):
    grid = dict(dx_m=.0002, dq_m=.0002, theta_rad=[-.06, .06], radius_m=1.)
    observed = SimpleNamespace(depth=lambda x, q: np.full_like(x, .004))

    def unexpected(*args, **kwargs):
        raise AssertionError('native reads for already observed depth')

    monkeypatch.setattr(curved_relief_plan, 'sources_at', unexpected)
    assert curved_relief_plan.find_crops([], [1.], [observed], grid) == ([], 0)


def test_small_enclosed_angular_gap_is_scheduled_without_imputing_depth():
    patch = dict(grid=[.99, -.064, .01, .0016], depth=np.full((81, 3), .004, np.float32))
    patch['depth'][37:44] = 0.
    layer = curved_relief_plan.SurfaceRelief([patch])
    (x, q), = curved_relief_plan.narrow_angular_gaps([1.], [layer], -.10, .10)
    assert x == 1.
    assert abs(q) < .002
    assert layer.depth(x, q) == 0.
