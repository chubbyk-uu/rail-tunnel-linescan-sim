import numpy as np
import pytest

from ssb_tools.curve_projection import CurvedWall, intersect_wall
from ssb_tools.global_geometry import GeometrySettings, Trajectory, cylinder_points, local_camera_rays
from ssb_tools.initial_unroll import BandSampler, PROJECTION, make_sampler
from ssb_tools.match_bands import native_sources
from ssb_tools.planar_alignment import PlanarAlignment


@pytest.mark.parametrize('curvature', [-1 / 30, 1 / 30])
def test_inverse_at_inner_and_outer_wall_against_circle(curvature):
    radius = 2.75
    phases = np.linspace(-1.2, 1.2, 12001)
    axis = .15 * phases
    knots = [[-3., curvature], [3., curvature]]
    table = np.zeros(len(phases), PROJECTION)
    table['sequence'] = table['lattice_row'] = np.arange(len(phases))
    table['x_axis_m'], table['theta_rad'] = axis, phases
    cols = np.linspace(-.45, .45, 101)
    image = (30 + 2 * phases[:, None] + 5 * cols[None, :]).astype(np.float32)
    valid = np.ones(len(cols), bool)
    sampler = make_sampler(table, image, cols, cols, valid, .00021,
                           dict(curvature_knots=knots, radius_m=radius))
    curve_radius = 1 / curvature
    for station, theta in [(.2, -.73), (.2, .7), (-.2, -.73), (-.2, .7)]:
        lateral = radius * np.sin(theta)
        height = radius * np.cos(theta)
        angle = (station - axis) * curvature
        left = curve_radius * (1 - np.cos(angle)) + lateral * np.cos(angle)
        along = (curve_radius - lateral) * np.sin(angle)
        residual = phases - np.arctan2(left, height)
        right = np.searchsorted(residual, 0.)
        expected_ids = np.array([right - 1, right])
        expected_weight = -residual[right - 1] / (residual[right] - residual[right - 1])
        expected_offsets = (radius * along / np.hypot(left, height))[expected_ids]
        result = native_sources(sampler, 0, np.array([station]), np.array([radius * theta]), radius)
        np.testing.assert_array_equal([result['lower_sequence'][0], result['upper_sequence'][0]], expected_ids)
        np.testing.assert_allclose(result['angular_weight'], expected_weight, rtol=0, atol=3e-11)
        expected_columns = np.interp(expected_offsets, cols, np.arange(len(cols)))
        np.testing.assert_allclose([result['lower_column'][0], result['upper_column'][0]], expected_columns, atol=1e-10)
        values, measured, _ = sampler.sample(0, [theta], [station])
        expected = (1 - expected_weight) * (30 + 2 * phases[right - 1] + 5 * expected_offsets[0])
        expected += expected_weight * (30 + 2 * phases[right] + 5 * expected_offsets[1])
        assert measured.item()
        assert values.item() == pytest.approx(expected, abs=5e-6)


def test_zero_curvature_retains_straight_pixels_and_coverage():
    theta = np.array([-.02, -.01, 0., .01, .02])
    table = np.zeros(len(theta), PROJECTION)
    table['sequence'] = table['lattice_row'] = np.arange(len(theta))
    table['x_axis_m'], table['theta_rad'] = .4 + .2 * theta, theta
    offsets = np.linspace(-.2, .2, 9)
    valid = np.ones(9, bool)
    image = np.arange(45, dtype=np.float32).reshape(5, 9)
    args = table, image, offsets, offsets, valid, .011
    existing = BandSampler(*args)
    zero = make_sampler(*args, dict(curvature_knots=[[-1., 0.], [1., 0.]], radius_m=2.75))
    for actual, expected in zip(zero.sample(0, theta + .003, [.193, .351, .545]),
                                existing.sample(0, theta + .003, [.193, .351, .545])):
        np.testing.assert_array_equal(actual, expected)


def test_curved_gap_does_not_interpolate_across_missing_exposure():
    alignment = PlanarAlignment([[-3., 1 / 30], [3., 1 / 30]])
    phases = np.array([-.02, -.01, .01, .02])
    wall = CurvedWall(alignment, 2.75, np.zeros(len(phases)))
    lo, hi, weight, supported, *_ = wall.exposures(0, phases, np.array([0, 1, 3, 4]), .011,
                                                   np.zeros(3), np.array([-.009, 0., .009]))
    np.testing.assert_array_equal(supported, [True, False, True])
    np.testing.assert_array_equal(lo, hi)
    np.testing.assert_array_equal(weight, 0.)


@pytest.mark.parametrize('curvature', [-1 / 30, 1 / 30])
def test_forward_intersection_round_trips_an_independent_circular_wall(curvature):
    radius = 2.75
    axis = np.array([-.1, .1, -.1, .1])
    station = np.array([.1, .3, -.3, -.1])
    theta = np.array([-.9, .9, -.9, .9])
    depth = np.array([.001, .02, .01, 0.])
    delta = curvature * (station - axis)
    lateral = (radius + depth) * np.sin(theta)
    local = np.column_stack(((1 / curvature - lateral) * np.sin(delta),
                             (1 - np.cos(delta)) / curvature + lateral * np.cos(delta),
                             (radius + depth) * np.cos(theta)))
    # Non-centred origins and non-unit directions exercise both Newton variables.
    origin = np.array([[.008, -.005, .004], [.003, .008, -.005], [-.01, .01, .008], [.02, -.01, .005]])
    ray = (local - origin) * np.array([.1, 1., .4, .2])[:, None]
    result = intersect_wall(PlanarAlignment([[-3., curvature], [3., curvature]]), radius, axis, origin, ray, depth)
    np.testing.assert_allclose(result, np.column_stack((station, radius * theta)), rtol=0, atol=1e-10)


def test_forward_zero_curvature_preserves_corrected_cylinder_rays():
    axis = np.array([-.1, .2, 1.5])
    theta = np.array([-.8, .2, 1.5])
    tangent = np.array([-.16, .05, .1])
    corrections = np.array([[.002, .003, .007, -.001, .006, -.005, .002]] * 3)
    radius, height = 2.75, 1.715
    dx, *vectors = local_camera_rays(theta, tangent, corrections, radius, height)
    result = intersect_wall(PlanarAlignment([[-3., 0.], [3., 0.]]), radius, axis + dx,
                            np.column_stack(vectors[:3]), np.column_stack(vectors[3:]), .01)
    expected = cylinder_points(axis, theta, tangent, corrections, radius, height, .01)
    np.testing.assert_allclose(result, expected, rtol=0, atol=1e-12)


def test_curved_hit_jacobian_matches_full_projection_perturbations_across_reversal():
    knots = [[-3., .02], [-1., 1 / 30], [1., -1 / 30], [3., -.02]]
    table = np.zeros(19, PROJECTION)
    table['theta_rad'] = np.linspace(-.9, .9, len(table))
    table['x_axis_m'] = np.linspace(-1.5, 1.5, len(table))
    offsets = np.linspace(-.4, .4, 25)
    sampler = make_sampler(table, np.ones((len(table), len(offsets)), np.float32), offsets, offsets,
                           np.ones(len(offsets), bool), .11, dict(curvature_knots=knots, radius_m=2.75))
    model = Trajectory(sampler, 2.75, 1.715, GeometrySettings(geometry_backend='numpy'))
    axis = np.array([-1.2, -.05, .02, 1.2])
    theta = np.array([-.7, .3, -.35, .7])
    tangent = np.array([-.12, -.06, .11, .07])
    local = np.array([[.002, .003, .007, -.001, .006, -.005, .002]] * len(axis))
    jac = model.local_derivatives(axis, theta, tangent, local)
    for field in range(local.shape[1]):
        perturbation = np.zeros_like(local)
        perturbation[:, field] = 2e-7
        plus = model.project_rays(axis, theta, tangent, local + perturbation)
        minus = model.project_rays(axis, theta, tangent, local - perturbation)
        np.testing.assert_allclose(jac[:, field], (plus - minus) / 4e-7, rtol=0, atol=2e-8)
