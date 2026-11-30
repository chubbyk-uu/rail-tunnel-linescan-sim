from pathlib import Path

import numpy as np
import pytest
import yaml

from ssb_tools.planar_alignment import PlanarAlignment, outer_overlap


def test_zero_curvature_reproduces_straight_coordinates():
    alignment = PlanarAlignment([[-2.5, 0], [42.5, 0]])
    s = np.array([-2.5, 0, 20, 42.5])
    np.testing.assert_allclose(alignment.to_world(s, .75, 2.015), np.column_stack((s, [.75] * 4, [2.015] * 4)))


@pytest.mark.parametrize('sign', [1, -1])
def test_circle_and_two_rails_have_the_expected_radii(sign):
    radius = 30.
    k = sign / radius
    alignment = PlanarAlignment([[-2.5, k], [15, k]])
    s = np.linspace(-2.5, 15, 41)
    xy, heading, curvature = alignment.frame(s)
    np.testing.assert_allclose(xy, np.column_stack((np.sin(k * s) / k, (1 - np.cos(k * s)) / k)), atol=1e-12)
    np.testing.assert_allclose(heading, k * s, atol=1e-12)
    np.testing.assert_allclose(curvature, k)
    for left in (-.75, .75):
        rail = alignment.to_world(s, left, 0)
        np.testing.assert_allclose(np.linalg.norm(rail[:, :2] - [0, 1 / k], axis=1), radius - sign * left)


def test_s_curve_is_continuous_at_knots_and_reverses_curvature():
    spec = Path(__file__).resolve().parents[1] / 'config/s_curve_40m.yaml'
    alignment = PlanarAlignment(yaml.safe_load(spec.read_text())['curvature_knots'])
    xyz, heading, curvature = alignment.frame([0, 10, 20, 30, 40])
    np.testing.assert_allclose(xyz[0], [0., 0.], atol=1e-12)
    np.testing.assert_allclose(xyz[-1], [39.138, 5.906], atol=.001)
    np.testing.assert_allclose(heading[[0, 2, 4]], [0, .4, 0], atol=1e-12)
    np.testing.assert_allclose(curvature, [0, 1 / 30, 0, -1 / 30, 0])
    interior = alignment.stations[1:-1]
    before, after = (alignment.frame(interior + delta) for delta in (-1e-7, 1e-7))
    for a, b in zip(before, after):
        np.testing.assert_allclose(a, b, atol=2.1e-7, rtol=0)
    with pytest.raises(ValueError, match='outside'):
        alignment.frame(42.5001)
    with pytest.raises(ValueError, match='nonpositive'):
        alignment.to_world(10, 31, 0)


def test_tighter_turn_reduces_outer_overlap():
    span = (-.42009557333333336, .42009557333333336)
    assert outer_overlap(30, 2.75, .6, span) == pytest.approx(.184, abs=.001)
    assert outer_overlap(6, 2.75, .6, span) < 0
    assert outer_overlap(1e6, 2.75, .6, span) == pytest.approx(span[1] - span[0] - .6, abs=2e-6)
