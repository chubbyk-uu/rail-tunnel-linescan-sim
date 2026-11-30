import numpy as np

from ssb_tools.curve_track_collision import check_support, rail_boxes
from ssb_tools.planar_alignment import PlanarAlignment


def test_left_and_right_rail_support_at_bend_and_reversal():
    alignment = PlanarAlignment([[0., 0.], [2., 1 / 30], [5., 1 / 30], [9., -1 / 30], [12., -1 / 30], [14., 0.]])
    gauge, width = 1.435, .073
    stations, bound, boxes = rail_boxes(alignment, gauge, width, .0005)
    assert bound <= .0005
    support = check_support(alignment, stations, boxes, gauge, width)
    assert support['samples'] > 0 and support['missing'] == 0
    centres, headings, lengths = boxes['left']
    broken = dict(boxes, left=(centres, headings, lengths * .8))
    assert check_support(alignment, stations, broken, gauge, width)['missing'] > 0


def test_straight_rails_match_track_centres_and_heading():
    gauge, width = 1.435, .073
    _, _, boxes = rail_boxes(PlanarAlignment([[0., 0.], [6., 0.]]), gauge, width, .0005)
    for name, direction in (('left', 1), ('right', -1)):
        centres, headings, lengths = boxes[name]
        np.testing.assert_allclose(centres, [[x, direction * (gauge + width) / 2] for x in (1., 3., 5.)])
        np.testing.assert_allclose(headings, 0.)
        np.testing.assert_allclose(lengths, 2.)
