import math

import numpy as np
import pytest

from ssb_tools.stage_b_defects import motif_gap, separate_crack_motifs


def test_conflicting_crack_moves_as_a_single_shape_and_retains_cavity():
    def item(x):
        path = [[x, .5], [x+1., .6]]
        return dict(id=f'crack_{x}', source_motif='same', paths_xq_m=[path], main_path_xq_m=path,
                    vertex_radius_m=[[.0002, .0003]], vertex_depth_m=[[.001, .002]])

    original = [item(1.), item(1.5), item(12.)]
    config = {'tunnel': {'radius_m': 2.75}, 'gate': {'start_deg': -125., 'end_deg': 125.}}
    result = separate_crack_motifs(original, config, 0., 20., 3., 42)
    assert result[0] is original[0]
    assert result[1] is not original[1]
    assert result[1]['vertex_depth_m'] == original[1]['vertex_depth_m']
    assert result[1]['vertex_radius_m'] == original[1]['vertex_radius_m']
    assert result[1]['main_path_xq_m'] == result[1]['paths_xq_m'][0]
    np.testing.assert_allclose(np.diff(result[1]['paths_xq_m'][0], axis=0),
                               np.diff(original[1]['paths_xq_m'][0], axis=0))
    centres = [np.mean(i['paths_xq_m'][0], axis=0) for i in result]
    assert min(motif_gap(a, b, math.tau*2.75) for k, a in enumerate(centres) for b in centres[:k]) >= 3.
    assert motif_gap([0., -8.5], [0., 8.5], math.tau*2.75) == pytest.approx(math.tau*2.75-17.)
