import numpy as np
import pytest

from ssb_tools.mosaic_source_seams import SEAM_DTYPE, SourceSeams


def test_source_switches_include_cross_batch_edges_and_ignore_single_source(tmp_path):
    source = np.array([[0, 0, 1, 1], [0, 0, 1, 1], [0, 2, 2, -1]], np.int16)
    counts = np.array([[1, 2, 2, 1], [1, 1, 2, 1], [1, 1, 1, 0]], np.uint16)
    p = tmp_path/'source_seams.bin'
    with p.open('wb') as f:
        writer = SourceSeams(f, stride=1)
        writer.write(source[:2], counts[:2], 0)
        writer.write(source[2:], counts[2:], 2)
        assert writer.describe()['switches_by_multi_observed_endpoints'] == dict(x=[1, 1, 1], q=[1, 1, 0])
    rows = np.fromfile(p, SEAM_DTYPE)
    assert [(x['q_bin'], x['x_bin']) for x in rows[rows['axis']==1]] == [(1, 1), (1, 2)]
    assert len(rows) == 5
    with p.open('wb') as f, pytest.raises(ValueError, match='selected source'):
        SourceSeams(f).write(source, np.ones_like(counts), 0)
