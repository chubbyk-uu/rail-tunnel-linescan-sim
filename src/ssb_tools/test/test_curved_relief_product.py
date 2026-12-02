import json

import numpy as np
import pytest

from ssb_tools import public_audit
from ssb_tools.curved_relief_product import load
from ssb_tools.session import sha256_file
from ssb_tools.surface_relief import SurfaceRelief


@pytest.mark.parametrize(('layer_count', 'schema'), [(4, 'v1'), (5, 'v2')])
def test_depth_product_checks_trajectory_order_and_file_hashes(tmp_path, layer_count, schema):
    trajectory = tmp_path/'trajectory.json'
    trajectory.write_text('{}')
    directory = tmp_path/'depth'
    directory.mkdir()
    report_path = directory/'report.json'
    passes = []
    for i in range(1, layer_count+1):
        path = directory/f'relief_{i:02d}.npz'
        patch = dict(grid=[0., 0., .001, .001], depth=np.full((2, 2), i*.001, np.float32))
        SurfaceRelief([patch]).save(path)
        passes.append(dict(output=path.name, sha256=sha256_file(path), patches=1))
    audit = dict(policy=public_audit.POLICY, installed=True, data_reads=1, blocked_reads=0)
    report = dict(schema='ssb.curved_relief_estimate.'+schema, trajectory_sha256=sha256_file(trajectory),
                  audit=audit, passes=passes)
    report_path.write_text(json.dumps(report))
    depths, paths = load(directory, trajectory)
    np.testing.assert_allclose(depths.depth(0., 0.), .001)
    expected = {str(path): sha256_file(path) for path in paths}
    assert load(directory, trajectory, expected_inputs=expected)[1] == paths

    report['passes'].reverse()
    report_path.write_text(json.dumps(report))
    with pytest.raises(ValueError, match='report.json'):
        load(directory, trajectory, expected_inputs=expected)
    with pytest.raises(ValueError, match='ordered stereo layers'):
        load(directory, trajectory)
    report['passes'].reverse()
    report_path.write_text(json.dumps(report))

    trajectory.write_text('{"changed": true}')
    with pytest.raises(ValueError, match='different verified trajectory'):
        load(directory, trajectory)
    trajectory.write_text('{}')
    paths[2].write_bytes(b'changed')
    with pytest.raises(ValueError, match='relief_02.npz'):
        load(directory, trajectory)
