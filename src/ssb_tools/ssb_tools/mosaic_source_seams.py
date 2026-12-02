"""Collect switches of the source actually written by the mosaic rasterizer."""
import numpy as np


SEAM_DTYPE = np.dtype([('q_bin', '<i4'), ('x_bin', '<i4'), ('axis', 'u1'),
                      ('before', '<i2'), ('after', '<i2'), ('count_before', '<u2'), ('count_after', '<u2')])


class SourceSeams:
    """Count every valid-source switch and retain a fixed grid of edge probes."""
    def __init__(self, file, stride=256):
        self.file = file
        self.stride = stride
        self.previous_source = self.previous_count = None
        self.switches = np.zeros((2, 3), np.int64)
        self.probes = 0

    def _edges(self, a, b, na, nb, axis, q0):
        if not a.size:
            return
        q, x = np.divmod(np.flatnonzero(a != b), a.shape[1])
        valid = (a[q, x] >= 0) & (b[q, x] >= 0)
        q, x = q[valid], x[valid]
        # Categories count how many of the two neighbouring pixels have
        # multiple observations. The sampled pair must be checked separately.
        observed = (na[q, x] >= 2).astype(np.intp) + (nb[q, x] >= 2)
        self.switches[axis] += np.bincount(observed, minlength=3)
        sampled = ((q+q0) if axis == 0 else x) % self.stride == 0
        q, x = q[sampled], x[sampled]
        records = np.empty(len(q), SEAM_DTYPE)
        records['q_bin'] = q+q0
        records['x_bin'] = x
        records['axis'] = axis
        records['before'], records['after'] = a[q, x], b[q, x]
        records['count_before'], records['count_after'] = na[q, x], nb[q, x]
        records.tofile(self.file)
        self.probes += len(records)

    def write(self, source, counts, q0):
        if (source.ndim != 2 or not source.size or counts.shape != source.shape
                or np.any((source < 0) != (counts == 0))):
            raise ValueError('selected source does not match observed coverage')
        # Bound sparse index buffers even if neighbouring sources alternate.
        rows = max(1, (1 << 20)//source.shape[1])
        for first in range(0, len(source), rows):
            part = slice(first, first+rows)
            self._edges(source[part, :-1], source[part, 1:], counts[part, :-1], counts[part, 1:], 0, q0+first)
        if self.previous_source is not None:
            self._edges(self.previous_source, source[:1], self.previous_count, counts[:1], 1, q0-1)
        for first in range(0, len(source)-1, rows):
            end = min(len(source)-1, first+rows)
            self._edges(source[first:end], source[first+1:end+1], counts[first:end], counts[first+1:end+1],
                        1, q0+first)
        self.previous_source = source[-1:].copy()
        self.previous_count = counts[-1:].copy()

    def describe(self):
        return dict(file='source_seams.bin', dtype=SEAM_DTYPE.descr, probes=self.probes, probe_stride=self.stride,
                    switches_by_multi_observed_endpoints=dict(x=self.switches[0].tolist(),
                                                              q=self.switches[1].tolist()))
