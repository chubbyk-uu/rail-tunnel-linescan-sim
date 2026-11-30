"""Nominal horizontal alignment with centreline arc length as its parameter."""
import argparse
import json
import math
from pathlib import Path

import numpy as np
import yaml


_NODES, _WEIGHTS = np.polynomial.legendre.leggauss(16)


class PlanarAlignment:
    """Piecewise linear signed curvature; s=0 has origin and heading (+X)."""

    def __init__(self, knots):
        knots = np.array(knots, dtype=float, copy=True)
        if knots.ndim != 2 or knots.shape[1] != 2 or len(knots) < 2 or not np.isfinite(knots).all():
            raise ValueError('expected at least two finite [station, curvature] pairs')
        self.stations, self.curvatures = knots.T
        length = np.diff(self.stations)
        if np.any(length <= 0) or not self.stations[0] <= 0 <= self.stations[-1]:
            raise ValueError('stations must strictly increase and include station zero in their domain')
        # Keep the heading variation in each quadrature interval bounded.
        if np.any(length * np.maximum(abs(self.curvatures[:-1]), abs(self.curvatures[1:])) > math.pi / 2):
            raise ValueError('subdivide curvature intervals with more than pi/2 radians of possible turn')
        self.slope = np.diff(self.curvatures) / length
        self.heading = np.r_[0., np.cumsum(.5 * length * (self.curvatures[:-1] + self.curvatures[1:]))]
        segment, offset = self._locate(0.)
        self.heading -= self._angle(segment, offset)
        steps = self._integrate(np.arange(len(length)), length)
        self.positions = np.vstack(([0., 0.], np.cumsum(steps, axis=0)))
        self.positions -= self.positions[segment] + self._integrate(segment, offset)

    def _locate(self, s):
        s = np.asarray(s, dtype=float)
        if not np.isfinite(s).all() or np.any((s < self.stations[0]) | (s > self.stations[-1])):
            raise ValueError('station outside the constructed alignment')
        segment = np.clip(np.searchsorted(self.stations, s, side='right') - 1, 0, len(self.slope) - 1)
        return segment, s - self.stations[segment]

    def _angle(self, segment, offset):
        return self.heading[segment] + offset * (self.curvatures[segment] + .5 * self.slope[segment] * offset)

    def _integrate(self, segment, offset):
        half = np.asarray(offset)[..., None] / 2
        angle = self._angle(np.asarray(segment)[..., None], half * (_NODES + 1))
        return half * np.stack((np.cos(angle) @ _WEIGHTS, np.sin(angle) @ _WEIGHTS), axis=-1)

    def frame(self, s):
        """Return XY centre, heading in radians, and signed curvature."""
        segment, offset = self._locate(s)
        centre = self.positions[segment] + self._integrate(segment, offset)
        return centre, self._angle(segment, offset), self.curvatures[segment] + self.slope[segment] * offset

    def to_world(self, s, left, height):
        """Map local offsets to XYZ, with height measured from the caller's datum."""
        s, left, height = np.broadcast_arrays(s, left, height)
        xy, heading, curvature = self.frame(s)
        if not (np.isfinite(left).all() and np.isfinite(height).all()) or np.any(1 - curvature * left <= 0):
            raise ValueError('invalid offset or nonpositive along-track scale')
        return np.stack((xy[..., 0] - left * np.sin(heading), xy[..., 1] + left * np.cos(heading), height), axis=-1)


def outer_overlap(radius, wall_radius, pitch, span):
    """Ideal same-phase overlap on the outer wall of a constant-radius bend."""
    if (not all(math.isfinite(v) for v in (radius, wall_radius, pitch, *span))
            or not radius > wall_radius > 0 or not pitch > 0 or not span[0] < 0 < span[1]):
        raise ValueError('expected a valid bend, positive pitch and a span straddling the optical axis')
    wall = radius + wall_radius
    angles = [math.atan(abs(edge) / wall_radius) for edge in span]
    return wall * (sum(a - math.asin(radius / wall * math.sin(a)) for a in angles) - pitch / radius)


def main():
    from .wall_coverage import calibrated_spans

    parser = argparse.ArgumentParser(description='Inspect nominal alignment and ideal outer-wall overlap.')
    parser.add_argument('--alignment', required=True, type=Path)
    parser.add_argument('--demo', required=True, type=Path)
    args = parser.parse_args()
    spec = yaml.safe_load(args.alignment.read_text())
    if spec['schema'] != 'ssb.planar_alignment.v1':
        raise ValueError('unsupported alignment schema')
    alignment = PlanarAlignment(spec['curvature_knots'])
    start, end = spec['target_m']
    if end <= start:
        raise ValueError('target must have positive length')
    config = yaml.safe_load((args.demo / 'capture.yaml').read_text())
    calibration = json.loads((args.demo / 'calibration.json').read_text())
    span = max(calibrated_spans(config, calibration), key=lambda pair: pair[1] - pair[0])
    max_curvature = float(np.max(abs(alignment.curvatures)))
    pitch = config['motion']['advance_per_rev_m']
    radius = 1 / max_curvature if max_curvature else None
    overlap = (outer_overlap(radius, config['calibration']['radius_m'], pitch, span)
               if radius else span[1] - span[0] - pitch)
    points, headings, _ = alignment.frame([start, end])
    print(json.dumps(dict(target_m=[start, end], construction_m=alignment.stations[[0, -1]].tolist(),
                          endpoints_xy_m=points.tolist(), endpoint_headings_deg=np.degrees(headings).tolist(),
                          minimum_radius_m=radius, ideal_outer_overlap_m=overlap,
                          scope='ideal same-phase overlap at minimum radius'), indent=2))


if __name__ == '__main__':
    main()
