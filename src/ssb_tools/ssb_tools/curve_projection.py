"""Nominal inverse projection from the developed wall to an encoder-driven camera."""
import numpy as np


def cuda_alignment_table(alignment):
    """Public centreline frame samples, including every curvature breakpoint."""
    divisions = np.ceil(np.diff(alignment.stations) / .020)
    if divisions.sum() + 1 > 100_000:
        raise ValueError('CUDA alignment table exceeds 100000 stations')
    stations = np.concatenate([np.linspace(a, b, int(n), endpoint=False)
                               for a, b, n in zip(alignment.stations[:-1], alignment.stations[1:], divisions)]
                              + [alignment.stations[-1:]])
    centres, heading, curvature = alignment.frame(stations)
    return np.column_stack((stations, centres, heading, curvature, np.cos(heading), np.sin(heading)))


def support_factor(alignment, radius):
    curvature = np.max(np.abs(alignment.curvatures))
    if radius * curvature >= .25:
        raise ValueError('nominal curvature exceeds the supported local wall projection')
    return float((1 - radius * curvature)**-2)


def intersect_wall(alignment, radius, axis, local_origin, local_ray, depth=0., derivatives=None):
    """Intersect a forward ray with a nominal tube, seeded by its tangent cylinder."""
    cx, yaw, axis_curvature = alignment.frame(axis)
    c, s = np.cos(yaw), np.sin(yaw)
    ox, oy, oz = local_origin.T
    dx, dy, dz = local_ray.T
    px = cx[:, 0] + c * ox - s * oy
    py = cx[:, 1] + s * ox + c * oy
    vx, vy = c * dx - s * dy, s * dx + c * dy
    rr = (radius + depth)**2
    a, b = dy**2 + dz**2, oy * dy + oz * dz
    discriminant = b**2 - a * (oy**2 + oz**2 - rr)
    if np.any((a <= 0) | (discriminant <= 0)):
        raise ValueError('ray does not intersect the nominal tangent cylinder')
    length = (np.sqrt(discriminant) - b) / a
    lower, upper = alignment.stations[[0, -1]]
    station = np.clip(axis + ox + length * dx, lower, upper)
    for _ in range(8):
        centre, heading, curvature = alignment.frame(station)
        tx, ty = np.cos(heading), np.sin(heading)
        x, y, z = px + length * vx - centre[:, 0], py + length * vy - centre[:, 1], oz + length * dz
        axial, left = x * tx + y * ty, y * tx - x * ty
        radial_error = left**2 + z**2 - rr
        if np.max(np.abs(axial), initial=0.) < 1e-11 and np.max(np.abs(radial_error), initial=0.) < 1e-10:
            if np.any(length <= 0):
                raise ValueError('nominal curved wall lies behind a camera ray')
            if derivatives is None:
                return np.column_stack((station, radius * np.arctan2(left, z)))
            da, dox, doy, doz, ddx, ddy, ddz = derivatives
            # Differentiate the moving local frame, then solve for the exit ray
            # length implicitly. The hit-offset vector has zero axial component.
            du = dox + length[:, None] * ddx + da * (1 - axis_curvature * (oy + length * dy))[:, None]
            dv = doy + length[:, None] * ddy + da * (axis_curvature * (ox + length * dx))[:, None]
            dw = doz + length[:, None] * ddz
            along = (c * tx + s * ty)[:, None] * du + (c * ty - s * tx)[:, None] * dv
            across = (s * tx - c * ty)[:, None] * du + (c * tx + s * ty)[:, None] * dv
            v_along, v_across = vx * tx + vy * ty, vy * tx - vx * ty
            slope = left * v_across + z * dz
            if np.any(np.abs(slope) < 1e-9):
                raise ValueError('ill-conditioned curved wall derivative')
            dt = -(left[:, None] * across + z[:, None] * dw) / slope[:, None]
            ds = (along + v_along[:, None] * dt) / (1 - curvature * left)[:, None]
            dl = across + v_across[:, None] * dt
            dh = dw + dz[:, None] * dt
            dq = radius * (z[:, None] * dl - left[:, None] * dh) / (left**2 + z**2)[:, None]
            return np.stack((ds, dq), axis=-1)
        axial_s = curvature * left - 1
        axial_t = vx * tx + vy * ty
        radial_s = -2 * left * curvature * axial
        radial_t = 2 * (left * (vy * tx - vx * ty) + z * dz)
        determinant = axial_s * radial_t - axial_t * radial_s
        if np.any(np.abs(determinant) < 1e-9):
            raise ValueError('ill-conditioned curved wall intersection')
        station = np.clip(station + (axial_t * radial_error - radial_t * axial) / determinant, lower, upper)
        length += (radial_s * axial - axial_s * radial_error) / determinant
    raise ValueError('nominal curved wall intersection did not converge inside the constructed alignment')


class CurvedWall:
    def __init__(self, alignment, radius, axis):
        self.alignment, self.radius = alignment, radius
        # Bound the support envelope over the calibrated line field. Keep the
        # exact per-ray detector and angular validity checks inside the envelope.
        self.reach_factor = support_factor(alignment, radius)
        self.centres, heading, _ = alignment.frame(axis)
        self.cosine = np.cos(heading)
        self.sine = np.sin(heading)

    def wall(self, station, theta):
        centre, heading, _ = self.alignment.frame(station)
        lateral = self.radius * np.sin(theta)
        return (centre[..., 0] - lateral * np.sin(heading),
                centre[..., 1] + lateral * np.cos(heading), self.radius * np.cos(theta))

    def camera_xy(self, rows, x, y):
        dx = x - self.centres[rows, 0]
        dy = y - self.centres[rows, 1]
        c, s = self.cosine[rows], self.sine[rows]
        return dx * c + dy * s, dy * c - dx * s

    def offset(self, rows, x, y, z):
        """Calibrated straight-wall offset for a point seen from a local camera frame."""
        along, left = self.camera_xy(rows, x, y)
        radial = np.hypot(left, z)
        return np.divide(self.radius * along, radial, out=np.full_like(left, np.inf), where=radial > 0)

    def angle(self, rows, x, y, z, theta):
        _, left = self.camera_xy(rows, x, y)
        angle = np.arctan2(left, z)
        delta = angle - theta
        return angle + 2 * np.pi * ((delta < -np.pi).astype(np.int8) - (delta > np.pi).astype(np.int8))

    def exposures(self, start, phase, lattice, footprint, station, theta):
        """Bracket each wall point in its own scan plane, preserving recorded gaps."""
        x, y, z = self.wall(station, theta)

        def residual(index):
            return phase[index] - self.angle(start + index, x, y, z, theta)

        # The phase depends weakly on station inside a calibrated band's reach.
        # Start near the developed angle and verify the bracket against real rows.
        right = np.clip(np.searchsorted(phase, theta), 0, len(phase) - 1)
        for _ in range(2):
            right = np.clip(np.searchsorted(phase, phase[right] - residual(right)), 0, len(phase) - 1)
        left = np.maximum(right - 1, 0)
        a, b = residual(left), residual(right)
        uncertain = ((a > 0) & (right > 0)) | ((b < 0) & (right < len(phase) - 1))
        if np.any(uncertain):
            # A bounded search uses the same ray equation if the local estimate
            # crossed a row centre or reached a band edge.
            lo = np.zeros_like(right[uncertain])
            hi = np.full_like(lo, len(phase) - 1)
            xx, yy, zz, tt = (part[uncertain] for part in (x, y, z, theta))
            while np.any(lo < hi):
                mid = (lo + hi) // 2
                angle = self.angle(start + mid, xx, yy, zz, tt)
                below = (phase[mid] < angle) & (lo < hi)
                lo, hi = np.where(below, mid + 1, lo), np.where(below, hi, mid)
            right[uncertain] = lo
            left = np.maximum(right - 1, 0)
            a, b = residual(left), residual(right)

        nearest = np.where(abs(a) <= abs(b), left, right)
        distance = np.minimum(abs(a), abs(b))
        contiguous = (lattice[right] - lattice[left] == 1) & (phase[right] - phase[left] <= footprint * (1 + 1e-8))
        centre_tolerance = 8 * np.finfo(float).eps * np.maximum(1, abs(theta))
        interpolate = contiguous & (a <= 0) & (b >= 0) & (distance > centre_tolerance)
        weight = np.divide(-a, b - a, out=np.zeros_like(a), where=interpolate)
        lower, upper = (start + np.where(interpolate, ids, nearest) for ids in (left, right))
        lower_offset = self.offset(lower, x, y, z)
        upper_offset = self.offset(upper, x, y, z)
        return lower, upper, weight, distance <= footprint / 2 + 1e-12, lower_offset, upper_offset
