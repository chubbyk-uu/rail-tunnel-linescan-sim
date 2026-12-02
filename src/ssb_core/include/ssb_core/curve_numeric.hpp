#pragma once

#include <cmath>

#ifdef __CUDACC__
#define SSB_TUBE __host__ __device__
#else
#define SSB_TUBE
#endif

namespace ssb::numeric {
struct TubeKnot {
  double station, x, y, heading, curvature, cosine, sine;
};
static_assert(sizeof(TubeKnot) == 7 * sizeof(double));

struct TubeFrame {
  double x, y, curvature, cosine, sine;
};

struct TubeAlignment {
  const TubeKnot* knots = nullptr;
  int size = 0;
  double inverse_step = 0.;

  SSB_TUBE double Clamp(double station) const {
    return std::fmax(knots[0].station, std::fmin(knots[size - 1].station, station));
  }

  SSB_TUBE TubeFrame At(double station) const {
    int lo = 0;
    if (inverse_step > 0.) {
      lo = static_cast<int>((station - knots[0].station) * inverse_step);
      if (lo > size - 2) lo = size - 2;
      if (lo > 0 && station < knots[lo].station) --lo;
      if (lo + 2 < size && station >= knots[lo + 1].station) ++lo;
    } else {
      int hi = size - 1;
      while (lo + 1 < hi) {
        const int mid = (lo + hi) / 2;
        if (station < knots[mid].station)
          hi = mid;
        else
          lo = mid;
      }
    }
    const auto a = knots[lo], b = knots[lo + 1];
    const double span = b.station - a.station, d = station - a.station, u = d / span;
    const double curvature = a.curvature + u * (b.curvature - a.curvature);
    const double heading = a.heading + .5 * d * (a.curvature + curvature);
    // Centreline Hermite interpolation with the public unit tangents. Heading
    // and curvature still use the exact piecewise curvature law.
    const double delta = u * u * (3. - 2. * u);
    const double k0 = d * (1. - u) * (1. - u), k1 = -d * u * (1. - u);
    return {a.x + delta * (b.x - a.x) + k0 * a.cosine + k1 * b.cosine,
            a.y + delta * (b.y - a.y) + k0 * a.sine + k1 * b.sine, curvature, std::cos(heading), std::sin(heading)};
  }
};

inline double UniformTubeInverseStep(const TubeKnot* knots, int size) {
  const double step = (knots[size - 1].station - knots[0].station) / (size - 1);
  for (int i = 1; i < size - 1; ++i)
    if (std::fabs((knots[i].station - knots[0].station) - i * step) > step * 1e-8) return 0.;
  return 1. / step;
}

struct TubeHit {
  double station, length, left, z, curvature, relative_cosine, relative_sine;
};

// The search variables are physical ray distance (in units of the supplied
// direction) and the station of the normal cross-section at the hit.
SSB_TUBE inline bool IntersectTube(TubeAlignment tube, TubeFrame camera, double axis, double radius, double ox,
                                   double oy, double oz, double dx, double dy, double dz, double seed_length,
                                   TubeHit& hit) {
  const double px = camera.x + camera.cosine * ox - camera.sine * oy;
  const double py = camera.y + camera.sine * ox + camera.cosine * oy;
  const double vx = camera.cosine * dx - camera.sine * dy;
  const double vy = camera.sine * dx + camera.cosine * dy;
  double distance = seed_length, station = tube.Clamp(axis + ox + distance * dx);
  for (int i = 0; i < 8; ++i) {
    const auto frame = tube.At(station);
    const double x = px + distance * vx - frame.x, y = py + distance * vy - frame.y;
    const double z = oz + distance * dz, axial = x * frame.cosine + y * frame.sine;
    const double left = y * frame.cosine - x * frame.sine;
    const double radial_error = left * left + z * z - radius * radius;
    if (std::fabs(axial) < 1e-11 && std::fabs(radial_error) < 1e-10) {
      hit = {station,
             distance,
             left,
             z,
             frame.curvature,
             camera.cosine * frame.cosine + camera.sine * frame.sine,
             camera.cosine * frame.sine - camera.sine * frame.cosine};
      return distance > 0.;
    }
    const double axial_s = frame.curvature * left - 1.;
    const double axial_t = vx * frame.cosine + vy * frame.sine;
    const double radial_s = -2. * left * frame.curvature * axial;
    const double radial_t = 2. * (left * (vy * frame.cosine - vx * frame.sine) + z * dz);
    const double determinant = axial_s * radial_t - axial_t * radial_s;
    if (!(std::fabs(determinant) >= 1e-9)) return false;
    station = tube.Clamp(station + (axial_t * radial_error - radial_t * axial) / determinant);
    distance += (radial_s * axial - axial_s * radial_error) / determinant;
  }
  return false;
}
}  // namespace ssb::numeric

#undef SSB_TUBE
