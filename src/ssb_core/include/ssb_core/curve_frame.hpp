#pragma once
#include <cmath>

#ifdef __CUDACC__
#define SSB_CURVE_HD __host__ __device__
#else
#define SSB_CURVE_HD
#endif

namespace ssb {
struct CurveFrame {
  double x, y, heading, curvature;
};

// An evenly spaced table expressed in the source lining's longitudinal coordinate.
struct CurveFrames {
  const CurveFrame* frames;
  int count;
  double first, step;

  SSB_CURVE_HD CurveFrame At(double station) const {
    const double index = fmax(0., fmin(count - 1., (station - first) / step));
    const int left = static_cast<int>(fmin(count - 2., index));
    const double t = index - left;
    const auto a = frames[left], b = frames[left + 1];
    return {a.x + t * (b.x - a.x), a.y + t * (b.y - a.y), a.heading + t * (b.heading - a.heading),
            a.curvature + t * (b.curvature - a.curvature)};
  }

  SSB_CURVE_HD double Project(double x, double y, double& lateral) const {
    int low = 0, high = count - 1;
    while (high - low > 1) {
      const int mid = (low + high) / 2;
      if (frames[mid].x < x)
        low = mid;
      else
        high = mid;
    }
    double station = first + step * (low + (x - frames[low].x) / (frames[high].x - frames[low].x));
    for (int iteration = 0; iteration < 4; ++iteration) {
      const auto f = At(station);
      const double c = cos(f.heading), s = sin(f.heading);
      lateral = -(x - f.x) * s + (y - f.y) * c;
      station += ((x - f.x) * c + (y - f.y) * s) / (1. - f.curvature * lateral);
      station = fmax(first, fmin(first + (count - 1) * step, station));
    }
    const auto f = At(station);
    lateral = -(x - f.x) * sin(f.heading) + (y - f.y) * cos(f.heading);
    return station;
  }
};
}  // namespace ssb

#undef SSB_CURVE_HD
