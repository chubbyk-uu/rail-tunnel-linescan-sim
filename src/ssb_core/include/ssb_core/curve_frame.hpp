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
  double cosine, sine;
};

// An evenly spaced table expressed in the source lining's longitudinal coordinate.
struct CurveFrames {
  const CurveFrame* frames;
  int count;
  double first, step, inverse_step;

  SSB_CURVE_HD CurveFrame At(double station) const {
    const double index = fmax(0., fmin(count - 1., (station - first) * inverse_step));
    const int left = static_cast<int>(fmin(count - 2., index));
    const double t = index - left;
    const auto a = frames[left], b = frames[left + 1];
    const double offset = t * (b.heading - a.heading);
    const double heading = a.heading + offset;
    double c, s;
    if (fabs(offset) <= .002) {
      // Rotate the precomputed basis by the within-cell heading change. At
      // .002 rad the omitted term in either expansion is below 1e-19.
      const double z = offset * offset;
      const double dc = 1. + z * (-.5 + z / 24.);
      const double ds = offset * (1. + z * (-1. / 6. + z / 120.));
      c = a.cosine * dc - a.sine * ds;
      s = a.sine * dc + a.cosine * ds;
    } else {
      c = cos(heading);
      s = sin(heading);
    }
    return {a.x + t * (b.x - a.x), a.y + t * (b.y - a.y), heading, a.curvature + t * (b.curvature - a.curvature), c, s};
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
    const double station = first + step * (low + (x - frames[low].x) / (frames[high].x - frames[low].x));
    bool converged;
    return Refine(x, y, lateral, station, At(station), converged);
  }

  SSB_CURVE_HD double ProjectNear(double x, double y, double& lateral, double camera_station,
                                  CurveFrame camera_frame) const {
    bool converged;
    const double station = Refine(x, y, lateral, camera_station, camera_frame, converged);
    return converged ? station : Project(x, y, lateral);
  }

 private:
  SSB_CURVE_HD double Refine(double x, double y, double& lateral, double station, CurveFrame frame,
                             bool& converged) const {
    const double last = first + (count - 1) * step;
    for (int iteration = 0; iteration < 4; ++iteration) {
      const double c = frame.cosine, s = frame.sine;
      const double dx = x - frame.x, dy = y - frame.y;
      lateral = -dx * s + dy * c;
      const double correction = (dx * c + dy * s) / (1. - frame.curvature * lateral);
      if (fabs(correction) < 1e-11 && station >= first && station <= last) {
        converged = true;
        return station;
      }
      station = fmax(first, fmin(last, station + correction));
      frame = At(station);
    }
    converged = false;
    lateral = -(x - frame.x) * frame.sine + (y - frame.y) * frame.cosine;
    return station;
  }
};
}  // namespace ssb

#undef SSB_CURVE_HD
