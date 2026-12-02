#pragma once

#include <cmath>
#include <cstdint>

#include "ssb_core/curve_numeric.hpp"

#ifdef __CUDACC__
#define SSB_RAY_FUNCTION __host__ __device__
#else
#define SSB_RAY_FUNCTION
#endif

// Pure numeric geometry. Inputs are public measured rays and image-fitted
// corrections; this header has no scene, simulator or filesystem dependency.
namespace ssb::numeric {
struct RayResult {
  double x, q;
  double derivative[7][2];
};

template <bool Curved = false>
SSB_RAY_FUNCTION inline bool Ray(double axis, double theta, double tangent, const double* correction, int fields,
                                 double radius, double height, bool derivatives, RayResult& result,
                                 TubeAlignment tube = {}, double depth = 0., const double* heading = nullptr) {
  if (!std::isfinite(axis) || !std::isfinite(theta) || !std::isfinite(tangent)) return false;
  for (int field=0; field<fields; ++field)
    if (!std::isfinite(correction[field])) return false;
  const double dx=correction[0], dq=correction[1];
  const double ca=std::cos(correction[2]), sa=std::sin(correction[2]);
  const double cb=std::cos(correction[3]), sb=std::sin(correction[3]);
  theta+=dq/radius;
  const double sy=std::sin(theta), sz=std::cos(theta);
  const double ry=ca*sy-sa*sz, rz=sa*sy+ca*sz;
  const double raw_vx=cb*tangent+sb*rz, raw_vy=ry, vz=-sb*tangent+cb*rz;
  double cy = fields == 7 ? std::cos(correction[6]) : 1.;
  double syaw = fields == 7 ? std::sin(correction[6]) : 0.;
  const double lateral=fields>=6 ? correction[4] : 0.;
  const double vertical=fields>=6 ? correction[5] : fields==5 ? correction[4] : 0.;
  const double station = axis + dx;
  double bx = 1., by = 0., support_x = height * sb * ca, support_y = -height * sa;
  TubeFrame camera{};
  if constexpr (Curved) {
    if (station != tube.Clamp(station)) return false;
    camera = tube.At(station);
    if (heading) {
      const double c = std::cos(*heading), s = std::sin(*heading);
      bx = c * camera.cosine + s * camera.sine;
      by = s * camera.cosine - c * camera.sine;
      const double ctotal = bx * cy - by * syaw;
      syaw = by * cy + bx * syaw;
      cy = ctotal;
      const double x = bx * support_x - by * support_y;
      support_y = by * support_x + bx * support_y;
      support_x = x;
    }
  }
  const double vx = cy * raw_vx - syaw * raw_vy, vy = syaw * raw_vx + cy * raw_vy;
  const double oy = lateral + support_y;
  const double oz=vertical+height*(cb*ca-1.);
  const double aa=vy*vy+vz*vz, bb=2.*(oy*vy+oz*vz);
  const double surface_radius = radius + depth;
  const double cc = oy * oy + oz * oz - surface_radius * surface_radius, discriminant = bb * bb - 4. * aa * cc;
  if (!(aa>0.) || !(discriminant>0.)) return false;
  double length = (-bb + std::sqrt(discriminant)) / (2. * aa);
  double py = oy + length * vy, pz = oz + length * vz;
  TubeHit hit{};
  if constexpr (Curved) {
    if (!IntersectTube(tube, camera, station, surface_radius, support_x, oy, oz, vx, vy, vz, length, hit))
      return false;
    length = hit.length;
    py = hit.left;
    pz = hit.z;
    result.x = hit.station;
  } else {
    result.x = station + support_x + length * vx;
  }
  result.q=radius*std::atan2(py,pz);
  if (!std::isfinite(result.x) || !std::isfinite(result.q)) return false;
  if (!derivatives) return true;
  const double along = Curved ? hit.relative_cosine * vx + hit.relative_sine * vy : vx;
  const double across = Curved ? hit.relative_cosine * vy - hit.relative_sine * vx : vy;
  const double slope = py * across + pz * vz, radial = py * py + pz * pz;
  if constexpr (Curved) {
    if (!(std::fabs(slope) >= 1e-9)) return false;
  }
  for (int field=0; field<fields; ++field) {
    double dox=0., doy=0., doz=0., dvx=0., dvy=0., dvz=0.;
    switch (field) {
      case 0: dox=1.; break;
      case 1: dvx=-sb*ry/radius; dvy=rz/radius; dvz=-cb*ry/radius; break;
      case 2:
        dox=-height*sb*sa; doy=-height*ca; doz=-height*cb*sa;
        dvx=sb*ry; dvy=-rz; dvz=cb*ry;
        break;
      case 3: dox=height*cb*ca; doz=-height*sb*ca; dvx=vz; dvz=-raw_vx; break;
      case 4: if (fields>=6) doy=1.; else doz=1.; break;
      case 5: doz=1.; break;
      case 6: dvx=-vy; dvy=vx; break;
    }
    if ((fields == 7 || heading) && field != 6) {
      const double x=cy*dvx-syaw*dvy;
      dvy=syaw*dvx+cy*dvy;
      dvx=x;
    }
    if constexpr (Curved) {
      if (heading && (field == 2 || field == 3)) {
        const double x = bx * dox - by * doy;
        doy = by * dox + bx * doy;
        dox = x;
      }
      if (field == 0 && heading) {
        // The absolute measured heading is fixed as the fitted station changes.
        dox -= camera.curvature * lateral;
      } else if (field == 0) {
        dox -= camera.curvature * oy;
        doy += camera.curvature * height * sb * ca;
        dvx -= camera.curvature * vy;
        dvy += camera.curvature * vx;
      }
    }
    const double du = dox + length * dvx, dv = doy + length * dvy, dw = doz + length * dvz;
    const double d_along = Curved ? hit.relative_cosine * du + hit.relative_sine * dv : du;
    const double d_across = Curved ? hit.relative_cosine * dv - hit.relative_sine * du : dv;
    const double dl = -(py * d_across + pz * dw) / slope;
    const double dpy = Curved ? d_across + dl * across : doy + dl * vy + length * dvy;
    const double dpz = Curved ? dw + dl * vz : doz + dl * vz + length * dvz;
    result.derivative[field][0] =
        Curved ? (d_along + dl * along) / (1. - hit.curvature * py) : dox + dl * vx + length * dvx;
    result.derivative[field][1]=radius*(pz*dpy-py*dpz)/radial;
    if (!std::isfinite(result.derivative[field][0]) ||
        !std::isfinite(result.derivative[field][1])) return false;
  }
  return true;
}

// Each block follows one side/field of the existing fixed CSR pattern. A group
// combines native pixels only when their spline rows are exactly identical.
struct JacobianBlock {
  double sign;
  int side, field, groups;
  uint32_t masks[4];
  const double* basis;
  const int64_t* inverse;
  const double* parameter_basis;
};

template <bool Curved = false>
SSB_RAY_FUNCTION inline bool DifferenceRow(int64_t row, int fields, double radius, double height,
                                           const double* const* axes, const double* const* phases,
                                           const double* const* tangents, const double* const* weights,
                                           const double* const* corrections, double* output, TubeAlignment tube = {},
                                           const double* const* headings = nullptr) {
  double points[2][2]={{0.,0.},{0.,0.}};
  for (int side=0; side<2; ++side) {
    for (int native=0; native<4; ++native) {
      const int64_t index=4*row+native;
      RayResult ray;
      const double weight=weights[side][index];
      if (!std::isfinite(weight) ||
          !Ray<Curved>(axes[side][index], phases[side][index], tangents[side][index],
                       corrections[side] + fields * index, fields, radius, height, false, ray, tube, 0.,
                       headings && headings[side] ? headings[side] + index : nullptr))
        return false;
      points[side][0]+=ray.x*weight;
      points[side][1]+=ray.q*weight;
    }
  }
  for (int direction=0; direction<2; ++direction) {
    output[2*row+direction]=points[1][direction]-points[0][direction];
    if (!std::isfinite(output[2*row+direction])) return false;
  }
  return true;
}

template <bool Curved = false>
SSB_RAY_FUNCTION inline bool JacobianRow(int64_t row, int fields, double radius, double height,
                                         const double* const* axes, const double* const* phases,
                                         const double* const* tangents, const double* const* weights,
                                         const double* const* corrections, const int64_t* starts,
                                         const JacobianBlock* blocks, int block_count, const int64_t* scale_positions,
                                         const double* scale_derivative, const double* current, const double* pitch,
                                         double* output, TubeAlignment tube = {},
                                         const double* const* headings = nullptr) {
  const int64_t begin=starts[row], width=starts[row+1]-begin;
  if (begin<0 || width<=0 || !std::isfinite(current[2*row]) ||
      !std::isfinite(current[2*row+1])) return false;
  for (int64_t entry=0; entry<2*width; ++entry) output[2*begin+entry]=0.;
  RayResult rays[2][4];
  for (int side=0; side<2; ++side) {
    for (int native=0; native<4; ++native) {
      const int64_t index=4*row+native;
      if (!std::isfinite(weights[side][index]) ||
          !Ray<Curved>(axes[side][index], phases[side][index], tangents[side][index],
                       corrections[side] + fields * index, fields, radius, height, true, rays[side][native], tube, 0.,
                       headings && headings[side] ? headings[side] + index : nullptr))
        return false;
    }
  }
  const double multiplier[2]={current[2*row]/pitch[0],current[2*row+1]/pitch[1]};
  for (int block_index=0; block_index<block_count; ++block_index) {
    const auto& block=blocks[block_index];
    for (int group=0; group<block.groups; ++group) {
      double derivative[2]={0.,0.};
      for (int native=0; native<4; ++native) {
        if (!(block.masks[group] & (1U<<native))) continue;
        for (int direction=0; direction<2; ++direction)
          derivative[direction]+=rays[block.side][native].derivative[block.field][direction]*
                                 weights[block.side][4*row+native];
      }
      for (int direction=0; direction<2; ++direction) {
        const double value=derivative[direction]*(block.sign*multiplier[direction]);
        for (int spline=0; spline<4; ++spline) {
          const int64_t index=(row*block.groups+group)*4+spline;
          const int64_t position=block.inverse[index]-begin;
          const double basis=block.basis[index];
          if (position<0 || position>=width || !std::isfinite(basis)) return false;
          output[2*begin+direction*width+position]+=value*basis;
        }
      }
    }
  }
  if (scale_positions) {
    const int64_t position=scale_positions[row]-begin;
    if (position<0 || position>=width || !std::isfinite(scale_derivative[row])) return false;
    output[2*begin+position]=scale_derivative[row]*multiplier[0];
  }
  for (int64_t entry=0; entry<2*width; ++entry)
    if (!std::isfinite(output[2*begin+entry])) return false;
  return true;
}
}  // namespace ssb::numeric

#undef SSB_RAY_FUNCTION
