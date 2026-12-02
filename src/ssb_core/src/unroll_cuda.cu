// Public-image reconstruction only. No renderer, scene or truth dependencies.
#include <cuda_runtime.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>

#include "ssb_core/curve_numeric.hpp"

namespace {
constexpr size_t kBudget = 256ull << 20;
constexpr int kMaxPixels = 1 << 20;
constexpr int kCurveCacheSlots = 12;
constexpr size_t kCurveSlotBytes = 12ull << 20;
thread_local std::string last_error;

void checked(cudaError_t status) {
  if (status != cudaSuccess) throw std::runtime_error(cudaGetErrorString(status));
}
template<class Function> int guarded(Function function) {
  try { function(); last_error.clear(); return 0; }
  catch (const std::exception& error) { last_error = error.what(); return -1; }
}

struct Row {
  int lower, upper;
  double weight;
  int supported, reserved;
};
static_assert(sizeof(Row) == 24);

struct Buffer {
  void* pointer = nullptr;
  size_t capacity = 0;
  ~Buffer() { if (pointer) cudaFree(pointer); }
  void clear() {
    if (pointer) checked(cudaFree(pointer));
    pointer = nullptr;
    capacity = 0;
  }
  void grow(size_t size) {
    if (size <= capacity) return;
    clear();
    checked(cudaMalloc(&pointer, size)); capacity = size;
  }
  template<class T> T* as() { return static_cast<T*>(pointer); }
  void upload(const void* data, size_t size) {
    grow(size); checked(cudaMemcpy(pointer, data, size, cudaMemcpyHostToDevice));
  }
};

struct CurveWindow {
  Buffer storage;
  int rows = 0;
};

struct Context {
  int width, rows = 0, columns = 0;
  std::string device;
  size_t peak = 0;
  Buffer native_offsets, output_offsets, geometry_valid, flat_offset, flat_gain, flat_valid;
  Buffer pixels, axes, row_sources, xs;
  Buffer image, count, source, best;
  Buffer global_rays, global_qs, global_depth;
  Buffer tube_knots, inverse_seeds;
  std::array<CurveWindow, kCurveCacheSlots> curve_windows;
  int tube_size = 0;
  double tube_inverse_step = 0.;
  Buffer runner_image, runner_score, runner_source;
  bool fusion = false;
  double fusion_gain = 1., feather_columns = 0.;
  size_t fusion_capacity() const {
    return runner_image.capacity+runner_score.capacity+runner_source.capacity;
  }
  bool use_depth = false;
  size_t curve_capacity() const {
    size_t total = 0;
    for (const auto& window : curve_windows) total += window.storage.capacity;
    return total;
  }
  void reserve_begin(size_t n, size_t columns) {
    size_t total = fusion_capacity() + native_offsets.capacity + output_offsets.capacity + geometry_valid.capacity +
                   flat_offset.capacity + flat_gain.capacity + flat_valid.capacity + pixels.capacity + axes.capacity +
                   row_sources.capacity + global_rays.capacity + global_qs.capacity + global_depth.capacity +
                   tube_knots.capacity + inverse_seeds.capacity + curve_capacity();
    total += std::max(xs.capacity, columns*sizeof(double))+
             std::max(image.capacity, n*sizeof(float))+
             std::max(count.capacity, n*sizeof(uint16_t))+
             std::max(source.capacity, n*sizeof(int16_t))+
             std::max(best.capacity, n*sizeof(float));
    if (total > kBudget) throw std::runtime_error("CUDA unroll allocation exceeds 256 MiB");
  }
  void reserve_check(size_t pixels_bytes, size_t axes_bytes, size_t row_bytes, size_t rays_bytes = 0,
                     size_t qs_bytes = 0, size_t seed_bytes = 0) {
    size_t total = fusion_capacity() + native_offsets.capacity + output_offsets.capacity + geometry_valid.capacity +
                   flat_offset.capacity + flat_gain.capacity + flat_valid.capacity + xs.capacity + image.capacity +
                   count.capacity + source.capacity + best.capacity + global_depth.capacity + tube_knots.capacity +
                   curve_capacity();
    total += std::max(pixels.capacity, pixels_bytes) + std::max(axes.capacity, axes_bytes) +
             std::max(row_sources.capacity, row_bytes) + std::max(global_rays.capacity, rays_bytes) +
             std::max(global_qs.capacity, qs_bytes) + std::max(inverse_seeds.capacity, seed_bytes);
    if (total > kBudget) throw std::runtime_error("CUDA unroll allocation exceeds 256 MiB");
  }
  size_t allocated() {
    size_t total = curve_capacity();
    for (auto* b : {&native_offsets, &output_offsets, &geometry_valid, &flat_offset,  &flat_gain,    &flat_valid,
                    &pixels,         &axes,           &row_sources,    &xs,           &image,        &count,
                    &source,         &best,           &global_rays,    &global_qs,    &global_depth, &runner_image,
                    &runner_score,   &runner_source,  &tube_knots,     &inverse_seeds})
      total += b->capacity;
    return total;
  }
  void account() {
    const size_t total = allocated();
    peak = std::max(peak, total);
    if (total > kBudget) throw std::runtime_error("CUDA unroll allocation exceeds 256 MiB");
  }
};

__device__ double inverse_column(double x, const double* offsets, int width) {
  if (x <= offsets[0]) return 0.;
  if (x >= offsets[width-1]) return width-1.;
  int left = 0, right = width-1;
  while (right-left > 1) {
    const int mid = (left+right)/2;
    if (offsets[mid] <= x) left = mid; else right = mid;
  }
  // Same linear inverse convention as np.interp; no approximate lookup table.
  const double slope = 1./(offsets[right]-offsets[left]);
  return slope*(x-offsets[left])+left;
}

struct Flat { const float* offset; const float* gain; const uint8_t* valid; };
// Same float32 formula as ssb_tools.native_rows.correct; fmad is disabled for this library.
__device__ float corrected(uint8_t raw, int column, const Flat& flat, bool* ok) {
  *ok = flat.valid[column] && raw != 255;
  return (static_cast<float>(raw)-flat.offset[column])*flat.gain[column];
}

struct Sample {
  float value;
  double column;
  bool valid;
  bool near_boundary;
};
template <bool check_boundary = false>
__device__ Sample along_offset(int row, double delta, const uint8_t* pixels, const double* native, const double* output,
                               const uint8_t* geometry, const Flat& flat, int width) {
  const double column = inverse_column(delta, native, width);
  const int left = static_cast<int>(floor(column));
  const int right = min(left+1, width-1);
  const float weight = static_cast<float>(column-left);
  bool ok_a, ok_b;
  const float a = corrected(pixels[static_cast<size_t>(row)*width+left], left, flat, &ok_a);
  const float b = corrected(pixels[static_cast<size_t>(row)*width+right], right, flat, &ok_b);
  const double corrected = inverse_column(delta, output, width);
  const int c0 = static_cast<int>(floor(corrected));
  const int c1 = min(c0+1, width-1);
  const bool valid = delta >= native[0] && delta <= native[width-1] &&
      delta >= output[0] && delta <= output[width-1] &&
      geometry[c0] && geometry[c1] && ok_a && ok_b;
  // The inverse guess can round to the other side of a column boundary.
  // Recover the reference bracket before deciding support in that case.
  const bool near_boundary =
      check_boundary && (fabs(delta - native[left]) < 1e-8 || fabs(delta - native[right]) < 1e-8 ||
                         fabs(delta - output[c0]) < 1e-8 || fabs(delta - output[c1]) < 1e-8);
  return {a * (1.f - weight) + b * weight, column, valid, near_boundary};
}

__device__ Sample along(int row, double x, const uint8_t* pixels, const double* axes, const double* native,
                        const double* output, const uint8_t* geometry, const Flat& flat, int width) {
  return along_offset(row, x - axes[row], pixels, native, output, geometry, flat, width);
}

__global__ void initialize(float* image, uint16_t* count, int16_t* source,
                           float* best, int pixels) {
  const int i = blockIdx.x*blockDim.x+threadIdx.x;
  if (i >= pixels) return;
  image[i] = nanf(""); count[i] = 0; source[i] = -1; best[i] = -INFINITY;
}

__global__ void initialize_runner(float* image, float* score, int16_t* source, int pixels) {
  int i = blockIdx.x*blockDim.x+threadIdx.x;
  if (i >= pixels) return;
  image[i] = nanf(""); score[i] = -INFINITY; source[i] = -1;
}

__global__ void feather(float* image, const float* best, const int16_t* source,
    const float* runner_image, const float* runner_score, const int16_t* runner_source,
    int pixels, double width_columns) {
  int i = blockIdx.x*blockDim.x+threadIdx.x;
  if (i >= pixels || runner_source[i] < 0 || abs(source[i]-runner_source[i]) != 1) return;
  double difference = static_cast<double>(best[i])-runner_score[i];
  if (difference >= width_columns) return;
  double weight = .5+difference/(2.*width_columns);
  image[i] = static_cast<float>(static_cast<double>(image[i])*weight+
                               static_cast<double>(runner_image[i])*(1.-weight));
}

__global__ void sample_band(const uint8_t* pixels, const double* axes, const Row* rows,
    const double* xs, const double* native, const double* output, const uint8_t* geometry,
    Flat flat, int width, int nq, int nx, int left, int right, int band,
    float* image, uint16_t* count, int16_t* source, float* best) {
  const int i = blockIdx.x*blockDim.x+threadIdx.x;
  const int span = right-left;
  if (i >= nq*span) return;
  const int q = i/span, column = left+i%span;
  const Row row = rows[q];
  if (!row.supported) return;
  const Sample a = along(row.lower, xs[column], pixels, axes, native, output, geometry, flat, width);
  const Sample b = along(row.upper, xs[column], pixels, axes, native, output, geometry, flat, width);
  if (!a.valid || !b.valid) return;
  const int target = q*nx+column;
  ++count[target];
  const double score = fmin(a.column, width-1.-a.column);
  if (score > best[target]) {
    image[target] = static_cast<float>(static_cast<double>(a.value)*(1.-row.weight)+
                                       static_cast<double>(b.value)*row.weight);
    best[target] = static_cast<float>(score);
    source[target] = static_cast<int16_t>(band);
  }
}

struct CurveStation {
  double x, y, cosine, sine;
};
struct CurveAngle {
  double phase, lateral, height;
};
struct CurveRow {
  CurveStation camera;
  double phase, phase_cosine, phase_sine;
  int64_t lattice;
};
static_assert(sizeof(CurveStation) == 32 && sizeof(CurveAngle) == 24 && sizeof(CurveRow) == 64);

__device__ double2 camera_xy(const CurveRow& ray, double x, double y) {
  const double dx = x - ray.camera.x, dy = y - ray.camera.y;
  return {dx * ray.camera.cosine + dy * ray.camera.sine, dy * ray.camera.cosine - dx * ray.camera.sine};
}

__device__ double curve_phase_residual(const CurveRow& ray, double lateral, double height) {
  const double angle = atan2(lateral, height);
  return ray.phase - angle;
}

struct CurveQuery {
  Row row;
  double lower_offset, upper_offset, snapped_phase;
};

__device__ bool curve_phase_below(const CurveRow& row, double x, double y, double z) {
  return z * row.phase_sine - camera_xy(row, x, y).y * row.phase_cosine < 0.;
}

__device__ bool curve_rows(const CurveRow* rows, int nrows, double x, double y, CurveAngle angle, double radius,
                           double footprint, CurveQuery& result) {
  int lower = 0, upper = nrows - 1;
  if (nrows > 1 && rows[nrows - 1].phase - rows[0].phase > 1e-10) {
    const double origin = rows[0].phase;
    const double rate = (nrows - 1) / (rows[nrows - 1].phase - origin);
    const int near = static_cast<int>(fmax(0., fmin(nrows - 1., (angle.phase - origin) * rate)));
    const double drift = angle.height * (camera_xy(rows[near], x, y).y - angle.lateral) / (radius * radius);
    const double prediction = 1. + (angle.phase + drift - origin) * rate;
    const int candidate = static_cast<int>(fmax(0., fmin(nrows - 1., prediction)));
    // The exposure grid supplies a seed only. Missing rows or variable phase
    // advance still use a verified bracket and the same bounded search.
    if (curve_phase_below(rows[candidate], x, y, angle.height))
      lower = min(candidate + 1, nrows - 1);
    else if (candidate == 0 || curve_phase_below(rows[candidate - 1], x, y, angle.height))
      lower = upper = candidate;
    else
      upper = candidate - 1;
  }
  while (lower < upper) {
    const int mid = (lower + upper) / 2;
    if (curve_phase_below(rows[mid], x, y, angle.height))
      lower = mid + 1;
    else
      upper = mid;
  }
  upper = lower;
  lower = max(0, upper - 1);
  auto a_xy = camera_xy(rows[lower], x, y);
  auto b_xy = camera_xy(rows[upper], x, y);
  const double da = curve_phase_residual(rows[lower], a_xy.y, angle.height);
  const double db = curve_phase_residual(rows[upper], b_xy.y, angle.height);
  const double distance = fmin(fabs(da), fabs(db));
  const double epsilon = 8. * 2.220446049250313e-16 * fmax(1., fabs(angle.phase));
  const bool interp = da <= 0. && db >= 0. && distance > epsilon && rows[upper].lattice - rows[lower].lattice == 1 &&
                      rows[upper].phase - rows[lower].phase <= footprint * (1. + 1e-8);
  const double weight = interp ? -da / (db - da) : 0.;
  if (!interp) {
    if (fabs(da) <= fabs(db)) {
      upper = lower;
      b_xy = a_xy;
    } else {
      lower = upper;
      a_xy = b_xy;
    }
  }
  const double radial_a = hypot(a_xy.y, angle.height), radial_b = hypot(b_xy.y, angle.height);
  if (!(radial_a > 0. && radial_b > 0.)) return false;
  const double phase = fabs(da) <= fabs(db) ? rows[lower].phase - da : rows[upper].phase - db;
  result = {{lower, upper, weight, distance <= footprint / 2 + 1e-12, 0},
            radius * a_xy.x / radial_a,
            radius * b_xy.x / radial_b,
            phase};
  return true;
}

__global__ void curved_band(const uint8_t* pixels, const CurveRow* rows, int nrows, const CurveStation* stations,
                            const CurveAngle* angles, double radius, double footprint, const double* native,
                            const double* output, const uint8_t* geometry, Flat flat, int width, int nq, int nx,
                            int left, int right, int band, float* image, uint16_t* count, int16_t* source,
                            float* best) {
  const int i = blockIdx.x * blockDim.x + threadIdx.x;
  const int span = right - left;
  if (i >= nq * span) return;
  const int q = i / span, col = left + i % span;
  const auto wall = stations[col];
  const auto angle = angles[q];
  const double x = wall.x - angle.lateral * wall.sine, y = wall.y + angle.lateral * wall.cosine;
  CurveQuery query;
  if (!curve_rows(rows, nrows, x, y, angle, radius, footprint, query) || !query.row.supported) return;
  const auto a = along_offset(query.row.lower, query.lower_offset, pixels, native, output, geometry, flat, width);
  const auto b = along_offset(query.row.upper, query.upper_offset, pixels, native, output, geometry, flat, width);
  if (!a.valid || !b.valid) return;
  const int target = q * nx + col;
  ++count[target];
  const double score = fmin(a.column, width - 1. - a.column);
  if (score > best[target]) {
    image[target] = static_cast<float>(static_cast<double>(a.value) * (1. - query.row.weight) +
                                       static_cast<double>(b.value) * query.row.weight);
    best[target] = static_cast<float>(score);
    source[target] = static_cast<int16_t>(band);
  }
}

// Pose corrections are evaluated once per recorded encoder row on the CPU.
// These vectors represent the same Ry(pitch) Rx(roll) cylinder rays as D3;
// neither actual vehicle poses nor renderer geometry are accepted by this ABI.
struct GlobalRay {
  double axis, phase, ox, oy, oz, tx, ty, tz, rx, ry, rz;
  int64_t lattice;
};
static_assert(sizeof(GlobalRay) == 96);
struct CurvedFittedRay {
  GlobalRay ray;
  CurveStation camera;
};
static_assert(sizeof(CurvedFittedRay) == 128);

__device__ Row global_rows(const GlobalRay* rays, int n, double phase, double footprint) {
  int a = 0, b = n;
  while (a < b) {
    int mid = (a+b)/2;
    if (rays[mid].phase < phase) a = mid+1; else b = mid;
  }
  int left = max(0, a-1), right = min(a, n-1);
  double gap = rays[right].phase-rays[left].phase;
  bool interpolate = rays[right].lattice-rays[left].lattice == 1 &&
      gap <= footprint*(1.+1e-8) && gap > 0. &&
      phase >= rays[left].phase && phase <= rays[right].phase;
  double dl = fabs(phase-rays[left].phase), dr = fabs(phase-rays[right].phase);
  int nearest = dl <= dr ? left : right;
  // Same machine-roundoff centre canonicalization as BandSampler.row_sources.
  if (fmin(dl, dr) <= 8.*2.220446049250313e-16*fmax(1., fabs(phase)))
    interpolate = false;
  return {interpolate ? left : nearest, interpolate ? right : nearest,
          interpolate ? fmin(1., fmax(0., (phase-rays[left].phase)/gap)) : 0.,
          fmin(dl, dr) <= footprint/2.+1e-12, 0};
}

__device__ double3 global_direction(const GlobalRay& r, double tangent, double angular_offset) {
  // Rotate inside the recorded row's finite angular footprint, around the
  // fitted scan axis (r.tx, 0, r.tz). This changes neither pose nor source row.
  double rx = r.rx, ry = r.ry, rz = r.rz;
  if (angular_offset != 0.) {
    double cs = cos(angular_offset), sn = sin(angular_offset);
    rx = cs*r.rx+sn*(r.tz*r.ry-r.ty*r.rz);
    ry = cs*r.ry+sn*(r.tx*r.rz-r.tz*r.rx);
    rz = cs*r.rz+sn*(r.ty*r.rx-r.tx*r.ry);
  }
  return {r.tx * tangent + rx, r.ty * tangent + ry, r.tz * tangent + rz};
}

__device__ double2 global_hit(const GlobalRay& r, double x, double radius, double angular_offset = 0.,
                              double depth = 0.) {
  const auto ray = global_direction(r, (x - r.axis) / radius, angular_offset);
  const double vx = ray.x, vy = ray.y, vz = ray.z;
  double aa = vy*vy+vz*vz, bb = 2.*(r.oy*vy+r.oz*vz);
  double surface_radius = radius+depth;
  double cc = r.oy*r.oy+r.oz*r.oz-surface_radius*surface_radius;
  double length = (-bb+sqrt(bb*bb-4.*aa*cc))/(2.*aa);
  return make_double2(r.ox+length*vx,
                     radius*atan2(r.oy+length*vy, r.oz+length*vz));
}

__device__ bool global_curve_hit(const CurvedFittedRay& row, ssb::numeric::TubeAlignment tube, double offset,
                                 double radius, double depth, double phase_offset, double2& point) {
  const auto& r = row.ray;
  const auto ray = global_direction(r, offset / radius, phase_offset);
  const double a = ray.y * ray.y + ray.z * ray.z, b = r.oy * ray.y + r.oz * ray.z;
  const double surface = radius + depth;
  const double disc = b * b - a * (r.oy * r.oy + r.oz * r.oz - surface * surface);
  if (!(a > 0. && disc > 0.)) return false;
  const double length = (sqrt(disc) - b) / a;
  ssb::numeric::TubeHit hit;
  const auto& frame = row.camera;
  const ssb::numeric::TubeFrame camera{frame.x, frame.y, 0., frame.cosine, frame.sine};
  if (!ssb::numeric::IntersectTube(tube, camera, r.axis, surface, r.ox, r.oy, r.oz, ray.x, ray.y, ray.z, length, hit))
    return false;
  point = {hit.station, radius * atan2(hit.left, hit.z)};
  return true;
}

__device__ bool global_curve_forward(const CurveRow* nominal, const CurvedFittedRay* fitted, int nrows,
                                     ssb::numeric::TubeAlignment tube, double station, double q, double radius,
                                     double footprint, double depth, CurveQuery& source, double2& projected) {
  if (!isfinite(station) || !isfinite(q) || station != tube.Clamp(station)) return false;
  const double theta = q / radius;
  const CurveAngle angle{theta, radius * sin(theta), radius * cos(theta)};
  const auto wall = tube.At(station);
  const double x = wall.x - angle.lateral * wall.sine, y = wall.y + angle.lateral * wall.cosine;
  if (!curve_rows(nominal, nrows, x, y, angle, radius, footprint, source)) return false;
  const auto row = source.row;
  const auto a = fitted[row.lower];
  if (row.lower == row.upper)
    return global_curve_hit(a, tube, source.lower_offset, radius, depth, source.snapped_phase - a.ray.phase, projected);
  double2 lo, hi;
  if (!global_curve_hit(a, tube, source.lower_offset, radius, depth, 0., lo) ||
      !global_curve_hit(fitted[row.upper], tube, source.upper_offset, radius, depth, 0., hi))
    return false;
  projected = {(1. - row.weight) * lo.x + row.weight * hi.x, (1. - row.weight) * lo.y + row.weight * hi.y};
  return true;
}

__device__ bool invert_curve(const CurveRow* nominal, const CurvedFittedRay* fitted, int nrows,
                             ssb::numeric::TubeAlignment tube, double target_x, double target_q, double radius,
                             double footprint, double depth, double& x, double& q, CurveQuery& query) {
  double2 point;
  for (int j = 0; j < 10; ++j) {
    if (!global_curve_forward(nominal, fitted, nrows, tube, x, q, radius, footprint, depth, query, point)) return false;
    const double ex = point.x - target_x, eq = point.y - target_q;
    x -= ex;
    q -= eq;
    if (fmax(fabs(ex), fabs(eq)) < 1e-9) break;
  }
  return global_curve_forward(nominal, fitted, nrows, tube, x, q, radius, footprint, depth, query, point) &&
         fmax(fabs(point.x - target_x), fabs(point.y - target_q)) < 1e-8;
}

constexpr int kSeedColumns = 8, kSeedRows = 4;

__host__ __device__ int seed_axis_size(int count, int step) { return (count - 2 + step) / step + 1; }

__device__ double seed_mix(double a, double b, double w) { return a + w * (b - a); }

__global__ void curve_inverse_seeds(const CurveRow* nominal, const CurvedFittedRay* fitted, int nrows,
                                    ssb::numeric::TubeAlignment tube, const double* xs, const double* qs, double radius,
                                    double footprint, int nq, int left, int right, double2* seeds) {
  const int cols = seed_axis_size(right - left, kSeedColumns);
  const int i = blockIdx.x * blockDim.x + threadIdx.x;
  if (i >= cols * seed_axis_size(nq, kSeedRows)) return;
  const double target_x = xs[min(right - 1, left + i % cols * kSeedColumns)];
  const double target_q = qs[min(nq - 1, i / cols * kSeedRows)];
  double x = target_x, q = target_q;
  CurveQuery query;
  const bool ok = invert_curve(nominal, fitted, nrows, tube, target_x, target_q, radius, footprint, 0., x, q, query);
  seeds[i] = ok ? make_double2(x - target_x, q - target_q) : make_double2(NAN, NAN);
}

__device__ double2 interpolate_seed(const double2* seeds, const double* xs, const double* qs, int col, int row,
                                    int left, int right, int nq) {
  const int cols = seed_axis_size(right - left, kSeedColumns);
  const int sx = min((col - left) / kSeedColumns, cols - 2);
  const int sq = min(row / kSeedRows, seed_axis_size(nq, kSeedRows) - 2);
  const auto idx = sq * cols + sx;
  const int c0 = left + sx * kSeedColumns, q0 = sq * kSeedRows;
  const double wx = (xs[col] - xs[c0]) / (xs[min(right - 1, c0 + kSeedColumns)] - xs[c0]);
  const double wq = (qs[row] - qs[q0]) / (qs[min(nq - 1, q0 + kSeedRows)] - qs[q0]);
  const auto a = seeds[idx], b = seeds[idx + 1], c = seeds[idx + cols], d = seeds[idx + cols + 1];
  return {seed_mix(seed_mix(a.x, b.x, wx), seed_mix(c.x, d.x, wx), wq),
          seed_mix(seed_mix(a.y, b.y, wx), seed_mix(c.y, d.y, wx), wq)};
}

__global__ void global_curved_band(const uint8_t* pixels, const CurveRow* nominal, const CurvedFittedRay* fitted,
                                   int nrows, ssb::numeric::TubeAlignment tube, const double* xs, const double* qs,
                                   double radius, double footprint, const double* native, const double* output,
                                   const uint8_t* geometry, Flat flat, int width, int nq, int nx, int left, int right,
                                   int band, const double* depths, const double2* seeds, float* image, uint16_t* count,
                                   int16_t* source, float* best) {
  const int i = blockIdx.x * blockDim.x + threadIdx.x, span = right - left;
  if (i >= nq * span) return;
  const int q_index = i / span, col = left + i % span;
  const int target = q_index * nx + col;
  // Both adjacent bands invert to the same fixed output surface point.
  const double depth = depths ? depths[target] : 0.;
  const double target_x = xs[col], target_q = qs[q_index];
  double x = target_x, q = target_q;
  CurveQuery query;
  bool ok = false;
  if (seeds && depth == 0.) {
    const auto seed = interpolate_seed(seeds, xs, qs, col, q_index, left, right, nq);
    x += seed.x;
    q += seed.y;
    for (int j = 0; j < 3; ++j) {
      double2 point;
      if (!global_curve_forward(nominal, fitted, nrows, tube, x, q, radius, footprint, depth, query, point)) break;
      const double ex = point.x - target_x, eq = point.y - target_q;
      if (fmax(fabs(ex), fabs(eq)) < 1e-10) {
        // Use the reference solve near missing exposures and angular edges.
        ok = query.row.supported && query.row.lower != query.row.upper;
        break;
      }
      x -= ex;
      q -= eq;
    }
  }
  Sample lo{}, hi{};
  if (ok) {
    lo = along_offset<true>(query.row.lower, query.lower_offset, pixels, native, output, geometry, flat, width);
    hi = along_offset<true>(query.row.upper, query.upper_offset, pixels, native, output, geometry, flat, width);
    ok = !lo.near_boundary && !hi.near_boundary;
  }
  if (!ok) {
    x = target_x;
    q = target_q;
    if (!invert_curve(nominal, fitted, nrows, tube, target_x, target_q, radius, footprint, depth, x, q, query) ||
        !query.row.supported)
      return;
    lo = along_offset(query.row.lower, query.lower_offset, pixels, native, output, geometry, flat, width);
    hi = along_offset(query.row.upper, query.upper_offset, pixels, native, output, geometry, flat, width);
  }
  if (!lo.valid || !hi.valid) return;
  ++count[target];
  const float score = static_cast<float>(fmin(lo.column, width - 1. - lo.column));
  if (score > best[target]) {
    const double w = query.row.weight;
    image[target] = static_cast<float>(static_cast<double>(lo.value) * (1. - w) + static_cast<double>(hi.value) * w);
    best[target] = score;
    source[target] = static_cast<int16_t>(band);
  }
}

__device__ double2 global_forward(const GlobalRay* rays, int n, double x, double q,
                                  double radius, double footprint, double depth, Row* row) {
  *row = global_rows(rays, n, q/radius, footprint);
  double offset = row->lower == row->upper ? q/radius-rays[row->lower].phase : 0.;
  double2 a = global_hit(rays[row->lower], x, radius, offset, depth);
  double2 b = global_hit(rays[row->upper], x, radius, offset, depth);
  return make_double2((1.-row->weight)*a.x+row->weight*b.x,
                      (1.-row->weight)*a.y+row->weight*b.y);
}

__global__ void global_band(const uint8_t* pixels, const double* axes,
    const GlobalRay* rays, int n, const double* qs, const double* xs,
    const double* native, const double* output, const uint8_t* geometry, Flat flat,
    int width, int nq, int nx, int left, int right, int band, double radius,
    double footprint, const double* depths, float* image, uint16_t* count, int16_t* source, float* best,
    float* runner_image, float* runner_score, int16_t* runner_source, double gain) {
  int i = blockIdx.x*blockDim.x+threadIdx.x, span = right-left;
  if (i >= nq*span) return;
  int q_index = i/span, column = left+i%span;
  double target_x = xs[column], target_q = qs[q_index];
  // Shared depth is evaluated at the known OUTPUT point, then held fixed
  // through inversion, exactly as the CPU's inverse_points implementation.
  double depth = depths ? depths[q_index*nx+column] : 0.;
  double x = target_x, q = target_q;
  Row row;
  for (int iteration = 0; iteration < 10; ++iteration) {
    double2 point = global_forward(rays, n, x, q, radius, footprint, depth, &row);
    double ex = point.x-target_x, eq = point.y-target_q;
    x -= ex; q -= eq;
    if (fmax(fabs(ex), fabs(eq)) < 1e-9) break;
  }
  double2 final = global_forward(rays, n, x, q, radius, footprint, depth, &row);
  if (!row.supported || !isfinite(x) || !isfinite(q) || !isfinite(final.x) || !isfinite(final.y) ||
      fmax(fabs(final.x-target_x), fabs(final.y-target_q)) >= 1e-8) return;
  Sample a = along(row.lower, x, pixels, axes, native, output, geometry, flat, width);
  Sample b = along(row.upper, x, pixels, axes, native, output, geometry, flat, width);
  if (!a.valid || !b.valid) return;
  int target = q_index*nx+column;
  ++count[target];
  float score = static_cast<float>(fmin(a.column, width-1.-a.column));
  float value = static_cast<float>(static_cast<double>(a.value)*(1.-row.weight)+
                                   static_cast<double>(b.value)*row.weight);
  if (runner_image) value = static_cast<float>(static_cast<double>(value)*gain);
  if (score > best[target]) {
    if (runner_image) {
      runner_image[target] = image[target]; runner_score[target] = best[target];
      runner_source[target] = source[target];
    }
    image[target] = value;
    best[target] = score;
    source[target] = static_cast<int16_t>(band);
  } else if (runner_image && score > runner_score[target]) {
    runner_image[target] = value; runner_score[target] = score;
    runner_source[target] = static_cast<int16_t>(band);
  }
}
}  // namespace

extern "C" {
int ssb_unroll_abi() { return 2; }
const char* ssb_unroll_error() { return last_error.c_str(); }

void* ssb_unroll_create(int width, const double* native, const double* output,
                        const uint8_t* geometry, const float* flat_offset, const float* flat_gain,
                        const uint8_t* flat_valid) {
  Context* result = nullptr;
  guarded([&] {
    if (width < 2 || width > 65536) throw std::runtime_error("invalid sensor width");
    auto context = std::make_unique<Context>(); context->width = width;
    int device; checked(cudaGetDevice(&device));
    cudaDeviceProp properties{}; checked(cudaGetDeviceProperties(&properties, device));
    context->device = properties.name;
    context->native_offsets.upload(native, width*sizeof(double));
    context->output_offsets.upload(output, width*sizeof(double));
    context->geometry_valid.upload(geometry, width);
    for (int i = 0; i < width; ++i)
      if (!std::isfinite(flat_offset[i]) || !std::isfinite(flat_gain[i])) throw std::runtime_error("nonfinite flat calibration");
    context->flat_offset.upload(flat_offset, width*sizeof(float));
    context->flat_gain.upload(flat_gain, width*sizeof(float));
    context->flat_valid.upload(flat_valid, width);
    context->account(); result = context.release();
  });
  return result;
}
void ssb_unroll_destroy(void* handle) { delete static_cast<Context*>(handle); }
const char* ssb_unroll_device(void* handle) { return static_cast<Context*>(handle)->device.c_str(); }
size_t ssb_unroll_peak_bytes(void* handle) { return static_cast<Context*>(handle)->peak; }

int ssb_unroll_begin(void* handle, int rows, int columns, const double* xs) {
  return guarded([&] {
    auto& c = *static_cast<Context*>(handle);
    if (rows <= 0 || columns <= 0 || static_cast<int64_t>(rows)*columns > kMaxPixels)
      throw std::runtime_error("invalid CUDA tile dimensions");
    c.rows = rows; c.columns = columns;
    c.use_depth = false; c.fusion = false;
    const size_t n = static_cast<size_t>(rows)*columns;
    c.reserve_begin(n, columns);
    c.image.grow(n*sizeof(float)); c.count.grow(n*sizeof(uint16_t));
    c.source.grow(n*sizeof(int16_t)); c.best.grow(n*sizeof(float));
    c.xs.upload(xs, columns*sizeof(double)); c.account();
    initialize<<<(n+255)/256,256>>>(c.image.as<float>(), c.count.as<uint16_t>(),
        c.source.as<int16_t>(), c.best.as<float>(), n);
    checked(cudaGetLastError());
  });
}
int ssb_unroll_band(void* handle, int native_rows, const uint8_t* pixels,
    const double* axes, const void* row_data, int left, int right, int band) {
  return guarded([&] {
    auto& c = *static_cast<Context*>(handle);
    const auto* rows = static_cast<const Row*>(row_data);
    if (native_rows <= 0 || left < 0 || right > c.columns || right <= left ||
        band < 0 || band >= std::numeric_limits<int16_t>::max())
      throw std::runtime_error("invalid CUDA band dimensions");
    const size_t bytes = static_cast<size_t>(native_rows)*c.width;
    if (bytes > kBudget/2) throw std::runtime_error("CUDA native input exceeds 128 MiB");
    c.reserve_check(bytes, native_rows*sizeof(double), c.rows*sizeof(Row));
    for (int i = 0; i < native_rows; ++i)
      if (!std::isfinite(axes[i])) throw std::runtime_error("nonfinite CUDA axis position");
    for (int q = 0; q < c.rows; ++q)
      if (rows[q].lower < 0 || rows[q].upper < 0 || rows[q].lower >= native_rows ||
          rows[q].upper >= native_rows || !std::isfinite(rows[q].weight))
        throw std::runtime_error("invalid CUDA source row");
    c.pixels.upload(pixels, bytes);
    c.axes.upload(axes, native_rows * sizeof(double));
    c.row_sources.upload(rows, c.rows * sizeof(Row));
    c.account();
    const int n = c.rows*(right-left);
    const Flat flat{c.flat_offset.as<float>(), c.flat_gain.as<float>(), c.flat_valid.as<uint8_t>()};
    sample_band<<<(n+255)/256,256>>>(c.pixels.as<uint8_t>(), c.axes.as<double>(), c.row_sources.as<Row>(),
        c.xs.as<double>(), c.native_offsets.as<double>(), c.output_offsets.as<double>(),
        c.geometry_valid.as<uint8_t>(), flat, c.width, c.rows, c.columns, left, right, band,
        c.image.as<float>(), c.count.as<uint16_t>(), c.source.as<int16_t>(), c.best.as<float>());
    checked(cudaGetLastError());
  });
}

int ssb_unroll_curve_abi() { return 1; }
int ssb_unroll_curve_band(void* handle, int native_rows, const uint8_t* pixels, const void* rows, const void* stations,
                          const void* angles, double radius, double footprint, int left, int right, int band) {
  return guarded([&] {
    auto& c = *static_cast<Context*>(handle);
    if (native_rows <= 0 || left < 0 || right > c.columns || right <= left || band < 0 ||
        band >= std::numeric_limits<int16_t>::max() || !std::isfinite(radius) || !std::isfinite(footprint) ||
        radius <= 0. || footprint <= 0.)
      throw std::runtime_error("invalid curved CUDA band dimensions or geometry");
    const size_t bytes = static_cast<size_t>(native_rows) * c.width;
    if (bytes > kBudget / 2) throw std::runtime_error("CUDA native input exceeds 128 MiB");
    const size_t station_bytes = static_cast<size_t>(c.columns) * sizeof(CurveStation);
    const size_t row_bytes = static_cast<size_t>(native_rows) * sizeof(CurveRow);
    const size_t angle_bytes = static_cast<size_t>(c.rows) * sizeof(CurveAngle);
    c.reserve_check(bytes, station_bytes, row_bytes + angle_bytes);
    c.pixels.upload(pixels, bytes);
    c.axes.upload(stations, station_bytes);
    c.row_sources.grow(row_bytes + angle_bytes);
    auto* combined = c.row_sources.as<uint8_t>();
    checked(cudaMemcpy(combined, rows, row_bytes, cudaMemcpyHostToDevice));
    checked(cudaMemcpy(combined + row_bytes, angles, angle_bytes, cudaMemcpyHostToDevice));
    c.account();
    const int n = c.rows * (right - left);
    const Flat flat{c.flat_offset.as<float>(), c.flat_gain.as<float>(), c.flat_valid.as<uint8_t>()};
    curved_band<<<(n + 255) / 256, 256>>>(
        c.pixels.as<uint8_t>(), c.row_sources.as<CurveRow>(), native_rows, c.axes.as<CurveStation>(),
        reinterpret_cast<const CurveAngle*>(combined + row_bytes), radius, footprint, c.native_offsets.as<double>(),
        c.output_offsets.as<double>(), c.geometry_valid.as<uint8_t>(), flat, c.width, c.rows, c.columns, left, right,
        band, c.image.as<float>(), c.count.as<uint16_t>(), c.source.as<int16_t>(), c.best.as<float>());
    checked(cudaGetLastError());
  });
}

int ssb_unroll_global_abi() { return 3; }
int ssb_unroll_curved_global_depth_abi() { return 1; }

int ssb_unroll_curved_global_bind(void* handle, const ssb::numeric::TubeKnot* knots, int count) {
  return guarded([&] {
    auto& c = *static_cast<Context*>(handle);
    if (!knots || count < 2 || count > 100000 || c.tube_size)
      throw std::runtime_error("invalid global CUDA alignment table");
    for (int i = 0; i < count; ++i) {
      const auto& k = knots[i];
      if (!std::isfinite(k.station) || !std::isfinite(k.x) || !std::isfinite(k.y) || !std::isfinite(k.heading) ||
          !std::isfinite(k.curvature) || !std::isfinite(k.cosine) || !std::isfinite(k.sine) ||
          (i && !(k.station > knots[i - 1].station && k.station - knots[i - 1].station <= .021)))
        throw std::runtime_error("invalid global CUDA alignment knot");
    }
    const size_t bytes = static_cast<size_t>(count) * sizeof(ssb::numeric::TubeKnot);
    if (c.peak + bytes > kBudget) throw std::runtime_error("CUDA unroll allocation exceeds 256 MiB");
    c.tube_knots.upload(knots, bytes);
    c.tube_size = count;
    c.tube_inverse_step = ssb::numeric::UniformTubeInverseStep(knots, count);
    c.account();
  });
}

static void curved_global_band(Context& c, int native_rows, const uint8_t* pixels, const CurveRow* nominal,
                               const CurvedFittedRay* fitted, const double* qs, int left, int right, int band,
                               double radius, double footprint, bool resident) {
  if (!c.tube_size || c.fusion || native_rows <= 0 || left < 0 || right > c.columns || right <= left || band < 0 ||
      band >= std::numeric_limits<int16_t>::max() || !std::isfinite(radius) || radius <= 0. ||
      !std::isfinite(footprint) || footprint <= 0.)
    throw std::runtime_error("invalid curved CUDA global band");
  const size_t image_bytes = static_cast<size_t>(native_rows) * c.width;
  if (image_bytes > kBudget / 2) throw std::runtime_error("CUDA native input exceeds 128 MiB");
  const size_t nominal_bytes = static_cast<size_t>(native_rows) * sizeof(CurveRow);
  const size_t fitted_bytes = static_cast<size_t>(native_rows) * sizeof(CurvedFittedRay);
  const size_t qs_bytes = static_cast<size_t>(c.rows) * sizeof(double);
  const int seed_count = c.rows >= 64 && right - left >= 512
                             ? seed_axis_size(right - left, kSeedColumns) * seed_axis_size(c.rows, kSeedRows)
                             : 0;
  const size_t seed_bytes = static_cast<size_t>(seed_count) * sizeof(double2);
  c.reserve_check(resident ? 0 : image_bytes, 0, resident ? 0 : nominal_bytes, resident ? 0 : fitted_bytes, qs_bytes,
                  seed_bytes);
  if (!resident) {
    c.pixels.upload(pixels, image_bytes);
    c.row_sources.upload(nominal, nominal_bytes);
    c.global_rays.upload(fitted, fitted_bytes);
    pixels = c.pixels.as<uint8_t>();
    nominal = c.row_sources.as<CurveRow>();
    fitted = c.global_rays.as<CurvedFittedRay>();
  }
  c.global_qs.upload(qs, qs_bytes);
  c.inverse_seeds.grow(seed_bytes);
  c.account();
  const ssb::numeric::TubeAlignment tube{c.tube_knots.as<ssb::numeric::TubeKnot>(), c.tube_size, c.tube_inverse_step};
  const Flat flat{c.flat_offset.as<float>(), c.flat_gain.as<float>(), c.flat_valid.as<uint8_t>()};
  const int n = c.rows * (right - left);
  auto* seeds = seed_count ? c.inverse_seeds.as<double2>() : nullptr;
  if (seeds) {
    curve_inverse_seeds<<<(seed_count + 127) / 128, 128>>>(nominal, fitted, native_rows, tube, c.xs.as<double>(),
                                                           c.global_qs.as<double>(), radius, footprint, c.rows, left,
                                                           right, seeds);
    checked(cudaGetLastError());
  }
  global_curved_band<<<(n + 127) / 128, 128>>>(
      pixels, nominal, fitted, native_rows, tube, c.xs.as<double>(), c.global_qs.as<double>(), radius, footprint,
      c.native_offsets.as<double>(), c.output_offsets.as<double>(), c.geometry_valid.as<uint8_t>(), flat, c.width,
      c.rows, c.columns, left, right, band, c.use_depth ? c.global_depth.as<double>() : nullptr, seeds,
      c.image.as<float>(), c.count.as<uint16_t>(), c.source.as<int16_t>(), c.best.as<float>());
  checked(cudaGetLastError());
}

int ssb_unroll_curved_global_band(void* handle, int native_rows, const uint8_t* pixels, const void* nominal,
                                  const void* fitted, const double* qs, int left, int right, int band, double radius,
                                  double footprint) {
  return guarded([&] {
    curved_global_band(*static_cast<Context*>(handle), native_rows, pixels, static_cast<const CurveRow*>(nominal),
                       static_cast<const CurvedFittedRay*>(fitted), qs, left, right, band, radius, footprint, false);
  });
}

int ssb_unroll_curved_cache_slots() { return kCurveCacheSlots; }

int ssb_unroll_curved_cache_rows(void* handle) {
  const auto& c = *static_cast<Context*>(handle);
  return (kCurveSlotBytes - 7) / (c.width + sizeof(CurveRow) + sizeof(CurvedFittedRay));
}

int ssb_unroll_curved_cache_clear(void* handle) {
  return guarded([&] {
    auto& c = *static_cast<Context*>(handle);
    for (auto& window : c.curve_windows) {
      window.rows = 0;
      window.storage.clear();
    }
  });
}

static size_t curved_nominal_offset(int width, int rows) {
  return (static_cast<size_t>(width) * rows + 7) & ~size_t{7};
}

int ssb_unroll_curved_cache_upload(void* handle, int slot, int rows, const uint8_t* pixels, const void* nominal,
                                   const void* fitted) {
  return guarded([&] {
    auto& c = *static_cast<Context*>(handle);
    if (!c.tube_size || slot < 0 || slot >= kCurveCacheSlots || rows <= 0 ||
        rows > ssb_unroll_curved_cache_rows(handle))
      throw std::runtime_error("invalid curved CUDA cache window");
    auto& window = c.curve_windows[slot];
    window.rows = 0;
    c.pixels.clear();
    c.row_sources.clear();
    c.global_rays.clear();
    const size_t nominal_offset = curved_nominal_offset(c.width, rows);
    const size_t fitted_offset = nominal_offset + rows * sizeof(CurveRow);
    const size_t size = fitted_offset + rows * sizeof(CurvedFittedRay);
    if (c.allocated() - window.storage.capacity + std::max(size, window.storage.capacity) > kBudget)
      throw std::runtime_error("CUDA unroll allocation exceeds 256 MiB");
    window.storage.grow(size);
    auto* data = window.storage.as<uint8_t>();
    checked(cudaMemcpy(data, pixels, static_cast<size_t>(c.width) * rows, cudaMemcpyHostToDevice));
    checked(cudaMemcpy(data + nominal_offset, nominal, fitted_offset - nominal_offset, cudaMemcpyHostToDevice));
    checked(cudaMemcpy(data + fitted_offset, fitted, size - fitted_offset, cudaMemcpyHostToDevice));
    c.account();
    window.rows = rows;
  });
}

int ssb_unroll_curved_cached_band(void* handle, int slot, int offset, int rows, const double* qs, int left, int right,
                                  int band, double radius, double footprint) {
  return guarded([&] {
    auto& c = *static_cast<Context*>(handle);
    if (slot < 0 || slot >= kCurveCacheSlots || offset < 0 || rows <= 0 || rows > c.curve_windows[slot].rows ||
        offset > c.curve_windows[slot].rows - rows)
      throw std::runtime_error("curved CUDA cache slice is not resident");
    auto& window = c.curve_windows[slot];
    auto* data = window.storage.as<uint8_t>();
    auto* nominal = reinterpret_cast<CurveRow*>(data + curved_nominal_offset(c.width, window.rows));
    auto* fitted = reinterpret_cast<CurvedFittedRay*>(nominal + window.rows);
    curved_global_band(c, rows, data + static_cast<size_t>(offset) * c.width, nominal + offset, fitted + offset, qs,
                       left, right, band, radius, footprint, true);
  });
}

int ssb_unroll_global_depth(void* handle, const double* depths) {
  return guarded([&] {
    auto& c = *static_cast<Context*>(handle);
    const size_t n = static_cast<size_t>(c.rows)*c.columns;
    if (!depths || !n) throw std::runtime_error("invalid CUDA global depth tile");
    for (size_t i = 0; i < n; ++i)
      if (!std::isfinite(depths[i]) || depths[i] < 0. || depths[i] > .03+1e-8)
        throw std::runtime_error("invalid CUDA global radial depth");
    size_t total = c.allocated() - c.global_depth.capacity;
    if (total+std::max(c.global_depth.capacity, n*sizeof(double)) > kBudget)
      throw std::runtime_error("CUDA unroll allocation exceeds 256 MiB");
    c.global_depth.upload(depths, n*sizeof(double)); c.account();
    c.use_depth = true;
  });
}
int ssb_unroll_global_band(void* handle, int native_rows, const uint8_t* pixels,
    const double* axes, const void* ray_data, const double* qs, int left, int right,
    int band, double radius, double footprint) {
  return guarded([&] {
    auto& c = *static_cast<Context*>(handle);
    if (native_rows < 2 || left < 0 || right > c.columns || right <= left ||
        band < 0 || band >= std::numeric_limits<int16_t>::max() ||
        !std::isfinite(radius) || radius <= 0. || !std::isfinite(footprint) || footprint <= 0.)
      throw std::runtime_error("invalid CUDA global band dimensions");
    const auto* rays = static_cast<const GlobalRay*>(ray_data);
    for (int i = 0; i < native_rows; ++i) {
      const double* values = &rays[i].axis;
      for (int j = 0; j < 11; ++j)
        if (!std::isfinite(values[j])) throw std::runtime_error("nonfinite CUDA global ray");
      if (axes[i] != rays[i].axis || (i && (rays[i].phase <= rays[i-1].phase ||
                                          rays[i].lattice <= rays[i-1].lattice)))
        throw std::runtime_error("invalid CUDA global ray ordering");
    }
    for (int i = 0; i < c.rows; ++i)
      if (!std::isfinite(qs[i])) throw std::runtime_error("nonfinite CUDA global grid");
    size_t bytes = static_cast<size_t>(native_rows)*c.width;
    if (bytes > kBudget/2) throw std::runtime_error("CUDA native input exceeds 128 MiB");
    c.reserve_check(bytes, native_rows*sizeof(double), 0);
    // Account for both current retained capacities and the requested new buffers.
    size_t extra = std::max(c.global_rays.capacity, native_rows*sizeof(GlobalRay))-c.global_rays.capacity+
                   std::max(c.global_qs.capacity, c.rows*sizeof(double))-c.global_qs.capacity;
    size_t retained = 0;
    for (auto* b : {&c.native_offsets, &c.output_offsets, &c.geometry_valid, &c.flat_offset,
        &c.flat_gain, &c.flat_valid, &c.xs, &c.image, &c.count, &c.source, &c.best,
        &c.row_sources, &c.global_rays, &c.global_qs, &c.global_depth,
        &c.runner_image, &c.runner_score, &c.runner_source}) retained += b->capacity;
    retained += std::max(c.pixels.capacity, bytes)+std::max(c.axes.capacity, native_rows*sizeof(double));
    if (retained+extra > kBudget) throw std::runtime_error("CUDA unroll allocation exceeds 256 MiB");
    c.pixels.upload(pixels, bytes); c.axes.upload(axes, native_rows*sizeof(double));
    c.global_rays.upload(rays, native_rows*sizeof(GlobalRay)); c.global_qs.upload(qs, c.rows*sizeof(double));
    c.account();
    Flat flat{c.flat_offset.as<float>(), c.flat_gain.as<float>(), c.flat_valid.as<uint8_t>()};
    int n = c.rows*(right-left);
    global_band<<<(n+255)/256,256>>>(c.pixels.as<uint8_t>(), c.axes.as<double>(),
        c.global_rays.as<GlobalRay>(), native_rows, c.global_qs.as<double>(), c.xs.as<double>(),
        c.native_offsets.as<double>(), c.output_offsets.as<double>(), c.geometry_valid.as<uint8_t>(),
        flat, c.width, c.rows, c.columns, left, right, band, radius, footprint,
        c.use_depth ? c.global_depth.as<double>() : nullptr,
        c.image.as<float>(), c.count.as<uint16_t>(), c.source.as<int16_t>(), c.best.as<float>(),
        c.fusion ? c.runner_image.as<float>() : nullptr,
        c.fusion ? c.runner_score.as<float>() : nullptr,
        c.fusion ? c.runner_source.as<int16_t>() : nullptr, c.fusion_gain);
    checked(cudaGetLastError());
  });
}
int ssb_unroll_fusion_abi() { return 1; }
int ssb_unroll_fusion_begin(void* handle, double width_columns) {
  return guarded([&] {
    auto& c = *static_cast<Context*>(handle);
    const size_t n = static_cast<size_t>(c.rows)*c.columns;
    if (!n || !std::isfinite(width_columns) || width_columns <= 0. || width_columns > c.width/4.)
      throw std::runtime_error("invalid CUDA feather width");
    size_t extra = std::max(c.runner_image.capacity, n*sizeof(float))-c.runner_image.capacity+
                   std::max(c.runner_score.capacity, n*sizeof(float))-c.runner_score.capacity+
                   std::max(c.runner_source.capacity, n*sizeof(int16_t))-c.runner_source.capacity;
    c.account();
    // account() records the high-water mark; it is also a conservative preallocation bound.
    if (c.peak+extra > kBudget) throw std::runtime_error("CUDA unroll allocation exceeds 256 MiB");
    c.runner_image.grow(n*sizeof(float)); c.runner_score.grow(n*sizeof(float));
    c.runner_source.grow(n*sizeof(int16_t)); c.account();
    c.fusion = true; c.feather_columns = width_columns; c.fusion_gain = 1.;
    initialize_runner<<<(n+255)/256,256>>>(c.runner_image.as<float>(), c.runner_score.as<float>(),
                                       c.runner_source.as<int16_t>(), n);
    checked(cudaGetLastError());
  });
}
int ssb_unroll_fusion_gain(void* handle, double gain) {
  return guarded([&] {
    auto& c = *static_cast<Context*>(handle);
    if (!c.fusion || !std::isfinite(gain) || gain < 1./1.08-1e-12 || gain > 1.08+1e-12)
      throw std::runtime_error("invalid CUDA bounded radiometric gain");
    c.fusion_gain = gain;
  });
}
int ssb_unroll_finish(void* handle, float* image, uint16_t* count, int16_t* source) {
  return guarded([&] {
    auto& c = *static_cast<Context*>(handle);
    const size_t n = static_cast<size_t>(c.rows)*c.columns;
    if (c.fusion) {
      feather<<<(n+255)/256,256>>>(c.image.as<float>(), c.best.as<float>(), c.source.as<int16_t>(),
          c.runner_image.as<float>(), c.runner_score.as<float>(), c.runner_source.as<int16_t>(),
          n, c.feather_columns);
      checked(cudaGetLastError());
      c.fusion = false;  // finish is repeatable: never feather an already feathered tile.
    }
    checked(cudaDeviceSynchronize());
    checked(cudaMemcpy(image, c.image.pointer, n*sizeof(float), cudaMemcpyDeviceToHost));
    checked(cudaMemcpy(count, c.count.pointer, n*sizeof(uint16_t), cudaMemcpyDeviceToHost));
    checked(cudaMemcpy(source, c.source.pointer, n*sizeof(int16_t), cudaMemcpyDeviceToHost));
  });
}
}  // extern "C"
