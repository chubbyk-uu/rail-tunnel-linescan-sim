#include "ssb_core/optix_renderer.hpp"

#include <cuda_runtime.h>
#include <dlfcn.h>
#include <link.h>
#include <optix.h>
#include <optix_function_table_definition.h>
#include <optix_stack_size.h>
#include <optix_stubs.h>

#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iterator>
#include <set>
#include <limits>
#include <chrono>
#include "ssb_core/stage_b_assets.hpp"
#include "ssb_core/local_geometry.hpp"
#include <stdexcept>

#include "launch_params.h"
#include "ssb_core/camera_model.hpp"
#include "ssb_core/sha256.hpp"
#include "ssb_core/texture.hpp"

#define SSB_CUDA(x)                                                                                  \
  do {                                                                                               \
    const cudaError_t e = (x);                                                                       \
    if (e != cudaSuccess) throw std::runtime_error(std::string(#x) + ": " + cudaGetErrorString(e));   \
  } while (0)
#define SSB_OPTIX(x)                                                                                 \
  do {                                                                                               \
    const OptixResult e = (x);                                                                       \
    if (e != OPTIX_SUCCESS)                                                                          \
      throw std::runtime_error(std::string(#x) + ": " + optixGetErrorName(e));                       \
  } while (0)

namespace ssb {
namespace {

struct alignas(OPTIX_SBT_RECORD_ALIGNMENT) Record {
  char header[OPTIX_SBT_RECORD_HEADER_SIZE];
};

std::string LoadedLibraryPath(const char* soname) {
  void* handle = dlopen(soname, RTLD_NOW | RTLD_NOLOAD);
  if (!handle) return "";
  link_map* map = nullptr;
  std::string path;
  if (dlinfo(handle, RTLD_DI_LINKMAP, &map) == 0 && map && map->l_name) path = map->l_name;
  dlclose(handle);
  return path;
}

// Verify that the index covers every segment's radius-expanded box and its
// entries form one dense rectangle in ascending segment order. Preserve the
// original neighbourhood traversal on older or custom grids.
std::vector<uint2> CrackFirstCells(const StageBAssets& assets) {
  if (!assets.integrated_cracks || assets.curve_frames.empty() || assets.indices.empty()) return {};
  struct Bounds {
    uint2 lo, hi;
    size_t cells;
  };
  const unsigned width = assets.crack_nx, height = assets.crack_nq;
  if (!std::isfinite(assets.crack_x0) || !std::isfinite(assets.crack_q0) || !std::isfinite(assets.crack_cell))
    return {};
  const size_t bytes = assets.segments.size() * (sizeof(CrackSegment) + sizeof(uint2)) +
                       (assets.offsets.size() + assets.indices.size()) * sizeof(unsigned) +
                       assets.crack_depths.size() * sizeof(float);
  if (bytes > (64u << 20)) return {};
  std::vector<Bounds> boxes(assets.segments.size(), {make_uint2(width, height), make_uint2(0, 0), 0});
  for (unsigned q = 0; q < height; ++q) {
    for (unsigned x = 0; x < width; ++x) {
      const size_t cell = size_t(q) * width + x;
      const unsigned begin = assets.offsets[cell], end = assets.offsets[cell + 1];
      for (unsigned i = begin; i < end; ++i) {
        const unsigned index = assets.indices[i];
        if (i != begin && index <= assets.indices[i - 1]) return {};
        auto& box = boxes[index];
        box.lo = make_uint2(std::min(box.lo.x, x), std::min(box.lo.y, q));
        box.hi = make_uint2(std::max(box.hi.x, x), std::max(box.hi.y, q));
        ++box.cells;
      }
    }
  }
  auto cell = [&](double value, double origin, unsigned count) {
    return unsigned(std::clamp(std::floor((value - origin) / assets.crack_cell), 0., double(count - 1)));
  };
  std::vector<uint2> first;
  first.reserve(boxes.size());
  for (size_t i = 0; i < boxes.size(); ++i) {
    const auto& box = boxes[i];
    if (!box.cells || size_t(box.hi.x - box.lo.x + 1) * (box.hi.y - box.lo.y + 1) != box.cells) return {};
    const auto& segment = assets.segments[i];
    const double reach = std::max(segment.r0, segment.r1) + 2e-6;
    if (cell(std::min(segment.x0, segment.x1) - reach, assets.crack_x0, width) < box.lo.x ||
        cell(std::max(segment.x0, segment.x1) + reach, assets.crack_x0, width) > box.hi.x ||
        cell(std::min(segment.q0, segment.q1) - reach, assets.crack_q0, height) < box.lo.y ||
        cell(std::max(segment.q0, segment.q1) + reach, assets.crack_q0, height) > box.hi.y)
      return {};
    first.push_back(box.lo);
  }
  return first;
}

// Host double-precision analytic hit, for the functional self-check only.
bool AnalyticHit(const Config& c, const HeadPose& h, double tan_u, double* x, double* q) {
  Vec3 d;
  for (int i = 0; i < 3; ++i) d[i] = h.optical[i] + tan_u * h.line[i];
  const double n = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
  for (auto& v : d) v /= n;
  const double oy = h.origin[1], oz = h.origin[2] - c.tunnel_axis_z_m;
  const double a = d[1] * d[1] + d[2] * d[2], b = 2 * (oy * d[1] + oz * d[2]);
  const double cc = oy * oy + oz * oz - c.tunnel_radius_m * c.tunnel_radius_m;
  const double disc = b * b - 4 * a * cc;
  if (a <= 0 || disc < 0) return false;
  const double t = (-b + std::sqrt(disc)) / (2 * a);
  *x = h.origin[0] + t * d[0];
  *q = c.tunnel_radius_m * std::atan2(oy + t * d[1], oz + t * d[2]);
  return true;
}

}  // namespace

std::filesystem::path DefaultPtxPath() {
  if (const char* env = std::getenv("SSB_PTX")) return env;
  return SSB_PTX_INSTALL_PATH;
}

struct OptixRenderer::Impl {
  Config config;
  size_t capacity = 0;
  std::filesystem::path ptx_path;
  std::string ptx_sha256;
  std::vector<int> debug_columns;
  OptixDeviceContext context = nullptr;
  OptixModule module = nullptr;
  OptixProgramGroup groups[3] = {};
  OptixPipeline pipeline = nullptr;
  OptixShaderBindingTable sbt = {};
  cudaStream_t stream = nullptr;
  std::vector<void*> allocations;
  LaunchParams params = {};
  std::unique_ptr<StageBAssets> assets;
  std::unique_ptr<CudaSurfaceRecipe> recipe;
  LocalGeometry local_geometry;
  std::vector<OptixInstance> instances;
  OptixInstance* device_instances=nullptr;
  unsigned char* ias_temp=nullptr;
  unsigned char* ias_output=nullptr;
  OptixAccelBufferSizes ias_sizes{};
  bool ias_built=false;
  std::vector<const SurfaceTexel*> tile_table;
  struct Slot { SurfaceTexel* data=nullptr; int tile=-1; uint64_t used=0; };
  std::vector<Slot> tile_slots;
  uint64_t cache_clock=0, cache_loads=0, cache_hits=0;
  size_t texture_peak_bytes=0, active_peak_tiles=0;
  double tile_load_seconds=0, footprint_seconds=0, launch_seconds=0;
  struct CpuSlot { std::vector<SurfaceTexel> data; uint64_t used=0; };
  std::map<unsigned,CpuSlot> cpu_tiles;
  uint64_t cpu_clock=0,cpu_cache_hits=0;
  size_t cpu_texture_peak_bytes=0;

  const std::vector<SurfaceTexel>& CpuTile(unsigned tile) {
    auto found=cpu_tiles.find(tile);
    if(found!=cpu_tiles.end()) {found->second.used=++cpu_clock;++cpu_cache_hits;return found->second.data;}
    const size_t slots=assets->cpu_budget/assets->tile_bytes;
    if(cpu_tiles.size()>=slots) {
      auto oldest=std::min_element(cpu_tiles.begin(),cpu_tiles.end(),[](const auto& a,const auto& b){return a.second.used<b.second.used;});
      cpu_tiles.erase(oldest);
    }
    auto inserted=cpu_tiles.emplace(tile,CpuSlot{assets->ReadTile(tile),++cpu_clock}).first;
    cpu_texture_peak_bytes=std::max(cpu_texture_peak_bytes,cpu_tiles.size()*assets->tile_bytes);
    return inserted->second.data;
  }

  void LoadTiles(const std::set<unsigned>& required) {
    if(!assets) return;
    if(required.size()>tile_slots.size()) throw std::runtime_error("Stage B: one row exceeds GPU texture budget");
    active_peak_tiles=std::max(active_peak_tiles,required.size());
    std::vector<std::pair<unsigned,SurfaceTexel*>> jobs;  // recipe tiles, generated in one launch
    for(auto tile:required) {
      auto found=std::find_if(tile_slots.begin(),tile_slots.end(),[&](const Slot& slot){return slot.tile==int(tile);});
      if(found!=tile_slots.end()) { found->used=++cache_clock; ++cache_hits; continue; }
      Slot* target=nullptr;
      for(auto& slot:tile_slots) if(slot.tile<0 || !required.count(unsigned(slot.tile)))
        if(!target || slot.used<target->used) target=&slot;
      if(!target) throw std::runtime_error("Stage B texture cache cannot evict a required tile");
      if(target->tile>=0) tile_table[target->tile]=nullptr;
      if(!target->data) target->data=Alloc<SurfaceTexel>(assets->tile_bytes/sizeof(SurfaceTexel));
      auto start=std::chrono::steady_clock::now();
      if(recipe)jobs.push_back({tile,target->data});
      else {
        const auto& data=CpuTile(tile);
        SSB_CUDA(cudaMemcpy(target->data,data.data(),assets->tile_bytes,cudaMemcpyHostToDevice));
      }
      tile_load_seconds+=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();
      target->tile=tile;target->used=++cache_clock;tile_table[tile]=target->data;++cache_loads;
    }
    if(!jobs.empty()) {
      auto start=std::chrono::steady_clock::now();
      recipe->Generate(jobs,stream);
      tile_load_seconds+=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();
    }
    size_t allocated=std::count_if(tile_slots.begin(),tile_slots.end(),[](const Slot& slot){return slot.data!=nullptr;});
    texture_peak_bytes=std::max(texture_peak_bytes,allocated*assets->tile_bytes);
    SSB_CUDA(cudaMemcpy(const_cast<SurfaceTexel**>(params.tiles),tile_table.data(),tile_table.size()*sizeof(void*),cudaMemcpyHostToDevice));
  }
  void* d_params = nullptr;
  unsigned char* host_pixels = nullptr;
  unsigned* host_invalid = nullptr;
  std::vector<unsigned> invalid_flags, invalid_columns;
  double* host_hits = nullptr;
  cudaDeviceProp device = {};
  int driver_version = 0, runtime_version = 0;

  template <class T>
  T* Alloc(size_t count, const void* init = nullptr) {
    void* p = nullptr;
    SSB_CUDA(cudaMalloc(&p, count * sizeof(T)));
    allocations.push_back(p);
    if (init) SSB_CUDA(cudaMemcpy(p, init, count * sizeof(T), cudaMemcpyHostToDevice));
    return static_cast<T*>(p);
  }

  void SetFrame(double origin) {
    if(ias_built && params.frame_x==origin) return;
    params.frame_x=origin;
    for(size_t i=0;i<instances.size();++i)
      instances[i].transform[3]=float(local_geometry.chunks[i].origin_x-origin);
    SSB_CUDA(cudaMemcpyAsync(device_instances,instances.data(),instances.size()*sizeof(OptixInstance),
                             cudaMemcpyHostToDevice,stream));
    OptixBuildInput input{};input.type=OPTIX_BUILD_INPUT_TYPE_INSTANCES;
    input.instanceArray.instances=reinterpret_cast<CUdeviceptr>(device_instances);
    input.instanceArray.numInstances=instances.size();
    OptixAccelBuildOptions options{};options.buildFlags=OPTIX_BUILD_FLAG_ALLOW_UPDATE;
    options.operation=ias_built?OPTIX_BUILD_OPERATION_UPDATE:OPTIX_BUILD_OPERATION_BUILD;
    SSB_OPTIX(optixAccelBuild(context,stream,&options,&input,1,reinterpret_cast<CUdeviceptr>(ias_temp),
      ias_built?ias_sizes.tempUpdateSizeInBytes:ias_sizes.tempSizeInBytes,
      reinterpret_cast<CUdeviceptr>(ias_output),ias_sizes.outputSizeInBytes,&params.handle,nullptr,0));
    ias_built=true;
  }

  void BuildLocalGeometry() {
    if (!assets->curve_frames.empty()) {
      params.curve = assets->Curve();
      params.curve.frames = Alloc<CurveFrame>(assets->curve_frames.size(), assets->curve_frames.data());
    }
    local_geometry=LocalizeGeometry(*assets);
    const auto& g=local_geometry;
    static_assert(sizeof(LocalOpticalVertex)==sizeof(float3));
    params.vertices=Alloc<float3>(g.vertices.size(),g.vertices.data());
    params.triangles=Alloc<uint3>(g.triangles.size(),g.triangles.data());
    params.face_material=Alloc<unsigned>(g.material.size(),g.material.data());
    params.critical_edges=Alloc<unsigned>(g.critical_edges.size(),g.critical_edges.data());
    params.primitive_origin_x=Alloc<double>(g.primitive_origin_x.size(),g.primitive_origin_x.data());
    const CUdeviceptr vertices=reinterpret_cast<CUdeviceptr>(params.vertices);
    const unsigned flags=OPTIX_GEOMETRY_FLAG_DISABLE_ANYHIT;
    std::vector<OptixBuildInput> inputs(g.chunks.size());
    std::vector<OptixAccelBufferSizes> sizes(g.chunks.size());
    OptixAccelBuildOptions options{};options.operation=OPTIX_BUILD_OPERATION_BUILD;
    size_t scratch_bytes=0;
    for(size_t i=0;i<g.chunks.size();++i) {
      auto& input=inputs[i];input.type=OPTIX_BUILD_INPUT_TYPE_TRIANGLES;
      auto& t=input.triangleArray;t.vertexBuffers=&vertices;t.numVertices=g.vertices.size();
      t.vertexFormat=OPTIX_VERTEX_FORMAT_FLOAT3;t.vertexStrideInBytes=sizeof(float3);
      t.indexBuffer=reinterpret_cast<CUdeviceptr>(params.triangles)+g.chunks[i].first_triangle*sizeof(uint3);
      t.numIndexTriplets=g.chunks[i].triangle_count;t.indexFormat=OPTIX_INDICES_FORMAT_UNSIGNED_INT3;
      t.indexStrideInBytes=sizeof(uint3);t.flags=&flags;t.numSbtRecords=1;
      SSB_OPTIX(optixAccelComputeMemoryUsage(context,&options,&input,1,&sizes[i]));
      scratch_bytes=std::max(scratch_bytes,sizes[i].tempSizeInBytes);
    }
    auto* scratch=Alloc<unsigned char>(scratch_bytes);
    for(size_t i=0;i<g.chunks.size();++i) {
      auto* output=Alloc<unsigned char>(sizes[i].outputSizeInBytes);
      OptixTraversableHandle gas;
      SSB_OPTIX(optixAccelBuild(context,stream,&options,&inputs[i],1,reinterpret_cast<CUdeviceptr>(scratch),
        sizes[i].tempSizeInBytes,reinterpret_cast<CUdeviceptr>(output),sizes[i].outputSizeInBytes,&gas,nullptr,0));
      OptixInstance instance{};instance.transform[0]=instance.transform[5]=instance.transform[10]=1;
      instance.instanceId=g.chunks[i].first_triangle;instance.visibilityMask=255;instance.traversableHandle=gas;
      instances.push_back(instance);
    }
    device_instances=Alloc<OptixInstance>(instances.size());
    OptixBuildInput input{};input.type=OPTIX_BUILD_INPUT_TYPE_INSTANCES;
    input.instanceArray.instances=reinterpret_cast<CUdeviceptr>(device_instances);input.instanceArray.numInstances=instances.size();
    options.buildFlags=OPTIX_BUILD_FLAG_ALLOW_UPDATE;
    SSB_OPTIX(optixAccelComputeMemoryUsage(context,&options,&input,1,&ias_sizes));
    ias_temp=Alloc<unsigned char>(std::max(ias_sizes.tempSizeInBytes,ias_sizes.tempUpdateSizeInBytes));
    ias_output=Alloc<unsigned char>(ias_sizes.outputSizeInBytes);
    SetFrame(OpticalFrame(config.start_x_m));
  }

  ~Impl() {
    if (stream) cudaStreamSynchronize(stream);
    if (pipeline) optixPipelineDestroy(pipeline);
    for (auto g : groups)
      if (g) optixProgramGroupDestroy(g);
    if (module) optixModuleDestroy(module);
    for (void* p : allocations) cudaFree(p);
    if (host_pixels) cudaFreeHost(host_pixels);
    if (host_invalid) cudaFreeHost(host_invalid);
    if (host_hits) cudaFreeHost(host_hits);
    if (stream) cudaStreamDestroy(stream);
    if (context) optixDeviceContextDestroy(context);
  }
};

OptixRenderer::OptixRenderer(const Config& config, const std::filesystem::path& ptx, size_t capacity)
    : impl_(std::make_unique<Impl>()) {
  auto& s = *impl_;
  config.Validate();
  if (capacity == 0 || capacity > 16384) throw std::invalid_argument("renderer capacity must be in [1, 16384]");
  s.config = config;
  s.capacity = capacity;
  s.ptx_path = ptx;
  s.debug_columns = DebugColumns(config);
  if(!config.optical_scene.empty()) s.assets=std::make_unique<StageBAssets>(config);
  const auto crack_first_cells = s.assets ? CrackFirstCells(*s.assets) : std::vector<uint2>{};
  s.params.tight_crack_lookup = !crack_first_cells.empty();
  s.params.stage_b=s.assets?1:0;
  s.params.row_stride=s.assets?s.assets->time_samples+1:1;
  s.params.integrated_cracks=s.assets && s.assets->integrated_cracks;
  if(s.assets) {
    const auto& a=*s.assets;
    s.params.calibration_target=a.calibration_target;
    s.params.target_origin=a.target_origin;s.params.target_pitch=a.target_pitch;
    s.params.target_width=a.target_width;s.params.target_albedo=a.target_albedo;
    s.params.area_samples=a.area_samples;s.params.time_samples=a.time_samples;s.params.light_samples=a.light_samples;
    s.params.light_enabled=a.light_enabled;s.params.shadows=a.shadows;
    s.params.adaptive_area=a.adaptive_area;s.params.area_rooks=a.area_rooks;
    s.params.crack_area_samples=a.crack_area_samples;s.params.crack_area_rooks=a.crack_area_rooks;
    s.params.convex_panel_visibility=a.convex_panel_visibility;
    s.params.texture_footprint_samples=a.texture_footprint_samples;s.params.texture_prefilter=a.texture_prefilter;
    s.params.tile_core = a.core;
    s.params.tile_gutter = a.gutter;
    s.params.tile_side = a.side;
  }

  std::ifstream in(ptx, std::ios::binary);
  const std::string code((std::istreambuf_iterator<char>(in)), {});
  if (code.empty()) throw std::runtime_error("cannot read OptiX PTX: " + ptx.string());
  s.ptx_sha256 = Sha256Hex(code.data(), code.size());

  SSB_CUDA(cudaFree(nullptr));
  int dev = 0;
  SSB_CUDA(cudaGetDevice(&dev));
  SSB_CUDA(cudaGetDeviceProperties(&s.device, dev));
  SSB_CUDA(cudaDriverGetVersion(&s.driver_version));
  SSB_CUDA(cudaRuntimeGetVersion(&s.runtime_version));
  SSB_OPTIX(optixInit());
  OptixDeviceContextOptions options = {};
  SSB_OPTIX(optixDeviceContextCreate(nullptr, &options, &s.context));
  SSB_CUDA(cudaStreamCreate(&s.stream));
  if(s.assets && s.assets->recipe)s.recipe=std::make_unique<CudaSurfaceRecipe>(*s.assets->recipe);

  const double R = config.tunnel_radius_m, zc = config.tunnel_axis_z_m;
  const unsigned flags = OPTIX_GEOMETRY_FLAG_DISABLE_ANYHIT;
  OptixBuildInput input = {};
  CUdeviceptr d_geometry = 0;
  if(s.assets) {
    s.BuildLocalGeometry();
  } else {
    // The analytic Stage A cylinder retains its translated row frame.
    OptixAabb box = {-1e4f, float(-R - 1), float(zc - R - 1), 1e4f, float(R + 1), float(zc + R + 1)};
    d_geometry=reinterpret_cast<CUdeviceptr>(s.Alloc<OptixAabb>(1,&box));
    input.type=OPTIX_BUILD_INPUT_TYPE_CUSTOM_PRIMITIVES;
    input.customPrimitiveArray.aabbBuffers=&d_geometry;input.customPrimitiveArray.numPrimitives=1;
    input.customPrimitiveArray.flags=&flags;input.customPrimitiveArray.numSbtRecords=1;
  }
  if(!s.assets) {
  OptixAccelBuildOptions accel = {};
  accel.buildFlags = OPTIX_BUILD_FLAG_NONE;
  accel.operation = OPTIX_BUILD_OPERATION_BUILD;
  OptixAccelBufferSizes sizes;
  SSB_OPTIX(optixAccelComputeMemoryUsage(s.context, &accel, &input, 1, &sizes));
  auto* temp = s.Alloc<unsigned char>(sizes.tempSizeInBytes);
  auto* gas = s.Alloc<unsigned char>(sizes.outputSizeInBytes);
  SSB_OPTIX(optixAccelBuild(s.context, s.stream, &accel, &input, 1, reinterpret_cast<CUdeviceptr>(temp),
                            sizes.tempSizeInBytes, reinterpret_cast<CUdeviceptr>(gas), sizes.outputSizeInBytes,
                            &s.params.handle, nullptr, 0));
  }
  SSB_CUDA(cudaStreamSynchronize(s.stream));

  OptixPipelineCompileOptions pc = {};
  pc.traversableGraphFlags = s.assets ? OPTIX_TRAVERSABLE_GRAPH_FLAG_ALLOW_SINGLE_LEVEL_INSTANCING :
                            OPTIX_TRAVERSABLE_GRAPH_FLAG_ALLOW_SINGLE_GAS;
  pc.numPayloadValues = 4;
  pc.numAttributeValues = 2;
  pc.pipelineLaunchParamsVariableName = "params";
  pc.usesPrimitiveTypeFlags = s.assets ? OPTIX_PRIMITIVE_TYPE_FLAGS_TRIANGLE : OPTIX_PRIMITIVE_TYPE_FLAGS_CUSTOM;
  OptixModuleCompileOptions mc = {};
  // These scene/quality settings never change during a renderer's lifetime.
  // Specialising them removes inactive scene paths and dynamic sample loops from
  // the shader; per-row poses, cache addresses and row counts remain unbound.
  std::vector<OptixModuleCompileBoundValueEntry> bound;
#define SSB_BOUND(field) bound.push_back({offsetof(LaunchParams,field),sizeof(s.params.field),&s.params.field,#field})
  SSB_BOUND(calibration_target);SSB_BOUND(stage_b);SSB_BOUND(row_stride);SSB_BOUND(area_samples);SSB_BOUND(time_samples);SSB_BOUND(light_samples);
  SSB_BOUND(light_enabled);SSB_BOUND(shadows);SSB_BOUND(adaptive_area);SSB_BOUND(area_rooks);SSB_BOUND(crack_area_samples);SSB_BOUND(crack_area_rooks);SSB_BOUND(convex_panel_visibility);SSB_BOUND(integrated_cracks);
  SSB_BOUND(texture_footprint_samples);SSB_BOUND(texture_prefilter);
  SSB_BOUND(tile_core);
  SSB_BOUND(tile_gutter);
  SSB_BOUND(tile_side);
  SSB_BOUND(tight_crack_lookup);
  bound.push_back({offsetof(LaunchParams, curve) + offsetof(CurveFrames, count), sizeof(s.params.curve.count),
                   &s.params.curve.count, "curve count"});
#undef SSB_BOUND
  mc.boundValues=bound.data();mc.numBoundValues=bound.size();
  char log[8192];
  size_t log_size = sizeof(log);
  SSB_OPTIX(optixModuleCreate(s.context, &mc, &pc, code.data(), code.size(), log, &log_size, &s.module));
  OptixProgramGroupDesc desc[3] = {};
  desc[0].kind = OPTIX_PROGRAM_GROUP_KIND_RAYGEN;
  desc[0].raygen.module = s.module;
  desc[0].raygen.entryFunctionName = "__raygen__scan";
  desc[1].kind = OPTIX_PROGRAM_GROUP_KIND_MISS;
  desc[1].miss.module = s.module;
  desc[1].miss.entryFunctionName = "__miss__primary";
  desc[2].kind = OPTIX_PROGRAM_GROUP_KIND_HITGROUP;
  desc[2].hitgroup.moduleCH = s.module;
  desc[2].hitgroup.entryFunctionNameCH = s.assets ? "__closesthit__wall" : "__closesthit__tunnel";
  if(!s.assets) {
    desc[2].hitgroup.moduleIS = s.module;
    desc[2].hitgroup.entryFunctionNameIS = "__intersection__tunnel";
  }
  OptixProgramGroupOptions go = {};
  log_size = sizeof(log);
  SSB_OPTIX(optixProgramGroupCreate(s.context, desc, 3, &go, log, &log_size, s.groups));
  OptixPipelineLinkOptions pl = {};
  pl.maxTraceDepth = 1;
  log_size = sizeof(log);
  SSB_OPTIX(optixPipelineCreate(s.context, &pc, &pl, s.groups, 3, log, &log_size, &s.pipeline));
  OptixStackSizes stack = {};
  for (auto g : s.groups) SSB_OPTIX(optixUtilAccumulateStackSizes(g, &stack, s.pipeline));
  unsigned a, b, c;
  SSB_OPTIX(optixUtilComputeStackSizes(&stack, 1, 0, 0, &a, &b, &c));
  SSB_OPTIX(optixPipelineSetStackSize(s.pipeline, a, b, c, s.assets?2:1));
  Record records[3] = {};
  for (int i = 0; i < 3; ++i) SSB_OPTIX(optixSbtRecordPackHeader(s.groups[i], records + i));
  auto* d_records = s.Alloc<Record>(3, records);
  const auto base = reinterpret_cast<CUdeviceptr>(d_records);
  s.sbt.raygenRecord = base;
  s.sbt.missRecordBase = base + sizeof(Record);
  s.sbt.missRecordCount = 1;
  s.sbt.missRecordStrideInBytes = sizeof(Record);
  s.sbt.hitgroupRecordBase = base + 2 * sizeof(Record);
  s.sbt.hitgroupRecordCount = 1;
  s.sbt.hitgroupRecordStrideInBytes = sizeof(Record);

  std::vector<float2> pixel_steps(config.width);
  for(int u=0;u<config.width;++u) pixel_steps[u]=make_float2(
      config.PixelTangentStep(u,Config::PixelDirection::AlongLine),
      config.PixelTangentStep(u,Config::PixelDirection::Perpendicular));
  std::vector<float> tangents(config.width);
  for (int u = 0; u < config.width; ++u) tangents[u] = static_cast<float>(config.PixelTangent(u));
  std::vector<int> slot(config.width, -1);
  for (size_t i = 0; i < s.debug_columns.size(); ++i) slot[s.debug_columns[i]] = static_cast<int>(i);
  s.params.sensor_noise = config.truth.sensor_noise;
  s.params.exposure_s = config.exposure_s;
  if (config.truth.sensor_noise.enabled) {
    std::vector<float> response(config.width);
    for (int column=0;column<config.width;++column) response[column]=ColumnResponse(config.truth.sensor_noise,column);
    s.params.sensor_column_response=s.Alloc<float>(response.size(),response.data());
  }
  s.params.width = config.width;
  s.params.radius = R;
  s.params.axis_z = zc;
  s.params.x_min = config.tunnel_x_min_m;
  s.params.x_max = config.tunnel_x_max_m;
  s.params.tangents = s.Alloc<float>(tangents.size(), tangents.data());
  s.params.pixel_steps = s.Alloc<float2>(pixel_steps.size(), pixel_steps.data());
  s.params.debug_slot = s.Alloc<int>(slot.size(), slot.data());
  s.params.debug_count = static_cast<unsigned>(s.debug_columns.size());
  s.params.rows = s.Alloc<DeviceRow>(capacity*s.params.row_stride);
  s.params.pixels = s.Alloc<unsigned char>(capacity * config.width);
  s.params.invalid = s.Alloc<unsigned>(capacity);
  s.params.invalid_flags = s.Alloc<unsigned>(capacity);
  s.params.invalid_column = s.Alloc<unsigned>(capacity);
  s.invalid_flags.resize(capacity);s.invalid_columns.resize(capacity);
  s.params.debug_hits = s.Alloc<double>(std::max<size_t>(1, capacity * s.debug_columns.size() * 2));
  if(s.assets) {
    const auto& a=*s.assets;
    s.tile_table.resize(a.nx*a.nq,nullptr);s.tile_slots.resize(a.cache_slots);
    s.params.tiles = s.Alloc<const SurfaceTexel*>(s.tile_table.size(), s.tile_table.data());
    s.params.tiles_x=a.nx;s.params.tiles_q=a.nq;s.params.pixels_x=a.pixel_x;s.params.pixels_q=a.pixel_q;
    s.params.tex_x0 = a.x0;
    s.params.tex_q0 = a.q0;
    s.params.tex_inverse_dx = 1. / a.dx;
    s.params.tex_inverse_dq = 1. / a.dq;
    s.params.tex_period = a.period;
    s.params.cracks=s.Alloc<CrackSegment>(std::max<size_t>(1,a.segments.size()),a.segments.empty()?nullptr:a.segments.data());
    s.params.crack_offsets=s.Alloc<unsigned>(a.offsets.size(),a.offsets.data());
    s.params.crack_indices=s.Alloc<unsigned>(std::max<size_t>(1,a.indices.size()),a.indices.empty()?nullptr:a.indices.data());
    if (s.params.tight_crack_lookup)
      s.params.crack_first_cell = s.Alloc<uint2>(crack_first_cells.size(), crack_first_cells.data());
    s.params.crack_x0 = a.crack_x0;
    s.params.crack_q0 = a.crack_q0;
    s.params.crack_inverse_cell = 1. / a.crack_cell;
    s.params.crack_nx=a.crack_nx;s.params.crack_nq=a.crack_nq;
    s.params.crack_interior=a.crack_interior;s.params.crack_interior_variation=a.crack_interior_variation;
    s.params.crack_edge_band=a.crack_edge_band;s.params.crack_edge_darkening=a.crack_edge_darkening;
    if(a.crack_cavity)s.params.crack_depths=s.Alloc<float>(std::max<size_t>(2,a.crack_depths.size()),a.crack_depths.empty()?nullptr:a.crack_depths.data());
    s.params.groove_albedo=a.groove_albedo;s.params.groove_detail_contrast=a.groove_detail_contrast;s.params.gap_albedo=a.gap_albedo;
    if(!a.filler.empty()) {
      s.params.filler=s.Alloc<unsigned short>(a.filler.size(),a.filler.data());
      s.params.filler_width=a.filler_width;s.params.filler_height=a.filler_height;s.params.filler_pitch=a.filler_pitch;
      s.params.filler_scale=a.filler_scale;s.params.filler_mean=a.filler_mean;s.params.filler_roughness=a.filler_roughness;
    }
    s.params.calibration_target=a.calibration_target;
    s.params.target_origin=a.target_origin;s.params.target_pitch=a.target_pitch;
    s.params.target_width=a.target_width;s.params.target_albedo=a.target_albedo;
    s.params.area_samples=a.area_samples;s.params.time_samples=a.time_samples;s.params.light_samples=a.light_samples;
    s.params.pixel_step=config.pixel_pitch_m/config.FocalLength();s.params.response_gain=a.response_gain;s.params.indirect_fill=a.indirect_fill;
    s.params.normal_scale=float(a.normal_map_scale);
    s.params.light_enabled=a.light_enabled;s.params.shadows=a.shadows;s.params.lamp_length=a.lamp_length;
    s.params.adaptive_area=a.adaptive_area;s.params.area_rooks=a.area_rooks;
    s.params.crack_area_samples=a.crack_area_samples;s.params.crack_area_rooks=a.crack_area_rooks;
    s.params.integrated_cracks=a.integrated_cracks;

    s.params.convex_panel_visibility=a.convex_panel_visibility;
    s.params.footprint_x=a.footprint_x;s.params.footprint_q=a.footprint_q;
    s.params.lamp_tangential=a.lamp_tangential;s.params.lamp_radial=a.lamp_radial;
    s.params.lamp_axial=a.lamp_axial;s.params.lamp_width=a.lamp_width;
  }
  s.d_params = s.Alloc<LaunchParams>(1);
  SSB_CUDA(cudaMallocHost(reinterpret_cast<void**>(&s.host_pixels), capacity * config.width));
  SSB_CUDA(cudaMallocHost(reinterpret_cast<void**>(&s.host_invalid), capacity * sizeof(unsigned)));
  SSB_CUDA(cudaMallocHost(reinterpret_cast<void**>(&s.host_hits),
                          std::max<size_t>(1, capacity * s.debug_columns.size() * 2) * sizeof(double)));
}

OptixRenderer::~OptixRenderer() = default;

void OptixRenderer::Render(const std::vector<RowJob>& jobs, std::vector<uint8_t>& pixels,
                           std::vector<double>& hits) {
  auto& s = *impl_;
  const size_t n = jobs.size();
  if (n == 0 || n > s.capacity) throw std::invalid_argument("render batch size out of range");
  std::vector<DeviceRow> rows(n*s.params.row_stride);
  const size_t tile_count = s.assets ? size_t(s.assets->nx) * s.assets->nq : 0;
  const double max_tangent = std::abs(s.config.PixelTangent(0));
  std::vector<std::vector<unsigned>> footprints(s.assets ? n : 0);
  std::vector<size_t> tile_row(tile_count);
  std::vector<unsigned> sample_tiles;
  const CurveFrames curve = s.assets ? s.assets->Curve() : CurveFrames{};
  auto prep_start=std::chrono::steady_clock::now();
  for (size_t i = 0; i < n; ++i) for(unsigned sample=0;sample<s.params.row_stride;++sample) {
    PoseSample pose=jobs[i].pose;
    if(sample) {
      // Linear local motion over an 8 us exposure, using the actual interpolated
      // velocity and scan speed. Acceleration terms are not inferred from commands.
      double dt=((sample-.5)/s.assets->time_samples-.5)*s.config.exposure_s;
      pose.x+=pose.v*dt;pose.theta+=pose.omega*dt;
      pose.y+=pose.vy*dt;pose.z+=pose.vz*dt;pose.roll+=pose.roll_rate*dt;pose.pitch+=pose.pitch_rate*dt;pose.yaw+=pose.yaw_rate*dt;
    }
    const HeadPose h=TrueHeadPose(s.config,pose);
    if (s.params.curve.count && !pose.body_valid)
      throw std::runtime_error("curved optics require a world-frame body pose");
    DeviceRow& r=rows[i*s.params.row_stride+sample];
    r.row_sequence=static_cast<uint64_t>(jobs[i].record.sequence);
    r.body_pose=pose.body_valid?1:0;
    r.origin_x=h.origin[0];r.origin_y=h.origin[1];r.origin_z=h.origin[2];
    for(int k=0;k<3;++k) {r.optical[k]=h.optical[k];r.line[k]=h.line[k];r.scan[k]=h.scan[k];}
    r.optical_q=s.config.tunnel_radius_m*std::atan2(double(r.optical[1]),double(r.optical[2]));
    if(s.assets) {
      sample_tiles.clear();
      r.curve_station = s.assets->AppendFootprint(h, s.params.pixel_step, max_tangent, sample_tiles);
      if (curve.count && s.params.integrated_cracks) r.curve_frame = curve.At(r.curve_station);
      for (auto id : sample_tiles) {
        if (tile_row[id] == i + 1) continue;
        tile_row[id] = i + 1;
        footprints[i].push_back(id);
      }
    }
  }
  s.footprint_seconds+=std::chrono::duration<double>(std::chrono::steady_clock::now()-prep_start).count();
  pixels.resize(n*s.params.width);hits.resize(n*s.debug_columns.size()*2);
  size_t first=0;
  std::vector<unsigned char> needed(tile_count);
  std::vector<unsigned> new_tiles;
  while(first<n) {
    size_t end=first;std::set<unsigned> required;
    while(end<n) {
      if(s.assets) {
        if(OpticalFrame(rows[end*s.params.row_stride].origin_x)!=
           OpticalFrame(rows[first*s.params.row_stride].origin_x)) break;
        new_tiles.clear();
        for (auto id : footprints[end])
          if (!needed[id]) new_tiles.push_back(id);
        if (required.size() + new_tiles.size() > s.assets->cache_slots) break;
        for (auto id : new_tiles) {
          needed[id] = 1;
          required.insert(id);
        }
      }
      ++end;
    }
    if(end==first) throw std::runtime_error("Stage B row footprint exceeds texture budget");
    if(s.assets) s.SetFrame(OpticalFrame(rows[first*s.params.row_stride].origin_x));
    s.LoadTiles(required);
    for (auto id : required) needed[id] = 0;
    const size_t count=end-first, hit_values=count*s.debug_columns.size()*2;
    s.params.row_count=count;
    auto launch_start=std::chrono::steady_clock::now();
    SSB_CUDA(cudaMemcpyAsync(const_cast<DeviceRow*>(s.params.rows),rows.data()+first*s.params.row_stride,
                              count*s.params.row_stride*sizeof(DeviceRow),cudaMemcpyHostToDevice,s.stream));
    SSB_CUDA(cudaMemsetAsync(s.params.invalid,0,count*sizeof(unsigned),s.stream));
    SSB_CUDA(cudaMemsetAsync(s.params.invalid_flags,0,count*sizeof(unsigned),s.stream));
    SSB_CUDA(cudaMemsetAsync(s.params.invalid_column,255,count*sizeof(unsigned),s.stream));
    SSB_CUDA(cudaMemcpyAsync(s.d_params,&s.params,sizeof(LaunchParams),cudaMemcpyHostToDevice,s.stream));
    SSB_OPTIX(optixLaunch(s.pipeline,s.stream,reinterpret_cast<CUdeviceptr>(s.d_params),sizeof(LaunchParams),
                          &s.sbt,s.params.width,count,1));
    SSB_CUDA(cudaMemcpyAsync(s.host_pixels,s.params.pixels,count*s.params.width,cudaMemcpyDeviceToHost,s.stream));
    SSB_CUDA(cudaMemcpyAsync(s.host_invalid,s.params.invalid,count*sizeof(unsigned),cudaMemcpyDeviceToHost,s.stream));
    SSB_CUDA(cudaMemcpyAsync(s.invalid_flags.data(),s.params.invalid_flags,count*sizeof(unsigned),cudaMemcpyDeviceToHost,s.stream));
    SSB_CUDA(cudaMemcpyAsync(s.invalid_columns.data(),s.params.invalid_column,count*sizeof(unsigned),cudaMemcpyDeviceToHost,s.stream));
    if(hit_values) SSB_CUDA(cudaMemcpyAsync(s.host_hits,s.params.debug_hits,hit_values*sizeof(double),cudaMemcpyDeviceToHost,s.stream));
    SSB_CUDA(cudaStreamSynchronize(s.stream));
    s.launch_seconds+=std::chrono::duration<double>(std::chrono::steady_clock::now()-launch_start).count();
    for(size_t i=0;i<count;++i) if(s.host_invalid[i])
      throw std::runtime_error("OptiX batch rejected: row sequence "+std::to_string(jobs[first+i].record.sequence)+
                               " has "+std::to_string(s.host_invalid[i])+" invalid wall/cache samples, flags="+
                               std::to_string(s.invalid_flags[i])+", column="+std::to_string(s.invalid_columns[i])+
                               ", x="+std::to_string(jobs[first+i].pose.x)+", theta="+std::to_string(jobs[first+i].pose.theta));
    std::copy_n(s.host_pixels,count*s.params.width,pixels.data()+first*s.params.width);
    if(hit_values) std::copy_n(s.host_hits,hit_values,hits.data()+first*s.debug_columns.size()*2);
    first=end;
  }
}

nlohmann::json OptixRenderer::Describe() const {
  const auto& s = *impl_;
  const char* runtime = std::getenv("SSB_OPTIX_RUNTIME");
  return {{"backend", "optix"},
          {"scene", s.assets ? "textured_triangle_tunnel.stage_b" : "analytic_cylinder.stage_a"},
          {"geometry_frame", s.params.curve.count ? "curved_2m_chunk_ias"
                             : s.assets           ? "fixed_2m_chunk_ias"
                                                  : "per_row_analytic"},
          {"geometry_chunks", s.local_geometry.chunks.size()},
          {"localized_triangles", s.local_geometry.triangles.size()},
          {"optical_scene_sha256", s.assets ? s.assets->scene_hash : ""},
          {"surface_sha256", s.assets ? s.assets->surface_hash : ""},
          {"defects_sha256", s.assets ? s.assets->defect_hash : ""},
          {"gpu_texture_budget_bytes", s.assets ? s.assets->gpu_budget : 0},
          {"cpu_texture_budget_bytes", s.assets ? s.assets->cpu_budget : 0},
          {"cpu_texture_allocated_peak_bytes", s.cpu_texture_peak_bytes},
          {"cpu_tile_cache_hits", s.cpu_cache_hits},
          {"texture_allocated_peak_bytes", s.texture_peak_bytes},
          {"active_texture_peak_tiles", s.active_peak_tiles},
          {"tile_loads", s.cache_loads},
          {"tile_hits", s.cache_hits},
          {"tile_load_seconds", s.tile_load_seconds},
          {"footprint_seconds", s.footprint_seconds},
          {"launch_seconds", s.launch_seconds},
          {"runtime_surface_recipe", bool(s.recipe)},
          {"recipe_source_device_bytes", s.recipe ? s.recipe->Bytes() : 0},
          {"area_axis_samples", s.params.area_samples},
          {"exposure_time_samples", s.params.time_samples},
          {"convex_panel_visibility", bool(s.params.convex_panel_visibility)},
          {"adaptive_area", bool(s.params.adaptive_area)},
          {"area_pattern", s.params.area_rooks ? "rooks" : "grid"},
          {"integrated_cracks", bool(s.params.integrated_cracks)},
          {"tight_crack_lookup", bool(s.params.tight_crack_lookup)},
          {"complex_crack_area_samples", s.params.integrated_cracks ? s.params.crack_area_samples : 0},
          {"crack_optics_model", s.assets && s.assets->crack_cavity ? "cavity_v2" : "flat_v1"},
          {"texture_footprint_samples", s.params.texture_footprint_samples},
          {"normal_map_scale", s.assets ? s.assets->normal_map_scale : 1.},
          {"joint_filler_texture", bool(s.params.filler)},
          {"texture_prefilter", bool(s.params.texture_prefilter)},
          {"sensor_noise_enabled", s.config.truth.sensor_noise.enabled},
          {"sensor_noise_model", "shot_read_prnu_v1; low-count Poisson, high-count Gaussian"},
          {"optix_abi_version", OPTIX_VERSION},
          {"device", s.device.name},
          {"compute_capability", std::to_string(s.device.major) + "." + std::to_string(s.device.minor)},
          {"cuda_driver_version", s.driver_version},
          {"cuda_runtime_version", s.runtime_version},
          {"optix_library", LoadedLibraryPath("libnvoptix.so.1")},
          {"cuda_library", LoadedLibraryPath("libcuda.so.1")},
          {"optix_runtime_env", runtime ? runtime : ""},
          {"ptx_path", s.ptx_path.string()},
          {"ptx_sha256", s.ptx_sha256},
          {"capacity_rows", s.capacity},
          {"debug_columns", s.debug_columns}};
}

nlohmann::json OptixRenderer::EvaluationAssets() const {
  const auto& s=*impl_;
  if(!s.assets) return nullptr;
  const auto& a=*s.assets;
  return {{"schema","ssb.optical_archive.v1"},{"scene",a.scene},{"surface",a.surface},{"defects",a.defects},
          {"scene_sha256",a.scene_hash},{"surface_sha256",a.surface_hash},{"defects_sha256",a.defect_hash}};
}

nlohmann::json OptixRenderer::SelfCheck() { return SelfCheckAt(nullptr); }

nlohmann::json OptixRenderer::SelfCheckAt(const PoseSample* pose) {
  auto& s = *impl_;
  const Config& c = s.config;
  // A one-row probe reuses the renderer and textures. Its columns and buffers
  // are independent of archive settings and are restored on all exit paths.
  struct ProbeColumns {
    Impl& state;
    std::vector<int> columns;
    int* slots = nullptr;
    double *device_hits = nullptr, *host_hits = nullptr;
    const int* saved_slots;
    double *saved_device_hits, *saved_host_hits;
    unsigned saved_count;
    bool active = false;
    explicit ProbeColumns(Impl& value) : state(value), saved_slots(value.params.debug_slot),
      saved_device_hits(value.params.debug_hits), saved_host_hits(value.host_hits),
      saved_count(value.params.debug_count) {}
    void SetUp() {
      const int width = state.config.width;
      std::vector<int> probe;
      for(int u=0; u<width; u+=std::max(1,width/8)) probe.push_back(u);
      if(probe.back()!=width-1) probe.push_back(width-1);
      std::vector<int> slot(width,-1);
      for(size_t i=0;i<probe.size();++i) slot[probe[i]]=int(i);
      SSB_CUDA(cudaMalloc(reinterpret_cast<void**>(&slots),width*sizeof(int)));
      SSB_CUDA(cudaMemcpy(slots,slot.data(),width*sizeof(int),cudaMemcpyHostToDevice));
      SSB_CUDA(cudaMalloc(reinterpret_cast<void**>(&device_hits),2*probe.size()*sizeof(double)));
      SSB_CUDA(cudaMallocHost(reinterpret_cast<void**>(&host_hits),2*probe.size()*sizeof(double)));
      columns.swap(state.debug_columns);
      state.debug_columns.swap(probe);
      state.params.debug_slot=slots;
      state.params.debug_hits=device_hits;
      state.params.debug_count=unsigned(state.debug_columns.size());
      state.host_hits=host_hits;
      active=true;
    }
    ~ProbeColumns() {
      cudaStreamSynchronize(state.stream);
      if(active) {
        state.debug_columns.swap(columns);
        state.params.debug_slot=saved_slots;
        state.params.debug_hits=saved_device_hits;
        state.params.debug_count=saved_count;
        state.host_hits=saved_host_hits;
      }
      if(slots) cudaFree(slots);
      if(device_hits) cudaFree(device_hits);
      if(host_hits) cudaFreeHost(host_hits);
    }
  } probes(s);
  probes.SetUp();
  RowJob job{};
  // Generic probe: not on a texture cell edge (theta = 0.3 put the whole line on a
  // 1 mm edge, where 1e-12 m decides the cell).
  job.pose.x = 0.5 * (c.tunnel_x_min_m + c.tunnel_x_max_m) - c.truth.head_mount_x_m + 0.01234;
  job.pose.theta = 0.3123;
  if (s.params.curve.count) {
    const auto frame = s.assets->Curve().At(job.pose.x);
    job.pose.body_valid = 1;
    job.pose.x = frame.x;
    job.pose.y = frame.y;
    job.pose.z = c.base_reference_z_m;
    job.pose.yaw = frame.heading;
  }
  if (pose) job.pose = *pose;
  std::vector<uint8_t> pixels;
  std::vector<double> hits;
  Render({job}, pixels, hits);
  const HeadPose h = TrueHeadPose(c, job.pose);
  if(s.assets) {
    double worst=0;
    for(size_t i=0;i<s.debug_columns.size();++i) {
      double x,q;
      if (!s.assets->CpuHit(h, c.PixelTangent(s.debug_columns[i]), 0, &x, &q,
                            s.params.curve.count ? &s.local_geometry : nullptr))
        throw std::runtime_error("Stage B self-check: CPU triangle miss");
      worst=std::max({worst,std::abs(hits[2*i]-x),std::abs(hits[2*i+1]-q)});
    }
    auto range=std::minmax_element(pixels.begin(),pixels.end());
    bool ok=worst<5e-6 && (s.assets->calibration_target==3 ? (c.truth.sensor_noise.enabled || *range.second==0) : *range.second>0);
    nlohmann::json result={{"passed",ok},{"max_debug_hit_error_m",worst},{"min_code",*range.first},
                           {"geometry_probe_columns",s.debug_columns},
                           {"max_code",*range.second},{"geometry_reference","independent double triangle intersections"},
                           {"radiometry_reference","not covered by this self-check; separate optical tests required"}};
    if(!ok) throw std::runtime_error("Stage B self-check failed: "+result.dump());
    return result;
  }
  int mismatched = 0;
  for (int u = 0; u < c.width; ++u) {
    double x, q;
    if (!AnalyticHit(c, h, c.PixelTangent(u), &x, &q)) throw std::runtime_error("self-check: analytic miss");
    if (!c.truth.sensor_noise.enabled) mismatched += pixels[u] != AlbedoCode(WallAlbedo(x, q));
  }
  double max_hit_error = 0;
  for (size_t i = 0; i < s.debug_columns.size(); ++i) {
    double x, q;
    AnalyticHit(c, h, c.PixelTangent(s.debug_columns[i]), &x, &q);
    max_hit_error = std::max({max_hit_error, std::abs(hits[2 * i] - x), std::abs(hits[2 * i + 1] - q)});
  }
  // Float ray directions may move a hit across a 1 mm noise cell edge on a few pixels.
  const bool ok = mismatched <= c.width / 100 && max_hit_error < 1e-5;
  nlohmann::json result = {{"probe_theta_rad", job.pose.theta},
                           {"geometry_probe_columns",s.debug_columns},
                           {"pixels_differing_from_host", c.truth.sensor_noise.enabled ? nlohmann::json(nullptr) : nlohmann::json(mismatched)},
                           {"radiometry_reference", c.truth.sensor_noise.enabled ? "noise statistics tested separately" : "analytic noiseless texture"},
                           {"max_debug_hit_error_m", max_hit_error},
                           {"passed", ok}};
  if (!ok) throw std::runtime_error("OptiX self-check failed: " + result.dump());
  return result;
}

}  // namespace ssb
