// Headless first-hit probe for a triangle mesh and explicit camera rays.
#include <cuda_runtime.h>
#include <optix_function_table_definition.h>
#include <optix_stack_size.h>
#include <optix_stubs.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

#include "mesh_probe.h"
#include "ssb_core/camera_model.hpp"

namespace {

static_assert(sizeof(ProbeRay) == 24 && sizeof(ProbeHit) == 16);
static_assert(sizeof(float3) == 12 && sizeof(uint3) == 12);

void Check(cudaError_t result) {
  if (result != cudaSuccess) throw std::runtime_error(cudaGetErrorString(result));
}

void Check(OptixResult result) {
  if (result != OPTIX_SUCCESS) throw std::runtime_error(optixGetErrorName(result));
}

class Probe {
 public:
  ~Probe() {
    if (pipeline) optixPipelineDestroy(pipeline);
    for (const auto group : groups) {
      if (group) optixProgramGroupDestroy(group);
    }
    if (module) optixModuleDestroy(module);
    for (const auto allocation : allocations) cudaFree(allocation);
    if (context) optixDeviceContextDestroy(context);
  }

  template <class T>
  CUdeviceptr Allocate(size_t count, const T* source = nullptr) {
    void* device = nullptr;
    Check(cudaMalloc(&device, count * sizeof(T)));
    allocations.push_back(device);
    if (source) Check(cudaMemcpy(device, source, count * sizeof(T), cudaMemcpyHostToDevice));
    return reinterpret_cast<CUdeviceptr>(device);
  }

  std::vector<ProbeHit> Run(const std::vector<float3>& vertices, const std::vector<uint3>& triangles,
                            const std::vector<ProbeRay>& rays, const std::string& ptx);

 private:
  OptixDeviceContext context{};
  OptixModule module{};
  OptixPipeline pipeline{};
  std::array<OptixProgramGroup, 3> groups{};
  std::vector<void*> allocations;
};

std::vector<ProbeHit> Probe::Run(const std::vector<float3>& vertices, const std::vector<uint3>& triangles,
                                 const std::vector<ProbeRay>& rays, const std::string& ptx) {
  Check(cudaFree(nullptr));
  Check(optixInit());
  const OptixDeviceContextOptions options{};
  Check(optixDeviceContextCreate(nullptr, &options, &context));

  const auto vertex_buffer = Allocate(vertices.size(), vertices.data());
  const unsigned flags = OPTIX_GEOMETRY_FLAG_DISABLE_ANYHIT;
  OptixBuildInput input{};
  input.type = OPTIX_BUILD_INPUT_TYPE_TRIANGLES;
  auto& geometry = input.triangleArray;
  geometry.vertexBuffers = &vertex_buffer;
  geometry.numVertices = vertices.size();
  geometry.vertexFormat = OPTIX_VERTEX_FORMAT_FLOAT3;
  geometry.indexBuffer = Allocate(triangles.size(), triangles.data());
  geometry.numIndexTriplets = triangles.size();
  geometry.indexFormat = OPTIX_INDICES_FORMAT_UNSIGNED_INT3;
  geometry.flags = &flags;
  geometry.numSbtRecords = 1;
  OptixAccelBuildOptions accel{};
  accel.operation = OPTIX_BUILD_OPERATION_BUILD;
  OptixAccelBufferSizes sizes{};
  Check(optixAccelComputeMemoryUsage(context, &accel, &input, 1, &sizes));
  const auto scratch = Allocate<char>(sizes.tempSizeInBytes);
  const auto gas = Allocate<char>(sizes.outputSizeInBytes);
  OptixTraversableHandle handle{};
  Check(optixAccelBuild(context, nullptr, &accel, &input, 1, scratch, sizes.tempSizeInBytes, gas,
                        sizes.outputSizeInBytes, &handle, nullptr, 0));

  OptixPipelineCompileOptions compile{};
  compile.traversableGraphFlags = OPTIX_TRAVERSABLE_GRAPH_FLAG_ALLOW_SINGLE_GAS;
  compile.numPayloadValues = 1;
  compile.numAttributeValues = 2;
  compile.pipelineLaunchParamsVariableName = "params";
  compile.usesPrimitiveTypeFlags = OPTIX_PRIMITIVE_TYPE_FLAGS_TRIANGLE;
  const OptixModuleCompileOptions module_options{};
  Check(optixModuleCreate(context, &module_options, &compile, ptx.data(), ptx.size(), nullptr, nullptr, &module));
  OptixProgramGroupDesc descriptions[3]{};
  descriptions[0].kind = OPTIX_PROGRAM_GROUP_KIND_RAYGEN;
  descriptions[0].raygen = {module, "__raygen__probe"};
  descriptions[1].kind = OPTIX_PROGRAM_GROUP_KIND_MISS;
  descriptions[1].miss = {module, "__miss__probe"};
  descriptions[2].kind = OPTIX_PROGRAM_GROUP_KIND_HITGROUP;
  descriptions[2].hitgroup.moduleCH = module;
  descriptions[2].hitgroup.entryFunctionNameCH = "__closesthit__probe";
  const OptixProgramGroupOptions group_options{};
  Check(optixProgramGroupCreate(context, descriptions, 3, &group_options, nullptr, nullptr, groups.data()));
  OptixPipelineLinkOptions link{};
  link.maxTraceDepth = 1;
  Check(optixPipelineCreate(context, &compile, &link, groups.data(), 3, nullptr, nullptr, &pipeline));
  OptixStackSizes stack{};
  for (const auto group : groups) Check(optixUtilAccumulateStackSizes(group, &stack, pipeline));
  unsigned traversal, state, continuation;
  Check(optixUtilComputeStackSizes(&stack, 1, 0, 0, &traversal, &state, &continuation));
  Check(optixPipelineSetStackSize(pipeline, traversal, state, continuation, 1));
  struct alignas(OPTIX_SBT_RECORD_ALIGNMENT) Header {
    char data[OPTIX_SBT_RECORD_HEADER_SIZE];
  };
  Header records[3]{};
  for (unsigned i = 0; i < 3; ++i) Check(optixSbtRecordPackHeader(groups[i], records + i));
  const auto record_buffer = Allocate(3, records);
  OptixShaderBindingTable table{};
  table.raygenRecord = record_buffer;
  table.missRecordBase = record_buffer + sizeof(Header);
  table.missRecordStrideInBytes = sizeof(Header);
  table.missRecordCount = 1;
  table.hitgroupRecordBase = record_buffer + 2 * sizeof(Header);
  table.hitgroupRecordStrideInBytes = sizeof(Header);
  table.hitgroupRecordCount = 1;

  const auto ray_buffer = Allocate(rays.size(), rays.data());
  const auto hits = Allocate<ProbeHit>(rays.size());
  const ProbeParams params{handle, reinterpret_cast<const ProbeRay*>(ray_buffer), reinterpret_cast<ProbeHit*>(hits)};
  const auto parameter_buffer = Allocate(1, &params);
  Check(optixLaunch(pipeline, nullptr, parameter_buffer, sizeof(params), &table, rays.size(), 1, 1));
  std::vector<ProbeHit> result(rays.size());
  Check(cudaMemcpy(result.data(), reinterpret_cast<const void*>(hits), result.size() * sizeof(ProbeHit),
                   cudaMemcpyDeviceToHost));
  return result;
}

template <class T>
std::vector<T> ReadBinary(const std::filesystem::path& path) {
  const auto bytes = std::filesystem::file_size(path);
  if (bytes == 0 || bytes % sizeof(T) || bytes / sizeof(T) > 2000000)
    throw std::runtime_error("invalid input size: " + path.string());
  std::vector<T> data(bytes / sizeof(T));
  std::ifstream file(path, std::ios::binary);
  if (!file.read(reinterpret_cast<char*>(data.data()), bytes)) throw std::runtime_error("cannot read " + path.string());
  return data;
}

}  // namespace

int main(int argc, char** argv) {
  try {
    if (argc != 4) throw std::runtime_error("usage: ssb_mesh_probe INPUT_DIR CAPTURE_YAML PTX");
    const std::filesystem::path folder = argv[1];
    const auto config = ssb::Config::Load(argv[2]);
    const auto vertices = ReadBinary<float3>(folder / "vertices.bin");
    const auto triangles = ReadBinary<uint3>(folder / "triangles.bin");
    for (const auto& triangle : triangles) {
      if (std::max({triangle.x, triangle.y, triangle.z}) >= vertices.size())
        throw std::runtime_error("triangle index outside vertex array");
    }
    const auto poses = ReadBinary<std::array<double, 7>>(folder / "camera_rows.bin");
    const auto columns = ReadBinary<uint32_t>(folder / "columns.bin");
    if (poses.size() * columns.size() > 2000000) throw std::runtime_error("ray count outside probe budget");
    std::vector<double> tangents;
    for (const auto column : columns) {
      if (column >= static_cast<unsigned>(config.width)) throw std::runtime_error("column outside detector");
      tangents.push_back(config.PixelTangent(column));
    }
    if (std::filesystem::exists(folder / "tangents.bin")) {
      tangents = ReadBinary<double>(folder / "tangents.bin");
      if (tangents.size() != columns.size() ||
          std::any_of(tangents.begin(), tangents.end(), [](double v) { return !std::isfinite(v) || std::abs(v) > 1.; }))
        throw std::runtime_error("invalid detector ray tangents");
    }
    std::vector<ProbeRay> rays;
    rays.reserve(poses.size() * columns.size());
    for (const auto& row : poses) {
      ssb::PoseSample pose{};
      pose.body_valid = 1;
      pose.x = row[0];
      pose.y = row[1];
      pose.z = row[2];
      pose.roll = row[3];
      pose.pitch = row[4];
      pose.yaw = row[5];
      pose.theta = row[6];
      const auto head = ssb::TrueHeadPose(config, pose);
      for (const double tangent : tangents) {
        const auto direction =
            make_float3(head.optical[0] + tangent * head.line[0], head.optical[1] + tangent * head.line[1],
                        head.optical[2] + tangent * head.line[2]);
        const float length =
            std::sqrt(direction.x * direction.x + direction.y * direction.y + direction.z * direction.z);
        rays.push_back({make_float3(head.origin[0], head.origin[1], head.origin[2]),
                        make_float3(direction.x / length, direction.y / length, direction.z / length)});
      }
    }
    std::ifstream ptx_file(argv[3]);
    const std::string ptx((std::istreambuf_iterator<char>(ptx_file)), {});
    if (ptx.empty()) throw std::runtime_error("cannot read mesh probe PTX");
    const auto hits = Probe().Run(vertices, triangles, rays, ptx);
    std::ofstream ray_file(folder / "rays.bin", std::ios::binary), hit_file(folder / "hits.bin", std::ios::binary);
    if (!ray_file.write(reinterpret_cast<const char*>(rays.data()), rays.size() * sizeof(ProbeRay)) ||
        !hit_file.write(reinterpret_cast<const char*>(hits.data()), hits.size() * sizeof(ProbeHit)))
      throw std::runtime_error("cannot write probe results");
    std::cout << rays.size() << " OptiX rays\n";
  } catch (const std::exception& error) {
    std::cerr << "ssb_mesh_probe: " << error.what() << '\n';
    return 1;
  }
}
