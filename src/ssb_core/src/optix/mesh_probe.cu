#include <optix_device.h>

#include "mesh_probe.h"

extern "C" __constant__ ProbeParams params;

extern "C" __global__ void __raygen__probe() {
  unsigned index = optixGetLaunchIndex().x;
  const ProbeRay ray = params.rays[index];
  optixTrace(params.handle, ray.origin, ray.direction, 0.f, 100.f, 0.f, 255, OPTIX_RAY_FLAG_DISABLE_ANYHIT, 0, 1, 0,
             index);
}

extern "C" __global__ void __miss__probe() { params.hits[optixGetPayload_0()] = {-1.f, 0.f, 0.f, ~0u}; }

extern "C" __global__ void __closesthit__probe() {
  const float2 uv = optixGetTriangleBarycentrics();
  params.hits[optixGetPayload_0()] = {optixGetRayTmax(), uv.x, uv.y, optixGetPrimitiveIndex()};
}
