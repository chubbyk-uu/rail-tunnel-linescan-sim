#pragma once

#include <optix.h>
#include <vector_types.h>

struct ProbeRay {
  float3 origin, direction;
};

struct ProbeHit {
  float distance, u, v;
  unsigned triangle;
};

struct ProbeParams {
  OptixTraversableHandle handle;
  const ProbeRay* rays;
  ProbeHit* hits;
};
