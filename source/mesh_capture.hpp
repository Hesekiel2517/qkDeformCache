// mesh_capture.hpp -- qkDeformCache: read a mesh item's fully evaluated state
#pragma once

#include "cache_store.hpp"

#include <lxsdk/lx_item.hpp>

#include <string>
#include <vector>

namespace qkdc {

// Carries the last captured topology from frame to frame so an unchanged
// topology is detected cheaply and shared instead of rebuilt.
struct CaptureState {
    TopologyPtr last;
    uint64_t    lastFingerprint = 0;
    unsigned    fullCaptures    = 0;   // statistics, for the log
};

// Evaluates the mesh item at 'time' exactly as Modo displays it (mesh
// operations and all deformers applied) and returns object-space positions
// plus the topology. With 'strict' the full connectivity hash is computed
// every frame; otherwise a cheap fingerprint decides whether the previous
// topology can be reused.
bool captureMesh(CLxUser_Scene& scene, CLxUser_Item& meshItem, double time, bool strict,
                 CaptureState& state, std::vector<float>& positions, TopologyPtr& topo,
                 std::string* err = nullptr);

// Reads the mesh's GL triangle surface ("glsurf") at 'time' and records how
// it maps to mesh points, so it can later be rebuilt from cached positions.
// 'points' are the evaluated point positions at the same time.
bool captureGLLayout(CLxUser_Scene& scene, CLxUser_Item& meshItem, double time,
                     const std::vector<float>& points, GLLayout& out, std::string* err = nullptr);

} // namespace qkdc
