// cache_analyze.hpp -- qkDeformCache: find out which meshes make playback slow
#pragma once

#include <lxsdk/lx_item.hpp>
#include <lxsdk/lx_io.hpp>

#include <string>
#include <vector>

namespace qkdc {

struct MeshReport {
    CLxUser_Item mesh;
    std::string  name;
    unsigned     points = 0, polys = 0;
    int          deformers = 0;
    bool         hidden = false;        // eye off: Modo does not draw it
    bool         cached = false;        // has an active cache already
    bool         deforming = false;     // shape changes over the frame range
    bool         topoChanges = false;   // point/polygon count changes
    double       evalMs = 0.0;          // evaluating the mesh at a new frame
    double       displayMs = 0.0;       // rebuilding Modo's viewport data for it
    double       cachedMs = 0.0;        // estimated cost when played from cache
    bool         suggest = false;
    std::string  verdict;
};

struct SceneReport {
    std::vector<MeshReport> meshes;
    std::string scope;                  // "selection" or "scene"
    double      beforeMs = 0.0;         // estimated per-frame cost of the meshes now
    double      afterMs  = 0.0;         // ... with the suggested caches active
    int         replicators = 0;
    double      seconds = 0.0;          // time the analysis took
};

// Which meshes to measure: "auto" = the selected items and everything below
// them, or the whole scene when nothing is selected; "scene" = every mesh;
// "selection" = only the selection (and below). Reads the scene only.
void analyzeScene(CLxUser_Scene& scene, SceneReport& out, CLxUser_Monitor* monitor = nullptr,
                  const std::string& scope = "auto");

// Multi-line text for the event log / command message.
std::string formatReport(const SceneReport& r);

// Meshes worth caching need at least this much time per frame (eval + display).
constexpr double kSuggestMs = 10.0;

} // namespace qkdc
