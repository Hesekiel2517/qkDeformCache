// cache_ops.hpp -- qkDeformCache: operations shared by commands and listener
#pragma once

#include <lxsdk/lx_item.hpp>
#include <lxsdk/lx_io.hpp>

#include <string>
#include <vector>

namespace qkdc {

// Resolve the cache items a command should act on:
//  - 'spec' names an item (ident or name): that cache, or the cache on that mesh
//  - otherwise the selected cache items and the caches on selected meshes
//  - otherwise (allIfNone) every cache item in the scene
void targetCaches(CLxUser_Scene& scene, const std::string& spec, bool allIfNone,
                  std::vector<CLxUser_Item>& out);

// Create a cache item for a mesh (or return the existing one).
bool addCache(CLxUser_Scene& scene, CLxUser_Item& mesh, CLxUser_Item& cache, std::string& msg);

// Evaluate the mesh over the cache's frame range and fill the cache.
bool buildCache(CLxUser_Item& cache, CLxUser_Monitor* monitor, std::string& msg);
// The same for several caches in one pass over time (one message per cache).
bool buildCaches(std::vector<CLxUser_Item>& caches, CLxUser_Monitor* monitor, std::vector<std::string>& msgs);

// Background build: records a little whenever the user is idle (pauses while
// scrubbing/playing, restarts after scene edits). Must start inside a command.
// When done, qkdc.bgFinish completes the caches (and switches them on).
bool startBackgroundBuild(std::vector<CLxUser_Item>& caches, bool activate, std::string& msg);
bool finishBackgroundBuild(std::vector<std::string>& msgs);
void cancelBackgroundBuild();
void backgroundSceneEdited();
bool backgroundProgress(double& fraction);   // false when no build is running

// Switch playback from cache on/off. On: disables the mesh's other deformers
// and remembers their state; off: restores them. Must run inside a command.
bool setActive(CLxUser_Item& cache, bool on, std::string& msg, bool force = false);

// Force the cache modifiers to bind again (after mode changes).
void resetModifiers(CLxUser_Scene& scene);

// Release the RAM cache (deactivates first).
void clearCache(CLxUser_Item& cache);

bool saveCache(CLxUser_Item& cache, const std::string& path, std::string& msg);
bool loadCache(CLxUser_Item& cache, const std::string& path, std::string& msg);

// Bring every cache in the scene into a consistent state:
//  - active but no frames in memory (and none loadable) -> back to live
//  - inactive but deformers still bypassed               -> restore them
//  - active flag set by hand without bypass               -> bypass properly
// Must run inside a command.
void reconcileScene(CLxUser_Scene& scene);

// Schedule reconcileScene() via qkdc.reconcile when the user is idle
// (used after a scene was loaded).
void scheduleReconcile();

// One line per cache for the event log.
std::string describeCache(CLxUser_Item& cache);

// Listener lifetime (registered when the first cache item appears).
void acquireListener();

} // namespace qkdc
