// qkdc.hpp -- qkDeformCache: shared names and helpers
#pragma once

#include <lxsdk/lx_item.hpp>
#include <lxsdk/lx_action.hpp>
#include <lxsdk/lx_value.hpp>
#include <lxsdk/lxidef.h>

#include <string>
#include <vector>

namespace qkdc {

// ---------------------------------------------------------------------------
// Server and channel names
// ---------------------------------------------------------------------------
#define QKDC_ITEMTYPE        "qkDeformCache"
#define QKDC_PREVIEWTYPE     "qkDeformCachePreview"   // ride preview across recorded actions
#define QKDC_MODIFIER        "qkDeformCache.mod"
#define QKDC_LOG             "qkDeformCache"

#define QKDC_CH_DEFORMER     "deformer"     // OBJREF, the evaluated deformer object
#define QKDC_CH_ACTIVE       "enable"       // bool, play back from cache (eye icon in the deformer list)
#define QKDC_CH_GEN          "cacheGen"     // int, bumped when cache content changes
#define QKDC_CH_HOLD         "holdEnds"     // bool, hold first/last frame outside range
#define QKDC_CH_USERANGE     "useSceneRange"
#define QKDC_CH_FSTART       "frameStart"
#define QKDC_CH_FEND         "frameEnd"
#define QKDC_CH_SUBFRAMES    "subframes"    // samples per frame (1 = whole frames)
#define QKDC_CH_STRICT       "strictTopology"
#define QKDC_CH_SAVED        "savedState"   // deformer enable states while active
#define QKDC_CH_FILE         "cacheFile"    // optional file for persistence
#define QKDC_CH_AUTOSAVE     "autoSave"
#define QKDC_CH_DISPLAY      "displayMode"  // 0 = deformer, 1 = fast viewport, 2 = auto (fast while playing)

// ---------------------------------------------------------------------------
// Logging into Modo's Event Log (System > Event Log, filter "qkDeformCache")
// ---------------------------------------------------------------------------
void logInfo(const char* fmt, ...);
void logError(const char* fmt, ...);

// ---------------------------------------------------------------------------
// Viewport drawing (cache_draw.cpp): drop cached vertex data and re-read
// which meshes are hidden.
// ---------------------------------------------------------------------------
void invalidateDrawing(CLxUser_Scene& scene);

// Playback / scrubbing state (cache_playback.cpp) and the auto mode switch.
bool timelineMoving();
void acquireAnimListener();
void autoSwitch(CLxUser_Scene& scene, bool moving);

// ---------------------------------------------------------------------------
// Own edits. Modo may report the plugin's own link and channel edits late
// (after the command, when SuppressListener has ended), so they are
// remembered for a short while and skipped by the scene listener.
// ---------------------------------------------------------------------------
void expectOwnLinkEvent(const std::string& fromIdent);
bool consumeOwnLinkEvent(const std::string& fromIdent);
// The same for channel edits (deformer enable, mesh visibility);
// writeOwnInt() records the event and writes the value.
bool consumeOwnChannelEvent(CLxUser_Item& item, const char* channel);
bool writeOwnInt(CLxUser_Item& item, const char* channel, int value);

// Re-entrancy guard: set while the plugin's own commands edit channels, so
// the scene listener does not treat those edits as user edits.
struct SuppressListener {
    SuppressListener();
    ~SuppressListener();
    static bool active();
};

// ---------------------------------------------------------------------------
// Item helpers
// ---------------------------------------------------------------------------
std::string itemIdent(CLxUser_Item& item);
bool        isCacheItem(CLxUser_Item& item);
bool        isMeshItem(CLxUser_Item& item);

// Mesh driven by a cache item (first forward link in the "deformers" graph).
bool        cacheTargetMesh(CLxUser_Item& cache, CLxUser_Item& mesh);
// Cache item attached to a mesh, if any.
bool        meshCacheItem(CLxUser_Item& mesh, CLxUser_Item& cache);
// All items linked into the mesh's deformer list except cache items.
void        meshDeformers(CLxUser_Item& mesh, std::vector<CLxUser_Item>& out);
// All cache items in the scene.
void        sceneCacheItems(CLxUser_Scene& scene, std::vector<CLxUser_Item>& out);

// Scene timing.
struct SceneTiming { double fps = 30.0; double start = 0.0; double end = 0.0; double current = 0.0; };
SceneTiming sceneTiming(CLxUser_Scene& scene);

// Channel access on the edit action (what the user sees in the Channels panel).
int         readInt(CLxUser_Item& item, const char* channel, int def = 0);
std::string readString(CLxUser_Item& item, const char* channel);
bool        writeInt(CLxUser_Item& item, const char* channel, int value);
bool        writeString(CLxUser_Item& item, const char* channel, const std::string& value);
// True if the channel has keys or is driven, i.e. writing a value would not stick.
bool        channelAnimated(CLxUser_Item& item, const char* channel);

} // namespace qkdc
