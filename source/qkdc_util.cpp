// qkdc_util.cpp -- qkDeformCache: logging, item and channel helpers
#include "qkdc.hpp"

#include <lxsdk/lx_log.hpp>
#include <lxsdk/lx_select.hpp>

#include <atomic>
#include <string>
#include <vector>
#include <algorithm>
#include <chrono>
#include <cstdarg>
#include <cstdio>

namespace qkdc {

// ---------------------------------------------------------------------------
// Logging. The subsystem is registered through the LXsSRV_LOGSUBSYSTEM tag on
// the package server (plugin_main.cpp); without it Info() is a silent no-op.
// ---------------------------------------------------------------------------
namespace {
void vlog(bool error, const char* fmt, va_list ap) {
    char buf[1024];
    std::vsnprintf(buf, sizeof(buf), fmt, ap);
    CLxUser_LogService svc;
    CLxUser_Log        log;
    CLxUser_LogEntry   entry;
    if (!svc.GetSubSystem(QKDC_LOG, log)) return;
    if (!svc.NewEntry(error ? LXe_WARNING : LXe_INFO, buf, entry)) return;
    log.AddEntry(entry);
}
} // namespace

void logInfo(const char* fmt, ...)  { va_list ap; va_start(ap, fmt); vlog(false, fmt, ap); va_end(ap); }
void logError(const char* fmt, ...) { va_list ap; va_start(ap, fmt); vlog(true,  fmt, ap); va_end(ap); }

// ---------------------------------------------------------------------------
// Listener suppression (main thread only, but atomic to be safe)
// ---------------------------------------------------------------------------
static std::atomic<int> g_suppress{0};
SuppressListener::SuppressListener()  { ++g_suppress; }
SuppressListener::~SuppressListener() { --g_suppress; }
bool SuppressListener::active()       { return g_suppress.load() > 0; }

namespace {
struct OwnLink { std::string ident; std::chrono::steady_clock::time_point until; };
std::vector<OwnLink>& ownLinks() { static std::vector<OwnLink> v; return v; }
void pruneOwnLinks() {
    auto& v = ownLinks();
    const auto now = std::chrono::steady_clock::now();
    v.erase(std::remove_if(v.begin(), v.end(), [&](const OwnLink& o) { return o.until < now; }), v.end());
}
} // namespace

void expectOwnLinkEvent(const std::string& fromIdent) {
    pruneOwnLinks();
    ownLinks().push_back({fromIdent, std::chrono::steady_clock::now() + std::chrono::seconds(5)});
}

bool consumeOwnChannelEvent(CLxUser_Item& item, const char* channel) {
    return consumeOwnLinkEvent(itemIdent(item) + "#" + channel);
}

bool writeOwnInt(CLxUser_Item& item, const char* channel, int value) {
    expectOwnLinkEvent(itemIdent(item) + "#" + channel);
    return writeInt(item, channel, value);
}

bool consumeOwnLinkEvent(const std::string& fromIdent) {
    // Modo may report one edit several times; every report within the window
    // counts as ours.
    pruneOwnLinks();
    for (const auto& o : ownLinks())
        if (o.ident == fromIdent) return true;
    return false;
}

// ---------------------------------------------------------------------------
// Items
// ---------------------------------------------------------------------------
namespace {
LXtItemType typeOf(const char* name) {
    CLxUser_SceneService svc;
    return svc.ItemType(name);
}
LXtItemType cacheType() { static LXtItemType t = typeOf(QKDC_ITEMTYPE); return t; }
LXtItemType meshType()  { static LXtItemType t = typeOf(LXsITYPE_MESH);  return t; }
LXtItemType sceneType() { static LXtItemType t = typeOf(LXsITYPE_SCENE); return t; }

bool sceneOf(CLxUser_Item& item, CLxUser_Scene& scene) {
    LXtObjectID obj = nullptr;
    return LXx_OK(item.Context(&obj)) && scene.take(obj);
}
} // namespace

std::string itemIdent(CLxUser_Item& item) {
    const char* id = item.IdentPtr();
    return id ? std::string(id) : std::string();
}

bool isCacheItem(CLxUser_Item& item) { return item.test() && item.IsA(cacheType()); }
bool isMeshItem(CLxUser_Item& item)  { return item.test() && item.IsA(meshType()); }

bool cacheTargetMesh(CLxUser_Item& cache, CLxUser_Item& mesh) {
    CLxUser_ItemGraph graph;
    if (!graph.from(cache, LXsGRAPH_DEFORMERS)) return false;
    const unsigned n = graph.Forward(cache);
    for (unsigned i = 0; i < n; ++i) {
        CLxUser_Item it;
        if (graph.Forward(cache, i, it) && isMeshItem(it)) { mesh.set(it); return true; }
    }
    return false;
}

bool meshCacheItem(CLxUser_Item& mesh, CLxUser_Item& cache) {
    CLxUser_ItemGraph graph;
    if (!graph.from(mesh, LXsGRAPH_DEFORMERS)) return false;
    const unsigned n = graph.Reverse(mesh);
    for (unsigned i = 0; i < n; ++i) {
        CLxUser_Item it;
        if (graph.Reverse(mesh, i, it) && isCacheItem(it)) { cache.set(it); return true; }
    }
    return false;
}

void meshDeformers(CLxUser_Item& mesh, std::vector<CLxUser_Item>& out) {
    out.clear();
    CLxUser_ItemGraph graph;
    if (!graph.from(mesh, LXsGRAPH_DEFORMERS)) return;
    const unsigned n = graph.Reverse(mesh);
    for (unsigned i = 0; i < n; ++i) {
        CLxUser_Item it;
        if (graph.Reverse(mesh, i, it) && !isCacheItem(it)) out.push_back(it);
    }
}

void sceneCacheItems(CLxUser_Scene& scene, std::vector<CLxUser_Item>& out) {
    out.clear();
    const int n = scene.NItems(cacheType());
    for (int i = 0; i < n; ++i) {
        CLxUser_Item it;
        if (scene.GetItem(cacheType(), unsigned(i), it)) out.push_back(it);
    }
}

SceneTiming sceneTiming(CLxUser_Scene& scene) {
    SceneTiming t;
    CLxUser_Item sceneItem;
    if (!scene.GetItem(sceneType(), sceneItem)) return t;
    CLxUser_ChannelRead read;
    if (!read.from(scene)) return t;
    t.fps   = read.FValue(sceneItem, LXsICHAN_SCENE_FPS);
    t.start = read.FValue(sceneItem, LXsICHAN_SCENE_SCENES);
    t.end   = read.FValue(sceneItem, LXsICHAN_SCENE_SCENEE);
    if (t.fps <= 0.0) t.fps = 30.0;
    CLxUser_SelectionService sel;
    t.current = sel.GetTime();
    return t;
}

// ---------------------------------------------------------------------------
// Channels
// ---------------------------------------------------------------------------
int readInt(CLxUser_Item& item, const char* channel, int def) {
    unsigned idx;
    if (LXx_FAIL(item.ChannelLookup(channel, &idx))) return def;
    CLxUser_ChannelRead read;
    if (!read.from(item)) return def;
    int v = def;
    if (LXx_FAIL(read.Integer(item, idx, &v))) return def;
    return v;
}

std::string readString(CLxUser_Item& item, const char* channel) {
    std::string s;
    CLxUser_ChannelRead read;
    if (read.from(item)) read.GetString(item, channel, s);
    return s;
}

// The edit action is the layer the user is editing (setup or animate mode).
// Writing there is undoable when done from inside a command.
static bool editWrite(CLxUser_Item& item, CLxUser_ChannelWrite& write) {
    CLxUser_Scene scene;
    if (!sceneOf(item, scene)) return false;
    CLxUser_SelectionService sel;
    LXtObjectID obj = nullptr;
    if (LXx_FAIL(scene.Channels(LXs_ACTIONLAYER_EDIT, sel.GetTime(), &obj))) return false;
    return write.take(obj);
}

bool writeInt(CLxUser_Item& item, const char* channel, int value) {
    unsigned idx;
    if (LXx_FAIL(item.ChannelLookup(channel, &idx))) return false;
    CLxUser_ChannelWrite write;
    if (!editWrite(item, write)) return false;
    return write.Set(item, idx, value);
}

bool writeString(CLxUser_Item& item, const char* channel, const std::string& value) {
    unsigned idx;
    if (LXx_FAIL(item.ChannelLookup(channel, &idx))) return false;
    CLxUser_ChannelWrite write;
    if (!editWrite(item, write)) return false;
    return write.Set(item, idx, value.c_str());
}

bool channelAnimated(CLxUser_Item& item, const char* channel) {
    unsigned idx;
    if (LXx_FAIL(item.ChannelLookup(channel, &idx))) return false;
    if (item.ChannelIsDriven(idx) == LXe_TRUE) return true;
    CLxUser_Scene scene;
    if (!sceneOf(item, scene)) return false;
    CLxUser_ChannelRead read;
    if (!read.from(scene)) return false;
    return read.IsAnimated(item, int(idx)) != 0;
}

} // namespace qkdc
