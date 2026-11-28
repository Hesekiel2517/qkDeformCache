// cache_listener.cpp -- qkDeformCache: keep caches honest when the scene changes
//
// Any edit that could change how a cached mesh deforms (keys, channel values,
// deformer links) marks the scene's caches stale. If a cache is playing back,
// it is switched back to live at the end of the user's command, inside the
// same undo step -- so the user immediately sees the rig react, and a single
// undo restores both the edit and the cached playback.
//
// Frames are not deleted on edit: after an undo they are valid again. The
// stale flag only blocks re-activation until the cache is rebuilt.

#include "cache_ops.hpp"
#include "cache_store.hpp"
#include "qkdc.hpp"

#include <lxsdk/lx_command.hpp>
#include <lxsdk/lx_listener.hpp>
#include <lxsdk/lx_package.hpp>
#include <lxsdk/lx_visitor.hpp>
#include <lxsdk/lxu_select.hpp>

#include <cstring>

namespace qkdc {

namespace {

// Channels that only affect display or selection, never point positions.
bool displayOnlyChannel(const char* name) {
    static const char* const kNames[] = {
        "select", "lock", "visible", "render", "glstate", "hVisible", "drawShape", "size",
        "glsurf", "silhouette", "dissolve", "wireColor", "fillColor", "wireAlpha", "fillAlpha",
        "isolate", "drawSurf", "drawWire", "useColor", "color", "glstate",
        // Draw Options package (glDraw)
        "style", "wire", "smooth", "wireOptions", "fillOptions", "solidOptions", nullptr };
    for (int i = 0; kNames[i]; ++i) if (std::strcmp(name, kNames[i]) == 0) return true;
    static const char* const kPrefixes[] = { "wireColor", "fillColor", "solidColor", nullptr };
    for (int i = 0; kPrefixes[i]; ++i) if (std::strncmp(name, kPrefixes[i], std::strlen(kPrefixes[i])) == 0) return true;
    return false;
}

// A deformer that an active cache switched off itself, and that is still off:
// reports about it are the cache's own doing, not a scene edit.
bool bypassedByActiveCache(CLxUser_Item& item) {
    if (readInt(item, "enable", 1) != 0) return false;
    LXtObjectID obj = nullptr;
    CLxUser_Scene scene;
    if (LXx_FAIL(item.Context(&obj)) || !scene.take(obj)) return false;
    std::vector<CLxUser_Item> caches;
    sceneCacheItems(scene, caches);
    const std::string key = itemIdent(item) + "=1;";
    for (auto& c : caches)
        if (readInt(c, QKDC_CH_ACTIVE) && readString(c, QKDC_CH_SAVED).find(key) != std::string::npos) return true;
    return false;
}

bool ignoredItemType(CLxUser_Item& item) {
    static CLxUser_SceneService svc;
    static const LXtItemType kTypes[] = {
        svc.ItemType(QKDC_ITEMTYPE),
        svc.ItemType(QKDC_PREVIEWTYPE),
        svc.ItemType(LXsITYPE_TEXTURELAYER),   // whole shader tree
        svc.ItemType(LXsITYPE_RENDEROUTPUT),
        svc.ItemType(LXsITYPE_POLYRENDER),     // render settings (resolution, frame range ...)
        svc.ItemType(LXsITYPE_SCENE),
        svc.ItemType(LXsITYPE_VIDEOCLIP),
        svc.ItemType(LXsITYPE_GROUP),
        svc.ItemType(LXsITYPE_CAMERA),
        svc.ItemType(LXsITYPE_LIGHT),
        svc.ItemType(LXsITYPE_ENVIRONMENT),
    };
    for (LXtItemType t : kTypes) if (t && item.IsA(t)) return true;
    return false;
}

// ---------------------------------------------------------------------------
// Runs at the end of the root-level undoable command that caused an edit.
class CBypassVisitor : public CLxImpl_Visitor, public CLxSingletonPolymorph {
public:
    LXxSINGLETON_METHOD
    CBypassVisitor() { AddInterface(new CLxIfc_Visitor<CBypassVisitor>); }

    LxResult vis_Evaluate() override {
        CLxSceneSelection ss;
        CLxUser_Scene scene;
        if (!ss.Get(scene)) return LXe_OK;
        std::vector<CLxUser_Item> caches;
        sceneCacheItems(scene, caches);
        for (auto& c : caches) {
            if (!readInt(c, QKDC_CH_ACTIVE)) continue;
            std::string msg;
            setActive(c, false, msg);
            logInfo("scene edited -- %s (rebuild to play from cache again)", msg.c_str());
        }
        return LXe_OK;
    }
};

// Runs reconcileScene() at the end of the command that edited "active".
class CSyncVisitor : public CLxImpl_Visitor, public CLxSingletonPolymorph {
public:
    LXxSINGLETON_METHOD
    CSyncVisitor() { AddInterface(new CLxIfc_Visitor<CSyncVisitor>); }
    LxResult vis_Evaluate() override {
        CLxSceneSelection ss;
        CLxUser_Scene scene;
        if (ss.Get(scene)) { reconcileScene(scene); resetModifiers(scene); }
        return LXe_OK;
    }
};

CSyncVisitor& syncVisitor() {
    static CSyncVisitor* v = new CSyncVisitor;
    return *v;
}

CBypassVisitor& bypassVisitor() {
    static CBypassVisitor* v = new CBypassVisitor;   // lives for the session
    return *v;
}

// ---------------------------------------------------------------------------
class CListener : public CLxImpl_SceneItemListener, public CLxSingletonPolymorph {
public:
    LXxSINGLETON_METHOD
    CListener() { AddInterface(new CLxIfc_SceneItemListener<CListener>); }

    void sil_ChannelValue(const char* /*action*/, ILxUnknownID itemObj, unsigned index) override {
        if (SuppressListener::active()) return;
        CLxUser_Item item(itemObj);
        if (!item.test()) return;
        if (isCacheItem(item)) {
            // "active" edited directly (Channels panel, item.channel): make
            // the deformer bypass follow at the end of the command.
            const char* name = nullptr;
            if (LXx_OK(item.ChannelName(index, &name)) && name &&
                (std::strcmp(name, QKDC_CH_ACTIVE) == 0 || std::strcmp(name, QKDC_CH_DISPLAY) == 0)) {
                CLxUser_CommandService cmd;
                cmd.DoAtEndOfRootLevelUndoableCommand((ILxUnknownID) syncVisitor());
            }
            return;
        }
        if (ignoredItemType(item)) return;
        const char* chan = nullptr;
        if (LXx_OK(item.ChannelName(index, &chan)) && chan && displayOnlyChannel(chan)) return;
        // A mesh's only "enable" channel is the Draw Options one (display only).
        if (chan && std::strcmp(chan, "enable") == 0 && isMeshItem(item)) return;
        if (chan && consumeOwnChannelEvent(item, chan)) return;   // our own edit, reported late
        if (chan && std::strcmp(chan, "enable") == 0 && bypassedByActiveCache(item)) return;
        sceneEdited(item, chan ? chan : "?");
    }

    void sil_LinkAdd(const char* graph, ILxUnknownID from, ILxUnknownID /*to*/) override { link(graph, from); }
    void sil_LinkRemAfter(const char* graph, ILxUnknownID from, ILxUnknownID /*to*/) override { link(graph, from); }

    void sil_ItemRemove(ILxUnknownID itemObj) override {
        CLxUser_Item item(itemObj);
        if (isCacheItem(item)) Registry::instance().remove(itemIdent(item));
    }

private:
    void link(const char* graph, ILxUnknownID from) {
        if (SuppressListener::active() || !graph) return;
        if (std::strcmp(graph, LXsGRAPH_DEFORMERS) != 0 && std::strcmp(graph, LXsGRAPH_DEFORMTREE) != 0) return;
        CLxUser_Item item(from);
        if (!item.test() || isCacheItem(item)) return;
        if (consumeOwnLinkEvent(itemIdent(item))) return;
        sceneEdited(item, "link");
    }

    void sceneEdited(CLxUser_Item& item, const char* what) {
        backgroundSceneEdited();   // a running background build starts over
        LXtObjectID obj = nullptr;
        CLxUser_Scene scene;
        if (LXx_FAIL(item.Context(&obj)) || !scene.take(obj)) return;

        std::vector<CLxUser_Item> caches;
        sceneCacheItems(scene, caches);
        bool anyActive = false;
        for (auto& c : caches) {
            auto store = Registry::instance().find(itemIdent(c));
            if (store && store->frameCount() && !store->stale()) {
                store->setStale(true);
                logInfo("%s: marked stale (edit on %s, %s)", itemIdent(c).c_str(), itemIdent(item).c_str(), what);
            }
            if (readInt(c, QKDC_CH_ACTIVE)) anyActive = true;
        }
        if (!anyActive) return;

        // Registering the same visitor twice within one command is a no-op in
        // Modo, so this is safe to call for every event. Outside an undoable
        // command (e.g. during undo itself) the call fails and we only keep
        // the stale flag.
        CLxUser_CommandService cmd;
        cmd.DoAtEndOfRootLevelUndoableCommand((ILxUnknownID) bypassVisitor());
    }
};

CLxSingletonListener<CListener>& listener() {
    static CLxSingletonListener<CListener>* l = new CLxSingletonListener<CListener>;
    return *l;
}

} // namespace

void acquireListener() {
    acquireAnimListener();
    auto& l = listener();
    if (l.count == 0) l.acquire();
}

} // namespace qkdc
