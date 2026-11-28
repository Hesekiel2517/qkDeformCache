// cache_commands.cpp -- qkDeformCache: user commands
//
//   qkdc.add                         add a cache to each selected mesh
//   qkdc.build    [item:<id>] [background] [activate]
//                                    record the evaluated mesh over the frame range;
//                                    background: a little at a time while idle
//   qkdc.cancel                      stop a background build
//   qkdc.activate [state:1|0] [item] play back from cache (bypasses deformers) / live
//   qkdc.clear    [item]             free the RAM cache, back to live
//   qkdc.save     [path] [item]      write the cache to a file
//   qkdc.load     [path] [item]      read a cache file
//   qkdc.memory   limit:<MB>         global RAM budget for all caches
//   qkdc.info                        print the state of all caches to the Event Log
//   qkdc.analyze  [scope] [select] [dialog]
//                                    measure which meshes make playback slow;
//                                    scope: auto (selection, else scene) | scene | selection
//   qkdc.cacheSuggested [activate] [dialog]
//                                    analyze, add caches to the meshes worth it,
//                                    build them in one pass and switch them on
//   qkdc.autoSwitch                  internal: auto mode display switch (no undo)
//   qkdc.reconcile                   internal: fix inconsistent states (after load,
//                                    or after "active" was toggled by hand)
//
// item:* means every cache in the scene, item:sel only the selection (no fallback).
// Without item: the selected cache items and the caches on selected meshes;
// build/activate/clear/info fall back to every cache in the scene.

#include "cache_analyze.hpp"
#include "cache_ops.hpp"
#include "cache_store.hpp"
#include "cache_actions.hpp"
#include "qkdc.hpp"
#include <algorithm>

#include <lxsdk/lx_stddialog.hpp>
#include <lxsdk/lx_vp.hpp>
#include <lxsdk/lxu_attrdesc.hpp>
#include <lxsdk/lxu_command.hpp>
#include <lxsdk/lxu_select.hpp>

namespace qkdc {


namespace {

bool currentScene(CLxUser_Scene& scene) {
    CLxSceneSelection ss;
    return ss.Get(scene);
}

// Report a plain-text error through Modo's "common" message table (%1).
void fail(CLxCommand& cmd, const std::string& text) {
    logError("%s", text.c_str());
    CLxUser_Message& m = cmd.cmd_message();
    m.SetCode(LXe_FAILED);
    m.SetMessage("common", "", 99);
    m.SetArgumentString(1, text.c_str());
    throw (LxResult) LXe_FAILED;
}

void info(CLxCommand& cmd, const std::string& text) {
    CLxUser_Message& m = cmd.cmd_message();
    m.SetCode(LXe_OK);
    m.SetMessage("common", "", 99);
    m.SetArgumentString(1, text.c_str());
}

// Modal info dialog with a plain text (the analysis report).
void showReport(const std::string& title, const std::string& text) {
    CLxUser_StdDialogService dlg;
    CLxUser_Message msg;
    if (!dlg.MessageAllocate(msg)) return;
    msg.SetCode(LXe_INFO);
    msg.SetMessage("common", "", 99);
    msg.SetArgumentString(1, text.c_str());
    dlg.MessageOpen(msg, title.c_str(), nullptr, nullptr);
}

void logLines(const std::string& text) {
    for (size_t a = 0; a < text.size();) {
        size_t b = text.find('\n', a);
        if (b == std::string::npos) b = text.size();
        if (b > a) logInfo("%s", text.substr(a, b - a).c_str());
        a = b + 1;
    }
}

void addBoolArg(CLxAttributeDesc& desc, const char* name, bool def) {
    desc.add(name, LXsTYPE_BOOLEAN);
    desc.arg_flag(LXfCMDARG_OPTIONAL);
    desc.default_val(def);
}

void addScopeArg(CLxAttributeDesc& desc) {
    desc.add("scope", LXsTYPE_STRING);
    desc.arg_flag(LXfCMDARG_OPTIONAL);
}

std::string readScopeArg(CLxCommand& cmd) {
    std::string s;
    cmd.cmd_read_arg("scope", s, "auto");
    return (s == "scene" || s == "selection") ? s : "auto";
}

void addItemArg(CLxAttributeDesc& desc) {
    desc.add("item", LXsTYPE_STRING);
    desc.arg_flag(LXfCMDARG_OPTIONAL);
}

std::string readItemArg(CLxCommand& cmd) {
    std::string s;
    cmd.cmd_read_arg("item", s, "");
    return s;
}

} // namespace

// ---------------------------------------------------------------------------
class CCmdAdd : public CLxCommand {
public:
    void execute() override {
        CLxUser_Scene scene;
        if (!currentScene(scene)) fail(*this, "no scene");
        CLxItemSelection sel;
        CLxItemSelection::ItemList list;
        sel.GetList(list);
        int added = 0;
        std::string last;
        for (auto& it : list) {
            if (!isMeshItem(it)) continue;
            CLxUser_Item cache;
            std::string msg;
            if (!addCache(scene, it, cache, msg)) fail(*this, msg);
            logInfo("%s", msg.c_str());
            last = msg;
            ++added;
        }
        if (!added) fail(*this, "Select one or more mesh items first.");
        info(*this, last);
    }
};

// ---------------------------------------------------------------------------
class CCmdBuild : public CLxCommand {
public:
    void setup_args(CLxAttributeDesc& desc) override {
        addItemArg(desc);
        addBoolArg(desc, "background", false);
        addBoolArg(desc, "activate", false);
        addBoolArg(desc, "add", false);
    }

    void execute() override {
        CLxUser_Scene scene;
        if (!currentScene(scene)) fail(*this, "no scene");
        // add: first give every selected mesh without a cache one.
        int add = 0;
        cmd_read_arg("add", add, 0);
        if (add) {
            CLxItemSelection sel;
            CLxItemSelection::ItemList list;
            sel.GetList(list);
            for (auto& it : list) {
                if (!isMeshItem(it)) continue;
                CLxUser_Item cache;
                std::string msg;
                if (!addCache(scene, it, cache, msg)) logError("%s", msg.c_str());
            }
        }
        std::vector<CLxUser_Item> caches;
        targetCaches(scene, readItemArg(*this), true, caches);
        if (caches.empty()) fail(*this, "No deform cache found. Select a mesh and run qkdc.add first.");
        int background = 0, activate = 0;
        cmd_read_arg("background", background, 0);
        cmd_read_arg("activate", activate, 0);

        if (background) {
            std::string msg;
            if (!startBackgroundBuild(caches, activate != 0, msg)) fail(*this, msg);
            info(*this, msg);
            return;
        }

        CLxUser_StdDialogService dlg;
        CLxUser_Monitor mon;
        dlg.MonitorAllocate("Building deform cache", mon);
        std::vector<std::string> msgs;
        const bool ok = buildCaches(caches, mon.test() ? &mon : nullptr, msgs);
        if (mon.test()) { mon.clear(); dlg.MonitorRelease(); }
        std::string summary;
        for (auto& m : msgs) summary += m + "\n";
        if (activate && ok)
            for (auto& cc : caches) { std::string m; if (!setActive(cc, true, m)) summary += m + "\n"; }
        if (!ok) fail(*this, summary);
        info(*this, summary);
    }
};

// Internal: completes a background build (runs when the last frame is in).
class CCmdBgFinish : public CLxCommand {
public:
    void execute() override {
        std::vector<std::string> msgs;
        finishBackgroundBuild(msgs);
        std::string s;
        for (auto& m : msgs) s += m + "\n";
        info(*this, s);
    }
};

// Internal: auto playback mode, switch between Modo's display and the
// plugin's drawing (cache_playback.cpp). A UI command: no undo entry.
class CCmdAutoSwitch : public CLxCommand {
public:
    void execute() override {
        CLxUser_Scene scene;
        if (currentScene(scene)) autoSwitch(scene, timelineMoving());
    }
};


// ---------------------------------------------------------------------------
// Action recording and the ride preview (cache_actions.cpp)
// ---------------------------------------------------------------------------
std::vector<std::string> splitKeys(const std::string& s) {
    std::vector<std::string> out;
    size_t a = 0;
    while (a <= s.size()) {
        size_t b = s.find(';', a);
        if (b == std::string::npos) b = s.size();
        std::string k = s.substr(a, b - a);
        while (!k.empty() && (k.front() == ' ' || k.front() == '{')) k.erase(0, 1);
        while (!k.empty() && (k.back() == ' ' || k.back() == '}')) k.pop_back();
        if (!k.empty()) out.push_back(k);
        a = b + 1;
    }
    return out;
}

class CCmdActionRecord : public CLxCommand {
public:
    void setup_args(CLxAttributeDesc& desc) override {
        desc.add("actions", LXsTYPE_STRING);
        desc.arg_flag(LXfCMDARG_OPTIONAL);
    }
    void execute() override {
        CLxUser_Scene scene;
        if (!currentScene(scene)) fail(*this, "no scene");
        std::string keys;
        cmd_read_arg("actions", keys, "");
        CLxUser_StdDialogService dlg;
        CLxUser_Monitor mon;
        dlg.MonitorAllocate("Recording actions", mon);
        std::string msg;
        const bool ok = recordActions(scene, splitKeys(keys), mon.test() ? &mon : nullptr, msg);
        if (mon.test()) { mon.clear(); dlg.MonitorRelease(); }
        logLines(msg);
        if (!ok) fail(*this, msg);
        info(*this, msg);
    }
};

class CCmdActionClear : public CLxCommand {
public:
    void setup_args(CLxAttributeDesc& desc) override {
        desc.add("actions", LXsTYPE_STRING);
        desc.arg_flag(LXfCMDARG_OPTIONAL);
    }
    void execute() override {
        std::string keys;
        cmd_read_arg("actions", keys, "");
        auto list = splitKeys(keys);
        if (list.empty()) ActionStore::instance().clear();
        for (auto& k : list) ActionStore::instance().remove(k);
        CLxUser_Scene scene;
        if (currentScene(scene)) { CLxUser_View3DportService vp; vp.InvalidateOverrider(scene, QKDC_PREVIEWTYPE); }
    }
};

class CCmdActionInfo : public CLxCommand {
public:
    void execute() override {
        auto recs = ActionStore::instance().all();
        if (recs.empty()) { logInfo("no recorded actions"); return; }
        for (auto& r : recs) {
            logInfo("action %s (%s): frames %d-%d, %zu item(s), %u mesh states, %.1f MB", r->name.c_str(), r->id.c_str(),
                    r->f0, r->f1, r->tracks.size(), r->uniqueFrames, double(r->bytes) / (1024.0 * 1024.0));
        }
    }
};

class CCmdProtoInfo : public CLxCommand {
public:
    void execute() override { logInfo("proto: %s", protoInfo().c_str()); }
};

// Creates the preview item if there is none, sets its schedule and switches it.
class CCmdPreview : public CLxCommand {
public:
    void setup_args(CLxAttributeDesc& desc) override {
        desc.add("schedule", LXsTYPE_STRING);
        desc.arg_flag(LXfCMDARG_OPTIONAL);
        addBoolArg(desc, "enable", true);
    }
    void execute() override {
        CLxUser_Scene scene;
        if (!currentScene(scene)) fail(*this, "no scene");
        CLxUser_SceneService svc;
        LXtItemType t = 0;
        svc.ItemTypeLookup(QKDC_PREVIEWTYPE, &t);
        // 1.3.3: the ride's preview item -- not one that only draws in a
        // zoomed view (Camera Kit Detail Zoom: header "only=zoom")
        CLxUser_Item prev;
        bool found = false;
        for (unsigned i = 0, n = unsigned(std::max(0, scene.NItems(t))); i < n && !found; ++i) {
            CLxUser_Item it;
            if (scene.GetItem(t, i, it) && readString(it, "schedule").find("only=zoom") == std::string::npos) {
                prev = it;
                found = true;
            }
        }
        if (!found) {
            if (!scene.NewItem(t, prev)) fail(*this, "cannot create the preview item");
            prev.SetName("Ride Preview");
        }
        int enable = 1;
        cmd_read_arg("enable", enable, 1);
        std::string sched;
        if (cmd_read_arg("schedule", sched, "")) writeString(prev, "schedule", sched);
        writeInt(prev, "enable", enable);
        CLxUser_View3DportService vp;
        vp.InvalidateOverrider(scene, QKDC_PREVIEWTYPE);
        const auto entries = parseSchedule(readString(prev, "schedule"));
        int missing = 0;
        for (auto& e : entries) if (!e.action.empty() && !ActionStore::instance().find(e.action)) ++missing;
        if (missing) logError("ride preview: %d of %zu scheduled action(s) are not recorded yet (qkdc.actionRecord)", missing, entries.size());
        info(*this, "ride preview: " + std::to_string(entries.size()) + " entries");
    }
};

class CCmdCancel : public CLxCommand {
public:
    void execute() override { cancelBackgroundBuild(); }
};

// ---------------------------------------------------------------------------
class CCmdActivate : public CLxCommand {
public:
    void setup_args(CLxAttributeDesc& desc) override {
        desc.add("state", LXsTYPE_INTEGER);
        desc.arg_flag(LXfCMDARG_OPTIONAL);
        desc.default_val(-1);
        addItemArg(desc);
        desc.add("force", LXsTYPE_BOOLEAN);
        desc.arg_flag(LXfCMDARG_OPTIONAL);
        desc.default_val(false);
    }

    void execute() override {
        CLxUser_Scene scene;
        if (!currentScene(scene)) fail(*this, "no scene");
        std::vector<CLxUser_Item> caches;
        targetCaches(scene, readItemArg(*this), true, caches);
        if (caches.empty()) fail(*this, "No deform cache found.");

        int state = -1, force = 0;
        cmd_read_arg("state", state, -1);
        cmd_read_arg("force", force, 0);
        // Toggle: if any target is active, switch all off; otherwise on.
        if (state < 0) {
            state = 1;
            for (auto& c : caches) if (readInt(c, QKDC_CH_ACTIVE)) { state = 0; break; }
        }
        std::string summary;
        bool ok = true;
        for (auto& c : caches) {
            std::string msg;
            if (!setActive(c, state != 0, msg, force != 0)) ok = false;
            summary += msg + "\n";
        }
        if (!ok) fail(*this, summary);
        info(*this, summary);
    }
};

// ---------------------------------------------------------------------------
class CCmdClear : public CLxCommand {
public:
    void setup_args(CLxAttributeDesc& desc) override { addItemArg(desc); }
    void execute() override {
        CLxUser_Scene scene;
        if (!currentScene(scene)) fail(*this, "no scene");
        std::vector<CLxUser_Item> caches;
        targetCaches(scene, readItemArg(*this), true, caches);
        for (auto& c : caches) clearCache(c);
        logInfo("cleared %zu cache(s); %zu MB in use", caches.size(),
                MemoryBudget::instance().used() >> 20);
    }
};

// ---------------------------------------------------------------------------
class CCmdSave : public CLxCommand {
public:
    void setup_args(CLxAttributeDesc& desc) override {
        desc.add("path", LXsTYPE_FILEPATH);
        desc.arg_flag(LXfCMDARG_OPTIONAL);
        addItemArg(desc);
    }
    void execute() override { run(true); }

    void run(bool save) {
        CLxUser_Scene scene;
        if (!currentScene(scene)) fail(*this, "no scene");
        std::vector<CLxUser_Item> caches;
        targetCaches(scene, readItemArg(*this), false, caches);
        if (caches.empty()) fail(*this, "Select a cache item or its mesh.");
        std::string path;
        cmd_read_arg("path", path, "");
        if (!path.empty() && caches.size() > 1) fail(*this, "A path can only be given for a single cache.");
        std::string summary;
        bool ok = true;
        for (auto& c : caches) {
            std::string p = path.empty() ? readString(c, QKDC_CH_FILE) : path;
            if (p.empty()) { ok = false; summary += itemIdent(c) + ": no path (set Cache File)\n"; continue; }
            std::string msg;
            if (!(save ? saveCache(c, p, msg) : loadCache(c, p, msg))) ok = false;
            summary += msg + "\n";
        }
        if (!ok) fail(*this, summary);
        info(*this, summary);
    }
};

class CCmdLoad : public CCmdSave {
public:
    void execute() override { run(false); }
};

// ---------------------------------------------------------------------------
class CCmdMemory : public CLxCommand {
public:
    void setup_args(CLxAttributeDesc& desc) override {
        desc.add("limit", LXsTYPE_INTEGER);
        desc.arg_flag(LXfCMDARG_OPTIONAL);
        desc.default_val(0);
    }
    void execute() override {
        int mb = 0;
        if (cmd_read_arg("limit", mb, 0) && mb > 0)
            MemoryBudget::instance().setLimit(size_t(mb) << 20);
        const std::string s = "deform cache memory: " + std::to_string(MemoryBudget::instance().used() >> 20) +
                              " MB used of " + std::to_string(MemoryBudget::instance().limit() >> 20) + " MB";
        logInfo("%s", s.c_str());
        info(*this, s);
    }
};

// ---------------------------------------------------------------------------
class CCmdInfo : public CLxCommand {
public:
    void execute() override {
        CLxUser_Scene scene;
        if (!currentScene(scene)) return;
        std::vector<CLxUser_Item> caches;
        sceneCacheItems(scene, caches);
        if (caches.empty()) logInfo("no deform caches in this scene");
        for (auto& c : caches) logInfo("%s", describeCache(c).c_str());
        logInfo("memory: %zu MB used of %zu MB", MemoryBudget::instance().used() >> 20,
                MemoryBudget::instance().limit() >> 20);
    }
};

// ---------------------------------------------------------------------------
class CCmdReconcile : public CLxCommand {
public:
    void execute() override {
        CLxUser_Scene scene;
        if (currentScene(scene)) reconcileScene(scene);
    }
};

// ---------------------------------------------------------------------------
class CCmdAnalyze : public CLxCommand {
public:
    void setup_args(CLxAttributeDesc& desc) override {
        addBoolArg(desc, "select", false);
        addBoolArg(desc, "dialog", true);
        addScopeArg(desc);
    }
    void execute() override {
        CLxUser_Scene scene;
        if (!currentScene(scene)) fail(*this, "no scene");
        int sel = 0, dialog = 1;
        cmd_read_arg("select", sel, 0);
        cmd_read_arg("dialog", dialog, 1);

        SceneReport rep;
        {
            CLxUser_StdDialogService dlg;
            CLxUser_Monitor mon;
            dlg.MonitorAllocate("Analysing playback", mon);
            analyzeScene(scene, rep, mon.test() ? &mon : nullptr, readScopeArg(*this));
            if (mon.test()) { mon.clear(); dlg.MonitorRelease(); }
        }
        const std::string text = formatReport(rep);
        logLines(text);
        if (sel) {
            CLxItemSelection s;
            bool first = true;
            for (auto& m : rep.meshes) {
                if (!m.suggest) continue;
                if (first) { s.Clear(); first = false; }
                CLxUser_Item it(m.mesh);
                s.Select(it);
            }
        }
        if (dialog) showReport("Deform Cache: Analysis", text);
        info(*this, text);
    }
};

// ---------------------------------------------------------------------------
class CCmdCacheSuggested : public CLxCommand {
public:
    void setup_args(CLxAttributeDesc& desc) override {
        addBoolArg(desc, "activate", true);
        addBoolArg(desc, "dialog", true);
        addBoolArg(desc, "background", false);
        addScopeArg(desc);
    }
    void execute() override {
        CLxUser_Scene scene;
        if (!currentScene(scene)) fail(*this, "no scene");
        int activate = 1, dialog = 1;
        cmd_read_arg("activate", activate, 1);
        cmd_read_arg("dialog", dialog, 1);

        CLxUser_StdDialogService dlg;
        SceneReport rep;
        {
            CLxUser_Monitor mon;
            dlg.MonitorAllocate("Analysing playback", mon);
            analyzeScene(scene, rep, mon.test() ? &mon : nullptr, readScopeArg(*this));
            if (mon.test()) { mon.clear(); dlg.MonitorRelease(); }
        }
        std::string text = formatReport(rep);
        logLines(text);

        std::vector<CLxUser_Item> caches;
        for (auto& m : rep.meshes) {
            if (!m.suggest) continue;
            CLxUser_Item mesh(m.mesh), cache;
            std::string msg;
            if (!addCache(scene, mesh, cache, msg)) { logError("%s", msg.c_str()); continue; }
            caches.push_back(cache);
        }
        if (caches.empty()) {
            text += "\nNothing to cache.";
            if (dialog) showReport("Deform Cache", text);
            info(*this, text);
            return;
        }

        int background = 0;
        cmd_read_arg("background", background, 0);
        if (background) {
            std::string msg;
            if (!startBackgroundBuild(caches, activate != 0, msg)) fail(*this, msg);
            text += "\n" + msg + "; progress is shown at the bottom of the viewports.\n";
            if (dialog) showReport("Deform Cache", text);
            info(*this, text);
            return;
        }

        std::vector<std::string> msgs;
        {
            CLxUser_Monitor mon;
            dlg.MonitorAllocate("Building deform caches", mon);
            buildCaches(caches, mon.test() ? &mon : nullptr, msgs);
            if (mon.test()) { mon.clear(); dlg.MonitorRelease(); }
        }
        text += "\nBuilt:\n";
        for (auto& m : msgs) text += "  " + m + "\n";
        if (activate) {
            int on = 0;
            for (auto& c : caches) {
                std::string msg;
                if (setActive(c, true, msg)) ++on; else logError("%s", msg.c_str());
            }
            text += std::to_string(on) + " of " + std::to_string(caches.size()) + " cache(s) switched on.\n";
        }
        if (dialog) showReport("Deform Cache", text);
        info(*this, text);
    }
};

// ---------------------------------------------------------------------------
static CLxMeta_Command<CCmdAdd>      g_cmdAdd("qkdc.add");
static CLxMeta_Command<CCmdBuild>    g_cmdBuild("qkdc.build");
static CLxMeta_Command<CCmdActivate> g_cmdActivate("qkdc.activate");
static CLxMeta_Command<CCmdClear>    g_cmdClear("qkdc.clear");
static CLxMeta_Command<CCmdSave>     g_cmdSave("qkdc.save");
static CLxMeta_Command<CCmdLoad>     g_cmdLoad("qkdc.load");
static CLxMeta_Command<CCmdMemory>   g_cmdMemory("qkdc.memory");
static CLxMeta_Command<CCmdInfo>     g_cmdInfo("qkdc.info");
static CLxMeta_Command<CCmdReconcile> g_cmdReconcile("qkdc.reconcile");
static CLxMeta_Command<CCmdAnalyze>  g_cmdAnalyze("qkdc.analyze");
static CLxMeta_Command<CCmdBgFinish> g_cmdBgFinish("qkdc.bgFinish");
static CLxMeta_Command<CCmdCancel>   g_cmdCancel("qkdc.cancel");
static CLxMeta_Command<CCmdAutoSwitch> g_cmdAutoSwitch("qkdc.autoSwitch");
static CLxMeta_Command<CCmdActionRecord> g_cmdActionRecord("qkdc.actionRecord");
static CLxMeta_Command<CCmdActionClear>  g_cmdActionClear("qkdc.actionClear");
static CLxMeta_Command<CCmdActionInfo>   g_cmdActionInfo("qkdc.actionInfo");
static CLxMeta_Command<CCmdPreview>      g_cmdPreview("qkdc.preview");
static CLxMeta_Command<CCmdCacheSuggested> g_cmdCacheSuggested("qkdc.cacheSuggested");
static CLxMeta_Command<CCmdProtoInfo> g_cmdProtoInfo("qkdc.protoInfo");

void setupCommandMeta(CLxMeta& root) {
    // Undoable model commands: they create items and edit channels.
    g_cmdAdd.set_type_model();
    g_cmdBuild.set_type_model();
    g_cmdActivate.set_type_model();
    g_cmdClear.set_type_model();
    g_cmdLoad.set_type_model();
    g_cmdSave.set_type_model();
    g_cmdMemory.set_type_UI();
    g_cmdInfo.set_type_UI();
    g_cmdReconcile.set_type_model();
    g_cmdAnalyze.set_type_model();          // may change the selection
    g_cmdBgFinish.set_type_model();
    g_cmdCancel.set_type_UI();
    g_cmdAutoSwitch.set_type_UI();
    g_cmdActionRecord.set_type_UI();     // switches actions and back; changes nothing
    g_cmdActionClear.set_type_UI();
    g_cmdActionInfo.set_type_UI();
    g_cmdPreview.set_type_model();       // creates / edits the preview item
    g_cmdCacheSuggested.set_type_model();
    g_cmdProtoInfo.set_type_UI();

    root.add(&g_cmdAdd);
    root.add(&g_cmdBuild);
    root.add(&g_cmdActivate);
    root.add(&g_cmdClear);
    root.add(&g_cmdSave);
    root.add(&g_cmdLoad);
    root.add(&g_cmdMemory);
    root.add(&g_cmdInfo);
    root.add(&g_cmdReconcile);
    root.add(&g_cmdAnalyze);
    root.add(&g_cmdBgFinish);
    root.add(&g_cmdCancel);
    root.add(&g_cmdAutoSwitch);
    root.add(&g_cmdActionRecord);
    root.add(&g_cmdActionClear);
    root.add(&g_cmdActionInfo);
    root.add(&g_cmdPreview);
    root.add(&g_cmdCacheSuggested);
    root.add(&g_cmdProtoInfo);
}

} // namespace qkdc
