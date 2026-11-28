// cache_ops.cpp -- qkDeformCache: build / activate / clear / save / load
#include "cache_ops.hpp"
#include "cache_store.hpp"
#include "mesh_capture.hpp"
#include "qkdc.hpp"

#include <lxsdk/lxu_select.hpp>
#include <lxsdk/lx_command.hpp>
#include <lxsdk/lx_scripts.hpp>
#include <lxsdk/lx_visitor.hpp>
#include <lxsdk/lx_vp.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <memory>
#include <set>
#include <sstream>

namespace qkdc {

namespace {

bool sceneOf(CLxUser_Item& item, CLxUser_Scene& scene) {
    LXtObjectID obj = nullptr;
    return LXx_OK(item.Context(&obj)) && scene.take(obj);
}

std::string itemName(CLxUser_Item& item) {
    std::string n;
    item.GetUniqueName(n);
    return n.empty() ? itemIdent(item) : n;
}

void addUnique(std::vector<CLxUser_Item>& list, CLxUser_Item& it) {
    for (auto& x : list) if (x == it) return;
    list.push_back(it);
}

// savedState format: "[#fast;]ident=value;ident=value". value >= 0: the
// deformer's previous enable state; value < 0: the deformer was unlinked from
// the mesh and goes back to position (-value - 1).
constexpr const char* kFastMarker = "#fast;";
constexpr const char* kAutoMarker = "#auto;";   // fast drawing only while the timeline moves
constexpr const char* kOffMarker  = "#off;";    // entries kept after restoring, for undo safety
// Playback mode the savedState was written for: 0 deformer, 1 fast, 2 auto.
int savedMode(const std::string& s) {
    if (s.rfind(kFastMarker, 0) == 0) return 1;
    if (s.rfind(kAutoMarker, 0) == 0) return 2;
    return 0;
}

std::vector<std::pair<std::string, int>> parseSaved(const std::string& s) {
    std::vector<std::pair<std::string, int>> out;
    std::stringstream ss(s);
    std::string tok;
    while (std::getline(ss, tok, ';')) {
        const auto eq = tok.rfind('=');
        if (eq == std::string::npos || eq == 0) continue;
        out.emplace_back(tok.substr(0, eq), std::atoi(tok.c_str() + eq + 1));
    }
    return out;
}

// Fast mode hides the mesh with its eye ("visible" = off): Modo then neither
// draws it nor rebuilds its display data, which is what costs the time. The
// mesh still carries the exact cached positions, and "render" is set to "on"
// (when it was "default") so renderers keep rendering it. The plugin draws the
// mesh in the viewport itself (cache_draw.cpp). Previous values are recorded
// in savedState as "@vis=..;@rnd=..;".
// Channel values: visible 0 default, 1 on, 2 off, 3 allOff; render 0 default,
// 1 on, 2 off.
// Mesh instances of a mesh (forward links in the "meshInst" graph).
void meshInstances(CLxUser_Item& mesh, std::vector<CLxUser_Item>& out) {
    out.clear();
    CLxUser_ItemGraph graph;
    if (!graph.from(mesh, "meshInst")) return;
    const unsigned n = graph.Forward(mesh);
    for (unsigned i = 0; i < n; ++i) {
        CLxUser_Item it;
        if (graph.Forward(mesh, i, it)) out.push_back(it);
    }
}

// Hide one item with its eye but keep it rendering. Returns false if the
// user had hidden it already (then it is left alone).
bool hideItem(CLxUser_Item& item, int vis, int rnd, bool hideNow = true) {
    if (vis == 2 || vis == 3) return false;
    if (rnd == 0) writeOwnInt(item, "render", 1);
    if (hideNow) writeOwnInt(item, "visible", 2);
    return true;
}

// hideNow = false (auto mode while stopped): only prepare (render on, record);
// the eye is switched by autoSwitch() when playback or scrubbing starts.
std::string hideMesh(CLxUser_Item& mesh, bool hideNow = true) {
    // Read everything first: instances inherit the mesh's visibility, so
    // their values change once the mesh is hidden.
    std::vector<CLxUser_Item> inst;
    meshInstances(mesh, inst);
    std::vector<std::pair<int, int>> instVals;
    for (auto& i : inst) instVals.emplace_back(readInt(i, "visible"), readInt(i, "render"));
    const int vis = readInt(mesh, "visible");
    const int rnd = readInt(mesh, "render");

    std::string rec = "@vis=" + std::to_string(vis) + ";@rnd=" + std::to_string(rnd) + ";";
    hideItem(mesh, vis, rnd, hideNow);
    // Instances are drawn by the plugin as well (cache_draw.cpp).
    for (size_t k = 0; k < inst.size(); ++k) {
        const std::string id = itemIdent(inst[k]);
        rec += "@ivis." + id + "=" + std::to_string(instVals[k].first) + ";@irnd." + id + "=" +
               std::to_string(instVals[k].second) + ";";
        hideItem(inst[k], instVals[k].first, instVals[k].second, hideNow);
    }
    return rec;
}

void showMesh(CLxUser_Item& mesh, const std::vector<std::pair<std::string, int>>& saved) {
    for (auto& kv : saved) {
        if (kv.first == "@vis") writeOwnInt(mesh, "visible", kv.second);
        if (kv.first == "@rnd") writeOwnInt(mesh, "render", kv.second);
    }
    // Instances: "@ivis.<ident>" / "@irnd.<ident>".
    CLxUser_Scene scene;
    if (sceneOf(mesh, scene)) {
        for (auto& kv : saved) {
            const bool v = kv.first.rfind("@ivis.", 0) == 0, r = kv.first.rfind("@irnd.", 0) == 0;
            if (!v && !r) continue;
            CLxUser_Item it;
            if (scene.GetItemByIdent(kv.first.c_str() + 6, it)) writeOwnInt(it, v ? "visible" : "render", kv.second);
        }
    }
    // Scenes saved by an earlier build hid the mesh through Draw Options.
    if (mesh.PackageTest("glDraw") != LXe_TRUE) return;
    for (auto& kv : saved) {
        if (kv.first == "@style")   writeOwnInt(mesh, "style", kv.second);
        if (kv.first == "@wire")    writeOwnInt(mesh, "wire", kv.second);
        if (kv.first == "@denable") writeOwnInt(mesh, "enable", kv.second);
    }
}

// Meshes a deformer acts on (its forward links in the deformers graph).
void deformerTargets(CLxUser_Item& d, std::vector<CLxUser_Item>& out) {
    out.clear();
    CLxUser_ItemGraph graph;
    if (!graph.from(d, LXsGRAPH_DEFORMERS)) return;
    const unsigned n = graph.Forward(d);
    for (unsigned i = 0; i < n; ++i) {
        CLxUser_Item it;
        if (graph.Forward(d, i, it) && isMeshItem(it)) out.push_back(it);
    }
}

// True if the mesh's positions come from its cache, so its deformers are not
// needed. Not the case for a cache with changing topology: that one only
// draws the viewport, the mesh itself keeps evaluating its rig.
bool meshPlaysFromCache(CLxUser_Item& mesh) {
    CLxUser_Item c;
    if (!meshCacheItem(mesh, c) || readInt(c, QKDC_CH_ACTIVE) == 0) return false;
    auto store = Registry::instance().find(itemIdent(c));
    return !store || store->constantTopology();
}

// Removes the enable record of one deformer ("ident=<value>;") from a
// savedState string; returns the recorded value, or -1 if there was none.
int takeEnableRecord(std::string& saved, const std::string& ident) {
    std::string out;
    int value = -1;
    size_t a = 0;
    while (a < saved.size()) {
        size_t b = saved.find(';', a);
        if (b == std::string::npos) b = saved.size();
        const std::string tok = saved.substr(a, b - a);
        const size_t eq = tok.rfind('=');
        const bool mine = eq != std::string::npos && tok.compare(0, eq, ident) == 0 && eq == ident.size() &&
                          tok[0] != '@' && tok[0] != '#' && std::atoi(tok.c_str() + eq + 1) >= 0;
        if (mine && value < 0) value = std::atoi(tok.c_str() + eq + 1);
        else if (!tok.empty()) out += tok + ";";
        a = b + 1;
    }
    saved = out;
    return value;
}

// Puts deformers listed as unlinked in a savedState string back onto the mesh,
// skipping any that are linked already. Undo can leave the string and the
// graph out of step (Modo undoes the links but not the string), so this never
// trusts the string alone and never creates a second link.
int relinkMissing(CLxUser_Scene& scene, CLxUser_Item& mesh, const std::string& saved) {
    std::vector<std::pair<int, CLxUser_Item>> relink;
    for (auto& kv : parseSaved(saved)) {
        CLxUser_Item d;
        if (kv.second < 0 && scene.GetItemByIdent(kv.first.c_str(), d)) relink.emplace_back(-kv.second - 1, d);
    }
    if (relink.empty()) return 0;
    std::sort(relink.begin(), relink.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
    CLxUser_ItemGraph graph;
    if (!graph.from(mesh, LXsGRAPH_DEFORMERS)) return 0;
    int restored = 0;
    for (auto& r : relink) {
        const unsigned n = graph.Reverse(mesh);
        bool linked = false;
        for (unsigned i = 0; i < n && !linked; ++i) {
            CLxUser_Item it;
            linked = graph.Reverse(mesh, i, it) && itemIdent(it) == itemIdent(r.second);
        }
        if (linked) continue;
        const int pos = std::min(r.first, int(n));
        expectOwnLinkEvent(itemIdent(r.second));
        if (LXx_OK(graph.SetLink(r.second, -1, mesh, pos)) || LXx_OK(graph.AddLink(r.second, mesh))) ++restored;
        else logError("%s: could not relink deformer %s", itemIdent(mesh).c_str(), itemIdent(r.second).c_str());
    }
    return restored;
}

} // namespace

// ---------------------------------------------------------------------------
void targetCaches(CLxUser_Scene& scene, const std::string& spec, bool allIfNone,
                  std::vector<CLxUser_Item>& out) {
    if (spec == "*") { out.clear(); sceneCacheItems(scene, out); return; }
    if (spec == "sel") { targetCaches(scene, std::string(), false, out); return; }   // selection only
    out.clear();
    auto consider = [&](CLxUser_Item& it) {
        if (isCacheItem(it)) { addUnique(out, it); return; }
        CLxUser_Item c;
        if (isMeshItem(it) && meshCacheItem(it, c)) addUnique(out, c);
    };

    if (!spec.empty()) {
        CLxUser_Item it;
        if (scene.GetItemByIdent(spec.c_str(), it) || scene.GetItem(spec.c_str(), it)) consider(it);
        return;
    }

    CLxItemSelection sel;
    CLxItemSelection::ItemList list;
    sel.GetList(list);
    for (auto& it : list) consider(it);

    if (out.empty() && allIfNone) sceneCacheItems(scene, out);
}

// ---------------------------------------------------------------------------
bool addCache(CLxUser_Scene& scene, CLxUser_Item& mesh, CLxUser_Item& cache, std::string& msg) {
    if (meshCacheItem(mesh, cache)) { msg = itemName(mesh) + " already has a cache"; return true; }

    CLxUser_SceneService svc;
    if (!scene.NewItem(svc.ItemType(QKDC_ITEMTYPE), cache)) { msg = "could not create cache item"; return false; }
    const std::string name = itemName(mesh) + " Cache";
    cache.SetName(name.c_str());

    CLxUser_ItemGraph graph;
    if (!graph.from(scene, LXsGRAPH_DEFORMERS) || LXx_FAIL(graph.AddLink(cache, mesh))) {
        msg = "could not link cache to " + itemName(mesh);
        return false;
    }

    // Default range = scene range.
    SceneTiming tm = sceneTiming(scene);
    writeInt(cache, QKDC_CH_FSTART, int(std::lround(tm.start * tm.fps)));
    writeInt(cache, QKDC_CH_FEND,   int(std::lround(tm.end   * tm.fps)));

    acquireListener();
    msg = "added " + name;
    return true;
}

// ---------------------------------------------------------------------------
namespace {

// One cache being recorded in a multi-cache build.
struct BuildJob {
    CLxUser_Item cache, mesh;
    std::shared_ptr<MeshCache> store;
    std::vector<Tick> ticks;             // this cache's sample times
    size_t next = 0;                     // next index into ticks
    int f0 = 0, f1 = 0, sub = 1;
    bool strict = false, failed = false, overBudget = false;
    CaptureState state;
    int stored = 0;
    double ms = 0.0;                     // time spent capturing this mesh
    std::string error;
};

void finishJob(CLxUser_Scene& scene, BuildJob& j, bool aborted, std::string& msg) {
    if (j.failed) {
        j.store->clear();
        msg = itemName(j.cache) + ": " + j.error;
        logError("%s", msg.c_str());
        return;
    }
    // Display layout for the plug-in's own drawing. Constant topology: Modo's
    // layout, so the mesh looks as Modo shows it; if that cannot be matched
    // (e.g. subdivision display), the cached polygons. Changing topology is
    // always drawn from the polygons of each frame (cache_draw.cpp).
    std::string glNote;
    if (j.stored && j.store->constantTopology()) {
        const Tick first = j.store->firstTick();
        FramePtr f = j.store->get(first);
        auto layout = std::make_shared<GLLayout>();
        std::string gerr;
        if (f && captureGLLayout(scene, j.mesh, toSeconds(first), f->pos, *layout, &gerr)) {
            j.store->setGLLayout(layout);
            glNote = ", fast display ready";
        } else if (f) {
            j.store->setGLLayout(buildTopologyLayout(*f->topo, f->pos.data()));
            glNote = ", fast display draws the base polygons (" + gerr + ")";
        }
    } else if (j.stored) {
        glNote = ", Auto / Fast Viewport only: the plug-in draws it, the rig stays live for rendering";
    }
    writeInt(j.cache, QKDC_CH_GEN, readInt(j.cache, QKDC_CH_GEN) + 1);

    std::ostringstream os;
    os.setf(std::ios::fixed);
    os.precision(1);
    os << itemName(j.cache) << ": " << j.stored << " samples (frames " << j.f0 << "-" << j.f1;
    if (j.sub > 1) os << ", " << j.sub << " per frame";
    os << "), " << double(j.store->bytes()) / (1024.0 * 1024.0) << " MB, "
       << (j.store->constantTopology() ? "constant topology" : "CHANGING topology")
       << ", " << j.ms / 1000.0 << " s (" << (j.stored ? j.ms / j.stored : 0.0) << " ms/frame)" << glNote;
    if (aborted)      os << " -- aborted by user";
    if (j.overBudget) os << " -- memory limit reached, cache is partial";
    msg = os.str();
    logInfo("%s", msg.c_str());


    const std::string path = readString(j.cache, QKDC_CH_FILE);
    if (!path.empty() && j.stored) {
        if (readInt(j.cache, QKDC_CH_AUTOSAVE, 0)) {
            std::string m;
            saveCache(j.cache, path, m);
        } else {
            // The file holds the previous recording. Keeping the path would
            // load that outdated cache with the scene next time.
            writeString(j.cache, QKDC_CH_FILE, "");
            logInfo("%s: %s holds the previous recording and is no longer used -- save the cache again to keep it",
                    itemName(j.cache).c_str(), path.c_str());
        }
    }
}

} // namespace

// ---------------------------------------------------------------------------
// Build session: records several caches in one pass over time, either all at
// once (buildCaches) or a little at a time while the user is idle.
// ---------------------------------------------------------------------------
class BuildSession {
public:
    CLxUser_Scene          scene;
    std::vector<BuildJob>  jobs;
    std::vector<Tick>      all;          // union of the jobs' sample times, in order
    size_t                 tickPos = 0;  // resume point: index into 'all'
    size_t                 jobPos  = 0;  //               and into 'jobs'
    size_t                 steps = 0, done = 0;
    bool                   activateWhenDone = false;
    bool                   aborted = false;

    bool prepare(std::vector<CLxUser_Item>& caches, std::vector<std::string>& msgs) {
        if (caches.empty() || !sceneOf(caches.front(), scene)) { msgs.push_back("no scene"); return false; }
        acquireListener();
        const SceneTiming tm = sceneTiming(scene);
        for (auto& c : caches) {
            BuildJob j;
            j.cache = c;
            if (!cacheTargetMesh(c, j.mesh)) { msgs.push_back(itemName(c) + ": not linked to a mesh"); continue; }
            // Playback must be live while we record, otherwise we would record ourselves.
            if (readInt(c, QKDC_CH_ACTIVE)) {
                std::string m;
                if (!setActive(c, false, m)) { msgs.push_back(m); continue; }
            }
            if (readInt(c, QKDC_CH_USERANGE, 1)) {
                j.f0 = int(std::lround(tm.start * tm.fps));
                j.f1 = int(std::lround(tm.end   * tm.fps));
            } else {
                j.f0 = readInt(c, QKDC_CH_FSTART, 0);
                j.f1 = readInt(c, QKDC_CH_FEND, 120);
            }
            if (j.f1 < j.f0) std::swap(j.f0, j.f1);
            j.sub    = std::max(1, std::min(16, readInt(c, QKDC_CH_SUBFRAMES, 1)));
            j.strict = readInt(c, QKDC_CH_STRICT, 0) != 0;
            const int total = (j.f1 - j.f0) * j.sub + 1;
            for (int k = 0; k < total; ++k)
                j.ticks.push_back(toTick((double(j.f0) + double(k) / double(j.sub)) / tm.fps));
            all.insert(all.end(), j.ticks.begin(), j.ticks.end());
            j.store = Registry::instance().get(itemIdent(c));
            j.store->clear();
            jobs.push_back(std::move(j));
        }
        std::sort(all.begin(), all.end());
        all.erase(std::unique(all.begin(), all.end()), all.end());
        for (auto& j : jobs) steps += j.ticks.size();
        return !jobs.empty();
    }

    // Start over (the scene changed while recording in the background).
    void restart() {
        for (auto& j : jobs) {
            j.store->clear();
            j.next = 0; j.stored = 0; j.ms = 0.0;
            j.failed = j.overBudget = false;
            j.state = CaptureState();
        }
        tickPos = jobPos = 0;
        done = 0;
    }

    bool complete() const { return tickPos >= all.size(); }
    double fraction() const { return steps ? double(done) / double(steps) : 1.0; }

    // Capture until 'budgetMs' is used up (at least one capture). One pass
    // over time: at each sample time every mesh is captured, so a rig shared
    // by several meshes is evaluated once per frame, not once per mesh.
    // Returns true when everything is recorded.
    bool step(double budgetMs, CLxUser_Monitor* monitor) {
        const auto start = std::chrono::steady_clock::now();
        std::vector<float> pos;
        TopologyPtr topo;
        while (tickPos < all.size()) {
            const Tick t = all[tickPos];
            for (; jobPos < jobs.size(); ++jobPos) {
                BuildJob& j = jobs[jobPos];
                if (j.failed || j.overBudget || j.next >= j.ticks.size() || j.ticks[j.next] != t) continue;
                ++j.next;
                ++done;
                const auto t0 = std::chrono::steady_clock::now();
                if (!captureMesh(scene, j.mesh, toSeconds(t), j.strict, j.state, pos, topo, &j.error)) {
                    j.failed = true;
                    continue;
                }
                const PutResult r = j.store->put(t, std::move(pos), topo);
                j.ms += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
                if (r == PutResult::OverBudget) j.overBudget = true;
                if (r == PutResult::Stored || r == PutResult::Replaced) ++j.stored;
                if (monitor && monitor->Step(1)) { aborted = true; tickPos = all.size(); return true; }
                if (std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count() >= budgetMs) {
                    ++jobPos;
                    if (jobPos >= jobs.size()) { jobPos = 0; ++tickPos; }
                    return complete();
                }
            }
            jobPos = 0;
            ++tickPos;
        }
        return true;
    }

    bool finish(std::vector<std::string>& msgs) {
        bool ok = !jobs.empty();
        for (auto& j : jobs) {
            if (!j.cache.test()) continue;
            std::string m;
            finishJob(scene, j, aborted, m);
            msgs.push_back(m);
            if (j.failed || !j.stored) ok = false;
        }
        if (jobs.size() > 1) logInfo("built %zu caches in one pass over %zu sample times", jobs.size(), all.size());
        return ok;
    }
};

bool buildCaches(std::vector<CLxUser_Item>& caches, CLxUser_Monitor* monitor, std::vector<std::string>& msgs) {
    msgs.clear();
    BuildSession s;
    if (!s.prepare(caches, msgs)) return false;
    if (monitor) monitor->Init(unsigned(s.steps));
    s.step(1e300, monitor);
    return s.finish(msgs);
}

// ---------------------------------------------------------------------------
// Background build: a little recording whenever the user is idle.
// ---------------------------------------------------------------------------
namespace {

struct Background {
    std::unique_ptr<BuildSession> session;
    double lastTime = -1e300;
    bool   finishing = false;
    bool   armed = false;               // an idle action or timer is pending
};
Background& bg() { static Background b; return b; }

void requestRedraw(CLxUser_Scene& scene) {
    CLxUser_View3DportService vp;
    vp.InvalidateOverrider(scene, QKDC_ITEMTYPE);
}

void scheduleBackgroundTick(int delayMs = 0);

class CIdleBuild : public CLxImpl_Visitor, public CLxSingletonPolymorph {
public:
    LXxSINGLETON_METHOD
    CIdleBuild() { AddInterface(new CLxIfc_Visitor<CIdleBuild>); }
    LxResult vis_Evaluate() override {
        Background& b = bg();
        b.armed = false;
        if (!b.session || b.finishing) return LXe_OK;
        // Another scene became current: give up quietly.
        CLxSceneSelection ss;
        CLxUser_Scene cur;
        if (!ss.Get(cur) || (void*) cur.m_loc != (void*) b.session->scene.m_loc) {
            logInfo("background build cancelled (scene changed)");
            b.session.reset();
            return LXe_OK;
        }
        // Scrubbing or playing: the time moves between idle calls. Wait.
        CLxUser_SelectionService sel;
        const double t = sel.GetTime();
        if (t != b.lastTime) { b.lastTime = t; scheduleBackgroundTick(50); return LXe_OK; }

        using clk = std::chrono::steady_clock;
        const auto t0 = clk::now();
        // One step is at least one frame of the rig; for heavy meshes that is
        // a few hundred ms, so keep the budget small: one frame per step.
        const bool done = b.session->step(30.0, nullptr);
        const double stepMs = std::chrono::duration<double, std::milli>(clk::now() - t0).count();
        requestRedraw(b.session->scene);
        if (done) {
            b.finishing = true;
            CLxUser_CommandService cmd;
            cmd.ExecuteArgString(LXfCMD_EXEC_NONE, LXiCTAG_NULL, "!qkdc.bgFinish");
        } else {
            // Leave Modo a pause after every step (proportional to the step),
            // so the viewport redraws, the progress bar moves and clicks and
            // keys are handled between frames.
            scheduleBackgroundTick(int(std::min(150.0, std::max(16.0, stepMs * 0.5))));
        }
        return LXe_OK;
    }
};

void scheduleBackgroundTick(int delayMs) {
    static CIdleBuild* v = new CIdleBuild;   // lives for the session
    Background& b = bg();
    if (b.armed) return;
    const int flags = LXfUSERIDLE_CMD_STACK_EMPTY | LXfUSERIDLE_NO_DIALOGS_OPEN |
                      LXfUSERIDLE_MOUSE_BUTTONS_UP | LXfUSERIDLE_KEYS_UP | LXfUSERIDLE_SCENE_STABLE;
    CLxUser_PlatformService pf;
    const LxResult r = delayMs > 0 ? pf.TimerStart((ILxUnknownID) *v, delayMs, flags)
                                   : pf.DoWhenUserIsIdle((ILxUnknownID) *v, flags);
    b.armed = LXx_OK(r);
}

} // namespace

bool startBackgroundBuild(std::vector<CLxUser_Item>& caches, bool activate, std::string& msg) {
    Background& b = bg();
    if (b.session) { msg = "a background build is already running (qkdc.cancel stops it)"; return false; }
    auto s = std::make_unique<BuildSession>();
    std::vector<std::string> msgs;
    if (!s->prepare(caches, msgs)) {
        msg.clear();
        for (auto& m : msgs) msg += m + "\n";
        if (msg.empty()) msg = "nothing to build";
        return false;
    }
    s->activateWhenDone = activate;
    msg = "building " + std::to_string(s->jobs.size()) + " cache(s) in the background (" +
          std::to_string(s->all.size()) + " sample times)";
    logInfo("%s", msg.c_str());
    b.session = std::move(s);
    b.finishing = false;
    b.lastTime = -1e300;
    scheduleBackgroundTick();
    return true;
}

bool finishBackgroundBuild(std::vector<std::string>& msgs) {
    Background& b = bg();
    if (!b.session) return false;
    std::unique_ptr<BuildSession> s = std::move(b.session);
    b.finishing = false;
    const bool ok = s->finish(msgs);
    if (s->activateWhenDone) {
        for (auto& j : s->jobs) {
            if (j.failed || !j.stored || !j.cache.test()) continue;
            std::string m;
            if (!setActive(j.cache, true, m)) logError("%s", m.c_str());
        }
    }
    requestRedraw(s->scene);
    return ok;
}

void cancelBackgroundBuild() {
    Background& b = bg();
    if (!b.session) return;
    for (auto& j : b.session->jobs) j.store->clear();
    requestRedraw(b.session->scene);
    b.session.reset();
    b.finishing = false;
    logInfo("background build cancelled");
}

void backgroundSceneEdited() {
    Background& b = bg();
    if (!b.session || b.finishing) return;
    b.session->restart();
}

bool backgroundProgress(double& fraction) {
    Background& b = bg();
    if (!b.session) return false;
    fraction = b.session->fraction();
    return true;
}

bool buildCache(CLxUser_Item& cache, CLxUser_Monitor* monitor, std::string& msg) {
    std::vector<CLxUser_Item> one{cache};
    std::vector<std::string> msgs;
    const bool ok = buildCaches(one, monitor, msgs);
    msg.clear();
    for (auto& m : msgs) msg += (msg.empty() ? "" : "\n") + m;
    return ok;
}

// ---------------------------------------------------------------------------
// Make both modifiers bind again (their dependencies depend on the mode).
void resetModifiers(CLxUser_Scene& scene) {
    // Invalidate makes Modo re-test the nodes (change_test() then reports the
    // mode change and the node binds again); reset drops cached results.
    scene.EvalModInvalidate(QKDC_MODIFIER);
    scene.EvalModReset(QKDC_MODIFIER);
    invalidateDrawing(scene);
}

// Display layout (triangles, GL vertex order) for the plugin's own drawing.
// Not stored in the cache file: captured from the evaluated mesh. With the
// cache active the evaluated points are the cached ones, so they match.
bool ensureGLLayout(CLxUser_Scene& scene, CLxUser_Item& mesh, MeshCache& store, std::string& err) {
    if (store.glLayout()) return true;
    if (!store.constantTopology()) return true;   // drawn from each frame's polygons
    const Tick first = store.firstTick();
    FramePtr f = store.get(first);
    if (!f) { err = "no cached frame"; return false; }
    auto layout = std::make_shared<GLLayout>();
    if (captureGLLayout(scene, mesh, toSeconds(first), f->pos, *layout, &err)) {
        store.setGLLayout(layout);
        return true;
    }
    // Modo's display cannot be matched to the points (subdivision display,
    // displacement): draw the cached polygons instead.
    store.setGLLayout(buildTopologyLayout(*f->topo, f->pos.data()));
    logInfo("%s: drawing the base polygons in the viewport (%s)", itemIdent(mesh).c_str(), err.c_str());
    err.clear();
    return true;
}

bool setActive(CLxUser_Item& cache, bool on, std::string& msg, bool force) {
    SuppressListener guard;
    struct ResetOnExit { CLxUser_Item& c; ~ResetOnExit() { CLxUser_Scene s; LXtObjectID o = nullptr;
        if (LXx_OK(c.Context(&o)) && s.take(o)) resetModifiers(s); } } resetOnExit{cache};
    CLxUser_Scene scene;
    CLxUser_Item  mesh;
    if (!sceneOf(cache, scene) || !cacheTargetMesh(cache, mesh)) {
        msg = itemName(cache) + ": not linked to a mesh";
        return false;
    }
    const bool isOn = readInt(cache, QKDC_CH_ACTIVE) != 0;

    if (on) {
        if (isOn) { msg = itemName(cache) + ": already active"; return true; }
        auto store = Registry::instance().find(itemIdent(cache));
        if ((!store || store->frameCount() == 0)) {
            const std::string path = readString(cache, QKDC_CH_FILE);
            std::string err;
            if (!path.empty()) {
                store = Registry::instance().get(itemIdent(cache));
                store->load(path, &err);
            }
        }
        if (!store || store->frameCount() == 0) { msg = itemName(cache) + ": cache is empty, build it first"; return false; }
        if (store->stale() && !force) { msg = itemName(cache) + ": scene changed since the cache was built, rebuild it first"; return false; }
        const bool changing = !store->constantTopology();
        const int  mode = readInt(cache, QKDC_CH_DISPLAY, 2);
        const bool fast = mode != 0;   // 1 fast, 2 auto: both need the drawing data
        if (changing && !fast) {
            msg = itemName(cache) + ": the topology changes over time; set Playback Mode to Auto or Fast Viewport "
                  "(a deformer cannot change the point count)";
            return false;
        }

        // Deformers still unlinked from an earlier activation (left that way
        // by an undo) go back first, so they are bypassed and recorded again.
        if (const int back = relinkMissing(scene, mesh, readString(cache, QKDC_CH_SAVED)))
            logInfo("%s: %d deformer(s) relinked before activation", itemName(cache).c_str(), back);

        // The fast viewport mode needs the display layout. It is not stored
        // in the cache file, so capture it now from the live rig if needed.
        if (fast) {
            std::string gerr;
            if (!ensureGLLayout(scene, mesh, *store, gerr)) {
                msg = itemName(cache) + ": fast viewport mode unavailable (" + gerr + "), use the Deformer mode";
                return false;
            }
        }

        std::string saved = mode == 1 ? std::string(kFastMarker) : mode == 2 ? std::string(kAutoMarker) : std::string();
        int bypassed = 0, skipped = 0;

        // Both modes switch the mesh's other deformers off; the cache
        // deformer then supplies the exact cached positions. The fast mode
        // additionally hides the mesh in the viewport and draws the cache
        // itself (cache_draw.cpp), so Modo has no display data to rebuild.
        std::vector<CLxUser_Item> defs;
        if (!changing) meshDeformers(mesh, defs);   // changing topology: the rig stays live
        int sharedLive = 0;
        std::vector<CLxUser_Item> targets;
        for (auto& d : defs) {
            unsigned idx;
            if (LXx_FAIL(d.ChannelLookup("enable", &idx))) continue;
            if (channelAnimated(d, "enable")) { ++skipped; continue; }
            // A deformer shared with a mesh that still plays live must stay
            // on, or that mesh would stop moving. This mesh is still correct
            // (the cache overrides the result), only not sped up yet; the
            // deformer goes off once the last of its meshes is cached.
            deformerTargets(d, targets);
            bool live = false;
            for (auto& t : targets)
                if (itemIdent(t) != itemIdent(mesh) && !meshPlaysFromCache(t)) { live = true; break; }
            if (live) { ++sharedLive; continue; }
            const int prev = readInt(d, "enable", 1);
            if (!prev) continue;
            if (writeOwnInt(d, "enable", 0)) {
                saved += itemIdent(d) + "=1;";
                ++bypassed;
            }
        }
        if (fast) saved += hideMesh(mesh, mode == 1 || timelineMoving());
        writeString(cache, QKDC_CH_SAVED, saved);
        writeInt(cache, QKDC_CH_ACTIVE, 1);
        msg = itemName(cache) + ": active (" + (mode == 1 ? "fast viewport" : mode == 2 ? "auto" : "deformer") + "), " +
              (changing ? std::string("changing topology, viewport only, rig stays live")
                        : std::to_string(bypassed) + " deformer(s) bypassed");
        if (skipped) msg += ", " + std::to_string(skipped) + " left live (animated enable)";
        if (sharedLive) msg += ", " + std::to_string(sharedLive) + " left on (shared with meshes that play live)";
        logInfo("%s", msg.c_str());
        return true;
    }

    // off
    // This mesh plays live again, so every deformer on it goes back on,
    // whichever cache switched it off (shared deformers are recorded by the
    // cache that was activated last).
    int restored = 0;
    {
        std::vector<CLxUser_Item> defs, caches;
        meshDeformers(mesh, defs);
        sceneCacheItems(scene, caches);
        for (auto& d : defs) {
            const std::string id = itemIdent(d);
            for (auto& c : caches) {
                std::string s = readString(c, QKDC_CH_SAVED);
                const int v = takeEnableRecord(s, id);
                if (v < 0) continue;
                writeString(c, QKDC_CH_SAVED, s);
                if (writeOwnInt(d, "enable", v)) ++restored;
            }
        }
    }
    const std::string saved = readString(cache, QKDC_CH_SAVED);
    restored += relinkMissing(scene, mesh, saved);
    std::string kept;
    const auto entries = parseSaved(saved);
    showMesh(mesh, entries);
    for (auto& kv : entries) {
        if (kv.first[0] == '@') continue;
        if (kv.second < 0) { kept += kv.first + "=" + std::to_string(kv.second) + ";"; continue; }
        CLxUser_Item d;
        if (scene.GetItemByIdent(kv.first.c_str(), d) && writeOwnInt(d, "enable", kv.second)) ++restored;
    }
    // Keep the unlink records (marked as restored): if this is undone, Modo
    // takes the links away again but leaves this string, and the next
    // activation or reconcile can still find and relink them.
    writeString(cache, QKDC_CH_SAVED, kept.empty() ? std::string() : std::string(kOffMarker) + kept);
    writeInt(cache, QKDC_CH_ACTIVE, 0);
    msg = itemName(cache) + ": live, " + std::to_string(restored) + " deformer(s) restored";
    if (isOn) logInfo("%s", msg.c_str());
    return true;
}

// ---------------------------------------------------------------------------
void clearCache(CLxUser_Item& cache) {
    std::string m;
    if (readInt(cache, QKDC_CH_ACTIVE)) setActive(cache, false, m);
    if (auto store = Registry::instance().find(itemIdent(cache))) store->clear();
    writeInt(cache, QKDC_CH_GEN, readInt(cache, QKDC_CH_GEN) + 1);
}

bool saveCache(CLxUser_Item& cache, const std::string& path, std::string& msg) {
    auto store = Registry::instance().find(itemIdent(cache));
    if (!store || store->frameCount() == 0) { msg = itemName(cache) + ": nothing to save"; return false; }
    std::string err;
    if (!store->save(path, &err)) { msg = itemName(cache) + ": " + err; logError("%s", msg.c_str()); return false; }
    writeString(cache, QKDC_CH_FILE, path);
    msg = itemName(cache) + ": saved to " + path;
    logInfo("%s", msg.c_str());
    return true;
}

bool loadCache(CLxUser_Item& cache, const std::string& path, std::string& msg) {
    auto store = Registry::instance().get(itemIdent(cache));
    std::string err;
    if (!store->load(path, &err)) { msg = itemName(cache) + ": " + err; logError("%s", msg.c_str()); return false; }
    writeString(cache, QKDC_CH_FILE, path);
    writeInt(cache, QKDC_CH_GEN, readInt(cache, QKDC_CH_GEN) + 1);
    msg = itemName(cache) + ": loaded " + std::to_string(store->frameCount()) + " samples from " + path;
    logInfo("%s", msg.c_str());
    return true;
}

// Point count of the mesh as Modo evaluates it now (mesh ops applied).
long evaluatedPointCount(CLxUser_Scene& scene, CLxUser_Item& meshItem) {
    CLxUser_SelectionService sel;
    CLxUser_ChannelRead chan;
    if (!scene.GetChannels(chan, sel.GetTime())) return -1;
    unsigned meshChan = 0;
    if (LXx_FAIL(meshItem.ChannelLookup(LXsICHAN_MESH_MESH, &meshChan))) return -1;
    CLxUser_MeshFilter filter;
    if (!chan.Object(meshItem, meshChan, filter)) return -1;
    CLxUser_Mesh mesh;
    if (!filter.GetMesh(mesh)) return -1;
    return long(mesh.NPoints());
}

void reconcileScene(CLxUser_Scene& scene) {
    std::vector<CLxUser_Item> caches;
    sceneCacheItems(scene, caches);
    for (auto& c : caches) {
        const bool active = readInt(c, QKDC_CH_ACTIVE) != 0;
        const std::string saved = readString(c, QKDC_CH_SAVED);
        std::string msg;

        if (active) {
            auto store = Registry::instance().get(itemIdent(c));
            if (store->frameCount() == 0) {
                const std::string path = readString(c, QKDC_CH_FILE);
                std::string err;
                if (!path.empty()) store->loadOnce(path, &err);
            }
            if (store->frameCount() == 0) {
                setActive(c, false, msg);
                logInfo("%s: no cached frames in memory -- switched to live", itemIdent(c).c_str());
                continue;
            }
            const int modeWanted = readInt(c, QKDC_CH_DISPLAY, 2);
            {
                // A cache recorded from a different mesh (e.g. the subdivision
                // level changed since) cannot play: back to live.
                CLxUser_Item mesh;
                const FramePtr f = store->constantTopology() ? store->get(store->firstTick()) : nullptr;
                const long n = f && cacheTargetMesh(c, mesh) ? evaluatedPointCount(scene, mesh) : -1;
                if (f && n >= 0 && size_t(n) * 3 != f->pos.size()) {
                    setActive(c, false, msg);
                    logError("%s: the mesh has %ld points, the cache %zu -- switched to live, rebuild the cache",
                             itemIdent(c).c_str(), n, f->pos.size() / 3);
                    continue;
                }
            }
            if (!saved.empty() && savedMode(saved) == modeWanted && modeWanted != 0) {
                // Active with the plugin's drawing (e.g. after loading the scene):
                // the display layout is not in the cache file, capture it again.
                CLxUser_Item mesh;
                std::string gerr;
                if (cacheTargetMesh(c, mesh) && !ensureGLLayout(scene, mesh, *store, gerr))
                    logError("%s: no display layout (%s)", itemIdent(c).c_str(), gerr.c_str());
            }
            if (saved.empty()) {
                // Switched on by hand (eye icon / channel): bypass the rig now.
                // On failure "enable" stays off, so the eye shows the truth.
                SuppressListener guard;
                writeInt(c, QKDC_CH_ACTIVE, 0);
                if (!setActive(c, true, msg, true)) logError("%s", msg.c_str());
            } else if (savedMode(saved) != modeWanted) {
                // Playback mode switched while active: bypass the other way.
                setActive(c, false, msg);
                if (!setActive(c, true, msg, true)) logError("%s", msg.c_str());
            }
        } else if (saved.rfind(kOffMarker, 0) == 0) {
            // Live, records kept for undo safety: only relink what is missing.
            CLxUser_Item mesh;
            if (cacheTargetMesh(c, mesh)) {
                SuppressListener guard;
                if (const int n = relinkMissing(scene, mesh, saved))
                    logInfo("%s: %d deformer(s) relinked", itemIdent(c).c_str(), n);
            }
        } else if (!saved.empty()) {
            setActive(c, false, msg);
            logInfo("%s", msg.c_str());
        }
    }
    autoSwitch(scene, timelineMoving());   // e.g. saved while playing
}

std::string describeCache(CLxUser_Item& cache) {
    std::ostringstream os;
    os.setf(std::ios::fixed);
    os.precision(1);
    CLxUser_Item mesh;
    os << itemName(cache) << " -> " << (cacheTargetMesh(cache, mesh) ? itemName(mesh) : std::string("(no mesh)"));
    auto store = Registry::instance().find(itemIdent(cache));
    if (!store || store->frameCount() == 0) {
        os << ": empty";
    } else {
        os << ": " << store->frameCount() << " samples, " << double(store->bytes()) / (1024.0 * 1024.0) << " MB, "
           << toSeconds(store->firstTick()) << "s-" << toSeconds(store->lastTick()) << "s"
           << (store->constantTopology() ? "" : ", changing topology")
           << (store->stale() ? ", STALE" : "");
    }
    os << (readInt(cache, QKDC_CH_ACTIVE) ? ", ACTIVE" : ", live");
    return os.str();
}

// ---------------------------------------------------------------------------
namespace {
class CIdleReconcile : public CLxImpl_Visitor, public CLxSingletonPolymorph {
public:
    LXxSINGLETON_METHOD
    CIdleReconcile() { AddInterface(new CLxIfc_Visitor<CIdleReconcile>); }
    LxResult vis_Evaluate() override {
        CLxUser_CommandService cmd;
        cmd.ExecuteArgString(LXfCMD_EXEC_NONE, LXiCTAG_NULL, "!qkdc.reconcile");
        return LXe_OK;
    }
};
} // namespace

// ---------------------------------------------------------------------------
// Auto mode: Modo draws the cached mesh while the timeline stands still; the
// plugin draws it (fast) while playing or scrubbing. Only the eyes of the mesh
// and its instances change; the evaluated geometry is exact all the time.
void autoSwitch(CLxUser_Scene& scene, bool moving) {
    std::vector<CLxUser_Item> caches;
    sceneCacheItems(scene, caches);
    SuppressListener guard;
    for (auto& c : caches) {
        if (!readInt(c, QKDC_CH_ACTIVE)) continue;
        const std::string saved = readString(c, QKDC_CH_SAVED);
        if (savedMode(saved) != 2) continue;
        CLxUser_Item mesh;
        if (!cacheTargetMesh(c, mesh)) continue;
        if (moving) {
            // Never hide a mesh the plugin cannot draw. Changing topology is
            // drawn from each frame's polygons and needs no display layout.
            auto store = Registry::instance().find(itemIdent(c));
            if (!store || store->frameCount() == 0) continue;
            if (!store->glLayout() && store->constantTopology()) continue;
        }
        for (auto& kv : parseSaved(saved)) {
            CLxUser_Item it;
            if (kv.first == "@vis") it = mesh;
            else if (kv.first.rfind("@ivis.", 0) == 0) { if (!scene.GetItemByIdent(kv.first.c_str() + 6, it)) continue; }
            else continue;
            if (kv.second == 2 || kv.second == 3) continue;          // hidden by the user
            const int want = moving ? 2 : kv.second;
            if (readInt(it, "visible") != want && !writeOwnInt(it, "visible", want))
                logError("%s: cannot switch the display (%s)", itemIdent(c).c_str(), moving ? "fast" : "Modo");
        }
    }
    invalidateDrawing(scene);
}

void scheduleReconcile() {
    static CIdleReconcile* v = new CIdleReconcile;   // lives for the session
    CLxUser_PlatformService pf;
    pf.DoWhenUserIsIdle((ILxUnknownID) *v, LXfUSERIDLE_CMD_STACK_EMPTY | LXfUSERIDLE_NO_DIALOGS_OPEN);
}

} // namespace qkdc
