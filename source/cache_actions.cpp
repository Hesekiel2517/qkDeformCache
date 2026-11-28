// cache_actions.cpp -- qkDeformCache: recording whole actions and drawing a
// preview of a ride across them (see cache_actions.hpp).
//
// Recording switches the actions with ILxActionClip::SetActive (the same as
// clicking them in the Actions list), evaluates every frame of the action's
// render range and reads, for every mesh the action shows, the evaluated
// object-space points and the world matrix. Frames whose points did not
// change share one Frame, so a mesh that only moves costs one copy of its
// points plus a matrix per frame. The previously active actions are active
// again afterwards.
//
// The preview item (qkDeformCachePreview) holds a schedule written by the
// qkCamera Kit: which action plays from which global frame to which, with
// which time offset and at which stage item. It draws through Modo's
// DrawingOverride, like the fast viewport mode of the caches.

#include "cache_actions.hpp"
#include <cstdio>
#include <chrono>

#include "mesh_capture.hpp"
#include "qkdc.hpp"

#include <lxsdk/lx_actionclip.hpp>
#include <lxsdk/lx_image.hpp>
#include <lxsdk/lx_io.hpp>
#include <lxsdk/lx_item.hpp>
#include <lxsdk/lx_locator.hpp>
#include <lxsdk/lx_select.hpp>
#include <lxsdk/lx_seltypes.hpp>
#include <lxsdk/lx_vp.hpp>
#include <lxsdk/lxidef.h>
#include <lxsdk/lxu_attrdesc.hpp>
#include <lxsdk/lxu_drawover.hpp>
#include <lxsdk/lxu_package.hpp>

#if defined(__APPLE__)
#define GL_SILENCE_DEPRECATION
#include <OpenGL/gl.h>
#elif defined(_WIN32)
#include <windows.h>
#include <GL/gl.h>
#else
#define GL_GLEXT_PROTOTYPES
#include <GL/gl.h>
#include <GL/glext.h>
#endif

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <list>
#include <map>
#include <mutex>
#include <set>
#include <sstream>
#include <unordered_map>

namespace qkdc {

// ---------------------------------------------------------------------------
// Store
// ---------------------------------------------------------------------------
ActionRecord::~ActionRecord() {
    if (bytes) MemoryBudget::instance().release(bytes);
}

namespace {
std::mutex                    g_storeMutex;
std::vector<ActionRecordPtr>  g_records;
std::atomic<uint64_t>         g_storeGen{1};
}

ActionStore& ActionStore::instance() { static ActionStore s; return s; }

ActionRecordPtr ActionStore::find(const std::string& key) const {
    std::lock_guard<std::mutex> g(g_storeMutex);
    for (auto& r : g_records) if (r->id == key) return r;
    for (auto& r : g_records) if (r->name == key) return r;
    return nullptr;
}

void ActionStore::put(ActionRecordPtr rec) {
    std::lock_guard<std::mutex> g(g_storeMutex);
    g_records.erase(std::remove_if(g_records.begin(), g_records.end(),
                                   [&](const ActionRecordPtr& r) { return r->id == rec->id; }), g_records.end());
    g_records.push_back(std::move(rec));
    g_storeGen.fetch_add(1);
}

void ActionStore::remove(const std::string& key) {
    std::lock_guard<std::mutex> g(g_storeMutex);
    g_records.erase(std::remove_if(g_records.begin(), g_records.end(),
                                   [&](const ActionRecordPtr& r) { return r->id == key || r->name == key; }), g_records.end());
    g_storeGen.fetch_add(1);
}

void ActionStore::clear() {
    std::lock_guard<std::mutex> g(g_storeMutex);
    g_records.clear();
    g_storeGen.fetch_add(1);
}

std::vector<ActionRecordPtr> ActionStore::all() const {
    std::lock_guard<std::mutex> g(g_storeMutex);
    return g_records;
}

uint64_t ActionStore::generation() const { return g_storeGen.load(); }

// ---------------------------------------------------------------------------
// Recording
// ---------------------------------------------------------------------------
namespace {

LXtItemType typeOf(const char* name) {
    static CLxUser_SceneService svc;
    LXtItemType t = 0;
    svc.ItemTypeLookup(name, &t);
    return t;
}

std::string uniqueName(CLxUser_Item& item) {
    const char* n = nullptr;
    return (LXx_OK(item.UniqueName(&n)) && n) ? std::string(n) : itemIdent(item);
}

// Visible in the active action: own and every parent's 'visible' is
// default (0) or on (1), as the action stores it (edit layer).
bool visibleInAction(CLxUser_Item item, CLxUser_ChannelRead& edit) {
    for (int depth = 0; depth < 256 && item.test(); ++depth) {
        unsigned idx = 0;
        if (LXx_OK(item.ChannelLookup(LXsICHAN_LOCATOR_VISIBLE, &idx))) {
            const int v = edit.IValue(item, idx);
            if (v != 0 && v != 1) return false;
        }
        CLxUser_Item parent;
        if (!item.GetParent(parent)) break;
        item = parent;
    }
    return true;
}

bool worldMatrix(CLxUser_Item& item, CLxUser_ChannelRead& chan, std::array<double, 16>& out) {
    static const double id[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    std::copy(id, id + 16, out.begin());
    CLxUser_Locator loc(item);
    LXtMatrix4 m4;
    if (!loc.test() || LXx_FAIL(loc.WorldTransform4(chan, m4))) return false;
    for (int r = 0; r < 4; ++r) for (int k = 0; k < 4; ++k) out[size_t(r * 4 + k)] = m4[r][k];
    return true;
}

// Sampled hash of the points: decides whether a frame equals the previous one.
uint64_t pointHash(const std::vector<float>& p) {
    uint64_t h = 1469598103934665603ull;
    auto mix = [&](uint32_t v) { for (int i = 0; i < 4; ++i) { h ^= (v >> (i * 8)) & 0xff; h *= 1099511628211ull; } };
    const size_t n = p.size() / 3;
    mix(uint32_t(n));
    const size_t step = std::max<size_t>(1, n / 4096);
    for (size_t i = 0; i < n; i += step)
        for (int k = 0; k < 3; ++k) { uint32_t b; std::memcpy(&b, &p[i * 3 + size_t(k)], 4); mix(b); }
    return h;
}

struct ClipInfo { CLxUser_Item item; std::string id, name; };

void sceneClips(CLxUser_Scene& scene, std::vector<ClipInfo>& out) {
    const LXtItemType t = typeOf(LXsITYPE_ACTIONCLIP);
    const int n = scene.NItems(t);
    for (int i = 0; i < n; ++i) {
        ClipInfo c;
        if (!scene.GetItem(t, unsigned(i), c.item)) continue;
        if (c.item.Type() != t) continue;            // not action poses
        c.id = itemIdent(c.item);
        c.name = uniqueName(c.item);
        out.push_back(std::move(c));
    }
}

} // namespace

bool recordActions(CLxUser_Scene& scene, const std::vector<std::string>& keys,
                   CLxUser_Monitor* monitor, std::string& msg) {
    std::vector<ClipInfo> clips, todo;
    sceneClips(scene, clips);
    if (keys.empty()) todo = clips;
    else for (auto& k : keys) {
        auto it = std::find_if(clips.begin(), clips.end(), [&](const ClipInfo& c) { return c.id == k; });
        if (it == clips.end()) it = std::find_if(clips.begin(), clips.end(), [&](const ClipInfo& c) { return c.name == k; });
        if (it == clips.end()) { msg = "no action named '" + k + "'"; return false; }
        todo.push_back(*it);
    }
    if (todo.empty()) { msg = "the scene has no actions"; return false; }

    SuppressListener quiet;   // action switches are not scene edits for the caches
    std::vector<CLxUser_Item> wasActive;
    for (auto& c : clips) { CLxUser_ActionClip ac(c.item); if (ac.test() && ac.Active()) wasActive.push_back(c.item); }

    const double fps = sceneTiming(scene).fps;
    const LXtItemType tMesh = typeOf(LXsITYPE_MESH), tInst = typeOf(LXsITYPE_MESHINST), tRender = typeOf(LXsITYPE_POLYRENDER);
    CLxUser_Item render;
    const bool haveRender = scene.GetItem(tRender, 0, render);

    std::ostringstream report;
    report.setf(std::ios::fixed);
    report.precision(1);
    bool ok = true;
    unsigned done = 0;
    if (monitor && monitor->test()) monitor->Initialize(unsigned(todo.size() * 1000));

    for (auto& clip : todo) {
        CLxUser_ActionClip ac(clip.item);
        if (!ac.test() || LXx_FAIL(ac.SetActive(1))) { msg = clip.name + ": cannot activate"; ok = false; break; }

        auto rec = std::make_shared<ActionRecord>();
        rec->id = clip.id; rec->name = clip.name; rec->fps = fps;
        CLxUser_ChannelRead edit;
        scene.GetChannels(edit, LXs_ACTIONLAYER_EDIT, 0.0);
        if (haveRender) {
            unsigned fi = 0, li = 0;
            render.ChannelLookup(LXsICHAN_POLYRENDER_FIRST, &fi);
            render.ChannelLookup(LXsICHAN_POLYRENDER_LAST, &li);
            rec->f0 = edit.IValue(render, fi);
            rec->f1 = edit.IValue(render, li);
        }
        if (rec->f1 < rec->f0) std::swap(rec->f0, rec->f1);

        // Tracks: visible meshes, visible instances (+ their hidden sources).
        std::vector<CLxUser_Item> items;
        auto trackOf = [&](CLxUser_Item& it) -> int {
            const std::string id = itemIdent(it);
            for (size_t i = 0; i < rec->tracks.size(); ++i) if (rec->tracks[i].ident == id) return int(i);
            return -1;
        };
        for (int i = 0, n = scene.NItems(tMesh); i < n; ++i) {
            CLxUser_Item m;
            if (!scene.GetItem(tMesh, unsigned(i), m) || !visibleInAction(m, edit)) continue;
            ActionTrack tr; tr.ident = itemIdent(m); tr.name = uniqueName(m);
            rec->tracks.push_back(std::move(tr)); items.push_back(m);
        }
        CLxUser_ItemGraph instGraph;
        instGraph.from(scene, LXsGRAPH_MESHINST);
        for (int i = 0, n = scene.NItems(tInst); i < n; ++i) {
            CLxUser_Item m;
            if (!scene.GetItem(tInst, unsigned(i), m) || !visibleInAction(m, edit)) continue;
            CLxUser_Item src;
            if (!instGraph.test() || !instGraph.Reverse(m) || !instGraph.Reverse(m, 0, src)) continue;
            int s = trackOf(src);
            if (s < 0) {
                ActionTrack st; st.ident = itemIdent(src); st.name = uniqueName(src); st.drawn = false;
                rec->tracks.push_back(std::move(st)); items.push_back(src);
                s = int(rec->tracks.size() - 1);
            }
            ActionTrack tr; tr.ident = itemIdent(m); tr.name = uniqueName(m); tr.source = s;
            rec->tracks.push_back(std::move(tr)); items.push_back(m);
        }

        const int nf = rec->f1 - rec->f0 + 1;
        std::vector<CaptureState> states(rec->tracks.size());
        std::vector<uint64_t> lastHash(rec->tracks.size(), 0);
        std::set<const Topology*> topos;
        bool over = false;
        for (auto& tr : rec->tracks) { tr.world.resize(size_t(nf)); if (tr.source < 0) tr.frames.resize(size_t(nf)); }

        for (int f = 0; f < nf && !over; ++f) {
            const double t = double(rec->f0 + f) / fps;
            CLxUser_ChannelRead chan;
            if (!scene.GetChannels(chan, t)) continue;
            for (size_t k = 0; k < rec->tracks.size(); ++k) {
                ActionTrack& tr = rec->tracks[k];
                worldMatrix(items[k], chan, tr.world[size_t(f)]);
                if (tr.source >= 0) continue;
                std::vector<float> pos;
                TopologyPtr topo;
                std::string err;
                if (!captureMesh(scene, items[k], t, false, states[k], pos, topo, &err)) continue;
                const uint64_t h = pointHash(pos);
                if (f > 0 && tr.frames[size_t(f - 1)] && tr.frames[size_t(f - 1)]->topo == topo && h == lastHash[k]) {
                    tr.frames[size_t(f)] = tr.frames[size_t(f - 1)];
                    continue;
                }
                size_t add = pos.size() * sizeof(float);
                if (topo && !topos.count(topo.get())) add += topo->bytes();
                if (!MemoryBudget::instance().reserve(add)) { over = true; break; }
                if (topo) topos.insert(topo.get());
                rec->bytes += add;
                auto fr = std::make_shared<Frame>();
                fr->tick = toTick(t); fr->pos = std::move(pos); fr->topo = topo;
                tr.frames[size_t(f)] = fr;
                lastHash[k] = h;
                ++rec->uniqueFrames;
            }
            if (monitor && monitor->test()) {
                const unsigned step = unsigned((f + 1) * 1000 / nf - f * 1000 / nf);
                if (monitor->Step(step)) { over = true; msg = "recording aborted"; }
            }
        }
        ++done;
        report << clip.name << ": frames " << rec->f0 << "-" << rec->f1 << ", " << rec->tracks.size() << " item(s), "
               << rec->uniqueFrames << " unique mesh states, " << double(rec->bytes) / (1024.0 * 1024.0) << " MB";
        if (over) report << " -- stopped (memory limit or aborted)";
        report << "\n";
        ActionStore::instance().put(rec);
        if (over) { ok = false; break; }
    }

    // Back to the actions that were active before.
    for (auto& it : wasActive) { CLxUser_ActionClip ac(it); if (ac.test()) ac.SetActive(1); }
    msg = report.str() + msg;
    return ok && done == todo.size();
}

// ---------------------------------------------------------------------------
// Schedule
// ---------------------------------------------------------------------------
// "action=01_Intro,in=0,out=120,offset=0,stage=locator012;action=02_Design,..."
// 1.2: an entry "mode=cut,camera=<ident>,hud=1" is the header (cut view).
namespace {
bool pairOf(const std::string& v, double& a, double& b) {
    const size_t c = v.find(':');
    if (c == std::string::npos) return false;
    a = std::atof(v.substr(0, c).c_str());
    b = std::atof(v.substr(c + 1).c_str());
    return true;
}
double ramp(double t, double a, double b) {        // 0 at a, 1 at b (linear, like a dissolve)
    if (b - a <= 1e-9) return t >= b ? 1.0 : 0.0;
    return std::max(0.0, std::min(1.0, (t - a) / (b - a)));
}
}

static double tableAt(const std::vector<std::pair<double, double>>& tab, double T) {
    if (T <= tab.front().first) return tab.front().second;
    if (T >= tab.back().first) return tab.back().second;
    auto it = std::upper_bound(tab.begin(), tab.end(), T,
                               [](double v, const std::pair<double, double>& p) { return v < p.first; });
    const auto& p1 = *it; const auto& p0 = *(it - 1);
    const double w = (p1.first - p0.first) > 1e-12 ? (T - p0.first) / (p1.first - p0.first) : 0.0;
    return p0.second + (p1.second - p0.second) * w;
}

double ScheduleEntry::opacityAt(double T) const {
    double o = opacity;
    if (!opacityTable.empty()) o *= tableAt(opacityTable, T);    // 1.3.1
    if (hasFadeIn) o *= ramp(T, fadeIn0, fadeIn1);
    if (hasFadeOut) o *= 1.0 - ramp(T, fadeOut0, fadeOut1);
    return std::max(0.0, std::min(1.0, o));
}

double ScheduleEntry::actionFrame(double T) const {
    if (times.empty()) return T - in + offset;
    if (T <= times.front().first) return times.front().second;
    if (T >= times.back().first) return times.back().second;
    auto it = std::upper_bound(times.begin(), times.end(), T,
                               [](double v, const std::pair<double, double>& p) { return v < p.first; });
    const auto& p1 = *it; const auto& p0 = *(it - 1);
    const double w = (p1.first - p0.first) > 1e-12 ? (T - p0.first) / (p1.first - p0.first) : 0.0;
    return p0.second + (p1.second - p0.second) * w;
}

std::vector<ScheduleEntry> parseSchedule(const std::string& text, ScheduleHeader* header) {
    std::vector<ScheduleEntry> out;
    if (header) *header = ScheduleHeader();
    size_t a = 0;
    while (a < text.size()) {
        size_t b = text.find(';', a);
        if (b == std::string::npos) b = text.size();
        const std::string entry = text.substr(a, b - a);
        ScheduleEntry e;
        bool isHeader = false;
        ScheduleHeader h;
        size_t p = 0;
        while (p < entry.size()) {
            size_t q = entry.find(',', p);
            if (q == std::string::npos) q = entry.size();
            const std::string kv = entry.substr(p, q - p);
            const size_t eq = kv.find('=');
            if (eq != std::string::npos) {
                std::string k = kv.substr(0, eq), v = kv.substr(eq + 1);
                while (!k.empty() && k.front() == ' ') k.erase(0, 1);
                if (k == "action") e.action = v;
                else if (k == "stage") e.stage = v;
                else if (k == "in") e.in = std::atof(v.c_str());
                else if (k == "out") e.out = std::atof(v.c_str());
                else if (k == "offset") e.offset = std::atof(v.c_str());
                else if (k == "image") e.image = v;
                else if (k == "imageOffset") e.imageOffset = std::atof(v.c_str());
                else if (k == "opacity") e.opacity = std::atof(v.c_str());
                else if (k == "layer") e.layer = v;
                else if (k == "fbo") e.fbo = (v == "1" || v == "true");
                else if (k == "fit") { e.contain = (v == "contain"); e.stretch = (v == "stretch"); }
                else if (k == "scale") e.scale = std::atof(v.c_str());
                else if (k == "fadeIn") e.hasFadeIn = pairOf(v, e.fadeIn0, e.fadeIn1);
                else if (k == "fadeOut") e.hasFadeOut = pairOf(v, e.fadeOut0, e.fadeOut1);
                else if (k == "view") { e.view = std::atof(v.c_str()); e.hasView = true; }
                else if (k == "label") e.label = v;
                else if (k == "times") {
                    size_t r = 0;
                    while (r < v.size()) {
                        size_t s2 = v.find('|', r);
                        if (s2 == std::string::npos) s2 = v.size();
                        double g, af;
                        if (pairOf(v.substr(r, s2 - r), g, af)) e.times.emplace_back(g, af);
                        r = s2 + 1;
                    }
                    std::sort(e.times.begin(), e.times.end());
                }
                else if (k == "opacityTable") {          // 1.3.1: keyed opacity (master frame : 0..1)
                    size_t r = 0;
                    while (r < v.size()) {
                        size_t s2 = v.find('|', r);
                        if (s2 == std::string::npos) s2 = v.size();
                        double g, o;
                        if (pairOf(v.substr(r, s2 - r), g, o)) e.opacityTable.emplace_back(g, o);
                        r = s2 + 1;
                    }
                    std::sort(e.opacityTable.begin(), e.opacityTable.end());
                }
                else if (k == "mode") { isHeader = true; h.cut = (v == "cut"); }
                else if (k == "camera") h.camera = v;
                else if (k == "hud") h.hud = (v == "1" || v == "true");
                else if (k == "aspect") h.aspect = std::atof(v.c_str());
                else if (k == "zoomcam") h.zoomcam = v;
                else if (k == "zoommaster") h.zoommaster = v;
                else if (k == "zoomdriver") h.zoomdriver = v;
                else if (k == "only") h.onlyZoom = (v == "zoom");
            }
            p = q + 1;
        }
        if (isHeader) { if (header) *header = h; }
        else if (!e.action.empty() || !e.image.empty()) out.push_back(e);
        a = b + 1;
    }
    return out;
}

// ---------------------------------------------------------------------------
// Preview item and its drawing
// ---------------------------------------------------------------------------
namespace {

struct CPreviewChannels {
    void init_chan(CLxAttributeDesc& desc) {
        desc.add_channel("enable", LXsTYPE_BOOLEAN, true);
        desc.add("schedule", LXsTYPE_STRING);
        desc.default_val("");
    }
};

// Vertex data for one recorded mesh state, built on first use and kept for a
// while (LRU), so meshes that only move are built once.
struct DrawEntry {
    FramePtr            frame;
    GLLayoutPtr         layout;
    std::vector<float>  pos, nrm;
};

class DrawCache {
public:
    const DrawEntry* get(const FramePtr& f) {
        auto it = map_.find(f.get());
        if (it != map_.end()) { lru_.splice(lru_.begin(), lru_, it->second); return &*it->second; }
        DrawEntry e;
        e.frame = f;
        auto lt = layouts_.find(f->topo.get());
        if (lt == layouts_.end()) lt = layouts_.emplace(f->topo.get(), std::make_pair(f->topo, buildTopologyLayout(*f->topo, f->pos.data()))).first;
        e.layout = lt->second.second;
        const GLSurfaceLayout& sl = e.layout->surfaces[0];
        if (f->pointCount() != e.layout->pointCount) return nullptr;
        e.pos.resize(size_t(sl.nvrt) * 3);
        e.nrm.resize(size_t(sl.nvrt) * 3);
        buildGLVertexData(sl, f->pos.data(), e.pos.data(), e.nrm.data());
        bytes_ += (e.pos.size() + e.nrm.size()) * sizeof(float);
        lru_.push_front(std::move(e));
        map_[f.get()] = lru_.begin();
        while (bytes_ > kMaxBytes && lru_.size() > 1) {
            auto& last = lru_.back();
            bytes_ -= (last.pos.size() + last.nrm.size()) * sizeof(float);
            map_.erase(last.frame.get());
            lru_.pop_back();
        }
        return &lru_.front();
    }
    void clear() { lru_.clear(); map_.clear(); layouts_.clear(); bytes_ = 0; }
private:
    static constexpr size_t kMaxBytes = size_t(768) << 20;
    std::list<DrawEntry> lru_;
    std::unordered_map<const Frame*, std::list<DrawEntry>::iterator> map_;
    std::unordered_map<const Topology*, std::pair<TopologyPtr, GLLayoutPtr>> layouts_;
    size_t bytes_ = 0;
};

DrawCache& drawCache() { static DrawCache c; return c; }

void drawEntry(const DrawEntry& e, const double* stage, const double* world, const float color[4]) {
    glPushAttrib(GL_ALL_ATTRIB_BITS);
    glPushClientAttrib(GL_CLIENT_ALL_ATTRIB_BITS);
    glMatrixMode(GL_MODELVIEW);
    glPushMatrix();
    glLoadIdentity();
    const GLfloat lpos[4] = {0.3f, 0.5f, 1.0f, 0.0f};
    const GLfloat ldif[4] = {0.85f, 0.85f, 0.85f, 1.0f};
    const GLfloat lamb[4] = {0.18f, 0.18f, 0.18f, 1.0f};
    glLightfv(GL_LIGHT0, GL_POSITION, lpos);
    glLightfv(GL_LIGHT0, GL_DIFFUSE, ldif);
    glLightfv(GL_LIGHT0, GL_AMBIENT, lamb);
    glPopMatrix();

    glPushMatrix();
    if (stage) glMultMatrixd(stage);
    glMultMatrixd(world);
    glUseProgram(0);
    glEnable(GL_DEPTH_TEST); glDepthMask(GL_TRUE); glDepthFunc(GL_LEQUAL);
    glDisable(GL_BLEND); glDisable(GL_TEXTURE_2D); glDisable(GL_CULL_FACE);
    glEnable(GL_LIGHTING); glEnable(GL_LIGHT0);
    glLightModeli(GL_LIGHT_MODEL_TWO_SIDE, GL_TRUE);
    glEnable(GL_NORMALIZE); glEnable(GL_COLOR_MATERIAL);
    glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE);
    glShadeModel(GL_SMOOTH);
    glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
    glColor4fv(color);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0);
    glEnableClientState(GL_VERTEX_ARRAY);
    glEnableClientState(GL_NORMAL_ARRAY);
    const GLSurfaceLayout& sl = e.layout->surfaces[0];
    if (sl.ntri) {
        glVertexPointer(3, GL_FLOAT, 0, e.pos.data());
        glNormalPointer(GL_FLOAT, 0, e.nrm.data());
        glDrawElements(GL_TRIANGLES, GLsizei(sl.ntri * 3), GL_UNSIGNED_INT, sl.tris.data());
    }
    glPopMatrix();
    glPopClientAttrib();
    glPopAttrib();
}


// ---------------------------------------------------------------------------
// qkCut prototype: images drawn to fill the viewport, and offscreen buffers
// ---------------------------------------------------------------------------
std::string framePath(const std::string& pattern, int frame) {
    const size_t pc = pattern.find('%');
    if (pc != std::string::npos) {
        char buf[2048];
        std::snprintf(buf, sizeof(buf), pattern.c_str(), frame);
        return buf;
    }
    const size_t h0 = pattern.find('#');
    if (h0 == std::string::npos) return pattern;
    size_t h1 = h0;
    while (h1 < pattern.size() && pattern[h1] == '#') ++h1;
    char num[32];
    std::snprintf(num, sizeof(num), "%0*d", int(h1 - h0), frame);
    return pattern.substr(0, h0) + num + pattern.substr(h1);
}

struct Tex { GLuint id = 0; unsigned w = 0, h = 0; double loadMs = 0; };

class TexCache {
public:
    const Tex* get(const std::string& path) {
        auto it = map_.find(path);
        if (it != map_.end()) { lru_.splice(lru_.begin(), lru_, it->second); return &it->second->second; }
        const auto t0 = std::chrono::steady_clock::now();
        CLxUser_ImageService svc;
        CLxUser_Image img;
        if (!svc.LoadNoCache(img, path)) return nullptr;
        unsigned w = 0, h = 0;
        img.Size(&w, &h);
        if (!w || !h) return nullptr;
        std::vector<unsigned char> px(size_t(w) * h * 4), line(size_t(w) * 4);
        for (unsigned y = 0; y < h; ++y) {
            const void* src = img.GetLine(y, LXiIMP_RGBA32, line.data());
            std::memcpy(&px[size_t(h - 1 - y) * w * 4], src ? src : line.data(), size_t(w) * 4);   // GL rows bottom up
        }
        Tex t; t.w = w; t.h = h;
        GLint prevTex = 0; glGetIntegerv(GL_TEXTURE_BINDING_2D, &prevTex);
        glGenTextures(1, &t.id);
        glBindTexture(GL_TEXTURE_2D, t.id);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, GLsizei(w), GLsizei(h), 0, GL_RGBA, GL_UNSIGNED_BYTE, px.data());
        glBindTexture(GL_TEXTURE_2D, GLuint(prevTex));
        t.loadMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        lastLoadMs = t.loadMs;
        lru_.emplace_front(path, t);
        map_[path] = lru_.begin();
        while (lru_.size() > kMax) {
            glDeleteTextures(1, &lru_.back().second.id);
            map_.erase(lru_.back().first);
            lru_.pop_back();
        }
        return &lru_.front().second;
    }
    double lastLoadMs = 0;
private:
    static constexpr size_t kMax = 48;
    std::list<std::pair<std::string, Tex>> lru_;
    std::unordered_map<std::string, std::list<std::pair<std::string, Tex>>::iterator> map_;
};
TexCache& texCache() { static TexCache c; return c; }

// Draws a texture over the whole viewport, filled (cover, centred) or whole
// (contain). blend: 0 = alpha over, 1 = ADD premultiplied (rgb += rgb*a*o,
// a += a*o -- the mix of a cut-view dissolve), 2 = premultiplied over.
enum { kBlendAlpha = 0, kBlendAdd = 1, kBlendPremult = 2 };
// 1.3.1: Modo calls pass_draw several times per frame into the same buffer
// (8 calls at one frame in ProdA): anything transparent added up (a 50 %
// background looked 87 %). Backgrounds and the cut view's mix are drawn
// "once per frame": depth test LESS against a stamp they leave behind.
const double kBgZ = 0.99999, kMixZ = 0.99998;

void stampDepth(double z, bool always = false) {
    glPushAttrib(GL_ALL_ATTRIB_BITS);
    glMatrixMode(GL_PROJECTION); glPushMatrix(); glLoadIdentity();
    glMatrixMode(GL_MODELVIEW);  glPushMatrix(); glLoadIdentity();
    glUseProgram(0);
    glDisable(GL_TEXTURE_2D); glDisable(GL_BLEND); glDisable(GL_LIGHTING); glDisable(GL_CULL_FACE);
    glEnable(GL_DEPTH_TEST); glDepthFunc(always ? GL_ALWAYS : GL_LESS); glDepthMask(GL_TRUE);
    glColorMask(GL_FALSE, GL_FALSE, GL_FALSE, GL_FALSE);
    glBegin(GL_QUADS);
    glVertex3d(-1, -1, z); glVertex3d(1, -1, z); glVertex3d(1, 1, z); glVertex3d(-1, 1, z);
    glEnd();
    glMatrixMode(GL_PROJECTION); glPopMatrix();
    glMatrixMode(GL_MODELVIEW);  glPopMatrix();
    glPopAttrib();
}

// 1.3.2: the window of the render frame this view shows (Camera Kit Detail
// Zoom): frame coordinates -1..1, centre (cx, cy), half size s
struct ViewWindow { bool on = false; double s = 1, cx = 0, cy = 0; };

void drawFullscreen(GLuint tex, unsigned tw, unsigned th, double opacity, bool behind = false,
                    int blend = kBlendAlpha, bool contain = false, double frameAspect = 0,
                    double onceZ = 0, bool onceNotEqual = false, const ViewWindow* win = nullptr,
                    bool stretch = false, double scale = 1.0) {
    GLint vp[4]; glGetIntegerv(GL_VIEWPORT, vp);
    const double vw = vp[2], vh = vp[3];
    double u0 = 0, u1 = 1, v0 = 0, v1 = 1, x = 1, y = 1;
    double gxw = 1, gyw = 1;                       // the frame in the viewport (NDC half size)
    if (tw && th && vw > 0 && vh > 0) {
        // 1.3: the frame the picture fills -- the camera's render frame, as Modo
        // fits it into the viewport (whole frame visible), or the whole viewport
        const double va = vw / vh;
        double gx = 1, gy = 1, ga = va;
        if (frameAspect > 1e-6) {
            ga = frameAspect;
            if (va > ga) gx = ga / va; else gy = va / ga;
        }
        const double ia = double(tw) / th;
        gxw = gx; gyw = gy;
        x = gx; y = gy;
        if (stretch) {
            // 1.3.3: Modo's camera background -- the whole picture on the frame, stretched
        } else if (contain) {
            if (ia > ga) y = gy * ga / ia; else x = gx * ia / ga;
        } else {
            if (ia > ga) { const double k = ga / ia; u0 = 0.5 - k / 2; u1 = 0.5 + k / 2; }
            else         { const double k = ia / ga; v0 = 0.5 - k / 2; v1 = 0.5 + k / 2; }
        }
    }
    if (tw && th && scale > 1e-6 && std::fabs(scale - 1.0) > 1e-9) { x *= scale; y *= scale; }
    const float o = float(std::max(0.0, std::min(1.0, opacity)));
    glPushAttrib(GL_ALL_ATTRIB_BITS);
    glMatrixMode(GL_PROJECTION); glPushMatrix(); glLoadIdentity();
    glMatrixMode(GL_MODELVIEW);  glPushMatrix(); glLoadIdentity();
    glUseProgram(0);
    // behind: only where nothing was drawn yet (depth still at the far plane);
    // onceZ (1.3.1): only where this frame has no stamp at onceZ yet
    // (onceNotEqual: draw over anything but the stamp itself -- the mix goes over grid lines too)
    if (onceZ > 0) { glEnable(GL_DEPTH_TEST); glDepthFunc(onceNotEqual ? GL_NOTEQUAL : GL_LESS); }
    else if (behind) { glEnable(GL_DEPTH_TEST); glDepthFunc(GL_LEQUAL); }
    else glDisable(GL_DEPTH_TEST);
    glDepthMask(GL_FALSE);
    glDisable(GL_LIGHTING); glDisable(GL_CULL_FACE);
    glEnable(GL_BLEND);
    if (blend == kBlendAdd) glBlendFuncSeparate(GL_SRC_ALPHA, GL_ONE, GL_ONE, GL_ONE);
    else if (blend == kBlendPremult) glBlendFunc(GL_ONE, GL_ONE_MINUS_SRC_ALPHA);
    else glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glEnable(GL_TEXTURE_2D);
    const double z = onceZ > 0 ? onceZ : behind ? kBgZ : 0.0;
    glBindTexture(GL_TEXTURE_2D, tex);
    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_MODULATE);
    if (blend == kBlendPremult) glColor4f(o, o, o, o);
    else glColor4f(1, 1, 1, o);
    // 1.3.2: zoomed view -- the picture is placed in frame coordinates and the
    // window (cx, cy, s) of the frame fills the frame rectangle
    double xl = -x, xr = x, yb = -y, yt = y;
    if (win && win->on && tw && th && win->s > 1e-9) {
        auto mx = [&](double px) { return gxw * (px / gxw - win->cx) / win->s; };
        auto my = [&](double py) { return gyw * (py / gyw - win->cy) / win->s; };
        xl = mx(-x); xr = mx(x); yb = my(-y); yt = my(y);
    }
    glBegin(GL_QUADS);
    glTexCoord2d(u0, v0); glVertex3d(xl, yb, z);
    glTexCoord2d(u1, v0); glVertex3d(xr, yb, z);
    glTexCoord2d(u1, v1); glVertex3d(xr, yt, z);
    glTexCoord2d(u0, v1); glVertex3d(xl, yt, z);
    glEnd();
    glBindTexture(GL_TEXTURE_2D, 0);
    glMatrixMode(GL_PROJECTION); glPopMatrix();
    glMatrixMode(GL_MODELVIEW);  glPopMatrix();
    glPopAttrib();
}

// One offscreen buffer (colour texture + depth) the size of the viewport.
struct Offscreen {
    GLuint fbo = 0, color = 0, depth = 0;
    int w = 0, h = 0;
    bool ok = false;
    std::string status;
    bool ensure(int nw, int nh) {
        if (fbo && nw == w && nh == h) return ok;
        release();
        w = nw; h = nh;
        GLint prevFbo = 0, prevTex = 0, prevRb = 0;
        glGetIntegerv(GL_FRAMEBUFFER_BINDING_EXT, &prevFbo);
        glGetIntegerv(GL_TEXTURE_BINDING_2D, &prevTex);
        glGetIntegerv(GL_RENDERBUFFER_BINDING_EXT, &prevRb);
        glGenTextures(1, &color);
        glBindTexture(GL_TEXTURE_2D, color);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
        glGenRenderbuffersEXT(1, &depth);
        glBindRenderbufferEXT(GL_RENDERBUFFER_EXT, depth);
        glRenderbufferStorageEXT(GL_RENDERBUFFER_EXT, GL_DEPTH_COMPONENT24, w, h);
        glGenFramebuffersEXT(1, &fbo);
        glBindFramebufferEXT(GL_FRAMEBUFFER_EXT, fbo);
        glFramebufferTexture2DEXT(GL_FRAMEBUFFER_EXT, GL_COLOR_ATTACHMENT0_EXT, GL_TEXTURE_2D, color, 0);
        glFramebufferRenderbufferEXT(GL_FRAMEBUFFER_EXT, GL_DEPTH_ATTACHMENT_EXT, GL_RENDERBUFFER_EXT, depth);
        const GLenum st = glCheckFramebufferStatusEXT(GL_FRAMEBUFFER_EXT);
        ok = (st == GL_FRAMEBUFFER_COMPLETE_EXT);
        char b[64]; std::snprintf(b, sizeof(b), "fbo %dx%d status 0x%x prev %d", w, h, unsigned(st), int(prevFbo));
        status = b;
        glBindFramebufferEXT(GL_FRAMEBUFFER_EXT, GLuint(prevFbo));
        glBindRenderbufferEXT(GL_RENDERBUFFER_EXT, GLuint(prevRb));
        glBindTexture(GL_TEXTURE_2D, GLuint(prevTex));
        return ok;
    }
    void release() {
        if (fbo) glDeleteFramebuffersEXT(1, &fbo);
        if (depth) glDeleteRenderbuffersEXT(1, &depth);
        if (color) glDeleteTextures(1, &color);
        fbo = color = depth = 0; ok = false;
    }
};
Offscreen& offscreen(int i = 0) { static Offscreen o[2]; return o[i & 1]; }

// Draw stats, read with qkdc.protoInfo.
std::string g_protoInfo;

// --- matrices (Modo's row layout = GL column-major) -------------------------
bool invert4(const double m[16], double inv[16]) {
    double t[16];
    t[0] = m[5]*m[10]*m[15]-m[5]*m[11]*m[14]-m[9]*m[6]*m[15]+m[9]*m[7]*m[14]+m[13]*m[6]*m[11]-m[13]*m[7]*m[10];
    t[4] = -m[4]*m[10]*m[15]+m[4]*m[11]*m[14]+m[8]*m[6]*m[15]-m[8]*m[7]*m[14]-m[12]*m[6]*m[11]+m[12]*m[7]*m[10];
    t[8] = m[4]*m[9]*m[15]-m[4]*m[11]*m[13]-m[8]*m[5]*m[15]+m[8]*m[7]*m[13]+m[12]*m[5]*m[11]-m[12]*m[7]*m[9];
    t[12] = -m[4]*m[9]*m[14]+m[4]*m[10]*m[13]+m[8]*m[5]*m[14]-m[8]*m[6]*m[13]-m[12]*m[5]*m[10]+m[12]*m[6]*m[9];
    t[1] = -m[1]*m[10]*m[15]+m[1]*m[11]*m[14]+m[9]*m[2]*m[15]-m[9]*m[3]*m[14]-m[13]*m[2]*m[11]+m[13]*m[3]*m[10];
    t[5] = m[0]*m[10]*m[15]-m[0]*m[11]*m[14]-m[8]*m[2]*m[15]+m[8]*m[3]*m[14]+m[12]*m[2]*m[11]-m[12]*m[3]*m[10];
    t[9] = -m[0]*m[9]*m[15]+m[0]*m[11]*m[13]+m[8]*m[1]*m[15]-m[8]*m[3]*m[13]-m[12]*m[1]*m[11]+m[12]*m[3]*m[9];
    t[13] = m[0]*m[9]*m[14]-m[0]*m[10]*m[13]-m[8]*m[1]*m[14]+m[8]*m[2]*m[13]+m[12]*m[1]*m[10]-m[12]*m[2]*m[9];
    t[2] = m[1]*m[6]*m[15]-m[1]*m[7]*m[14]-m[5]*m[2]*m[15]+m[5]*m[3]*m[14]+m[13]*m[2]*m[7]-m[13]*m[3]*m[6];
    t[6] = -m[0]*m[6]*m[15]+m[0]*m[7]*m[14]+m[4]*m[2]*m[15]-m[4]*m[3]*m[14]-m[12]*m[2]*m[7]+m[12]*m[3]*m[6];
    t[10] = m[0]*m[5]*m[15]-m[0]*m[7]*m[13]-m[4]*m[1]*m[15]+m[4]*m[3]*m[13]+m[12]*m[1]*m[7]-m[12]*m[3]*m[5];
    t[14] = -m[0]*m[5]*m[14]+m[0]*m[6]*m[13]+m[4]*m[1]*m[14]-m[4]*m[2]*m[13]-m[12]*m[1]*m[6]+m[12]*m[2]*m[5];
    t[3] = -m[1]*m[6]*m[11]+m[1]*m[7]*m[10]+m[5]*m[2]*m[11]-m[5]*m[3]*m[10]-m[9]*m[2]*m[7]+m[9]*m[3]*m[6];
    t[7] = m[0]*m[6]*m[11]-m[0]*m[7]*m[10]-m[4]*m[2]*m[11]+m[4]*m[3]*m[10]+m[8]*m[2]*m[7]-m[8]*m[3]*m[6];
    t[11] = -m[0]*m[5]*m[11]+m[0]*m[7]*m[9]+m[4]*m[1]*m[11]-m[4]*m[3]*m[9]-m[8]*m[1]*m[7]+m[8]*m[3]*m[5];
    t[15] = m[0]*m[5]*m[10]-m[0]*m[6]*m[9]-m[4]*m[1]*m[10]+m[4]*m[2]*m[9]+m[8]*m[1]*m[6]-m[8]*m[2]*m[5];
    double det = m[0]*t[0] + m[1]*t[4] + m[2]*t[8] + m[3]*t[12];
    if (std::fabs(det) < 1e-18) return false;
    det = 1.0 / det;
    for (int i = 0; i < 16; ++i) inv[i] = t[i] * det;
    return true;
}

// Rotation rows (0..2) -> quaternion (w, x, y, z); rows are unit length here.
void rowsToQuat(const double r[9], double q[4]) {
    const double tr = r[0] + r[4] + r[8];
    if (tr > 0) { double s = std::sqrt(tr + 1.0) * 2; q[0] = 0.25 * s; q[1] = (r[5] - r[7]) / s; q[2] = (r[6] - r[2]) / s; q[3] = (r[1] - r[3]) / s; }
    else if (r[0] > r[4] && r[0] > r[8]) { double s = std::sqrt(1.0 + r[0] - r[4] - r[8]) * 2; q[0] = (r[5] - r[7]) / s; q[1] = 0.25 * s; q[2] = (r[3] + r[1]) / s; q[3] = (r[6] + r[2]) / s; }
    else if (r[4] > r[8]) { double s = std::sqrt(1.0 + r[4] - r[0] - r[8]) * 2; q[0] = (r[6] - r[2]) / s; q[1] = (r[3] + r[1]) / s; q[2] = 0.25 * s; q[3] = (r[7] + r[5]) / s; }
    else { double s = std::sqrt(1.0 + r[8] - r[0] - r[4]) * 2; q[0] = (r[1] - r[3]) / s; q[1] = (r[6] + r[2]) / s; q[2] = (r[7] + r[5]) / s; q[3] = 0.25 * s; }
}
void quatToRows(const double q[4], double r[9]) {
    const double w = q[0], x = q[1], y = q[2], z = q[3];
    r[0] = 1 - 2*(y*y + z*z); r[1] = 2*(x*y + w*z);     r[2] = 2*(x*z - w*y);
    r[3] = 2*(x*y - w*z);     r[4] = 1 - 2*(x*x + z*z); r[5] = 2*(y*z + w*x);
    r[6] = 2*(x*z + w*y);     r[7] = 2*(y*z - w*x);     r[8] = 1 - 2*(x*x + y*y);
}
// World matrix between two recorded frames: position and scale linear,
// rotation slerped (1.2 retime: slow motion between recorded frames).
void lerpWorld(const double* a, const double* b, double w, double out[16]) {
    if (w <= 1e-6) { std::copy(a, a + 16, out); return; }
    if (w >= 1 - 1e-6) { std::copy(b, b + 16, out); return; }
    double sa[3], sb[3], ra[9], rb[9];
    for (int i = 0; i < 3; ++i) {
        sa[i] = std::sqrt(a[i*4]*a[i*4] + a[i*4+1]*a[i*4+1] + a[i*4+2]*a[i*4+2]);
        sb[i] = std::sqrt(b[i*4]*b[i*4] + b[i*4+1]*b[i*4+1] + b[i*4+2]*b[i*4+2]);
        for (int k = 0; k < 3; ++k) { ra[i*3+k] = sa[i] > 1e-12 ? a[i*4+k] / sa[i] : 0; rb[i*3+k] = sb[i] > 1e-12 ? b[i*4+k] / sb[i] : 0; }
    }
    double qa[4], qb[4], q[4];
    rowsToQuat(ra, qa); rowsToQuat(rb, qb);
    double d = qa[0]*qb[0] + qa[1]*qb[1] + qa[2]*qb[2] + qa[3]*qb[3];
    if (d < 0) { for (double& v : qb) v = -v; d = -d; }
    if (d > 0.9995) { for (int i = 0; i < 4; ++i) q[i] = qa[i] + (qb[i] - qa[i]) * w; }
    else {
        const double th = std::acos(std::min(1.0, d)), s = std::sin(th);
        const double ka = std::sin((1 - w) * th) / s, kb = std::sin(w * th) / s;
        for (int i = 0; i < 4; ++i) q[i] = qa[i] * ka + qb[i] * kb;
    }
    const double n = std::sqrt(q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3]);
    for (double& v : q) v /= (n > 1e-12 ? n : 1);
    double r[9];
    quatToRows(q, r);
    for (int i = 0; i < 3; ++i) {
        const double sc = sa[i] + (sb[i] - sa[i]) * w;
        for (int k = 0; k < 3; ++k) out[i*4+k] = r[i*3+k] * sc;
        out[i*4+3] = a[i*4+3] + (b[i*4+3] - a[i*4+3]) * w;
    }
    for (int k = 0; k < 4; ++k) out[12+k] = a[12+k] + (b[12+k] - a[12+k]) * w;
}

// --- HUD: seven-segment digits (no font needed) -----------------------------
void hudText(const std::string& text, double x, double y, double h) {
    static const unsigned char segs[10] = {0x3f, 0x06, 0x5b, 0x4f, 0x66, 0x6d, 0x7d, 0x07, 0x7f, 0x6f};
    const double w = h * 0.5;
    auto seg = [&](double x0, int s) {           // a b c d e f g
        const double t = h, m = h / 2;
        switch (s) {
            case 0: glVertex2d(x0, y + t); glVertex2d(x0 + w, y + t); break;
            case 1: glVertex2d(x0 + w, y + t); glVertex2d(x0 + w, y + m); break;
            case 2: glVertex2d(x0 + w, y + m); glVertex2d(x0 + w, y); break;
            case 3: glVertex2d(x0, y); glVertex2d(x0 + w, y); break;
            case 4: glVertex2d(x0, y); glVertex2d(x0, y + m); break;
            case 5: glVertex2d(x0, y + m); glVertex2d(x0, y + t); break;
            case 6: glVertex2d(x0, y + m); glVertex2d(x0 + w, y + m); break;
        }
    };
    glBegin(GL_LINES);
    for (char c : text) {
        if (c >= '0' && c <= '9') {
            for (int sidx = 0; sidx < 7; ++sidx) if (segs[c - '0'] & (1 << sidx)) seg(x, sidx);
            x += w * 1.6;
        } else if (c == ':') {
            glVertex2d(x + w * 0.2, y + h * 0.25); glVertex2d(x + w * 0.2, y + h * 0.32);
            glVertex2d(x + w * 0.2, y + h * 0.68); glVertex2d(x + w * 0.2, y + h * 0.75);
            x += w * 0.8;
        } else if (c == '-') {
            glVertex2d(x, y + h / 2); glVertex2d(x + w, y + h / 2); x += w * 1.6;
        } else x += w * 1.0;                     // space and anything else
    }
    glEnd();
}

void drawHud(const std::string& label, double T, double fps) {
    GLint vp[4]; glGetIntegerv(GL_VIEWPORT, vp);
    const int f = int(std::lround(T));
    const int ifps = std::max(1, int(std::lround(fps)));
    const int fr = ((f % ifps) + ifps) % ifps, secs = (f - fr) / ifps;
    char tc[64];
    std::snprintf(tc, sizeof(tc), "%02d:%02d:%02d:%02d", (secs / 3600) % 100, (secs / 60) % 60, secs % 60, fr);
    std::string text = (label.empty() ? std::string() : label + "   ") + std::to_string(f) + "   " + tc;
    glPushAttrib(GL_ALL_ATTRIB_BITS);
    glMatrixMode(GL_PROJECTION); glPushMatrix(); glLoadIdentity();
    glOrtho(0, vp[2], 0, vp[3], -1, 1);
    glMatrixMode(GL_MODELVIEW); glPushMatrix(); glLoadIdentity();
    glUseProgram(0);
    glDisable(GL_DEPTH_TEST); glDisable(GL_LIGHTING); glDisable(GL_TEXTURE_2D);
    glEnable(GL_BLEND); glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    // bottom centre: the corners hold Modo's axis and statistics
    double tw = 0;
    for (char c : text) tw += (c >= '0' && c <= '9') || c == '-' ? 18 * 0.5 * 1.6 : c == ':' ? 18 * 0.5 * 0.8 : 18 * 0.5;
    const double x0 = std::max(14.0, (vp[2] - tw) * 0.5), y0 = 14;
    glLineWidth(3.0f); glColor4f(0, 0, 0, 0.7f); hudText(text, x0 + 1, y0 - 1, 18);
    glLineWidth(1.6f); glColor4f(1, 1, 1, 0.95f); hudText(text, x0, y0, 18);
    glMatrixMode(GL_PROJECTION); glPopMatrix();
    glMatrixMode(GL_MODELVIEW); glPopMatrix();
    glPopAttrib();
}

// Binds an offscreen buffer as the draw target, cleared; returns false
// (and changes nothing) if it cannot be used.
struct FboScope {
    GLint prevFbo = 0, prevDraw = 0, vp[4] = {0, 0, 0, 0};
    bool active = false;
    bool begin(Offscreen& off, bool clear = true) {
        glGetIntegerv(GL_VIEWPORT, vp);
        if (!off.ensure(vp[2], vp[3])) return false;
        glGetIntegerv(GL_FRAMEBUFFER_BINDING_EXT, &prevFbo);
        glGetIntegerv(GL_DRAW_BUFFER, &prevDraw);
        glPushAttrib(GL_ALL_ATTRIB_BITS);
        glBindFramebufferEXT(GL_FRAMEBUFFER_EXT, off.fbo);
        glDrawBuffer(GL_COLOR_ATTACHMENT0_EXT);
        glViewport(0, 0, vp[2], vp[3]);
        glDisable(GL_SCISSOR_TEST);
        glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
        if (clear) {
            glClearColor(0, 0, 0, 0);
            glClearDepth(1.0);
            glDepthMask(GL_TRUE);
            glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        }
        active = true;
        return true;
    }
    // Modo draws the viewport into its own buffer: always put it back
    void end() {
        if (!active) return;
        glBindFramebufferEXT(GL_FRAMEBUFFER_EXT, GLuint(prevFbo));
        glDrawBuffer(GLenum(prevDraw));
        glPopAttrib();
        glViewport(vp[0], vp[1], vp[2], vp[3]);
        active = false;
    }
};

// 1.3.2: Camera Kit Detail Zoom. The help camera stands where the zoomed
// camera stands, with the film back scaled by s and the film offset moved to
// the window's centre. This view is the help camera's view when its
// projection matches the help camera's lens: (frame half width in NDC) /
// P[0] = half film width / focal length.
double chanF(CLxUser_Item& item, CLxUser_ChannelRead& chan, const char* name, double def = 0) {
    unsigned idx;
    if (LXx_FAIL(item.ChannelLookup(name, &idx))) return def;
    return chan.FValue(item, idx);
}
int chanI(CLxUser_Item& item, CLxUser_ChannelRead& chan, const char* name, int def = 0) {
    unsigned idx;
    if (LXx_FAIL(item.ChannelLookup(name, &idx))) return def;
    return chan.IValue(item, idx);
}
double gateWidth(double apX, double apY, double aspect, int fit) {
    if (aspect <= 1e-9 || apX <= 0 || apY <= 0) return apX;
    const double film = apX / apY;
    switch (fit) {
        case 1: return apX;                                         // horizontal
        case 2: return apY * aspect;                                // vertical
        case 3: return aspect >= film ? apY * aspect : apX;         // overscan
        default: return aspect >= film ? apX : apY * aspect;        // fill
    }
}
ViewWindow viewWindow(CLxUser_Scene& scene, CLxUser_ChannelRead& chan, bool haveChan,
                      const ScheduleHeader& hdr, std::string& info) {
    ViewWindow w;
    if (hdr.zoomcam.empty() || hdr.zoommaster.empty() || !haveChan || hdr.aspect <= 1e-6) return w;
    CLxUser_Item zc, zm;
    if (!(scene.GetItemByIdent(hdr.zoomcam.c_str(), zc) || scene.GetItem(hdr.zoomcam.c_str(), zc))) return w;
    if (!(scene.GetItemByIdent(hdr.zoommaster.c_str(), zm) || scene.GetItem(hdr.zoommaster.c_str(), zm))) return w;
    const double apXm = chanF(zm, chan, "apertureX"), apYm = chanF(zm, chan, "apertureY");
    const double offXm = chanF(zm, chan, "offsetX"), offYm = chanF(zm, chan, "offsetY");
    const double apXh = chanF(zc, chan, "apertureX"), offXh = chanF(zc, chan, "offsetX"), offYh = chanF(zc, chan, "offsetY");
    const double f = chanF(zc, chan, "focalLen");
    const double gx = gateWidth(apXm, apYm, hdr.aspect, chanI(zm, chan, "filmFit"));
    if (gx <= 1e-9 || apXm <= 1e-9 || f <= 1e-9) return w;
    if (!hdr.zoomdriver.empty()) {                 // 1.3.3: zoom switched off -> whole frame
        CLxUser_Item zd;
        if ((scene.GetItemByIdent(hdr.zoomdriver.c_str(), zd) || scene.GetItem(hdr.zoomdriver.c_str(), zd)) &&
            chanF(zd, chan, "zoom", 1.0) <= 1e-6) {
            info = "zoom: off";
            return w;
        }
    }
    const double s = apXh / apXm;
    GLint vp[4]; glGetIntegerv(GL_VIEWPORT, vp);
    GLdouble P[16]; glGetDoublev(GL_PROJECTION_MATRIX, P);
    if (vp[2] <= 0 || vp[3] <= 0 || std::fabs(P[0]) < 1e-12 || std::fabs(P[15]) > 1e-9) return w;  // perspective only
    const double va = double(vp[2]) / vp[3];
    const double gxn = va > hdr.aspect ? hdr.aspect / va : 1.0;
    const double measured = gxn / P[0], expected = gx * s * 0.5 / f;
    const bool match = std::fabs(measured / expected - 1.0) < 0.01;
    char b[200];
    std::snprintf(b, sizeof(b), "zoom: s %.4f, view %.5f / help camera %.5f -> %s", s, measured, expected,
                  match ? "cropped" : "whole frame");
    info = b;
    if (!match) return w;
    w.on = true;
    w.s = s;
    w.cx = (offXh - offXm) / (gx * 0.5);
    w.cy = (offYh - offYm) / (gx / hdr.aspect * 0.5);
    return w;
}

class CPreviewDraw : public CLxDrawingOverride {
public:
    void pass_draw() override {
        if (!glGetString(GL_VERSION)) return;
        CLxUser_Scene& scene = pass_scene();
        if (!scene.test()) return;

        static uint64_t seenGen = 0;
        const uint64_t gen = ActionStore::instance().generation();
        if (gen != seenGen) { drawCache().clear(); seenGen = gen; }

        const LXtItemType tPrev = typeOf(QKDC_PREVIEWTYPE);
        const int np = scene.NItems(tPrev);
        if (np <= 0) return;

        const SceneTiming timing = sceneTiming(scene);
        const double T = timing.current * timing.fps;
        CLxUser_ChannelRead chan;
        const bool haveChan = chan.from(scene, timing.current);

        static const float kColors[4][4] = {
            {0.66f, 0.66f, 0.68f, 1.0f}, {0.72f, 0.66f, 0.58f, 1.0f},
            {0.58f, 0.66f, 0.72f, 1.0f}, {0.64f, 0.70f, 0.60f, 1.0f}};

        const auto tDraw0 = std::chrono::steady_clock::now();
        int images = 0, fboUsed = 0, mixed = 0;
        std::string hudLabel;
        bool hud = false;
        std::string zoomInfo;
        for (int pi = 0; pi < np; ++pi) {
            CLxUser_Item prev;
            if (!scene.GetItem(tPrev, unsigned(pi), prev) || !readInt(prev, "enable", 1)) continue;
            ScheduleHeader hdr;
            const std::vector<ScheduleEntry> sched = parseSchedule(readString(prev, "schedule"), &hdr);
            hud = hud || hdr.hud;

            // camera of the viewport now (for entries that hold another moment's view)
            std::array<double, 16> camNow{};
            bool haveCam = false;
            CLxUser_Item camItem;
            if (!hdr.camera.empty() && haveChan &&
                (scene.GetItemByIdent(hdr.camera.c_str(), camItem) || scene.GetItem(hdr.camera.c_str(), camItem)))
                haveCam = worldMatrix(camItem, chan, camNow);

            // 1.3.2: Detail Zoom -- does this view look through the help camera?
            const ViewWindow win = viewWindow(scene, chan, haveChan, hdr, zoomInfo);
            if (hdr.onlyZoom && !win.on) continue;       // 1.3.3: the zoomed view's own picture

            auto drawImage = [&](const ScheduleEntry& e, double opacity, bool behind, int blend,
                                 double onceZ = 0) {
                // 1.2.1: the file of the action frame shown at T (offset / times as for
                // actions) -- without offset or times this is T - in + imageOffset as before
                const int f = int(std::lround(e.actionFrame(T) + e.imageOffset));
                const Tex* t = texCache().get(framePath(e.image, f));
                if (t) { drawFullscreen(t->id, t->w, t->h, opacity, behind, blend, e.contain, hdr.aspect, onceZ,
                                        false, &win, e.stretch, e.scale); ++images; }
            };
            auto drawAction = [&](size_t si) {
                const ScheduleEntry& e = sched[si];
                ActionRecordPtr rec = ActionStore::instance().find(e.action);
                if (!rec || rec->tracks.empty()) return;
                const int nf = rec->f1 - rec->f0 + 1;
                // 1.2: fractional action frame (retime) -> two recorded frames
                double ff = e.actionFrame(T) - rec->f0;
                ff = std::max(0.0, std::min(double(nf - 1), ff));
                const int i0 = int(std::floor(ff)), i1 = std::min(nf - 1, i0 + 1);
                const double w = ff - i0;
                std::array<double, 16> stage{};
                bool haveStage = false;
                if (!e.stage.empty() && haveChan) {
                    CLxUser_Item st;
                    if (scene.GetItemByIdent(e.stage.c_str(), st) || scene.GetItem(e.stage.c_str(), st))
                        haveStage = worldMatrix(st, chan, stage);
                }
                // 1.2: the view of another moment (cut view: a fly gap holds A's last
                // and B's first picture): modelview * C_now * inverse(C_then)
                bool pushed = false;
                if (e.hasView && haveCam && std::fabs(e.view - T) > 1e-6) {
                    CLxUser_ChannelRead c2;
                    std::array<double, 16> camThen{};
                    double inv[16];
                    if (c2.from(scene, e.view / timing.fps) && worldMatrix(camItem, c2, camThen) &&
                        invert4(camThen.data(), inv)) {
                        glMatrixMode(GL_MODELVIEW); glPushMatrix();
                        glMultMatrixd(camNow.data());
                        glMultMatrixd(inv);
                        pushed = true;
                    }
                }
                // one colour per action (a hold or an instance keeps its shot's colour)
                size_t hsh = 0;
                for (char ch : e.action) hsh = hsh * 131 + size_t((unsigned char)ch);
                const float* color = kColors[hdr.cut ? hsh % 4 : si % 4];
                double wm[16];
                for (const ActionTrack& tr : rec->tracks) {
                    if (!tr.drawn || size_t(i1) >= tr.world.size()) continue;
                    const ActionTrack& geo = tr.source >= 0 ? rec->tracks[size_t(tr.source)] : tr;
                    if (size_t(i1) >= geo.frames.size()) continue;
                    FramePtr fr = (w < 0.5 || !geo.frames[size_t(i1)]) ? geo.frames[size_t(i0)] : geo.frames[size_t(i1)];
                    if (!fr) fr = geo.frames[size_t(i1)];
                    if (!fr) continue;
                    const DrawEntry* d = drawCache().get(fr);
                    if (!d) continue;
                    lerpWorld(tr.world[size_t(i0)].data(), tr.world[size_t(i1)].data(), w, wm);
                    drawEntry(*d, haveStage ? stage.data() : nullptr, wm, color);
                }
                if (pushed) { glMatrixMode(GL_MODELVIEW); glPopMatrix(); }
            };

            // 1. backgrounds -- once per frame (1.3.1), then the stamp
            bool anyBg = false;
            for (const ScheduleEntry& e : sched)
                if (!e.image.empty() && e.layer != "over" && T >= e.in && T <= e.out) {
                    drawImage(e, e.opacityAt(T), true, kBlendAlpha, kBgZ);
                    anyBg = true;
                }
            if (anyBg) stampDepth(kBgZ);

            if (!hdr.cut) {
                // 2. world view: every action at its stage
                for (size_t si = 0; si < sched.size(); ++si) {
                    const ScheduleEntry& e = sched[si];
                    if (e.action.empty() || T < e.in || T > e.out) continue;
                    if (!e.fbo) { drawAction(si); continue; }
                    FboScope fs;
                    if (!fs.begin(offscreen(0))) { drawAction(si); continue; }
                    drawAction(si);
                    fs.end();
                    drawFullscreen(offscreen(0).color, 0, 0, e.opacityAt(T));
                    ++fboUsed;
                }
                // 3. images over the meshes (finished renders)
                for (const ScheduleEntry& e : sched)
                    if (!e.image.empty() && e.layer == "over" && T >= e.in && T <= e.out)
                        drawImage(e, e.opacityAt(T), false, kBlendAlpha);
                continue;
            }

            // 2'. cut view: what the film shows -- the entries on screen now, each
            // alone, mixed like a dissolve: sum(o_i * picture_i) over the background
            std::vector<std::pair<size_t, double>> on;
            double best = -1;
            for (size_t si = 0; si < sched.size(); ++si) {
                const ScheduleEntry& e = sched[si];
                const bool content = !e.action.empty() || (!e.image.empty() && e.layer == "over");
                if (!content || T < e.in || T > e.out) continue;
                const double o = e.opacityAt(T);
                if (o <= 1e-4) continue;
                on.emplace_back(si, o);
                if (o > best && !e.label.empty()) { best = o; hudLabel = e.label; }
            }
            auto drawOne = [&](size_t si, bool alone) {
                const ScheduleEntry& e = sched[si];
                if (!e.action.empty()) drawAction(si);
                else drawImage(e, 1.0, false, kBlendAlpha);
                (void)alone;
            };
            if (on.size() == 1 && on[0].second >= 0.999) { drawOne(on[0].first, true); continue; }
            if (on.empty()) continue;
            Offscreen& mix = offscreen(1);
            {
                GLint vp[4]; glGetIntegerv(GL_VIEWPORT, vp);
                if (!mix.ensure(vp[2], vp[3]) || !offscreen(0).ensure(vp[2], vp[3])) {
                    for (auto& p : on) drawOne(p.first, false);   // no buffers: draw them all
                    continue;
                }
            }
            { FboScope fm; if (fm.begin(mix, true)) fm.end(); }          // the mix starts empty
            for (auto& p : on) {
                FboScope fe;                                                // the picture alone
                if (!fe.begin(offscreen(0), true)) break;
                drawOne(p.first, false);
                fe.end();
                FboScope fm;                                                // added with its weight
                if (!fm.begin(mix, false)) break;
                drawFullscreen(offscreen(0).color, 0, 0, p.second, false, kBlendAdd);
                fm.end();
                ++fboUsed;
            }
            drawFullscreen(mix.color, 0, 0, 1.0, false, kBlendPremult, false, 0, kMixZ, true);   // once per frame
            stampDepth(kMixZ, true);
            ++mixed;
        }
        if (hud) drawHud(hudLabel, T, timing.fps);
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - tDraw0).count();
        // 1.3.1: how often pass_draw ran at this frame (Modo calls it several times)
        static double lastT = -1e30; static int callsT = 0;
        if (T != lastT) { lastT = T; callsT = 0; }
        ++callsT;
        char b[900];
        std::snprintf(b, sizeof(b), "draw %.2f ms, images %d (last load %.1f ms), fbo %d, mixed %d [%s], gl %s; "
                      "pass_draw calls at frame %.0f: %d; %s",
                      ms, images, texCache().lastLoadMs, fboUsed, mixed, offscreen(0).status.c_str(),
                      reinterpret_cast<const char*>(glGetString(GL_VERSION)), T, callsT,
                      zoomInfo.empty() ? "zoom: off" : zoomInfo.c_str());
        g_protoInfo = b;
    }
};

CLxMeta_Channels<CPreviewChannels>          g_prevChanMeta;
CLxMeta_Package<CLxPackage>                 g_prevPkgMeta(QKDC_PREVIEWTYPE);
CLxMeta_DrawingOverride<CPreviewDraw>       g_prevDrawMeta;

} // namespace

std::string protoInfo() { return g_protoInfo; }

void setupActionMeta(CLxMeta& root) {
    g_prevPkgMeta.set_supertype();   // "." -- no supertype
    g_prevDrawMeta.set_flags(LXfDRAWOVER_PASS_SOLID);
    g_prevPkgMeta.add(&g_prevChanMeta);       // found before the cache item's channels
    g_prevPkgMeta.add(&g_prevDrawMeta);
    root.add(&g_prevPkgMeta);
}

} // namespace qkdc
