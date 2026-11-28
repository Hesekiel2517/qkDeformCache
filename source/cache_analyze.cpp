// cache_analyze.cpp -- qkDeformCache: find out which meshes make playback slow
//
// For every mesh in scope the analysis measures what a frame change costs:
//
//  - evaluation: generating the evaluated mesh (rig, deformers, mesh ops) at
//    a time Modo has not evaluated yet;
//  - display: Modo's viewport update for a deforming mesh it draws. This
//    cannot be timed from a command (reading the display surface rebuilds it
//    completely, which playback does not), so it is estimated per point,
//    calibrated against measured playback (200,000 points: 96 ms evaluation,
//    121 ms per frame in total);
//  - whether the shape changes at all over the frame range (a static mesh is
//    kept by Modo and costs nothing per frame), and whether the point or
//    polygon count changes (not cacheable yet).
//
// Every mesh is measured at its own sub-frame times, so meshes sharing a rig
// do not profit from each other's evaluation and each shows its full cost.
// The analysis only reads the scene; it does not change time or selection.

#include "cache_analyze.hpp"
#include "cache_store.hpp"
#include "qkdc.hpp"

#include <lxsdk/lx_mesh.hpp>
#include <lxsdk/lxu_select.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <set>
#include <sstream>

namespace qkdc {

namespace {

using Clock = std::chrono::steady_clock;
double msSince(Clock::time_point t0) { return std::chrono::duration<double, std::milli>(Clock::now() - t0).count(); }

LXtItemType typeByName(const char* name) {
    CLxUser_SceneService svc;
    LXtItemType t = 0;
    svc.ItemTypeLookup(name, &t);
    return t;
}

// Meshes in scope: selected meshes and all meshes below selected items.
void collect(CLxUser_Item& item, std::set<std::string>& seen, std::vector<CLxUser_Item>& out) {
    if (isMeshItem(item) && seen.insert(itemIdent(item)).second) out.push_back(item);
    unsigned n = 0;
    if (LXx_FAIL(item.SubCount(&n))) return;
    for (unsigned i = 0; i < n; ++i) {
        CLxUser_Item child;
        if (item.GetSubItem(i, child)) collect(child, seen, out);
    }
}

std::string scopeMeshes(CLxUser_Scene& scene, const std::string& scope, std::vector<CLxUser_Item>& out) {
    out.clear();
    std::set<std::string> seen;
    if (scope != "scene") {
        CLxItemSelection sel;
        CLxItemSelection::ItemList list;
        sel.GetList(list);
        for (auto& it : list) collect(it, seen, out);
        if (!out.empty() || scope == "selection") return "selection";
    }

    const LXtItemType mt = typeByName(LXsITYPE_MESH);
    const int n = scene.NItems(mt);
    for (int i = 0; i < n; ++i) {
        CLxUser_Item it;
        if (scene.GetItem(mt, unsigned(i), it) && seen.insert(itemIdent(it)).second) out.push_back(it);
    }
    return "scene";
}

// What a frame looks like, cheaply: counts plus 64 sampled positions.
struct Signature {
    unsigned points = 0, polys = 0;
    uint64_t hash = 0;
    bool ok = false;
};

Signature evaluate(CLxUser_Scene& scene, CLxUser_Item& mesh, double time, double& ms) {
    Signature s;
    const auto t0 = Clock::now();
    CLxUser_ChannelRead chan;
    unsigned mc = 0;
    if (!scene.GetChannels(chan, time) || LXx_FAIL(mesh.ChannelLookup(LXsICHAN_MESH_MESH, &mc))) return s;
    CLxUser_MeshFilter filter;
    CLxUser_Mesh m;
    if (!chan.Object(mesh, mc, filter) || !filter.GetMesh(m)) return s;
    ms = msSince(t0);

    s.points = unsigned(m.NPoints());
    s.polys  = unsigned(m.NPolygons());
    CLxUser_Point pt;
    pt.fromMesh(m);
    uint64_t h = 1469598103934665603ull;
    const unsigned step = std::max(1u, s.points / 64);
    for (unsigned i = 0; i < s.points; i += step) {
        LXtFVector p;
        if (LXx_FAIL(pt.SelectByIndex(i)) || LXx_FAIL(pt.Pos(p))) continue;
        for (int k = 0; k < 3; ++k) {
            // Quantize so float noise from sub-frame offsets does not count.
            const int64_t q = int64_t(std::llround(double(p[k]) * 1e4));
            h = (h ^ uint64_t(q)) * 1099511628211ull;
        }
    }
    s.hash = h;
    s.ok = true;
    return s;
}

// Modo's viewport update of a deforming mesh during playback, per point.
double displayCost(unsigned points) { return double(points) * 125e-6; }

// Drawing a cached mesh ourselves: measured ~7.5 ms per frame for 200,000
// points including Modo's own overhead; about 35 ns per point.
double cachedCost(unsigned points) { return double(points) * 35e-6; }

std::string fmtMs(double ms) {
    char b[32];
    std::snprintf(b, sizeof b, ms >= 100.0 ? "%.0f" : "%.1f", ms);
    return b;
}

} // namespace

void analyzeScene(CLxUser_Scene& scene, SceneReport& out, CLxUser_Monitor* monitor, const std::string& scope) {
    out = SceneReport();
    const auto tStart = Clock::now();
    std::vector<CLxUser_Item> meshes;
    out.scope = scopeMeshes(scene, scope, meshes);

    const LXtItemType rt = typeByName("replicator");
    if (rt) out.replicators = scene.NItems(rt);

    const SceneTiming tm = sceneTiming(scene);
    const double fps = tm.fps > 0 ? tm.fps : 30.0;
    const double f0 = std::round(tm.start * fps), f1 = std::round(tm.end * fps);
    const double fm = std::round((f0 + f1) * 0.5);
    const double samples[3] = {f0, fm, f1};

    if (monitor) monitor->Init(unsigned(meshes.size()));
    for (size_t i = 0; i < meshes.size(); ++i) {
        MeshReport r;
        r.mesh = meshes[i];
        const char* nm = nullptr;
        r.name = (LXx_OK(r.mesh.UniqueName(&nm)) && nm) ? nm : itemIdent(r.mesh);
        std::vector<CLxUser_Item> defs;
        meshDeformers(r.mesh, defs);
        r.deformers = int(defs.size());

        CLxUser_Item cache;
        r.cached = meshCacheItem(r.mesh, cache) && readInt(cache, QKDC_CH_ACTIVE) != 0;
        const int vis = readInt(r.mesh, "visible");
        r.hidden = (vis == 2 || vis == 3) && !r.cached;   // hidden by the fast mode counts as shown

        // Unique sub-frame offset per mesh and measurement: times Modo has
        // not evaluated before, and not shared with other meshes.
        const double off = (double(i) + 1.0) * 0.00731;

        double ms[3] = {0, 0, 0};
        Signature sig[3];
        for (int k = 0; k < 3; ++k) sig[k] = evaluate(scene, r.mesh, (samples[k] + off) / fps, ms[k]);
        r.points = sig[0].points;
        r.polys  = sig[0].polys;
        r.topoChanges = sig[0].ok && ((sig[1].points != sig[0].points || sig[2].points != sig[0].points) ||
                                      (sig[1].polys != sig[0].polys || sig[2].polys != sig[0].polys));
        r.deforming = r.topoChanges || (sig[0].ok && (sig[1].hash != sig[0].hash || sig[2].hash != sig[0].hash));
        double sorted[3] = {ms[0], ms[1], ms[2]};
        std::sort(sorted, sorted + 3);
        r.evalMs = sorted[1];

        if (!r.hidden && !r.cached && r.deforming) r.displayMs = displayCost(r.points);

        const double cost = r.evalMs + r.displayMs;
        r.cachedMs = cachedCost(r.points);
        if (r.cached)             r.verdict = "already cached";
        else if (r.hidden)        r.verdict = "hidden, not drawn";
        else if (!r.deforming)    r.verdict = "static, Modo keeps it";
        else if (cost < kSuggestMs) r.verdict = "cheap (" + fmtMs(cost) + " ms), not worth it";
        else {
            r.suggest = true;
            if (r.topoChanges) r.cachedMs *= 2.0;   // own triangulation when the topology switches
            r.verdict = "CACHE: " + fmtMs(cost) + " ms -> ~" + fmtMs(r.cachedMs) + " ms per frame" +
                        (r.topoChanges ? " (changing topology: Auto / Fast Viewport)" : "");
        }

        if (!r.hidden) {
            const double now = r.cached ? r.cachedMs : (r.deforming ? cost : 0.0);
            out.beforeMs += now;
            out.afterMs  += r.suggest ? r.cachedMs : now;
        }
        out.meshes.push_back(r);
        if (monitor && monitor->Step(1)) break;
    }

    std::stable_sort(out.meshes.begin(), out.meshes.end(), [](const MeshReport& a, const MeshReport& b) {
        if (a.suggest != b.suggest) return a.suggest;
        return (a.evalMs + a.displayMs) > (b.evalMs + b.displayMs);
    });
    out.seconds = msSince(tStart) / 1000.0;
}

std::string formatReport(const SceneReport& r) {
    std::ostringstream os;
    int nSuggest = 0;
    for (auto& m : r.meshes) nSuggest += m.suggest ? 1 : 0;
    os << "Analysis of " << r.meshes.size() << " mesh(es) in the " << r.scope << ": " << nSuggest
       << " worth caching (" << fmtMs(r.seconds * 1000.0) << " ms)\n";
    for (auto& m : r.meshes) {
        os << "  " << m.name << " -- " << m.points << " pts, " << m.deformers << " deformer(s)";
        if (m.deforming && !m.hidden && !m.cached)
            os << ", eval " << fmtMs(m.evalMs) << " ms + display ~" << fmtMs(m.displayMs) << " ms";
        os << ": " << m.verdict << "\n";
    }
    if (r.beforeMs > 0.0) {
        auto fpsOf = [](double ms) { return ms > 0.0 ? 1000.0 / ms : 0.0; };
        os << "Deforming meshes per frame: ~" << fmtMs(r.beforeMs) << " ms now";
        if (nSuggest) os << ", ~" << fmtMs(r.afterMs) << " ms with the suggested caches (at most ~"
                         << fmtMs(fpsOf(r.afterMs)) << " instead of ~" << fmtMs(fpsOf(r.beforeMs)) << " fps)";
        os << "\n";
    }
    if (r.replicators)
        os << "Note: " << r.replicators << " replicator(s) in the scene; their cost is not covered by mesh caches.\n";
    if (r.meshes.empty())
        os << "No meshes found" << (r.scope == "selection" ? " under the selection." : ".") << "\n";
    return os.str();
}

} // namespace qkdc
