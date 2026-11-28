// cache_item.cpp -- qkDeformCache: the cache item, its modifier and the
// deformer object that plays cached positions back.
//
// How it fits into Modo's deformation system
// -------------------------------------------
// The item type declares (package tags, same as Modo's own MDD2 deformer)
//     deformer.channel = "deformer"   (OBJREF channel holding the deformer)
//     deformer.flags   = "+WX"        (no weights, no transform)
// and is linked to its mesh in the "deformers" graph, like any influence.
//
// An eval modifier runs per cache item and time. It writes a CCacheDeformer
// object into the "deformer" channel. Modo then calls SetMesh() with the mesh
// being deformed, enumerates the points and asks for offsets in runs.
//
// The offset is   cached_position[i] - incoming_position[i]
// so the result equals the cached state no matter what the deformers before
// us did. While the cache is "active" the other deformers are switched off
// (cache_ops.cpp), so incoming = base mesh and Modo has nothing else to
// compute. If a deformer could not be switched off (e.g. its enable channel
// is animated) the result is still correct, just not faster.

#include "qkdc.hpp"
#include "cache_ops.hpp"
#include "cache_store.hpp"

#include <lxsdk/lx_deform.hpp>
#include <lxsdk/lx_value.hpp>
#include <lxsdk/lx_mesh.hpp>
#include <lxsdk/lx_visitor.hpp>
#include <lxsdk/lxu_attrdesc.hpp>
#include <lxsdk/lxu_modifier.hpp>
#include <lxsdk/lxu_package.hpp>
#include <lxsdk/lxu_simd.hpp>
#include <lxsdk/lxdeform.h>
#include <lxsdk/lxlog.h>

#include <atomic>
#include <cmath>
#include <cstring>
#include <chrono>
#include <memory>
#include <mutex>
#include <set>

namespace qkdc {

// Deformer objects are created per evaluation (every frame, on worker
// threads); report each kind of event only once per cache item.
static bool firstTime(const std::string& key) {
    static std::mutex m;
    static std::set<std::string> seen;
    std::lock_guard<std::mutex> g(m);
    return seen.insert(key).second;
}

// ---------------------------------------------------------------------------
// Deformer object
// ---------------------------------------------------------------------------
class CCacheDeformer : public CLxImpl_Deformer, public CLxImpl_MeshInfluence {
public:
    // Snapshot handed over by the modifier. 'data' points either into the
    // shared frame or into 'blended' (sub-frame interpolation).
    FramePtr                            frame;
    std::shared_ptr<std::vector<float>> blended;
    const float*                        data   = nullptr;
    uint32_t                            npts   = 0;
    std::string                         key;

    CLxUser_Mesh   mesh;
    CLxUser_Point  enumPoint;      // cursor used during enumeration only
    bool           meshOk = false;
    // -1: not yet checked, 0: resolve point index via accessor, 1: trust idx[]
    std::atomic<int> idxMode{-1};

    bool live() const { return data && meshOk; }

    // ---- ILxMeshInfluence ------------------------------------------------
    LxResult minf_SetMesh(unsigned /*index*/, ILxUnknownID meshObj, ILxUnknownID /*item*/) override {
        if (!meshObj) {
            mesh.clear();
            enumPoint.clear();
            meshOk = false;
            return LXe_OK;
        }
        mesh.set(meshObj);
        enumPoint.fromMesh(mesh);
        meshOk = data && unsigned(mesh.NPoints()) == npts;
        idxMode.store(-1);
        if (data && !meshOk && firstTime(key + "#count" + std::to_string(mesh.NPoints())))
            logError("%s: mesh has %d points, cache has %u -- cache ignored (rebuild the cache)",
                     key.c_str(), mesh.NPoints(), npts);
        return LXe_OK;
    }

    LxResult minf_SetTransform(unsigned /*index*/, LXtMatrix4 /*xfrm*/) override { return LXe_OK; }

    // ---- ILxDeformer -----------------------------------------------------
    unsigned dinf_Flags() override { return LXfDEFORMER_NO_WEIGHT; }

    LxResult dinf_EnumeratePartition(ILxUnknownID visitor, unsigned /*part*/) override {
        if (!live()) return LXe_OK;     // inactive: affect no points at all
        return enumPoint.Enumerate(LXiMARK_ANY, visitor, nullptr);
    }

    LxResult dinf_SetPartition(unsigned /*part*/) override {
        return live() ? LXe_OK : LXe_INVALIDARG;
    }

    LXtDeformElt dinf_Element(unsigned* segment) override {
        segment[0] = 0;
        return (LXtDeformElt) enumPoint.ID();
    }

    float dinf_Weight(LXtDeformElt, const LXtFVector, int) override { return 1.0f; }

    LxResult dinf_WeightRun(unsigned, const LXtDeformElt*, const float**, const int*,
                            float* weight, unsigned num) override {
        for (unsigned i = 0; i < num; ++i) weight[i] = 1.0f;
        return LXe_OK;
    }

    void dinf_Offset(LXtDeformElt elt, float weight, const LXtFVector pos, int idx, LXtFVector offset) override {
        offset[0] = offset[1] = offset[2] = 0.0f;
        if (!live()) return;
        CLxUser_Point pt;
        pt.fromMesh(mesh);
        const uint32_t i = resolve(pt, elt, &idx, 0);
        if (i >= npts) return;
        const float* c = data + size_t(i) * 3;
        offset[0] = (c[0] - pos[0]) * weight;
        offset[1] = (c[1] - pos[1]) * weight;
        offset[2] = (c[2] - pos[2]) * weight;
    }

    LxResult dinf_OffsetRun(unsigned, const LXtDeformElt* elt, const float** pos, const int* idx,
                            const float* weight, float** offset, unsigned num) override {
        if (!live()) {
            for (unsigned i = 0; i < num; ++i) offset[0][i] = offset[1][i] = offset[2][i] = 0.0f;
            return LXe_OK;
        }
        CLxUser_Point pt;
        pt.fromMesh(mesh);
        detectIndexMode(pt, elt, idx, num);
        const bool trust = idxMode.load() == 1;
        for (unsigned i = 0; i < num; ++i) {
            const uint32_t k = trust ? uint32_t(idx[i]) : resolve(pt, elt, nullptr, i);
            if (k >= npts) { offset[0][i] = offset[1][i] = offset[2][i] = 0.0f; continue; }
            const float* c = data + size_t(k) * 3;
            const float  w = weight ? weight[i] : 1.0f;
            offset[0][i] = (c[0] - pos[0][i]) * w;
            offset[1][i] = (c[1] - pos[1][i]) * w;
            offset[2][i] = (c[2] - pos[2][i]) * w;
        }
        return LXe_OK;
    }

private:
    uint32_t resolve(CLxUser_Point& pt, const LXtDeformElt* elt, const int* idx, unsigned i) {
        if (idx && idxMode.load() == 1) return uint32_t(idx[i]);
        unsigned k = 0xffffffffu;
        if (LXx_FAIL(pt.Select((LXtPointID) elt[i])) || LXx_FAIL(pt.Index(&k))) return 0xffffffffu;
        return k;
    }
    uint32_t resolve(CLxUser_Point& pt, LXtDeformElt elt, const int* idx, unsigned) {
        return resolve(pt, &elt, idx, 0);
    }

    // Modo passes an index array with each run. If it is the point index we
    // can skip the accessor lookups entirely. Verified once per mesh on the
    // first run; on any mismatch we fall back to the accessor.
    void detectIndexMode(CLxUser_Point& pt, const LXtDeformElt* elt, const int* idx, unsigned num) {
        if (idxMode.load() != -1) return;
        int mode = 0;
        if (idx && num) {
            mode = 1;
            const unsigned step = num > 16 ? num / 16 : 1;
            for (unsigned i = 0; i < num; i += step) {
                unsigned k = 0xffffffffu;
                if (LXx_FAIL(pt.Select((LXtPointID) elt[i])) || LXx_FAIL(pt.Index(&k)) || int(k) != idx[i]) {
                    mode = 0;
                    break;
                }
            }
        }
        int expected = -1;
        idxMode.compare_exchange_strong(expected, mode);
    }
};

static CLxPolymorph<CCacheDeformer>* deformerSpawner() {
    static CLxPolymorph<CCacheDeformer>* spawn = nullptr;
    if (!spawn) {
        CLxSpawnerCreate<CCacheDeformer> sc("qkDeformCache.deformer");
        if (sc.created) {
            sc.AddInterface(new CLxIfc_Deformer<CCacheDeformer>);
            sc.AddInterface(new CLxIfc_MeshInfluence<CCacheDeformer>);
        }
        spawn = sc.spawn;
    }
    return spawn;
}

// ---------------------------------------------------------------------------
// Channels
// ---------------------------------------------------------------------------
struct CChannels {
    bool        active     = false;
    int         cacheGen   = 0;
    bool        holdEnds   = true;
    std::string cacheFile;
    int         displayMode = 2;
    double      time       = 0.0;

    void init_chan(CLxAttributeDesc& desc) {
        CChannels* c = nullptr;

        desc.add(QKDC_CH_DEFORMER, LXsTYPE_OBJREF);

        desc.add_channel(QKDC_CH_ACTIVE,   LXsTYPE_BOOLEAN, false, &c->active,   LXfECHAN_READ);
        desc.add_channel(QKDC_CH_GEN,      LXsTYPE_INTEGER, 0,     &c->cacheGen, LXfECHAN_READ);
        desc.add_channel(QKDC_CH_HOLD,     LXsTYPE_BOOLEAN, true,  &c->holdEnds, LXfECHAN_READ);
        static LXtTextValueHint displayHints[] = {
            {0, "deformer"}, {1, "fastViewport"}, {2, "auto"}, {-1, "=qkdc-display"}, {-1, nullptr}};
        desc.add_channel(QKDC_CH_DISPLAY,  LXsTYPE_INTEGER, 2,     &c->displayMode, LXfECHAN_READ);
        desc.set_hint(displayHints);
        desc.add(QKDC_CH_FILE, LXsTYPE_FILEPATH);
        desc.default_val("");
        desc.struct_offset(&c->cacheFile);
        desc.eval_flag(LXfECHAN_READ);

        // Settings used by the commands only (not read during evaluation).
        desc.add_channel(QKDC_CH_USERANGE,  LXsTYPE_BOOLEAN, true);
        desc.add_channel(QKDC_CH_FSTART,    LXsTYPE_INTEGER, 0);
        desc.add_channel(QKDC_CH_FEND,      LXsTYPE_INTEGER, 120);
        desc.add_channel(QKDC_CH_SUBFRAMES, LXsTYPE_INTEGER, 1);
        desc.set_min(1);
        desc.set_max(16);
        desc.add_channel(QKDC_CH_STRICT,    LXsTYPE_BOOLEAN, false);
        desc.add_channel(QKDC_CH_AUTOSAVE,  LXsTYPE_BOOLEAN, false);
        desc.add(QKDC_CH_SAVED, LXsTYPE_STRING);
        desc.default_val("");
    }
};

// ---------------------------------------------------------------------------
// Modifier: one node per cache item. It reads the time, so it runs on every
// frame; all work happens in the evaluation below. Every playback mode
// delivers the exact cached positions (render-correct); the modes only differ
// in who draws the mesh in the viewport (cache_draw.cpp, cache_playback.cpp).
// ---------------------------------------------------------------------------
class CCacheModifier : public CLxEvalModifier {
public:
    unsigned timeIdx = ~0u;
    void bind(CLxUser_Item&, unsigned) override {
        timeIdx = ~0u;
        // Modo also calls bind() on a throw-away node without an evaluation
        // (to compare channel sets); only a real node may read the time.
        if (mod_eval()->test()) mod_eval()->ReadTime(&timeIdx);
    }
    double time() { return timeIdx == ~0u ? 0.0 : mod_attr()->Float(timeIdx); }
};

class CCacheEvaluation : public CLxObjectEvaluation {
public:
    // State of the previous evaluation of this node, used to tell Modo how
    // much changed. Returning "identical" when only the time moved (and we
    // contribute nothing) keeps Modo from re-deforming the mesh and
    // rebuilding its display every frame.
    bool     evaluated = false;
    bool     lastContrib = false;
    int      lastGen = -1, lastMode = -1;
    bool     lastActive = false;
    uint32_t lastPoints = 0;

    void alloc_obj(CLxEvalModifier& com, ILxUnknownID& obj) override {
        CChannels ch;
        com.mod_read_attr(&ch);
        ch.time = static_cast<CCacheModifier&>(com).time();

        CCacheDeformer* d = deformerSpawner()->Alloc((void**) &obj);
        d->key = com.mod_item()->IdentPtr();

        const bool sameSettings = evaluated && ch.active == lastActive && ch.cacheGen == lastGen && ch.displayMode == lastMode;
        evaluated = true; lastActive = ch.active; lastGen = ch.cacheGen; lastMode = ch.displayMode;

        if (!ch.active) {
            if (sameSettings && !lastContrib) com.mod_result(LXeDEFORM_IDENTICAL);
            lastContrib = false;
            return;
        }
        struct Report {   // set the change code once the object is filled
            CLxEvalModifier& c; bool same; CCacheEvaluation& self; CCacheDeformer* d;
            ~Report() {
                const bool contrib = d->data != nullptr;
                if (same && self.lastContrib && contrib && d->npts == self.lastPoints) c.mod_result(LXeDEFORM_NEWOFFSET);
                self.lastContrib = contrib;
                self.lastPoints = d->npts;
            }
        } report{com, sameSettings, *this, d};

        auto cache = Registry::instance().get(d->key);
        if (cache->frameCount() == 0 && !ch.cacheFile.empty()) {
            std::string err;
            if (cache->loadOnce(ch.cacheFile, &err))
                logInfo("%s: loaded %zu frames from %s", d->key.c_str(), cache->frameCount(), ch.cacheFile.c_str());
            else if (!err.empty())
                logError("%s: could not load %s: %s", d->key.c_str(), ch.cacheFile.c_str(), err.c_str());
        }

        // A deformer cannot change the point count, so a cache whose topology
        // changes over time leaves the mesh alone: the rig stays live (and
        // renders exactly), the plug-in only takes over the viewport drawing.
        if (!cache->constantTopology()) return;

        const Tick t = toTick(ch.time);
        Sample s = cache->sample(t, toTick(0.5));
        if (!s && ch.holdEnds) s.a = cache->nearest(t);
        if (!s) return;

        d->frame = s.a;
        d->npts  = s.a->pointCount();
        if (s.b && s.blend > 0.0f) {
            d->blended = std::make_shared<std::vector<float>>();
            MeshCache::blend(s, *d->blended);
            d->data = d->blended->data();
        } else {
            d->data = s.a->pos.data();
        }
    }
};

// ---------------------------------------------------------------------------
// Package: lifecycle hooks
// ---------------------------------------------------------------------------
class CCachePackage : public CLxPackage {
public:
    void add() override { acquireListener(); }
    // A loaded scene may have caches flagged active whose frames are not in
    // memory; fix that once the load has finished and the user is idle.
    void after_load() override { scheduleReconcile(); }
};

// ---------------------------------------------------------------------------
// Meta objects, wired up in plugin_main.cpp
// ---------------------------------------------------------------------------
CLxMeta_Channels<CChannels>                 g_chanMeta;
CLxMeta_Package<CCachePackage>              g_pkgMeta(QKDC_ITEMTYPE);
CLxMeta_EvalModifier<CCacheModifier>        g_modMeta(QKDC_MODIFIER);
CLxMeta_ObjectEvaluation<CCacheEvaluation>  g_evalMeta(QKDC_CH_DEFORMER);

CLxMeta* drawOverrideMeta();   // cache_draw.cpp

void setupItemMeta(CLxMeta& root) {
    g_pkgMeta.set_supertype();   // "." -- no supertype, like Modo's own deformMDD2
    g_pkgMeta.add_tag(LXsPKG_DEFORMER_CHANNEL, QKDC_CH_DEFORMER);
    g_pkgMeta.add_tag(LXsPKG_DEFORMER_FLAGS,   "+WX");
    g_pkgMeta.add_tag(LXsPKG_DEFORMER_CREATECMD, "qkdc.add");
    g_pkgMeta.add_tag(LXsSRV_LOGSUBSYSTEM,     QKDC_LOG);
    g_pkgMeta.add(drawOverrideMeta());   // own viewport drawing (fast and auto mode)

    g_modMeta.set_itemtype(QKDC_ITEMTYPE);
    g_modMeta.add(&g_evalMeta);

    root.add(&g_chanMeta);
    root.add(&g_pkgMeta);
    root.add(&g_modMeta);
}

} // namespace qkdc
