// cache_store.hpp -- qkDeformCache
//
// SDK-independent storage for cached, fully evaluated mesh states.
//
// A MeshCache holds one entry per sampled time. Each entry stores the final
// point positions and a shared pointer to the topology (polygons, tags, UVs)
// that was valid at that time. Identical topologies are stored once and
// shared, so a mesh whose topology never changes costs one Topology plus
// 12 bytes per point per frame.
//
// Thread safety: Modo evaluates deformers and mesh operations on several
// threads at once. All public methods are safe to call concurrently. Readers
// receive shared_ptr<const Frame>, so a frame stays valid for as long as an
// evaluation holds on to it, even if the cache is cleared meanwhile.

#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <shared_mutex>
#include <string>
#include <unordered_map>
#include <vector>

namespace qkdc {

// ---------------------------------------------------------------------------
// Time
// ---------------------------------------------------------------------------
// Times are quantised to ticks so that floating point noise in Modo's time
// values (2.0333333 vs 2.03333331) maps to the same cache entry. 6000 ticks
// per second are exact for 24, 25, 30, 48, 50, 60 and 120 fps.
using Tick = int64_t;
constexpr double kTicksPerSecond = 6000.0;
Tick   toTick(double seconds);
double toSeconds(Tick t);

// ---------------------------------------------------------------------------
// Topology
// ---------------------------------------------------------------------------
struct Topology {
    uint32_t              pointCount = 0;
    std::vector<uint32_t> polyStart;     // nPolys + 1 offsets into polyVerts
    std::vector<uint32_t> polyVerts;     // point indices, polygon by polygon
    std::vector<uint32_t> polyType;      // LXtID4 polygon type per polygon
    std::vector<uint32_t> polyMaterial;  // index into tags, per polygon
    std::vector<uint32_t> polyPart;      // index into tags, per polygon
    std::vector<std::string> tags;       // string table for material/part tags
    std::string           uvName;        // name of the cached UV map ("" = none)
    std::vector<float>    uv;            // 2 floats per entry of polyVerts, or empty

    uint64_t hash = 0;                   // connectivity hash, see computeHash()

    uint32_t polyCount() const { return polyStart.empty() ? 0u : uint32_t(polyStart.size() - 1); }
    size_t   bytes() const;
    // Hash over point count, polygon types and vertex lists. Tags and UVs
    // are deliberately left out: they do not change how positions map to
    // points, which is what decides whether the fast path can be used.
    void     computeHash();
    // Integrity check (offsets ascending, indices < pointCount, array sizes).
    bool     valid() const;
};

using TopologyPtr = std::shared_ptr<const Topology>;

// ---------------------------------------------------------------------------
// Frame
// ---------------------------------------------------------------------------
struct Frame {
    Tick               tick = 0;
    std::vector<float> pos;        // 3 floats per point
    TopologyPtr        topo;       // never null for a stored frame

    uint32_t pointCount() const { return uint32_t(pos.size() / 3); }
};

using FramePtr = std::shared_ptr<const Frame>;

// ---------------------------------------------------------------------------
// Display layout: how Modo's GL triangle surface ("glsurf") of the mesh is
// built from the mesh points. Captured once when the cache is built and used
// to fill the display buffers directly from cached positions.
// ---------------------------------------------------------------------------
struct GLVector {
    uint32_t           type = 0;     // LXtID4, e.g. 'OPOS', 'NORM', 'TXUV'
    std::string        name;
    uint32_t           dim  = 0;
    std::vector<float> data;         // constant data (empty for OPOS / NORM)
};

struct GLSurfaceLayout {
    uint32_t              nvrt = 0, ntri = 0;
    std::vector<uint32_t> tris;          // 3 * ntri
    std::vector<uint32_t> vertToPoint;   // nvrt, GL vertex -> mesh point index
    std::vector<GLVector> vectors;       // in Modo's original order
    bool                  flipNormals = false;   // Modo's winding is opposite to ours

    // Only in layouts built by buildTopologyLayout: one GL vertex per polygon
    // corner, so normals can be hard across edges sharper than the smoothing
    // angle. faceStart (nFaces + 1) splits the GL vertices into polygons
    // (corners of a face are consecutive), pointStart / pointCorners list the
    // GL vertices of every mesh point.
    std::vector<uint32_t> faceStart;
    std::vector<uint32_t> pointStart, pointCorners;
    float                 smoothCos = 0.7660444f;   // cos(40 deg), Modo's default
};

struct GLLayout {
    uint32_t                     pointCount = 0;
    std::vector<GLSurfaceLayout> surfaces;
    size_t bytes() const;
};
using GLLayoutPtr = std::shared_ptr<const GLLayout>;

// Display layout built from the cached polygons themselves: one surface,
// one GL vertex per polygon corner, n-gons ear-clipped, normals smoothed
// up to a 40 degree angle (hard edges beyond, like Modo's default material).
// Used where Modo's own display layout cannot be reused: meshes whose
// topology changes over time, and meshes Modo displays subdivided.
// Curves and other non-surface polygons are left out.
// points (optional, pointCount * 3): positions used to triangulate n-gons
// in their plane and to pick quad diagonals; without them n-gons are fanned.
GLLayoutPtr buildTopologyLayout(const Topology& topo, const float* points = nullptr);

// Fill positions (gathered from 'points') and smooth normals (from the GL
// triangles) for one surface. pos/nrm must hold 3 * nvrt floats.
void buildGLVertexData(const GLSurfaceLayout& s, const float* points, float* pos, float* nrm);

// Result of sampling at an arbitrary time.
struct Sample {
    FramePtr a, b;          // b is null for an exact hit
    float    blend = 0.0f;  // 0 -> a, 1 -> b
    explicit operator bool() const { return bool(a); }
};

// ---------------------------------------------------------------------------
// Global memory budget, shared by all caches in the process.
// ---------------------------------------------------------------------------
class MemoryBudget {
public:
    static MemoryBudget& instance();
    void   setLimit(size_t bytes) { limit_.store(bytes); }
    size_t limit() const          { return limit_.load(); }
    size_t used() const           { return used_.load(); }
    // Reserve bytes; false (and nothing reserved) if the limit would be exceeded.
    bool   reserve(size_t bytes);
    void   release(size_t bytes);
private:
    std::atomic<size_t> limit_{size_t(4) << 30};   // 4 GB default
    std::atomic<size_t> used_{0};
};

// ---------------------------------------------------------------------------
// MeshCache
// ---------------------------------------------------------------------------
enum class PutResult { Stored, Replaced, OverBudget, Invalid };

class MeshCache {
public:
    MeshCache() = default;
    ~MeshCache();
    MeshCache(const MeshCache&) = delete;
    MeshCache& operator=(const MeshCache&) = delete;

    // Store a frame. 'positions' must hold 3 * topo->pointCount floats.
    // Topologies equal to one already stored (same hash and same arrays)
    // are shared rather than duplicated.
    PutResult put(Tick t, std::vector<float>&& positions, TopologyPtr topo);

    FramePtr  get(Tick t) const;
    bool      has(Tick t) const;

    // Exact frame if present, otherwise the two neighbours around t if both
    // exist, have the same topology and lie at most maxGap ticks apart
    // (used for sub-frame evaluation, e.g. motion blur). Empty if neither.
    Sample    sample(Tick t, Tick maxGap) const;
    // Linear blend of a sample into out (resized to 3 * pointCount).
    static void blend(const Sample& s, std::vector<float>& out);
    // Frame closest to t (first or last frame outside the cached range).
    FramePtr  nearest(Tick t) const;
    Tick      firstTick() const;   // 0 if empty
    Tick      lastTick() const;    // 0 if empty

    // Stale = something in the scene changed after the cache was built.
    // Frames are kept (an undo can make them valid again); the flag only
    // informs the user and blocks activation without a rebuild.
    void      setStale(bool s) { stale_.store(s); }
    bool      stale() const    { return stale_.load(); }

    // Load from 'path' once per cache lifetime (until clear()). Used for lazy
    // loading of a saved cache when a scene is opened. Thread safe.
    bool      loadOnce(const std::string& path, std::string* err = nullptr);

    // Display layout for the fast viewport mode (null if not captured).
    void        setGLLayout(GLLayoutPtr l) { std::unique_lock<std::shared_mutex> g(mutex_); gl_ = std::move(l); generation_.fetch_add(1); }
    GLLayoutPtr glLayout() const          { std::shared_lock<std::shared_mutex> g(mutex_); return gl_; }

    void      clear();
    // Drop all frames inside [from, to] (inclusive), e.g. after an edit
    // that only affects part of the timeline.
    void      clearRange(Tick from, Tick to);

    size_t    frameCount() const;
    size_t    bytes() const;
    // True if every stored frame uses the same topology.
    bool      constantTopology() const;
    // Topology of the first stored frame (null if empty).
    TopologyPtr firstTopology() const;
    std::vector<Tick> ticks() const;

    // Increments whenever the content changes; evaluations compare it to
    // decide whether their output is stale.
    uint64_t  generation() const { return generation_.load(); }

    // Binary persistence. Returns false and leaves an error message on failure.
    bool      save(const std::string& path, std::string* err = nullptr) const;
    bool      load(const std::string& path, std::string* err = nullptr);

private:
    TopologyPtr internTopology_(TopologyPtr topo);   // caller holds write lock
    void        releaseFrame_(const Frame& f);        // caller holds write lock
    void        pruneTopologies_();                   // caller holds write lock

    mutable std::shared_mutex          mutex_;
    std::map<Tick, FramePtr>           frames_;
    std::unordered_multimap<uint64_t, TopologyPtr> topologies_;
    size_t                             bytes_ = 0;
    std::atomic<uint64_t>              generation_{1};
    std::atomic<bool>                  stale_{false};
    std::mutex                         loadMutex_;
    GLLayoutPtr                        gl_;
    bool                               loadTried_ = false;
};

// ---------------------------------------------------------------------------
// Registry: one MeshCache per cache item, looked up by a stable key
// (the item's identity string). Lets commands, listeners and evaluators
// find the same cache without passing pointers through Modo.
// ---------------------------------------------------------------------------
class Registry {
public:
    static Registry& instance();
    std::shared_ptr<MeshCache> get(const std::string& key);          // creates on demand
    std::shared_ptr<MeshCache> find(const std::string& key) const;   // null if absent
    void   remove(const std::string& key);
    void   rename(const std::string& from, const std::string& to);
    std::vector<std::string> keys() const;
    void   clearAll();
private:
    mutable std::mutex mutex_;
    std::unordered_map<std::string, std::shared_ptr<MeshCache>> caches_;
};

} // namespace qkdc
