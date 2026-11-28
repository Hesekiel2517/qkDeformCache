// cache_store.cpp -- qkDeformCache
#include "cache_store.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace qkdc {

// ---------------------------------------------------------------------------
// Time
// ---------------------------------------------------------------------------
Tick toTick(double seconds)   { return Tick(std::llround(seconds * kTicksPerSecond)); }
double toSeconds(Tick t)      { return double(t) / kTicksPerSecond; }

// ---------------------------------------------------------------------------
// Topology
// ---------------------------------------------------------------------------
namespace {
constexpr uint64_t kFnvOffset = 1469598103934665603ull;
constexpr uint64_t kFnvPrime  = 1099511628211ull;

inline void fnv(uint64_t& h, const void* data, size_t n) {
    const unsigned char* p = static_cast<const unsigned char*>(data);
    for (size_t i = 0; i < n; ++i) { h ^= p[i]; h *= kFnvPrime; }
}
template <class T> inline void fnvVec(uint64_t& h, const std::vector<T>& v) {
    uint64_t n = v.size();
    fnv(h, &n, sizeof(n));
    if (!v.empty()) fnv(h, v.data(), v.size() * sizeof(T));
}

bool sameTopology(const Topology& a, const Topology& b) {
    return a.hash == b.hash && a.pointCount == b.pointCount &&
           a.polyStart == b.polyStart && a.polyVerts == b.polyVerts &&
           a.polyType == b.polyType && a.polyMaterial == b.polyMaterial &&
           a.polyPart == b.polyPart && a.tags == b.tags &&
           a.uvName == b.uvName && a.uv == b.uv;
}
} // namespace

size_t Topology::bytes() const {
    size_t n = sizeof(Topology);
    n += polyStart.size() * 4 + polyVerts.size() * 4 + polyType.size() * 4;
    n += polyMaterial.size() * 4 + polyPart.size() * 4 + uv.size() * 4;
    for (const auto& s : tags) n += s.size() + sizeof(std::string);
    n += uvName.size();
    return n;
}

void Topology::computeHash() {
    uint64_t h = kFnvOffset;
    fnv(h, &pointCount, sizeof(pointCount));
    fnvVec(h, polyStart);
    fnvVec(h, polyVerts);
    fnvVec(h, polyType);
    hash = h;
}

bool Topology::valid() const {
    const size_t np = polyCount();
    if (polyStart.empty()) return polyVerts.empty();
    if (polyStart.front() != 0 || polyStart.back() != polyVerts.size()) return false;
    for (size_t i = 0; i + 1 < polyStart.size(); ++i)
        if (polyStart[i] > polyStart[i + 1]) return false;
    for (uint32_t v : polyVerts) if (v >= pointCount) return false;
    if (polyType.size() != np) return false;
    if (!polyMaterial.empty() && polyMaterial.size() != np) return false;
    if (!polyPart.empty() && polyPart.size() != np) return false;
    for (uint32_t t : polyMaterial) if (t >= tags.size()) return false;
    for (uint32_t t : polyPart)     if (t >= tags.size()) return false;
    if (!uv.empty() && uv.size() != polyVerts.size() * 2) return false;
    return true;
}

// ---------------------------------------------------------------------------
// GL layout
// ---------------------------------------------------------------------------
size_t GLLayout::bytes() const {
    size_t n = sizeof(GLLayout);
    for (const auto& s : surfaces) {
        n += s.tris.size() * 4 + s.vertToPoint.size() * 4
           + (s.faceStart.size() + s.pointStart.size() + s.pointCorners.size()) * 4;
        for (const auto& v : s.vectors) n += v.data.size() * 4 + v.name.size();
    }
    return n;
}

namespace {

// Polygon normal by Newell's method: robust for n-gons, concave or slightly
// non-planar. Length = twice the area.
inline void newell(const float* pts, const uint32_t* idx, uint32_t n, float out[3]) {
    double x = 0, y = 0, z = 0;
    for (uint32_t i = 0; i < n; ++i) {
        const float* a = pts + size_t(idx[i]) * 3;
        const float* b = pts + size_t(idx[(i + 1) % n]) * 3;
        x += double(a[1] - b[1]) * double(a[2] + b[2]);
        y += double(a[2] - b[2]) * double(a[0] + b[0]);
        z += double(a[0] - b[0]) * double(a[1] + b[1]);
    }
    out[0] = float(x); out[1] = float(y); out[2] = float(z);
}

// Ear clipping in the polygon's plane. corners[i] is the GL vertex of
// polygon corner i, pts the point positions. Falls back to a fan when the
// polygon is degenerate or no ear is found (self-intersecting outlines).
void earClip(const float* pts, const std::vector<uint32_t>& pointOf, const std::vector<uint32_t>& corners,
             std::vector<uint32_t>& tris) {
    const size_t n = corners.size();
    auto fan = [&]() {
        for (size_t k = 1; k + 1 < n; ++k) { tris.push_back(corners[0]); tris.push_back(corners[k]); tris.push_back(corners[k + 1]); }
    };
    std::vector<uint32_t> ptIdx(n);
    for (size_t i = 0; i < n; ++i) ptIdx[i] = pointOf[i];
    float nr[3];
    newell(pts, ptIdx.data(), uint32_t(n), nr);
    const float ax = std::fabs(nr[0]), ay = std::fabs(nr[1]), az = std::fabs(nr[2]);
    if (ax + ay + az <= 0.0f) { fan(); return; }
    // Project onto the plane of the two smallest normal components; keep
    // the orientation so the outline runs counter-clockwise.
    int u = 0, v = 1; float sign = nr[2];
    if (ax >= ay && ax >= az) { u = 1; v = 2; sign = nr[0]; }
    else if (ay >= az)        { u = 2; v = 0; sign = nr[1]; }
    std::vector<float> P(n * 2);
    for (size_t i = 0; i < n; ++i) {
        const float* p = pts + size_t(ptIdx[i]) * 3;
        P[i * 2] = p[u]; P[i * 2 + 1] = sign >= 0.0f ? p[v] : -p[v];
    }
    auto cross = [&](size_t a, size_t b, size_t c) {
        return (P[b * 2] - P[a * 2]) * (P[c * 2 + 1] - P[a * 2 + 1]) - (P[b * 2 + 1] - P[a * 2 + 1]) * (P[c * 2] - P[a * 2]);
    };
    std::vector<size_t> ring(n);
    for (size_t i = 0; i < n; ++i) ring[i] = i;
    size_t guard = 0;
    while (ring.size() > 3 && guard < n * n) {
        bool clipped = false;
        const size_t m = ring.size();
        for (size_t i = 0; i < m; ++i) {
            const size_t a = ring[(i + m - 1) % m], b = ring[i], c = ring[(i + 1) % m];
            if (cross(a, b, c) <= 0.0f) continue;                      // reflex corner
            bool inside = false;
            for (size_t k = 0; k < m && !inside; ++k) {
                const size_t q = ring[k];
                if (q == a || q == b || q == c) continue;
                if (P[q * 2] == P[b * 2] && P[q * 2 + 1] == P[b * 2 + 1]) continue;
                inside = cross(a, b, q) >= 0.0f && cross(b, c, q) >= 0.0f && cross(c, a, q) >= 0.0f;
            }
            if (inside) continue;
            tris.push_back(corners[a]); tris.push_back(corners[b]); tris.push_back(corners[c]);
            ring.erase(ring.begin() + long(i));
            clipped = true;
            break;
        }
        if (!clipped) break;
        ++guard;
    }
    if (ring.size() == 3) { tris.push_back(corners[ring[0]]); tris.push_back(corners[ring[1]]); tris.push_back(corners[ring[2]]); return; }
    // No ear left (twisted outline): fan what remains.
    for (size_t k = 1; k + 1 < ring.size(); ++k) {
        tris.push_back(corners[ring[0]]); tris.push_back(corners[ring[k]]); tris.push_back(corners[ring[k + 1]]);
    }
}

} // namespace

GLLayoutPtr buildTopologyLayout(const Topology& topo, const float* points) {
    auto id4 = [](char a, char b, char c, char d) {
        return (uint32_t(uint8_t(a)) << 24) | (uint32_t(uint8_t(b)) << 16) | (uint32_t(uint8_t(c)) << 8) | uint32_t(uint8_t(d));
    };
    const uint32_t kFace = id4('F','A','C','E'), kSubd = id4('S','U','B','D'), kPsub = id4('P','S','U','B');
    auto layout = std::make_shared<GLLayout>();
    layout->pointCount = topo.pointCount;
    GLSurfaceLayout s;
    const uint32_t np = topo.polyCount();
    s.vertToPoint.reserve(topo.polyVerts.size());
    s.faceStart.reserve(size_t(np) + 1);
    s.faceStart.push_back(0);
    s.tris.reserve(size_t(topo.polyVerts.size()) * 3);
    std::vector<uint32_t> corners, pointOf;
    for (uint32_t p = 0; p < np; ++p) {
        const uint32_t type = p < topo.polyType.size() ? topo.polyType[p] : 0u;
        if (type && type != kFace && type != kSubd && type != kPsub) continue;   // curves, text ...
        const uint32_t a = topo.polyStart[p], b = topo.polyStart[p + 1];
        if (b - a < 3) continue;
        const uint32_t first = uint32_t(s.vertToPoint.size());
        corners.clear(); pointOf.clear();
        for (uint32_t k = a; k < b; ++k) {
            corners.push_back(first + (k - a));
            pointOf.push_back(topo.polyVerts[k]);
            s.vertToPoint.push_back(topo.polyVerts[k]);
        }
        const uint32_t n = b - a;
        if (n == 3) {
            s.tris.insert(s.tris.end(), {corners[0], corners[1], corners[2]});
        } else if (n == 4 || !points) {
            // Quads: split along the shorter diagonal when positions are known.
            bool alt = false;
            if (n == 4 && points) {
                auto d2 = [&](uint32_t i, uint32_t j) {
                    const float* x = points + size_t(pointOf[i]) * 3; const float* y = points + size_t(pointOf[j]) * 3;
                    return (x[0]-y[0])*(x[0]-y[0]) + (x[1]-y[1])*(x[1]-y[1]) + (x[2]-y[2])*(x[2]-y[2]);
                };
                alt = d2(1, 3) < d2(0, 2);
            }
            if (alt) s.tris.insert(s.tris.end(), {corners[1], corners[2], corners[3], corners[1], corners[3], corners[0]});
            else for (uint32_t k = 1; k + 1 < n; ++k) s.tris.insert(s.tris.end(), {corners[0], corners[k], corners[k + 1]});
        } else {
            earClip(points, pointOf, corners, s.tris);
        }
        s.faceStart.push_back(uint32_t(s.vertToPoint.size()));
    }
    s.nvrt = uint32_t(s.vertToPoint.size());
    s.ntri = uint32_t(s.tris.size() / 3);
    // Point -> its corners (CSR).
    s.pointStart.assign(size_t(topo.pointCount) + 1, 0);
    for (uint32_t v : s.vertToPoint) ++s.pointStart[size_t(v) + 1];
    for (size_t i = 1; i < s.pointStart.size(); ++i) s.pointStart[i] += s.pointStart[i - 1];
    s.pointCorners.resize(s.vertToPoint.size());
    std::vector<uint32_t> fill(s.pointStart.begin(), s.pointStart.end() - 1);
    for (uint32_t c = 0; c < s.nvrt; ++c) s.pointCorners[fill[s.vertToPoint[c]]++] = c;
    layout->surfaces.push_back(std::move(s));
    return layout;
}

void buildGLVertexData(const GLSurfaceLayout& s, const float* points, float* pos, float* nrm) {
    const uint32_t nv = s.nvrt;
    for (uint32_t v = 0; v < nv; ++v) {
        const float* p = points + size_t(s.vertToPoint[v]) * 3;
        pos[v * 3 + 0] = p[0]; pos[v * 3 + 1] = p[1]; pos[v * 3 + 2] = p[2];
    }
    std::memset(nrm, 0, sizeof(float) * 3 * nv);
    const float sign = s.flipNormals ? -1.0f : 1.0f;

    if (!s.faceStart.empty()) {
        // Per corner: face normals (Newell, area weighted) of the faces at
        // the same point that meet this face at less than the smoothing angle.
        const size_t nf = s.faceStart.size() - 1;
        std::vector<float> fn(nf * 3), fu(nf * 3);
        std::vector<uint32_t> faceOf(nv);
        for (size_t f = 0; f < nf; ++f) {
            const uint32_t a = s.faceStart[f], b = s.faceStart[f + 1];
            newell(points, s.vertToPoint.data() + a, b - a, &fn[f * 3]);
            const float l = std::sqrt(fn[f*3]*fn[f*3] + fn[f*3+1]*fn[f*3+1] + fn[f*3+2]*fn[f*3+2]);
            for (int k = 0; k < 3; ++k) fu[f * 3 + size_t(k)] = l > 0.0f ? fn[f * 3 + size_t(k)] / l : 0.0f;
            for (uint32_t c = a; c < b; ++c) faceOf[c] = uint32_t(f);
        }
        for (uint32_t c = 0; c < nv; ++c) {
            const uint32_t f = faceOf[c], p = s.vertToPoint[c];
            const float* u = &fu[size_t(f) * 3];
            float* d = nrm + size_t(c) * 3;
            for (uint32_t k = s.pointStart[p]; k < s.pointStart[p + 1]; ++k) {
                const uint32_t g = faceOf[s.pointCorners[k]];
                const float* w = &fu[size_t(g) * 3];
                if (g != f && u[0] * w[0] + u[1] * w[1] + u[2] * w[2] < s.smoothCos) continue;
                const float* n = &fn[size_t(g) * 3];
                d[0] += n[0]; d[1] += n[1]; d[2] += n[2];
            }
        }
    } else {
        const uint32_t* t = s.tris.data();
        for (uint32_t i = 0; i < s.ntri; ++i, t += 3) {
            const float* a = pos + t[0] * 3;
            const float* b = pos + t[1] * 3;
            const float* c = pos + t[2] * 3;
            const float e1[3] = {b[0] - a[0], b[1] - a[1], b[2] - a[2]};
            const float e2[3] = {c[0] - a[0], c[1] - a[1], c[2] - a[2]};
            // Unnormalized cross product = area-weighted face normal.
            const float n[3] = {e1[1] * e2[2] - e1[2] * e2[1], e1[2] * e2[0] - e1[0] * e2[2], e1[0] * e2[1] - e1[1] * e2[0]};
            for (int k = 0; k < 3; ++k) {
                float* d = nrm + t[k] * 3;
                d[0] += n[0]; d[1] += n[1]; d[2] += n[2];
            }
        }
    }
    for (uint32_t v = 0; v < nv; ++v) {
        float* d = nrm + v * 3;
        const float l = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
        if (l > 0.0f) { const float k = sign / l; d[0] *= k; d[1] *= k; d[2] *= k; } else { d[1] = 1.0f; }
    }
}

// ---------------------------------------------------------------------------
// MemoryBudget
// ---------------------------------------------------------------------------
MemoryBudget& MemoryBudget::instance() {
    static MemoryBudget b;
    return b;
}

bool MemoryBudget::reserve(size_t bytes) {
    size_t cur = used_.load();
    for (;;) {
        if (cur + bytes > limit_.load()) return false;
        if (used_.compare_exchange_weak(cur, cur + bytes)) return true;
    }
}

void MemoryBudget::release(size_t bytes) {
    size_t cur = used_.load();
    for (;;) {
        size_t next = cur >= bytes ? cur - bytes : 0;
        if (used_.compare_exchange_weak(cur, next)) return;
    }
}

// ---------------------------------------------------------------------------
// MeshCache
// ---------------------------------------------------------------------------
MeshCache::~MeshCache() {
    MemoryBudget::instance().release(bytes_);
}

TopologyPtr MeshCache::internTopology_(TopologyPtr topo) {
    auto range = topologies_.equal_range(topo->hash);
    for (auto it = range.first; it != range.second; ++it)
        if (it->second == topo || sameTopology(*it->second, *topo)) return it->second;
    return nullptr;
}

void MeshCache::releaseFrame_(const Frame& f) {
    const size_t b = f.pos.size() * sizeof(float);
    bytes_ -= std::min(bytes_, b);
    MemoryBudget::instance().release(b);
}

void MeshCache::pruneTopologies_() {
    // A topology is referenced by the map itself plus every frame using it.
    // Count frame references explicitly instead of trusting use_count(),
    // which also includes evaluations that are still holding a frame.
    std::unordered_map<const Topology*, size_t> refs;
    for (const auto& kv : frames_) ++refs[kv.second->topo.get()];
    for (auto it = topologies_.begin(); it != topologies_.end();) {
        if (refs.find(it->second.get()) == refs.end()) {
            const size_t b = it->second->bytes();
            bytes_ -= std::min(bytes_, b);
            MemoryBudget::instance().release(b);
            it = topologies_.erase(it);
        } else {
            ++it;
        }
    }
}

PutResult MeshCache::put(Tick t, std::vector<float>&& positions, TopologyPtr topo) {
    if (!topo || !topo->valid() || positions.size() != size_t(topo->pointCount) * 3)
        return PutResult::Invalid;

    std::unique_lock<std::shared_mutex> lock(mutex_);

    TopologyPtr shared = internTopology_(topo);
    const bool newTopo = !shared;
    const size_t posBytes  = positions.size() * sizeof(float);
    const size_t topoBytes = newTopo ? topo->bytes() : 0;

    // Free the frame being replaced first, so replacing never fails for budget
    // reasons when the new frame is no larger than the old one.
    bool replaced = false;
    auto old = frames_.find(t);
    if (old != frames_.end()) {
        releaseFrame_(*old->second);
        frames_.erase(old);
        replaced = true;
    }

    if (!MemoryBudget::instance().reserve(posBytes + topoBytes)) {
        if (replaced) { pruneTopologies_(); generation_.fetch_add(1); }
        return PutResult::OverBudget;
    }
    bytes_ += posBytes + topoBytes;

    if (newTopo) {
        topologies_.emplace(topo->hash, topo);
        shared = topo;
    }

    auto f   = std::make_shared<Frame>();
    f->tick  = t;
    f->pos   = std::move(positions);
    f->topo  = shared;
    frames_[t] = std::move(f);

    if (replaced) pruneTopologies_();
    generation_.fetch_add(1);
    return replaced ? PutResult::Replaced : PutResult::Stored;
}

FramePtr MeshCache::get(Tick t) const {
    std::shared_lock<std::shared_mutex> lock(mutex_);
    auto it = frames_.find(t);
    return it == frames_.end() ? nullptr : it->second;
}

bool MeshCache::has(Tick t) const {
    std::shared_lock<std::shared_mutex> lock(mutex_);
    return frames_.count(t) != 0;
}

Sample MeshCache::sample(Tick t, Tick maxGap) const {
    std::shared_lock<std::shared_mutex> lock(mutex_);
    Sample s;
    if (frames_.empty()) return s;
    auto hi = frames_.lower_bound(t);
    if (hi != frames_.end() && hi->first == t) { s.a = hi->second; return s; }
    if (hi == frames_.end() || hi == frames_.begin()) return s;
    auto lo = std::prev(hi);
    const Tick gap = hi->first - lo->first;
    if (gap <= 0 || gap > maxGap) return s;
    if (lo->second->topo != hi->second->topo) return s;   // cannot blend across topology changes
    s.a = lo->second;
    s.b = hi->second;
    s.blend = float(double(t - lo->first) / double(gap));
    return s;
}

void MeshCache::blend(const Sample& s, std::vector<float>& out) {
    if (!s.a) { out.clear(); return; }
    out.resize(s.a->pos.size());
    if (!s.b || s.blend <= 0.0f) { std::memcpy(out.data(), s.a->pos.data(), out.size() * sizeof(float)); return; }
    const float w = s.blend, iw = 1.0f - w;
    const float* a = s.a->pos.data();
    const float* b = s.b->pos.data();
    for (size_t i = 0, n = out.size(); i < n; ++i) out[i] = a[i] * iw + b[i] * w;
}

FramePtr MeshCache::nearest(Tick t) const {
    std::shared_lock<std::shared_mutex> lock(mutex_);
    if (frames_.empty()) return nullptr;
    auto hi = frames_.lower_bound(t);
    if (hi == frames_.end()) return std::prev(hi)->second;
    if (hi == frames_.begin() || hi->first == t) return hi->second;
    auto lo = std::prev(hi);
    return (t - lo->first <= hi->first - t) ? lo->second : hi->second;
}

Tick MeshCache::firstTick() const {
    std::shared_lock<std::shared_mutex> lock(mutex_);
    return frames_.empty() ? 0 : frames_.begin()->first;
}

Tick MeshCache::lastTick() const {
    std::shared_lock<std::shared_mutex> lock(mutex_);
    return frames_.empty() ? 0 : frames_.rbegin()->first;
}

bool MeshCache::loadOnce(const std::string& path, std::string* err) {
    std::lock_guard<std::mutex> guard(loadMutex_);
    if (loadTried_) return frameCount() != 0;
    loadTried_ = true;
    return load(path, err);
}

void MeshCache::clear() {
    std::unique_lock<std::shared_mutex> lock(mutex_);
    MemoryBudget::instance().release(bytes_);
    bytes_ = 0;
    frames_.clear();
    topologies_.clear();
    gl_.reset();
    stale_.store(false);
    generation_.fetch_add(1);
}

void MeshCache::clearRange(Tick from, Tick to) {
    if (to < from) std::swap(from, to);
    std::unique_lock<std::shared_mutex> lock(mutex_);
    auto it = frames_.lower_bound(from);
    bool any = false;
    while (it != frames_.end() && it->first <= to) {
        releaseFrame_(*it->second);
        it = frames_.erase(it);
        any = true;
    }
    if (any) { pruneTopologies_(); generation_.fetch_add(1); }
}

size_t MeshCache::frameCount() const {
    std::shared_lock<std::shared_mutex> lock(mutex_);
    return frames_.size();
}

size_t MeshCache::bytes() const {
    std::shared_lock<std::shared_mutex> lock(mutex_);
    return bytes_;
}

bool MeshCache::constantTopology() const {
    std::shared_lock<std::shared_mutex> lock(mutex_);
    if (frames_.empty()) return true;
    const Topology* first = frames_.begin()->second->topo.get();
    for (const auto& kv : frames_) if (kv.second->topo.get() != first) return false;
    return true;
}

TopologyPtr MeshCache::firstTopology() const {
    std::shared_lock<std::shared_mutex> lock(mutex_);
    return frames_.empty() ? nullptr : frames_.begin()->second->topo;
}

std::vector<Tick> MeshCache::ticks() const {
    std::shared_lock<std::shared_mutex> lock(mutex_);
    std::vector<Tick> out;
    out.reserve(frames_.size());
    for (const auto& kv : frames_) out.push_back(kv.first);
    return out;
}

// ---------------------------------------------------------------------------
// Persistence
// ---------------------------------------------------------------------------
// Layout (little endian, as written by the host):
//   char[4] "QKDC"  u32 version  u32 topoCount  u32 frameCount
//   topoCount x Topology:
//     u32 pointCount
//     vec<u32> polyStart, polyVerts, polyType, polyMaterial, polyPart
//     u32 tagCount, tagCount x string
//     string uvName, vec<f32> uv
//   frameCount x Frame:
//     i64 tick  u32 topoIndex  vec<f32> pos
// vec<T> = u64 count + raw data, string = u64 length + bytes.
namespace {
constexpr uint32_t kVersion = 1;

struct Writer {
    FILE* f;
    bool ok = true;
    void raw(const void* p, size_t n) { if (ok && n && std::fwrite(p, 1, n, f) != n) ok = false; }
    template <class T> void pod(const T& v) { raw(&v, sizeof(T)); }
    template <class T> void vec(const std::vector<T>& v) { pod<uint64_t>(v.size()); raw(v.data(), v.size() * sizeof(T)); }
    void str(const std::string& s) { pod<uint64_t>(s.size()); raw(s.data(), s.size()); }
};

struct Reader {
    FILE* f;
    bool ok = true;
    void raw(void* p, size_t n) { if (ok && n && std::fread(p, 1, n, f) != n) ok = false; }
    template <class T> void pod(T& v) { raw(&v, sizeof(T)); }
    template <class T> void vec(std::vector<T>& v) {
        uint64_t n = 0; pod(n);
        if (!ok || n > (uint64_t(1) << 34) / sizeof(T)) { ok = false; return; }
        v.resize(size_t(n)); raw(v.data(), size_t(n) * sizeof(T));
    }
    void str(std::string& s) {
        uint64_t n = 0; pod(n);
        if (!ok || n > (uint64_t(1) << 20)) { ok = false; return; }
        s.resize(size_t(n)); raw(&s[0], size_t(n));
    }
};

struct FileCloser { void operator()(FILE* f) const { if (f) std::fclose(f); } };
} // namespace

bool MeshCache::save(const std::string& path, std::string* err) const {
    std::shared_lock<std::shared_mutex> lock(mutex_);

    std::vector<const Topology*> topoList;
    std::unordered_map<const Topology*, uint32_t> topoIndex;
    for (const auto& kv : frames_) {
        const Topology* t = kv.second->topo.get();
        if (topoIndex.emplace(t, uint32_t(topoList.size())).second) topoList.push_back(t);
    }

    const std::string tmp = path + ".tmp";
    std::unique_ptr<FILE, FileCloser> fp(std::fopen(tmp.c_str(), "wb"));
    if (!fp) { if (err) *err = "cannot open " + tmp + " for writing"; return false; }
    Writer w{fp.get()};
    w.raw("QKDC", 4);
    w.pod<uint32_t>(kVersion);
    w.pod<uint32_t>(uint32_t(topoList.size()));
    w.pod<uint32_t>(uint32_t(frames_.size()));
    for (const Topology* t : topoList) {
        w.pod(t->pointCount);
        w.vec(t->polyStart); w.vec(t->polyVerts); w.vec(t->polyType);
        w.vec(t->polyMaterial); w.vec(t->polyPart);
        w.pod<uint32_t>(uint32_t(t->tags.size()));
        for (const auto& s : t->tags) w.str(s);
        w.str(t->uvName); w.vec(t->uv);
    }
    for (const auto& kv : frames_) {
        w.pod<int64_t>(kv.first);
        w.pod<uint32_t>(topoIndex[kv.second->topo.get()]);
        w.vec(kv.second->pos);
    }
    if (std::fflush(fp.get()) != 0) w.ok = false;
    fp.reset();
    if (!w.ok) { std::remove(tmp.c_str()); if (err) *err = "write failed (disk full?)"; return false; }
    std::remove(path.c_str());
    if (std::rename(tmp.c_str(), path.c_str()) != 0) {
        if (err) *err = "cannot rename " + tmp + " to " + path;
        return false;
    }
    return true;
}

bool MeshCache::load(const std::string& path, std::string* err) {
    std::unique_ptr<FILE, FileCloser> fp(std::fopen(path.c_str(), "rb"));
    if (!fp) { if (err) *err = "cannot open " + path; return false; }
    Reader r{fp.get()};
    char magic[4] = {};
    r.raw(magic, 4);
    uint32_t version = 0, topoCount = 0, frameCount = 0;
    r.pod(version); r.pod(topoCount); r.pod(frameCount);
    if (!r.ok || std::memcmp(magic, "QKDC", 4) != 0) { if (err) *err = "not a qkDeformCache file"; return false; }
    if (version != kVersion) { if (err) *err = "unsupported file version " + std::to_string(version); return false; }

    std::vector<TopologyPtr> topos;
    topos.reserve(topoCount);
    for (uint32_t i = 0; i < topoCount && r.ok; ++i) {
        auto t = std::make_shared<Topology>();
        r.pod(t->pointCount);
        r.vec(t->polyStart); r.vec(t->polyVerts); r.vec(t->polyType);
        r.vec(t->polyMaterial); r.vec(t->polyPart);
        uint32_t nTags = 0; r.pod(nTags);
        if (nTags > (1u << 20)) r.ok = false;
        if (r.ok) { t->tags.resize(nTags); for (auto& s : t->tags) r.str(s); }
        r.str(t->uvName); r.vec(t->uv);
        if (!r.ok) break;
        t->computeHash();
        if (!t->valid()) { r.ok = false; break; }
        topos.push_back(t);
    }

    struct Pending { Tick t; uint32_t topo; std::vector<float> pos; };
    std::vector<Pending> pending;
    pending.reserve(frameCount);
    for (uint32_t i = 0; i < frameCount && r.ok; ++i) {
        Pending p;
        int64_t tick = 0;
        r.pod(tick); r.pod(p.topo); r.vec(p.pos);
        p.t = tick;
        if (!r.ok) break;
        if (p.topo >= topos.size() || p.pos.size() != size_t(topos[p.topo]->pointCount) * 3) { r.ok = false; break; }
        pending.push_back(std::move(p));
    }
    if (!r.ok) { if (err) *err = "file is truncated or corrupt"; return false; }

    clear();
    for (auto& p : pending) {
        if (put(p.t, std::move(p.pos), topos[p.topo]) == PutResult::OverBudget) {
            if (err) *err = "memory budget exceeded while loading; cache is partial";
            return false;
        }
    }
    return true;
}

// ---------------------------------------------------------------------------
// Registry
// ---------------------------------------------------------------------------
Registry& Registry::instance() {
    static Registry r;
    return r;
}

std::shared_ptr<MeshCache> Registry::get(const std::string& key) {
    std::lock_guard<std::mutex> lock(mutex_);
    auto& c = caches_[key];
    if (!c) c = std::make_shared<MeshCache>();
    return c;
}

std::shared_ptr<MeshCache> Registry::find(const std::string& key) const {
    std::lock_guard<std::mutex> lock(mutex_);
    auto it = caches_.find(key);
    return it == caches_.end() ? nullptr : it->second;
}

void Registry::remove(const std::string& key) {
    std::lock_guard<std::mutex> lock(mutex_);
    caches_.erase(key);
}

void Registry::rename(const std::string& from, const std::string& to) {
    std::lock_guard<std::mutex> lock(mutex_);
    auto it = caches_.find(from);
    if (it == caches_.end() || from == to) return;
    caches_[to] = it->second;
    caches_.erase(from);
}

std::vector<std::string> Registry::keys() const {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<std::string> out;
    for (const auto& kv : caches_) out.push_back(kv.first);
    return out;
}

void Registry::clearAll() {
    std::lock_guard<std::mutex> lock(mutex_);
    caches_.clear();
}

} // namespace qkdc
