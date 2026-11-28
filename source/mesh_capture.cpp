// mesh_capture.cpp -- qkDeformCache
#include "mesh_capture.hpp"

#include "qkdc.hpp"

#include <lxsdk/lx_mesh.hpp>
#include <lxsdk/lx_action.hpp>
#include <lxsdk/lx_trisurf.hpp>
#include <lxsdk/lx_value.hpp>
#include <lxsdk/lxlocator.h>

#include <cmath>
#include <cstring>
#include <unordered_map>

namespace qkdc {

namespace {

constexpr uint64_t kFnvOffset = 1469598103934665603ull;
constexpr uint64_t kFnvPrime  = 1099511628211ull;
inline void mix(uint64_t& h, uint64_t v) {
    for (int i = 0; i < 8; ++i) { h ^= (v >> (i * 8)) & 0xff; h *= kFnvPrime; }
}

inline uint32_t pointIndex(CLxUser_Point& pt, LXtPointID id) {
    unsigned idx = 0;
    if (LXx_FAIL(pt.Select(id)) || LXx_FAIL(pt.Index(&idx))) return 0xffffffffu;
    return idx;
}

// Cheap signature: point/polygon counts and the vertex lists of up to 256
// polygons spread over the mesh. Catches every topology change seen in
// practice (mesh ops adding/removing geometry) at a fraction of a full scan.
uint64_t fingerprint(CLxUser_Mesh& /*mesh*/, CLxUser_Point& pt, CLxUser_Polygon& poly,
                     unsigned nPoints, unsigned nPolys) {
    uint64_t h = kFnvOffset;
    mix(h, nPoints);
    mix(h, nPolys);
    if (nPolys) {
        const unsigned samples = nPolys < 256 ? nPolys : 256;
        for (unsigned s = 0; s < samples; ++s) {
            const unsigned pi = unsigned((uint64_t(s) * nPolys) / samples);
            unsigned vc = 0;
            if (LXx_FAIL(poly.SelectByIndex(pi)) || LXx_FAIL(poly.VertexCount(&vc))) continue;
            mix(h, vc);
            for (unsigned v = 0; v < vc; ++v) {
                LXtPointID pid = nullptr;
                if (LXx_OK(poly.VertexByIndex(v, &pid))) mix(h, pointIndex(pt, pid));
            }
        }
    }
    return h;
}

TopologyPtr fullTopology(CLxUser_Point& pt, CLxUser_Polygon& poly, unsigned nPoints, unsigned nPolys) {
    auto t = std::make_shared<Topology>();
    t->pointCount = nPoints;
    t->polyStart.reserve(nPolys + 1);
    t->polyType.reserve(nPolys);
    t->polyVerts.reserve(size_t(nPolys) * 4);
    t->polyStart.push_back(0);
    for (unsigned i = 0; i < nPolys; ++i) {
        unsigned vc = 0;
        LXtID4 type = 0;
        if (LXx_OK(poly.SelectByIndex(i))) {
            poly.VertexCount(&vc);
            poly.Type(&type);
            for (unsigned v = 0; v < vc; ++v) {
                LXtPointID pid = nullptr;
                uint32_t idx = 0;
                if (LXx_OK(poly.VertexByIndex(v, &pid))) idx = pointIndex(pt, pid);
                if (idx >= nPoints) idx = 0;   // defensive: keep the topology valid
                t->polyVerts.push_back(idx);
            }
        }
        t->polyType.push_back(uint32_t(type));
        t->polyStart.push_back(uint32_t(t->polyVerts.size()));
    }
    t->computeHash();
    return t;
}

} // namespace

bool captureMesh(CLxUser_Scene& scene, CLxUser_Item& meshItem, double time, bool strict,
                 CaptureState& state, std::vector<float>& positions, TopologyPtr& topo,
                 std::string* err) {
    // Evaluated channels (action = null) at the requested time. This is the
    // same path Modo uses for "deformed" mesh access: the mesh channel holds a
    // MeshFilter that generates the mesh with mesh ops and deformers applied.
    CLxUser_ChannelRead chan;
    if (!scene.GetChannels(chan, time)) { if (err) *err = "cannot read channels"; return false; }

    unsigned meshChan = 0;
    if (LXx_FAIL(meshItem.ChannelLookup(LXsICHAN_MESH_MESH, &meshChan))) {
        if (err) *err = "item has no mesh channel";
        return false;
    }
    CLxUser_MeshFilter filter;
    if (!chan.Object(meshItem, meshChan, filter)) { if (err) *err = "no mesh filter"; return false; }
    CLxUser_Mesh mesh;
    if (!filter.GetMesh(mesh)) { if (err) *err = "mesh generation failed"; return false; }

    const unsigned nPoints = unsigned(mesh.NPoints());
    const unsigned nPolys  = unsigned(mesh.NPolygons());

    CLxUser_Point   pt;
    CLxUser_Polygon poly;
    pt.fromMesh(mesh);
    poly.fromMesh(mesh);

    positions.resize(size_t(nPoints) * 3);
    LXtFVector p;
    for (unsigned i = 0; i < nPoints; ++i) {
        if (LXx_OK(pt.SelectByIndex(i)) && LXx_OK(pt.Pos(p))) {
            positions[size_t(i) * 3 + 0] = p[0];
            positions[size_t(i) * 3 + 1] = p[1];
            positions[size_t(i) * 3 + 2] = p[2];
        }
    }


    if (strict) {
        TopologyPtr t = fullTopology(pt, poly, nPoints, nPolys);
        ++state.fullCaptures;
        topo = (state.last && state.last->hash == t->hash && state.last->polyVerts == t->polyVerts) ? state.last : t;
        state.last = topo;
        return true;
    }

    const uint64_t fp = fingerprint(mesh, pt, poly, nPoints, nPolys);
    if (state.last && fp == state.lastFingerprint && state.last->pointCount == nPoints) {
        topo = state.last;
        return true;
    }
    topo = fullTopology(pt, poly, nPoints, nPolys);
    ++state.fullCaptures;
    state.last = topo;
    state.lastFingerprint = fp;
    return true;
}

// ---------------------------------------------------------------------------
// GL layout capture
// ---------------------------------------------------------------------------
namespace {
struct PosKey {
    uint32_t x, y, z;
    bool operator==(const PosKey& o) const { return x == o.x && y == o.y && z == o.z; }
};
struct PosHash {
    size_t operator()(const PosKey& k) const {
        uint64_t h = kFnvOffset; mix(h, k.x); mix(h, k.y); mix(h, k.z); return size_t(h);
    }
};
PosKey keyOf(const float* p) {
    PosKey k;
    std::memcpy(&k.x, p + 0, 4); std::memcpy(&k.y, p + 1, 4); std::memcpy(&k.z, p + 2, 4);
    return k;
}
} // namespace

bool captureGLLayout(CLxUser_Scene& scene, CLxUser_Item& meshItem, double time,
                     const std::vector<float>& points, GLLayout& out, std::string* err) {
    out = GLLayout();
    const uint32_t npts = uint32_t(points.size() / 3);
    out.pointCount = npts;

    CLxUser_ChannelRead chan;
    if (!scene.GetChannels(chan, time)) { if (err) *err = "cannot read channels"; return false; }
    unsigned gi = 0;
    if (LXx_FAIL(meshItem.ChannelLookup(LXsICHAN_LOCATOR_GLSURF, &gi))) { if (err) *err = "no glsurf channel"; return false; }
    CLxUser_ValueReference ref;
    if (!chan.Object(meshItem, gi, ref)) { if (err) *err = "glsurf not readable"; return false; }
    CLxUser_TriangleGroup tg;
    if (!ref.Get(tg)) { if (err) *err = "glsurf holds no triangle group"; return false; }

    // Exact-position lookup: GL vertices are copies of mesh points (split at
    // UV seams / hard edges), so their object positions match bit for bit.
    std::unordered_map<PosKey, uint32_t, PosHash> lookup;
    lookup.reserve(npts * 2);
    for (uint32_t i = 0; i < npts; ++i) lookup.emplace(keyOf(&points[size_t(i) * 3]), i);

    for (unsigned si = 0;; ++si) {
        CLxUser_TriangleSurface ts;
        if (!tg.GetSurf(si, ts)) break;
        GLSurfaceLayout s;
        unsigned nv = 0, nt = 0;
        ts.GetSize(&nv, &nt);
        s.nvrt = nv; s.ntri = nt;
        const unsigned* tris = ts.Triangles();
        if (!tris && nt) { if (err) *err = "glsurf has no triangle array"; return false; }
        s.tris.assign(tris, tris + size_t(nt) * 3);

        const float* opos = nullptr;
        const float* onrm = nullptr;
        for (unsigned vi = 0;; ++vi) {
            LXtID4 type = 0; const char* name = nullptr; unsigned dim = 0;
            if (LXx_FAIL(ts.VectorInfo(vi, &type, &name, &dim))) break;
            GLVector v;
            v.type = uint32_t(type); v.name = name ? name : ""; v.dim = dim;
            const float* data = ts.Vector(vi);
            if (type == LXi_VMAP_OBJECTPOS) opos = data;
            else if (type == LXi_VMAP_NORMAL) onrm = data;
            else if (data) v.data.assign(data, data + size_t(nv) * dim);
            s.vectors.push_back(std::move(v));
        }
        if (!opos) { if (err) *err = "glsurf has no object positions"; return false; }

        s.vertToPoint.resize(nv);
        unsigned misses = 0;
        for (unsigned v = 0; v < nv; ++v) {
            auto it = lookup.find(keyOf(opos + size_t(v) * 3));
            if (it == lookup.end()) { ++misses; s.vertToPoint[v] = 0; }
            else s.vertToPoint[v] = it->second;
        }
        if (misses) {
            if (err) *err = std::to_string(misses) + " of " + std::to_string(nv) +
                            " display vertices do not match mesh points (subdivision or displacement?)";
            return false;
        }

        // Decide the normal orientation by comparing with Modo's normals.
        if (onrm && nv) {
            std::vector<float> p(size_t(nv) * 3), n(size_t(nv) * 3);
            buildGLVertexData(s, points.data(), p.data(), n.data());
            double dot = 0.0;
            for (size_t k = 0; k < n.size(); ++k) dot += double(n[k]) * double(onrm[k]);
            s.flipNormals = dot < 0.0;
        }
        out.surfaces.push_back(std::move(s));
    }
    if (out.surfaces.empty()) { if (err) *err = "glsurf is empty"; return false; }
    return true;
}

} // namespace qkdc
