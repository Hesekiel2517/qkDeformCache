// Unit tests for cache_store (no Modo needed). Build: see tests/run_tests.sh
#include "../source/cache_store.hpp"

#include <cassert>
#include <cmath>
#include <cstdio>
#include <thread>

using namespace qkdc;

static int failures = 0;
#define CHECK(c) do { if (!(c)) { std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #c); ++failures; } } while (0)

static TopologyPtr grid(uint32_t nx, uint32_t ny, const char* mat = "Default") {
    auto t = std::make_shared<Topology>();
    t->pointCount = nx * ny;
    t->tags = {mat};
    t->polyStart.push_back(0);
    for (uint32_t j = 0; j + 1 < ny; ++j)
        for (uint32_t i = 0; i + 1 < nx; ++i) {
            uint32_t a = j * nx + i;
            t->polyVerts.insert(t->polyVerts.end(), {a, a + 1, a + nx + 1, a + nx});
            t->polyStart.push_back(uint32_t(t->polyVerts.size()));
            t->polyType.push_back(0x46414345);  // 'FACE'
            t->polyMaterial.push_back(0);
        }
    t->computeHash();
    return t;
}

static std::vector<float> positions(uint32_t n, float v) { return std::vector<float>(n * 3, v); }

int main() {
    MemoryBudget::instance().setLimit(size_t(1) << 30);

    // --- time quantisation
    CHECK(toTick(2.0333333) == toTick(2.03333331));
    CHECK(toTick(1.0 / 24.0) == 250);
    CHECK(toTick(1.0 / 30.0) == 200);

    // --- topology hash / validity
    auto g1 = grid(4, 3), g2 = grid(4, 3), g3 = grid(5, 3);
    CHECK(g1->valid());
    CHECK(g1->hash == g2->hash);
    CHECK(g1->hash != g3->hash);
    {
        Topology bad = *g1; bad.polyVerts[0] = 99;
        CHECK(!bad.valid());
    }

    // --- put / get / sharing
    {
        MeshCache c;
        CHECK(c.put(0,   positions(12, 0.f), g1) == PutResult::Stored);
        CHECK(c.put(200, positions(12, 1.f), g2) == PutResult::Stored);   // equal topology, separate object
        CHECK(c.get(0)->topo == c.get(200)->topo);                         // shared
        CHECK(c.constantTopology());
        CHECK(c.put(400, positions(15, 2.f), g3) == PutResult::Stored);
        CHECK(!c.constantTopology());
        CHECK(c.put(400, positions(12, 3.f), g1) == PutResult::Replaced);
        CHECK(c.constantTopology());                                       // g3 pruned with the replaced frame
        CHECK(c.put(600, positions(11, 0.f), g1) == PutResult::Invalid);   // wrong point count
        CHECK(c.frameCount() == 3);
        CHECK(!c.has(100));
    }
    CHECK(MemoryBudget::instance().used() == 0);   // destructor released everything

    // --- sampling and blending
    {
        MeshCache c;
        c.put(0,   positions(12, 0.f), g1);
        c.put(200, positions(12, 10.f), g1);
        Sample s = c.sample(50, 200);
        CHECK(s && s.b && std::fabs(s.blend - 0.25f) < 1e-6f);
        std::vector<float> out; MeshCache::blend(s, out);
        CHECK(out.size() == 36 && std::fabs(out[0] - 2.5f) < 1e-5f);
        CHECK(c.sample(50, 100).a == nullptr);   // gap too large
        CHECK(c.sample(300, 200).a == nullptr);  // outside
        Sample exact = c.sample(200, 0);
        CHECK(exact && !exact.b);
        c.put(400, positions(15, 0.f), g3);
        CHECK(c.sample(300, 400).a == nullptr);  // topology differs
    }

    // --- clearRange and generation
    {
        MeshCache c;
        for (int i = 0; i < 10; ++i) c.put(i * 200, positions(12, float(i)), g1);
        uint64_t gen = c.generation();
        c.clearRange(400, 1000);
        CHECK(c.frameCount() == 6);
        CHECK(c.generation() > gen);
        c.clear();
        CHECK(c.frameCount() == 0 && c.bytes() == 0);
    }
    CHECK(MemoryBudget::instance().used() == 0);

    // --- memory budget
    {
        MemoryBudget::instance().setLimit(4096);
        MeshCache c;
        int stored = 0;
        for (int i = 0; i < 100; ++i)
            if (c.put(i, positions(12, 0.f), g1) != PutResult::OverBudget) ++stored;
        CHECK(stored > 0 && stored < 100);
        CHECK(c.bytes() <= 4096);
        MemoryBudget::instance().setLimit(size_t(1) << 30);
    }
    CHECK(MemoryBudget::instance().used() == 0);

    // --- save / load round trip
    {
        MeshCache c;
        auto uvTopo = std::make_shared<Topology>(*g1);
        uvTopo->uvName = "Texture";
        uvTopo->uv.assign(uvTopo->polyVerts.size() * 2, 0.5f);
        uvTopo->computeHash();
        c.put(0,   positions(12, 1.f), uvTopo);
        c.put(200, positions(12, 2.f), uvTopo);
        c.put(400, positions(15, 3.f), g3);
        std::string err;
        CHECK(c.save("/tmp/qkdc_test.qkdc", &err));
        MeshCache d;
        CHECK(d.load("/tmp/qkdc_test.qkdc", &err));
        CHECK(d.frameCount() == 3);
        CHECK(d.get(200)->pos[5] == 2.f);
        CHECK(d.get(0)->topo == d.get(200)->topo);
        CHECK(d.get(0)->topo->uvName == "Texture" && d.get(0)->topo->uv.size() == uvTopo->uv.size());
        CHECK(d.get(400)->topo->hash == g3->hash);
        CHECK(!d.load("/tmp/does_not_exist.qkdc", &err));
        FILE* f = std::fopen("/tmp/qkdc_trunc.qkdc", "wb"); std::fwrite("QKDC\1\0\0\0", 1, 8, f); std::fclose(f);
        CHECK(!d.load("/tmp/qkdc_trunc.qkdc", &err));
        CHECK(d.frameCount() == 3);   // failed load leaves existing content alone
    }

    // --- concurrent readers and a writer
    {
        MeshCache c;
        std::atomic<bool> stop{false};
        std::vector<std::thread> readers;
        for (int r = 0; r < 4; ++r)
            readers.emplace_back([&] {
                std::vector<float> out;
                while (!stop) { auto s = c.sample(toTick(0.5), 1000); MeshCache::blend(s, out); }
            });
        for (int i = 0; i < 2000; ++i) {
            c.put((i % 50) * 200, positions(12, float(i)), (i % 7) ? g1 : g3 /*wrong size on purpose -> Invalid*/);
            if (i % 100 == 0) c.clear();
        }
        stop = true;
        for (auto& t : readers) t.join();
    }
    CHECK(MemoryBudget::instance().used() == 0);

    // --- changing topology: storage, sampling, own display layout, file
    {
        MeshCache c;
        auto g1 = grid(3, 3);   // 9 points, 4 quads
        auto g2 = grid(4, 3);   // 12 points, 6 quads
        CHECK(c.put(0,    positions(9, 0.0f),  g1) == PutResult::Stored);
        CHECK(c.put(200,  positions(12, 1.0f), g2) == PutResult::Stored);
        CHECK(c.put(400,  positions(12, 2.0f), g2) == PutResult::Stored);
        CHECK(!c.constantTopology());
        CHECK(!c.sample(100, 1000));                     // no blend across a topology change
        auto s = c.sample(300, 1000);                    // same topology: blend
        CHECK(s && s.b && std::fabs(s.blend - 0.5f) < 1e-6f);
        CHECK(c.nearest(150)->pointCount() == 12);

        auto f = c.get(200);
        auto L = buildTopologyLayout(*g2, f->pos.data());
        CHECK(L->pointCount == 12 && L->surfaces.size() == 1);
        CHECK(L->surfaces[0].ntri == 12);                // 6 quads -> 12 triangles
        CHECK(L->surfaces[0].nvrt == 24);                // one GL vertex per corner
        std::vector<float> p(72), n(72);
        buildGLVertexData(L->surfaces[0], f->pos.data(), p.data(), n.data());
        bool unit = true;
        for (int v = 0; v < 24; ++v) {
            const float l = std::sqrt(n[v*3]*n[v*3] + n[v*3+1]*n[v*3+1] + n[v*3+2]*n[v*3+2]);
            unit = unit && std::fabs(l - 1.0f) < 1e-4f;
        }
        CHECK(unit);

        // concave n-gon (an L, 6 corners): ear clipping keeps every triangle
        // inside, a fan from corner 0 would not; flat face -> all normals +Z
        {
            auto L6 = std::make_shared<Topology>();
            L6->pointCount = 6;
            L6->polyStart = {0, 6};
            L6->polyVerts = {0, 1, 2, 3, 4, 5};
            L6->polyType = {0};
            const float P[18] = {0,0,0, 2,0,0, 2,1,0, 1,1,0, 1,2,0, 0,2,0};
            // start the outline at (2,1): a fan from there would cut across
            // the notch to (1,2) and cover area outside the L
            L6->polyVerts = {2, 3, 4, 5, 0, 1};
            auto LL = buildTopologyLayout(*L6, P);
            const auto& sl = LL->surfaces[0];
            CHECK(sl.ntri == 4);
            float area = 0.0f;
            for (uint32_t i = 0; i < sl.ntri; ++i) {
                const float* a = P + sl.vertToPoint[sl.tris[i*3]] * 3;
                const float* b = P + sl.vertToPoint[sl.tris[i*3+1]] * 3;
                const float* q = P + sl.vertToPoint[sl.tris[i*3+2]] * 3;
                const float cz = (b[0]-a[0])*(q[1]-a[1]) - (b[1]-a[1])*(q[0]-a[0]);
                CHECK(cz > 0.0f);                          // same winding, none flipped
                area += 0.5f * cz;
            }
            CHECK(std::fabs(area - 3.0f) < 1e-5f);         // exactly the L's area
            std::vector<float> pp(18), nn(18);
            buildGLVertexData(sl, P, pp.data(), nn.data());
            bool up = true;
            for (int v = 0; v < 6; ++v) up = up && std::fabs(nn[v*3+2] - 1.0f) < 1e-5f;
            CHECK(up);
        }
        // hard edges: a cube's corner normals stay on their faces (90 > 40 deg)
        {
            auto C = std::make_shared<Topology>();
            C->pointCount = 8;
            C->polyVerts = {0,1,2,3, 4,7,6,5, 0,4,5,1, 1,5,6,2, 2,6,7,3, 3,7,4,0};
            C->polyStart = {0,4,8,12,16,20,24};
            C->polyType.assign(6, 0);
            const float P[24] = {0,0,0, 1,0,0, 1,1,0, 0,1,0, 0,0,1, 1,0,1, 1,1,1, 0,1,1};
            auto LC = buildTopologyLayout(*C, P);
            const auto& sl = LC->surfaces[0];
            std::vector<float> pp(sl.nvrt * 3), nn(sl.nvrt * 3);
            buildGLVertexData(sl, P, pp.data(), nn.data());
            bool axis = true;
            for (uint32_t v = 0; v < sl.nvrt; ++v) {
                const float m = std::max(std::fabs(nn[v*3]), std::max(std::fabs(nn[v*3+1]), std::fabs(nn[v*3+2])));
                axis = axis && std::fabs(m - 1.0f) < 1e-5f;
            }
            CHECK(sl.nvrt == 24 && axis);
        }

        // curves are not drawn
        auto t = std::make_shared<Topology>(*g1);
        t->polyType[0] = 0x43555256;   // 'CURV'
        CHECK(buildTopologyLayout(*t)->surfaces[0].ntri == 6);

        std::string err;
        CHECK(c.save("/tmp/qkdc_topo.qkdc", &err));
        MeshCache d;
        CHECK(d.load("/tmp/qkdc_topo.qkdc", &err));
        CHECK(d.frameCount() == 3 && !d.constantTopology());
        CHECK(d.get(0)->pointCount() == 9 && d.get(400)->pointCount() == 12);
        CHECK(d.get(200)->topo == d.get(400)->topo);     // shared again after loading
        CHECK(d.get(400)->pos == c.get(400)->pos);
    }
    CHECK(MemoryBudget::instance().used() == 0);

    // --- registry
    {
        auto a = Registry::instance().get("mesh001");
        CHECK(Registry::instance().find("mesh001") == a);
        Registry::instance().rename("mesh001", "mesh002");
        CHECK(!Registry::instance().find("mesh001") && Registry::instance().find("mesh002") == a);
        Registry::instance().clearAll();
    }

    std::printf(failures ? "%d FAILURES\n" : "all tests passed\n", failures);
    return failures ? 1 : 0;
}
