// cache_draw.cpp -- qkDeformCache: own viewport drawing for the fast mode
//
// Modo rebuilds its display data for a deforming mesh every frame (hundreds
// of milliseconds for large meshes), and it does not draw display data that a
// plug-in writes into the mesh's channels. So the fast viewport mode draws the
// cached mesh itself:
//
//  - The cache package carries Modo's DrawingOverride interface. While a cache
//    item exists in the scene, Modo calls pass_draw() in the solid pass of
//    every 3D viewport, with its OpenGL 2.1 context current and its camera
//    matrices loaded (verified on macOS, Modo 17.1).
//  - In fast mode the mesh still carries the exact cached positions (so any
//    renderer sees the right geometry), but it is hidden with its eye and set
//    to render anyway (cache_ops). Hidden meshes cost Modo nothing in the
//    viewport; this file draws the cached positions at the current time.
//


#include "qkdc.hpp"
#include "cache_store.hpp"
#include "cache_ops.hpp"

#include <lxsdk/lxu_drawover.hpp>
#include <lxsdk/lx_locator.hpp>
#include <lxsdk/lx_select.hpp>
#include <lxsdk/lx_vp.hpp>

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
#include <chrono>
#include <cstdlib>
#include <map>
#include <string>
#include <vector>

namespace qkdc {

namespace {

// The fast mode hides the mesh with its eye; whether the user had it visible
// before is recorded in the cache's savedState ("@vis=<value>;").
bool shownByUser(CLxUser_Item& cache) {
    const std::string s = readString(cache, QKDC_CH_SAVED);
    const auto p = s.find("@vis=");
    if (p == std::string::npos) return true;
    const int vis = std::atoi(s.c_str() + p + 5);
    return vis != 2 && vis != 3;
}

// The same for an instance ("@ivis.<ident>=<value>;"); unrecorded = draw.
bool instanceShownByUser(const std::string& saved, const std::string& ident) {
    const std::string key = "@ivis." + ident + "=";
    const auto p = saved.find(key);
    if (p == std::string::npos) return false;          // not hidden by us: Modo draws it
    const int vis = std::atoi(saved.c_str() + p + key.size());
    return vis != 2 && vis != 3;
}

void instancesOf(CLxUser_Item& mesh, std::vector<CLxUser_Item>& out) {
    out.clear();
    CLxUser_ItemGraph graph;
    if (!graph.from(mesh, "meshInst")) return;
    const unsigned n = graph.Forward(mesh);
    for (unsigned i = 0; i < n; ++i) {
        CLxUser_Item it;
        if (graph.Forward(mesh, i, it)) out.push_back(it);
    }
}

bool worldMatrix(CLxUser_Item& item, CLxUser_ChannelRead& chan, double world[16]) {
    static const double id[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    for (int k = 0; k < 16; ++k) world[k] = id[k];
    CLxUser_Locator loc(item);
    LXtMatrix4 m4;
    if (!loc.test() || LXx_FAIL(loc.WorldTransform4(chan, m4))) return false;
    for (int r = 0; r < 4; ++r) for (int k = 0; k < 4; ++k) world[r * 4 + k] = m4[r][k];
    return true;
}

bool fastActive(CLxUser_Item& cache) {
    if (!readInt(cache, QKDC_CH_ACTIVE)) return false;
    const int mode = readInt(cache, QKDC_CH_DISPLAY, 2);
    return mode == 1 || (mode == 2 && timelineMoving());
}

// Vertex data for one cache at one time, shared by all viewports.
struct DrawData {
    Tick                            tick = 0;
    int                             gen = -1;
    GLLayoutPtr                     layout;
    TopologyPtr                     topo;        // topology the own layout was built from
    GLLayoutPtr                     topoLayout;  // own layout (changing topology)
    std::vector<std::vector<float>> pos, nrm;   // per surface
};

std::map<std::string, DrawData>& drawCache() {
    static std::map<std::string, DrawData> m;
    return m;
}

const DrawData* prepare(CLxUser_Item& cache, double time) {
    const std::string key = itemIdent(cache);
    auto store = Registry::instance().find(key);
    if (!store || store->frameCount() == 0) return nullptr;

    const Tick t   = toTick(time);
    const int  gen = readInt(cache, QKDC_CH_GEN);
    DrawData&  d   = drawCache()[key];
    if (d.layout && d.tick == t && d.gen == gen && !d.pos.empty()) return &d;

    const bool constant = store->constantTopology();
    Sample s = store->sample(t, toTick(0.5));
    // Between two samples of different topology there is nothing to blend:
    // show the nearer one. Outside the range only with Hold First/Last Frame.
    if (!s && (readInt(cache, QKDC_CH_HOLD, 1) || (t >= store->firstTick() && t <= store->lastTick())))
        s.a = store->nearest(t);
    if (!s) return nullptr;

    // Modo's display layout for a mesh of constant topology; otherwise one
    // built from the frame's own polygons (rebuilt only when it changes).
    GLLayoutPtr layout = constant ? store->glLayout() : nullptr;
    if (!layout) {
        if (d.topo != s.a->topo || !d.topoLayout) { d.topo = s.a->topo; d.topoLayout = buildTopologyLayout(*s.a->topo, s.a->pos.data()); }
        layout = d.topoLayout;
    }
    if (s.a->pointCount() != layout->pointCount) return nullptr;

    std::vector<float> blended;
    const float* points = s.a->pos.data();
    if (s.b && s.blend > 0.0f) { MeshCache::blend(s, blended); points = blended.data(); }

    d.pos.resize(layout->surfaces.size());
    d.nrm.resize(layout->surfaces.size());
    for (size_t i = 0; i < layout->surfaces.size(); ++i) {
        const GLSurfaceLayout& sl = layout->surfaces[i];
        d.pos[i].resize(size_t(sl.nvrt) * 3);
        d.nrm[i].resize(size_t(sl.nvrt) * 3);
        buildGLVertexData(sl, points, d.pos[i].data(), d.nrm[i].data());
    }
    d.layout = layout;
    d.tick   = t;
    d.gen    = gen;
    return &d;
}

void drawMesh(const DrawData& d, const double world[16], const float color[4]) {
    glPushAttrib(GL_ALL_ATTRIB_BITS);
    glPushClientAttrib(GL_CLIENT_ALL_ATTRIB_BITS);
    glMatrixMode(GL_MODELVIEW);

    // Headlight: light position given in eye space.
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
    glMultMatrixd(world);

    glUseProgram(0);
    glEnable(GL_DEPTH_TEST);
    glDepthMask(GL_TRUE);
    glDepthFunc(GL_LEQUAL);
    glDisable(GL_BLEND);
    glDisable(GL_TEXTURE_2D);
    glDisable(GL_CULL_FACE);
    glEnable(GL_LIGHTING);
    glEnable(GL_LIGHT0);
    glLightModeli(GL_LIGHT_MODEL_TWO_SIDE, GL_TRUE);
    glEnable(GL_NORMALIZE);
    glEnable(GL_COLOR_MATERIAL);
    glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE);
    glShadeModel(GL_SMOOTH);
    glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
    glColor4fv(color);

    glBindBuffer(GL_ARRAY_BUFFER, 0);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0);
    glEnableClientState(GL_VERTEX_ARRAY);
    glEnableClientState(GL_NORMAL_ARRAY);
    for (size_t i = 0; i < d.pos.size(); ++i) {
        const GLSurfaceLayout& sl = d.layout->surfaces[i];
        if (!sl.ntri) continue;
        glVertexPointer(3, GL_FLOAT, 0, d.pos[i].data());
        glNormalPointer(GL_FLOAT, 0, d.nrm[i].data());
        glDrawElements(GL_TRIANGLES, GLsizei(sl.ntri * 3), GL_UNSIGNED_INT, sl.tris.data());
    }

    glPopMatrix();
    glPopClientAttrib();
    glPopAttrib();
}

// Progress of a background build: a thin bar along the bottom of the view.
void drawProgress(double fraction) {
    GLint vp[4] = {0, 0, 0, 0};
    glGetIntegerv(GL_VIEWPORT, vp);
    const float w = float(vp[2]), h = float(vp[3]);
    if (w < 40.0f || h < 20.0f) return;
    glPushAttrib(GL_ALL_ATTRIB_BITS);
    glMatrixMode(GL_PROJECTION); glPushMatrix(); glLoadIdentity();
    glOrtho(0.0, w, 0.0, h, -1.0, 1.0);
    glMatrixMode(GL_MODELVIEW);  glPushMatrix(); glLoadIdentity();
    glUseProgram(0);
    glDisable(GL_DEPTH_TEST); glDisable(GL_LIGHTING); glDisable(GL_TEXTURE_2D); glDisable(GL_CULL_FACE);
    glEnable(GL_BLEND); glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    const float x0 = 12.0f, x1 = w - 12.0f, y0 = 6.0f, y1 = 12.0f;
    const float xf = x0 + (x1 - x0) * float(std::max(0.0, std::min(1.0, fraction)));
    glBegin(GL_QUADS);
    glColor4f(0.0f, 0.0f, 0.0f, 0.55f);              // track
    glVertex2f(x0 - 1, y0 - 1); glVertex2f(x1 + 1, y0 - 1); glVertex2f(x1 + 1, y1 + 1); glVertex2f(x0 - 1, y1 + 1);
    glColor4f(1.0f, 0.62f, 0.12f, 0.95f);            // done
    glVertex2f(x0, y0); glVertex2f(xf, y0); glVertex2f(xf, y1); glVertex2f(x0, y1);
    glEnd();
    glMatrixMode(GL_MODELVIEW);  glPopMatrix();
    glMatrixMode(GL_PROJECTION); glPopMatrix();
    glMatrixMode(GL_MODELVIEW);
    glPopAttrib();
}

class CDrawOverride : public CLxDrawingOverride {
public:
    void pass_draw() override {
        if (!glGetString(GL_VERSION)) return;   // called without a GL context too
        CLxUser_Scene& scene = pass_scene();
        if (!scene.test()) return;

        double progress = 0.0;
        if (backgroundProgress(progress)) drawProgress(progress);

        std::vector<CLxUser_Item> caches;
        sceneCacheItems(scene, caches);
        if (caches.empty()) return;

        CLxUser_SelectionService sel;
        const double time = sel.GetTime();
        CLxUser_ChannelRead chan;
        bool haveChan = false;

        for (auto& c : caches) {
            CLxUser_Item mesh;
            if (!fastActive(c) || !cacheTargetMesh(c, mesh)) continue;
            const bool drawSelf = shownByUser(c);   // instances may still be shown

            const DrawData* d = prepare(c, time);
            if (!d) continue;

            if (!haveChan) { haveChan = chan.from(scene, time); }
            float color[4] = {0.62f, 0.62f, 0.62f, 1.0f};
            double world[16];
            if (haveChan) worldMatrix(mesh, chan, world); else { double id[16] = {1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1}; std::copy(id, id + 16, world); }
            if (drawSelf) drawMesh(*d, world, color);

            // Mesh instances share the cached geometry; each at its own place.
            if (haveChan) {
                const std::string saved = readString(c, QKDC_CH_SAVED);
                std::vector<CLxUser_Item> inst;
                instancesOf(mesh, inst);
                for (auto& i : inst) {
                    if (!instanceShownByUser(saved, itemIdent(i))) continue;
                    double iw[16];
                    if (worldMatrix(i, chan, iw)) drawMesh(*d, iw, color);
                }
            }

        }
    }
};

CLxMeta_DrawingOverride<CDrawOverride> g_drawMeta;

} // namespace

CLxMeta* drawOverrideMeta() {
    g_drawMeta.set_flags(LXfDRAWOVER_PASS_SOLID);
    return &g_drawMeta;
}

// Mode changes: drop vertex data that may be stale.
void invalidateDrawing(CLxUser_Scene& /*scene*/) {
    drawCache().clear();
}

} // namespace qkdc
