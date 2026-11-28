// cache_playback.cpp -- qkDeformCache: follow playback and scrubbing
//
// The "auto" playback mode lets Modo draw a cached mesh while the timeline
// stands still (selection, wireframe, materials as usual) and switches to the
// plugin's own fast drawing while Modo plays or the user scrubs. Modo reports
// both through its animation listener.

#include "qkdc.hpp"

#include <lxsdk/lx_anim.hpp>
#include <lxsdk/lx_listener.hpp>
#include <lxsdk/lxu_select.hpp>
#include <lxsdk/lx_visitor.hpp>
#include <lxsdk/lx_scripts.hpp>
#include <lxsdk/lx_seltypes.hpp>
#include <lxsdk/lx_undo.hpp>
#include <lxsdk/lx_command.hpp>

#ifdef __APPLE__
#include <CoreGraphics/CoreGraphics.h>
#endif

#include <atomic>
#include <string>

namespace qkdc {

namespace {

std::atomic<bool> g_playing{false};
std::atomic<bool> g_scrubbing{false};

void switchWhenIdle();

// The eye switch is a channel edit. Modo accepts those only while a command
// runs; outside, the internal UI command qkdc.autoSwitch does it, which keeps
// it out of the undo list.
void changed() {
    CLxUser_UndoService undo;
    if (undo.State() == LXiUNDO_INVALID) {
        // Outside any command (idle action): edits are refused here.
        CLxUser_CommandService cmd;
        cmd.ExecuteArgString(LXfCMD_EXEC_NONE, LXiCTAG_NULL, "!qkdc.autoSwitch");
        return;
    }
    // Inside a command, e.g. the user's Play: switch at once, before Modo draws
    // the next frame. anim.play keeps no undo step, so nothing is recorded
    // (verified: the undo list is unchanged after play and stop).
    CLxSceneSelection ss;
    CLxUser_Scene scene;
    if (ss.Get(scene)) autoSwitch(scene, timelineMoving());
}

// Modo does not always send PlayEnd (not when playback stops at the end of
// the range, nor when it is started at the last frame), and possibly not
// ScrubEnd either. A watchdog timer therefore checks whether the current time
// still changes; two quiet ticks in a row mean the timeline has stopped.
// Scrubbing instead ends when the mouse button is released.
constexpr int kWatchMs = 100;
constexpr int kWatchFlags = LXiUSERIDLE_ALWAYS;
double g_lastTime = -1e30;
int    g_quietTicks = 0;
bool   g_armed = false;

void armWatchdog();

// Physical mouse button state. Modo's idle flags do not cover the timeline's
// drag loop, so ask the system directly.
bool mouseButtonDown() {
#ifdef __APPLE__
    const CGEventSourceStateID src = kCGEventSourceStateCombinedSessionState;
    return CGEventSourceButtonState(src, kCGMouseButtonLeft) ||
           CGEventSourceButtonState(src, kCGMouseButtonRight) ||
           CGEventSourceButtonState(src, kCGMouseButtonCenter);
#else
    return false;
#endif
}

// Channel writes are not possible from a timer (Modo may be anywhere), so the
// switch back to Modo's display runs as a user idle action.
class CIdleSwitch : public CLxImpl_Visitor, public CLxSingletonPolymorph {
public:
    LXxSINGLETON_METHOD
    CIdleSwitch() { AddInterface(new CLxIfc_Visitor<CIdleSwitch>); }
    LxResult vis_Evaluate() override { changed(); return LXe_OK; }
};

void switchWhenIdle() {
    static CIdleSwitch* v = new CIdleSwitch;   // lives for the session
    CLxUser_PlatformService pf;
    pf.DoWhenUserIsIdle((ILxUnknownID) *v, LXfUSERIDLE_CMD_STACK_EMPTY | LXfUSERIDLE_NO_DIALOGS_OPEN);
}

class CWatchdog : public CLxImpl_Visitor, public CLxSingletonPolymorph {
public:
    LXxSINGLETON_METHOD
    CWatchdog() { AddInterface(new CLxIfc_Visitor<CWatchdog>); }
    LxResult vis_Evaluate() override {
        g_armed = false;
        if (!timelineMoving()) return LXe_OK;
        CLxUser_SelectionService sel;
        const double t = sel.GetTime();
        if (g_scrubbing && !g_playing) {
            // Scrubbing lasts while a mouse button is held, also when the
            // pointer rests on one frame. Released: back to Modo at once.
            if (mouseButtonDown()) { g_lastTime = t; armWatchdog(); return LXe_OK; }
            g_scrubbing = false;
            switchWhenIdle();
            return LXe_OK;
        }
        if (t != g_lastTime) { g_lastTime = t; g_quietTicks = 0; }
        else if (++g_quietTicks >= 2) {   // ~0.2 s without a new frame
            g_playing = false;
            g_scrubbing = false;
            switchWhenIdle();
            return LXe_OK;
        }
        armWatchdog();
        return LXe_OK;
    }
};

void armWatchdog() {
    if (g_armed) return;
    static CWatchdog* v = new CWatchdog;   // lives for the session
    CLxUser_PlatformService pf;
    if (LXx_OK(pf.TimerStart((ILxUnknownID) *v, kWatchMs, kWatchFlags))) g_armed = true;
}

void startMoving() {
    CLxUser_SelectionService sel;
    g_lastTime = sel.GetTime();
    g_quietTicks = 0;
    changed();
    armWatchdog();
}

class CAnimListener : public CLxImpl_AnimListener, public CLxSingletonPolymorph {
public:
    LXxSINGLETON_METHOD
    CAnimListener() { AddInterface(new CLxIfc_AnimListener<CAnimListener>); }

    LxResult animevent_PlayStart() override {
        if (!g_playing.exchange(true) && !g_scrubbing) startMoving();
        return LXe_OK;
    }
    LxResult animevent_PlayEnd() override {
        if (g_playing.exchange(false) && !g_scrubbing) changed();
        return LXe_OK;
    }
    LxResult animevent_ScrubTime() override {
        if (!g_scrubbing.exchange(true) && !g_playing) startMoving();
        return LXe_OK;
    }
    LxResult animevent_ScrubEnd() override {
        if (g_scrubbing.exchange(false) && !g_playing) changed();
        return LXe_OK;
    }
};

} // namespace

bool timelineMoving() { return g_playing.load() || g_scrubbing.load(); }

void acquireAnimListener() {
    static CLxSingletonListener<CAnimListener>* l = new CLxSingletonListener<CAnimListener>;
    if (l->count == 0) l->acquire();
}

} // namespace qkdc
