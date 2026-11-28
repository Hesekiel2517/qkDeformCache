// cache_actions.hpp -- qkDeformCache: recording whole actions for previews
//
// An action-based scene shows one animation per action; Modo can only show
// one action at a time. To preview a camera ride across several actions
// (qkCamera Kit), every action is recorded once: all meshes it shows, over
// its frame range, as object-space points (shared while they do not change)
// plus one world matrix per frame. A preview item then draws the recorded
// actions at any time, each at its own stage and in its own time.

#pragma once

#include "cache_store.hpp"

#include <array>
#include <memory>
#include <string>
#include <vector>

class CLxUser_Scene;
class CLxUser_Monitor;

namespace qkdc {

struct ActionTrack {
    std::string ident, name;
    bool        drawn  = true;   // false: only recorded as the source of an instance
    int         source = -1;     // instance: index of the track whose geometry it shows
    std::vector<FramePtr> frames;                  // per frame; unchanged frames share one Frame
    std::vector<std::array<double, 16>> world;     // per frame, Modo's row layout (GL ready)
};

struct ActionRecord {
    std::string id, name;
    int    f0 = 0, f1 = 0;       // frame range (the action's render range)
    double fps = 30.0;
    std::vector<ActionTrack> tracks;
    size_t   bytes = 0;          // reserved in the memory budget
    unsigned uniqueFrames = 0;
    ~ActionRecord();
};
using ActionRecordPtr = std::shared_ptr<const ActionRecord>;

class ActionStore {
public:
    static ActionStore& instance();
    ActionRecordPtr find(const std::string& idOrName) const;
    void put(ActionRecordPtr rec);
    void remove(const std::string& idOrName);
    void clear();
    std::vector<ActionRecordPtr> all() const;
    uint64_t generation() const;
};

// Records the given actions (ids or names; empty = all actions of the scene).
bool recordActions(CLxUser_Scene& scene, const std::vector<std::string>& keys,
                   CLxUser_Monitor* monitor, std::string& msg);

// Preview item (qkDeformCachePreview): schedule parsing, shared with the commands.
struct ScheduleEntry {
    std::string action, stage;   // action id or name; stage item ident ("" = origin)
    double in = 0, out = 0;      // global frames
    double offset = 0;           // action frame = global frame - in + offset
    // images (qkCut): image=, imageOffset=, opacity=, layer=, fbo=, fit=
    std::string image;           // image file; '#'s or %d take the frame number
    double imageOffset = 0;      // file frame = global frame - in + imageOffset
    double opacity = 1.0;        // 0..1, for images and (with fbo / in the cut view) for meshes
    std::string layer;           // "bg" (behind the meshes, default) or "over"
    bool fbo = false;            // meshes of this entry through an offscreen buffer
    bool contain = false;        // fit=contain: whole image inside the viewport (else: cover)
    bool stretch = false;        // 1.3.3 fit=stretch: the image fills the frame exactly (Modo's camera background)
    double scale = 1.0;          // 1.3.3 scale=: size about the frame centre (camera background overscan)
    // 1.2 cut view / retime:
    double fadeIn0 = 0, fadeIn1 = 0, fadeOut0 = 0, fadeOut1 = 0;  // fadeIn=a:b, fadeOut=c:d (global frames)
    bool hasFadeIn = false, hasFadeOut = false;
    std::vector<std::pair<double, double>> times;  // times=g:a|g:a -- global -> action frame (held past the ends)
    double view = 0; bool hasView = false;         // view=g: draw from the camera as it is at global frame g
    std::string label;                              // label=035: shown by the HUD
    std::vector<std::pair<double, double>> opacityTable;  // 1.3.1 opacityTable=g:o|g:o -- keyed opacity
    double opacityAt(double T) const;
    double actionFrame(double T) const;
};
struct ScheduleHeader {          // an entry "mode=cut,camera=<ident>,hud=1"
    bool cut = false;            // cut view: only what the film shows, mixed like an edit
    std::string camera;          // the camera the viewport looks through (for view=)
    bool hud = false;            // frame / timecode / label in the corner
    double aspect = 0;           // 1.3: render frame aspect (w/h, pixel aspect included);
                                 // pictures fit the camera frame, not the viewport
    std::string zoomcam;         // 1.3.2: Camera Kit Detail Zoom -- the help camera and the camera
    std::string zoommaster;      // it zooms into: pictures are cropped to the same window
    std::string zoomdriver;      // 1.3.3: the Detail Zoom driver -- its "zoom" channel is 0 while the zoom is off
    bool onlyZoom = false;       // 1.3.3 only=zoom: this preview draws only in the zoomed view
};
std::vector<ScheduleEntry> parseSchedule(const std::string& text, ScheduleHeader* header = nullptr);
std::string protoInfo();   // last draw stats (qkdc.protoInfo)

} // namespace qkdc
