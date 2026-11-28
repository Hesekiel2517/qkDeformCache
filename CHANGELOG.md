# Changelog

## 1.3.3
- New image fit `fit=stretch` (the whole picture on the camera frame, as
  Modo draws a camera's background image) and `scale=` (size about the
  frame centre, Modo's background-image overscan).
- Header `zoomdriver=<item>`: the Camera Kit's Detail Zoom driver; while
  its `zoom` channel is 0 (zoom switched off) nothing is cropped.
- Header `only=zoom`: this preview item draws only in the view that looks
  through the Detail Zoom help camera (the camera's background image,
  cropped to the zoom window -- Modo itself draws it only for the camera).
- `qkdc.preview` writes the ride's preview item, never such a zoom-only one.

## 1.3.2
- **Detail Zoom (Camera Kit 1.33):** new header keys `zoomcam=<help camera>`
  and `zoommaster=<camera>`. The Camera Kit's Detail Zoom looks through a
  help camera that follows the camera with a smaller film back and a moved
  film offset (a 2D pan / zoom). In the view that looks through it the
  pictures (`image=` entries: backgrounds, finished renders) are cropped to
  the same window of the render frame, so they zoom along with the 3D.
  The view is recognised by its projection (frame width / focal length of
  the help camera, 1 % tolerance); every other view shows the whole frame
  as before. Without the keys nothing changes.
- `qkdc.protoInfo` reports the zoom window and whether this view was cropped.

## 1.3.1
- **Transparent pictures added up:** Modo calls the drawing several times
  per frame into the same buffer (8 calls at one frame in ProdA), so a 50 %
  background looked like 87 %, and the cut view's dissolves were laid on
  several times too. Backgrounds and the dissolve mix are now drawn once
  per frame: they leave a mark in the depth buffer that later calls of the
  same frame respect (a new frame starts with an empty depth buffer).
  Measured: a 50 % background now shows 48.5 %.
- New entry key `opacityTable=g:o|g:o` (master frame : 0..1): keyed opacity,
  linear between the rows, multiplied with `opacity` and the ramps.
- `qkdc.protoInfo` also reports how many times the drawing ran at the
  current frame.

## 1.3.0
- Pictures (`image=` entries) fit the camera's **render frame** instead of
  the whole viewport: header key `aspect=<width/height>` (pixel aspect
  included). `fit=cover` fills the frame and crops, `fit=contain` shows the
  whole picture inside it. Modo shows the frame fitted into the viewport,
  so a background or a render lines up with the 3D whatever the viewport's
  shape. Without `aspect=` nothing changes.

## 1.2.1
- Picture entries take the file of the action frame shown at that moment
  (`offset=` / `times=` as for actions, file = action frame + `imageOffset`):
  finished renders replace live 3D frame-exactly, also held pictures over a
  fly gap. Without offset or times nothing changes.

## 1.2.0
- **Ride preview for the qkCamera Kit** (`qkdc.actionRecord`, `qkdc.preview`):
  whole actions recorded once and drawn from memory at their stages
  (Ride in Viewport, camera kit 1.18).
- **Cut view** (schedule header `mode=cut,camera=<id>,hud=1`): only the
  entries on screen, each drawn on its own into an offscreen buffer and
  mixed like an edit (sum of opacity x picture over the background) --
  a real dissolve, no see-through of overlapping parts.
- Schedule keys: `fadeIn=a:b`, `fadeOut=c:d` (linear opacity ramps),
  `times=g:a|g:a` (global -> action frame table: retime, reverse, freeze;
  held past its ends), `view=g` (draw from the camera as it was at frame g:
  a held picture over a fly gap), `label=035` (HUD), `image=` / `fit=` /
  `layer=` / `opacity=` / `fbo=` (pictures filling or fitting the viewport).
- Between two recorded frames (slow motion) the item matrices are
  interpolated (position and scale linear, rotation slerped).
- HUD: shot number, frame and timecode at the bottom of the viewport.
- `qkdc.protoInfo`: draw time and buffer state in the log.

## 1.1.0
- Changing topology: meshes whose point or polygon count changes over time
  (animated mesh ops, generated geometry) are cached with the polygons of every
  frame and play back in Auto and Fast Viewport mode. The plug-in draws them;
  the rig stays live, so renders are exact.
- Meshes Modo displays subdivided: the plug-in's own drawing falls back to the
  base polygons instead of refusing Fast Viewport.
- Render settings (resolution, frame range ...) no longer mark caches as outdated.
- build_mac.sh installs the binary as a new file, so rebuilding while Modo runs
  no longer invalidates the plug-in's code signature.

## 1.0.0
- First public release.
