# qkDeformCache

A deformer cache for Modo: record a deformed or animated mesh once and play
it back from memory, so heavy rigs scrub and play in real time again.

- Exact: the cache is a regular deformer and delivers the same positions as
  the live rig, so renders get the cached result too.
- Fast: a 200,000-point mesh on a bend + twist rig plays at ~126 fps from
  cache instead of ~8 fps live (Modo 17.1, Apple silicon).
- Auto mode: Modo draws the mesh as usual while the timeline stands still;
  while playing or scrubbing the plug-in draws it itself.
- Background build with a progress bar, scene analysis that finds the meshes
  that slow playback down, one pass over time for many meshes.

Full documentation: `docs/index.html`.

## Requirements

- Modo 17.1 (built against SDK 17.1 build 251515)
- macOS 11 or later, Apple silicon or Intel (universal binary included)
- Windows / Linux: build from source (portable, untested)

## Installation

1. Download `qkDeformCache_1.3.3.lpk` from the [latest release](https://github.com/Hesekiel2517/qkDeformCache/releases/latest).
2. Drag the `.lpk` into the Modo viewport and confirm.
3. Restart Modo.

A **Deform Cache** button then appears in the timeline bar and in the modes
bar.

## Quick start

1. Click **Deform Cache > Analyze Scene** to see which meshes are worth caching,
   or select the meshes yourself.
2. Click **Cache Suggested Meshes** (or **Cache Selection**). The caches build
   in the background and switch on when done.
3. Play. Toggle a cache with the eye icon in the mesh's deformer list.

After rig or animation changes, use **Rebuild All in Background**.

## Build from source

```
LXSDK_PATH=/path/to/LXSDK-251515 ./build_mac.sh
```

or with CMake directly:

```
cmake -S source -B build -DLXSDK_PATH=/path/to/LXSDK-251515
cmake --build build --config Release -j
cmake --install build --config Release   # -> extra/<platform>/qkDeformCache.lx
```

The Modo SDK is available from The Foundry; it is not part of this package.


## License

MIT © 2026 Leonard Billeke. See [LICENSE](LICENSE).
