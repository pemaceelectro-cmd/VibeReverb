# VibeReverb

**VibeReverb** by **VibeOrgan** is a physically informed algorithmic reverb plugin (VST3 and CLAP, Windows), built with [iPlug2](https://github.com/iPlug2/iPlug2).

It combines:

- **Early reflections** from a 2nd-order image-source model with frequency-dependent wall, ceiling and floor absorption.
- **Late reverb** from a Feedback Delay Network (Householder matrix, adjustable order) whose decay is set on **8 adjustable frequency bands**, with delay modulation and output all-pass diffusion.
- **Rooms** as shoeboxes, free polygons or approximated church shapes, with source and listener placed on a plan view.
- **Microphone arrays** (A/B, XY, ORTF, NOS, Blumlein, Decca tree, surround tree) with adjustable spacing, angle and polar pattern, and **stereo, 5.1, 7.1 and binaural** output.
- **Dry and wet parametric EQs** with free band placement and per-band solo.
- A light, monochrome, tabbed and resizable UI with a 3D decay waterfall.

## Status

Milestone **M0 (skeleton)**: the plug-in builds as VST3, CLAP and a standalone app. Audio passes through with input, dry and output gains; the tabbed interface (light theme, navy accent, resizable from 800×600, zoom 50–200 %) shows placeholders for the pages to come. The architecture plan is in [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md).

## Building

Requirements: Windows 10/11 x64, Visual Studio 2026 (MSVC v145), CMake 4.2 or later.

iPlug2, including the VST3 and CLAP SDKs, is expected in `dependencies/iPlug2`. That folder is not versioned: copy iPlug2 there (or pass `-DIPLUG2_DIR=<path>`). On first configure, iPlug2's CMake scripts also download Microsoft WIL and the WebView2 SDK into the build folder.

```powershell
cmake --preset vs2026
cmake --build build/vs2026 --config Release --parallel
```

The results are in `build/vs2026/out`: `VibeReverb.vst3`, `VibeReverb.clap` and `VibeReverb.exe` (standalone). To have the build copy the plug-ins into your user plug-in folders (`%LOCALAPPDATA%\Programs\Common\VST3` and `...\CLAP`), use the `vs2026-deploy` preset instead. You can also open `build/vs2026/VibeReverb.sln` in Visual Studio.

The standalone app starts with its **input muted**, so a microphone cannot feed back into the speakers. Click *Input muted* in the header to enable it.

## Repository layout

| Folder | Content |
|---|---|
| `plugin/` | iPlug2 project: `config.h`, the plug-in class, Windows resources |
| `src/state/` | Parameter table and state versioning |
| `src/dsp/` | Signal processing (no iPlug2 dependency) |
| `src/ui/` | Theme and custom IGraphics controls |
| `docs/` | Architecture plan |

## License

VibeReverb is free software, released under the **GNU General Public License v3.0**. See [LICENSE](LICENSE).

iPlug2 is distributed under its own permissive license. The VST3 SDK and the CLAP SDK are distributed under the MIT license. The Roboto fonts in `plugin/resources/fonts` are distributed under the Apache License 2.0. VST is a registered trademark of Steinberg Media Technologies GmbH.
