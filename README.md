# VibeReverb

**VibeReverb** by **VibeOrgan** is a physically informed algorithmic reverb plugin (VST3 and CLAP, Windows), built with [iPlug2](https://github.com/iPlug2/iPlug2).

It combines:

- **Early reflections** from a 2nd-order image-source model with frequency-dependent wall, ceiling and floor absorption.
- **Late reverb** from a Feedback Delay Network (Householder matrix, adjustable order) whose decay is set on **12 adjustable frequency bands**, with delay modulation and output all-pass diffusion.
- **Rooms** as shoeboxes, free polygons or approximated church shapes, with source and listener placed on a plan view.
- **Microphone arrays** (A/B, XY, ORTF, NOS, Blumlein, Decca tree, surround tree) with adjustable spacing, angle and polar pattern, and **stereo, 5.1, 7.1 and binaural** output.
- **Dry and wet parametric EQs** with free band placement and per-band solo.
- A light, monochrome, tabbed and resizable UI with a 3D decay waterfall.

## Status

Milestone **M1 (late reverb)**: the plug-in builds as VST3, CLAP and a standalone app, and produces a reverb tail from a feedback delay network.

* 4 to 32 delay lines (default 16), Householder or nested Householder matrix, click-free order changes.
* The decay time (RT60) is set on 12 bands whose frequencies can be moved. A least-squares graphic EQ in each line reaches the target within 10 % in every band (2.3 % on average in the tests) at 44.1, 48 and 96 kHz.
* Pre-delay, input diffusion, slow delay modulation, output all-pass filters and stereo width.
* *Decay* tab: RT60 curve editor with band layout and RT60 presets. *Engine* tab: order, matrix, diffusion, modulation and CPU load.
* CPU use at 48 kHz: about 1.6 % of one core for 16 lines and 2.9 % for 32 lines.

The other tabs still show placeholders. Early reflections, rooms and microphones come in the next milestones. The architecture plan is in [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md).

## Building

Requirements: Windows 10/11 x64, Visual Studio 2026 (MSVC v145), CMake 4.2 or later.

iPlug2, including the VST3 and CLAP SDKs, is expected in `dependencies/iPlug2`. That folder is not versioned: copy iPlug2 there (or pass `-DIPLUG2_DIR=<path>`). On first configure, iPlug2's CMake scripts also download Microsoft WIL and the WebView2 SDK into the build folder.

```powershell
cmake --preset vs2026
cmake --build build/vs2026 --config Release --parallel
```

The results are in `build/vs2026/out`: `VibeReverb.vst3`, `VibeReverb.clap` and `VibeReverb.exe` (standalone). To have the build copy the plug-ins into your user plug-in folders (`%LOCALAPPDATA%\Programs\Common\VST3` and `...\CLAP`), use the `vs2026-deploy` preset instead. You can also open `build/vs2026/VibeReverb.sln` in Visual Studio.

### Tests

The DSP unit tests (no iPlug2 dependency) are built with the rest:

```powershell
build/vs2026/tests/Release/VibeReverbTests.exe          # all tests
build/vs2026/tests/Release/VibeReverbTests.exe --bench  # tests + CPU benchmark
```

They check that the network is lossless without its filters, that it stays stable with random settings, the RT60 of every band at 44.1, 48 and 96 kHz, the attenuation filter design and click-free order changes. `ctest -C Release --test-dir build/vs2026` runs them too.

The standalone app starts with its **input muted**, so a microphone cannot feed back into the speakers. Click *Input muted* in the header to enable it.

## Repository layout

| Folder | Content |
|---|---|
| `plugin/` | iPlug2 project: `config.h`, the plug-in class, Windows resources |
| `src/state/` | Parameter table and state versioning |
| `src/dsp/` | Signal processing (no iPlug2 dependency) |
| `src/ui/` | Theme and custom IGraphics controls |
| `tests/` | DSP unit tests and CPU benchmark |
| `docs/` | Architecture plan |

## License

VibeReverb is free software, released under the **GNU General Public License v3.0**. See [LICENSE](LICENSE).

iPlug2 is distributed under its own permissive license. The VST3 SDK and the CLAP SDK are distributed under the MIT license. The Roboto fonts in `plugin/resources/fonts` are distributed under the Apache License 2.0. VST is a registered trademark of Steinberg Media Technologies GmbH.
