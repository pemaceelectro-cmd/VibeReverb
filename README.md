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

**Version 1.2.0.** The plug-in builds as VST3, CLAP and a standalone app for Windows 10/11 (64-bit).

* **Download:** the installer and the plug-in files are on the [Releases page](https://github.com/pemaceelectro-cmd/VibeReverb/releases).
* **User guide:** [docs/USER_GUIDE.md](docs/USER_GUIDE.md).
* **Patents and third-party code:** [docs/PATENTS.md](docs/PATENTS.md).
* **Techniques and sources:** [docs/REFERENCES.md](docs/REFERENCES.md).

What it does:


* **Room** tab: the room on a plan view, as a shoebox, a free polygon of up to 16 corners, or a church template (basilica with apse, Latin cross, rotunda, with a vault). You can drag the source, the listener, the walls and the polygon's corners, and type every value. Walls hide the reflections they block in an L- or cross-shaped room. The tab also sets the source and listener heights, the stereo source width, the listener direction, and the air temperature and humidity.
* **Materials** tab: walls, ceiling and floor, each from a library of 22 materials or edited per band (12 absorption coefficients). The tab shows the room's RT60 per band (Eyring or Sabine, with ISO 9613-1 air absorption).
* **Microphones** tab: 7 stereo arrays (A/B, XY, ORTF, NOS, Blumlein, Decca tree, Mid-Side) with editable spacing, angle and polar pattern, drawn from above with their patterns.
* **Output formats**: stereo, **5.1 and 7.1** (a surround tree: Decca tree in front, cardioids at the back, a side pair in 7.1, optional LFE) and **binaural** for headphones (spherical head after Brown and Duda, with an optional torso echo and optional pinna echoes). Put the plug-in on a 5.1 or 7.1 track in your host to hear every channel; on a narrower track the output is folded down (ITU-R BS.775) and a warning is shown. In CLAP hosts the 6- and 8-channel ports carry no surround type (an iPlug2 limitation), so prefer the VST3 for surround. The standalone app is stereo.
* **Spatialized dry signal**: the direct sound reaches each capsule with its own delay and pattern gain. At 0 % *Spatialization* it has no added latency and stays at input level; at 100 % it has the room's real distance delay and level. *Raw input* is available for classic insert use.
* **Early reflections**: image sources up to order 2 (24 per source), filtered by the materials and the air, picked up by every capsule of the array.
* **Late reverb**: a feedback delay network of 4 to 32 lines, with one decorrelated output per capsule mixed to the coherence of the chosen array. Its delays, level and start time follow the room. Its decay is set on 12 movable bands, in *Physical* (from the room), *Manual* (drawn) or *Hybrid* (room × trim) mode.
* **Equalizer** tab: two 12-band parametric equalizers, one on the dry path and one on the reverb. The band types are bell, shelves, high-pass and low-pass (12 to 48 dB/oct), notch, band-pass and tilt. You edit them on a graph with a live spectrum analyzer: double-click to add a band, drag it, use the wheel for Q, right-click for the type. Alt+click or *Solo* lets you hear a single band's region.
* **Mix** tab: one *Mix* knob for the dry/reverb balance (constant power), early and late levels, pre-delay, spatialization and width. It also has the dry signal options; *Direct sound in wet* sends the spatialized direct sound through the reverb path. A peak meter per output channel shows every channel of the format.
* Every change is click-free (all values smoothed, structural changes crossfaded), and this is checked by tests.
* Every value can be typed with the keyboard: click a number.
* **Undo/redo** (Ctrl+Z, Ctrl+Y, 50 steps) and **A/B comparison** in the header, with previous/next preset buttons. The A/B slots are saved with the session.
* **Presets** menu in the header: 30 presets, from 10 spaces (Room, Studio, Stage, Chamber hall, Hall, Church, Cathedral, Basilica, Baroque church, Rotunda), each in a Neutral, Warm or Bright version. The spaces are based on published data (for example Wigmore Hall, the Vienna Musikverein, the Roman basilicas and the Pantheon), and their decay is measured on the rendered reverb in the tests. A preset sets the room, materials, positions, pre-delay and decay; it keeps the levels and engine settings.
* **Visualize** tab: a 3D waterfall of the reverb's impulse response (drag to turn it, wheel to zoom), and the energy decay curve of each band with the measured T30, T20 and EDT next to the target. It is computed in the background, never on the audio thread.
* CPU use at 48 kHz with 16 lines: about 2.9 % of one core in stereo, 4.4 % in 5.1, 5.8 % in 7.1 and 3.9 % in binaural.

The architecture plan is in [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md).

## Building

Requirements: Windows 10/11 x64, Visual Studio 2026 (MSVC v145), CMake 4.2 or later.

iPlug2, including the VST3 and CLAP SDKs, is expected in `dependencies/iPlug2`. That folder is not versioned: copy iPlug2 there (or pass `-DIPLUG2_DIR=<path>`). On first configure, iPlug2's CMake scripts also download Microsoft WIL and the WebView2 SDK into the build folder.

```powershell
cmake --preset vs2026
cmake --build build/vs2026 --config Release --parallel
```

The results are in `build/vs2026/out`: `VibeReverb.vst3`, `VibeReverb.clap` and `VibeReverb.exe` (standalone). To have the build copy the plug-ins into your user plug-in folders (`%LOCALAPPDATA%\Programs\Common\VST3` and `...\CLAP`), use the `vs2026-deploy` preset instead. You can also open `build/vs2026/VibeReverb.sln` in Visual Studio.

### Installer

The Windows installer is built with [Inno Setup 6](https://jrsoftware.org/isinfo.php) from `installer/VibeReverb.iss`, after a Release build:

```powershell
& "$env:LOCALAPPDATA\Programs\Inno Setup 6\ISCC.exe" installer\VibeReverb.iss
```

(or `C:\Program Files (x86)\Inno Setup 6\ISCC.exe`, depending on how Inno Setup was installed). The result is `build/installer/VibeReverb-1.2.0-Setup.exe`.

### Tests

The DSP unit tests (no iPlug2 dependency) are built with the rest:

```powershell
build/vs2026/tests/Release/VibeReverbTests.exe          # all tests
build/vs2026/tests/Release/VibeReverbTests.exe --bench  # tests + CPU benchmark
```

They check that the network is lossless without its filters, that it stays stable with random settings, the RT60 of every band at 44.1, 48 and 96 kHz, the attenuation and reflection filter designs, click-free order changes, air absorption, the Sabine and Eyring formulas, the image sources, the arrival time of the first reflection and the level of the late reverb. `--envelope` prints the energy envelope around the early/late transition. `ctest -C Release --test-dir build/vs2026` runs them too.

The *Bypass* button in the header (an automatable parameter) lets the input through unprocessed, with a short fade so there is no click. The reverb keeps running underneath, so its tail is there again as soon as the bypass is switched off.

## Repository layout

| Folder | Content |
|---|---|
| `plugin/` | iPlug2 project: `config.h`, the plug-in class, Windows resources |
| `src/state/` | Parameter table and state versioning |
| `src/acoustics/` | Room geometry, materials, air absorption, image sources (no iPlug2 dependency) |
| `src/dsp/` | Signal processing (no iPlug2 dependency) |
| `src/spatial/` | Microphone capsules, arrays and diffuse-field coherence (no iPlug2 dependency) |
| `src/ui/` | Theme and custom IGraphics controls |
| `tests/` | DSP unit tests and CPU benchmark |
| `docs/` | Architecture plan |

## License

VibeReverb is free software, released under the **GNU General Public License v3.0**. See [LICENSE](LICENSE).

iPlug2 is distributed under its own permissive license. The VST3 SDK and the CLAP SDK are distributed under the MIT license. The Roboto fonts in `plugin/resources/fonts` are distributed under the Apache License 2.0. VST is a registered trademark of Steinberg Media Technologies GmbH.
