# AGENTS.md

Guidance for coding agents (and humans) working on VibeReverb. Keep it current: update this file when the build, the release procedure or a standing rule changes.

## Project

VibeReverb is a spatial reverb plug-in by VibeOrgan (GPL v3): VST3, CLAP and a standalone app for Windows 10/11 x64, built with iPlug2. Current version: **1.6.0** (see `CMakeLists.txt`).

The engine models a room (shoebox or polygon, materials, image sources), an early diffuse field, a late FDN reverb with 12-band frequency-dependent decay, then renders through microphone arrays (stereo, 5.1, 7.1) or a binaural head model. Plan and design decisions: [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md). User-facing description: [docs/USER_GUIDE.md](docs/USER_GUIDE.md). Sources for every technique: [docs/REFERENCES.md](docs/REFERENCES.md).

### Recent history

- **1.3.0** – Early diffuse field (`src/dsp/EarlyDiffuse.*`): a fixed sparse tapped delay line that starts with the direct sound. Tap gains follow the scattered share 1 − (1 − s)ⁿ of the diffuse-field energy after n reflections, with a cos² hand-over to the FDN over about 35 ms; 8 tap groups are decorrelated per channel by Hadamard sign rows. Specular image sources are scaled by (1 − s)^order. New parameters, appended: `kScattering` (%, default 20, Materials tab) and `kDiffuseLevel` (dB, Mix tab).
- **1.4.0** – Separate **Dry** and **Wet** levels replace the 1.0.1 Mix knob. `kDry`/`kWet` take back the old `kMix`/`kUnused1` slots (dB, −70…+6, −70 = off; defaults 0 / −8). State version 4; version 3 states (Mix) are converted to the same gains (`DryWetDbFromMix`).
- **1.4.1** – Microphones tab: both lobes of a figure-8 are drawn alike (rear lobe filled too) with **+** / **−** signs; the room plan draws the rear line in proportion. Drawing only, the sound is unchanged.
- **1.4.2** – Lighter CPU while values move: a settings change recomputes only what it affects (`ReverbEngine::Changes`), the recomputation interval is a time (`kDesignIntervalS`, 256 samples at 48 kHz), and the FDN and reflection-class filter designs run on a worker thread (`src/dsp/DesignWorker.*`, off during offline renders). Same sound; moving the size or positions is still costly (per-sample tap glides).
- **1.5.0** – Third feedback matrix, **Hadamard** (Sylvester at 4, 8, 16, 32 lines, Paley at 12 and 24); a change of matrix cross-fades over 30 ms. State version 5 (`kFdnMatrix` goes from two to three choices; the normalized A/B slot is converted). FDN outputs must stay read from the lines, before the matrix (US 8,345,887, see `docs/PATENTS.md` section 2).
- **1.6.0** – Early/late balance matched to measured real rooms (`docs/ARCHITECTURE.md` §12.1): the late gain compensates the energy spread of the all-passes around the FDN, the early diffuse field also carries the specular orders 3 and up, and the FDN's input has the decay colour of the time before it. No parameter or state change, but sessions sound different (less tail in small rooms).

## Repository layout

```
src/acoustics/   room geometry, polygons, materials, image sources, air absorption
src/dsp/         FDN, early reflections, early diffuse field, EQs, surround, IR analysis
src/spatial/     microphone arrays and head model
src/state/       parameters (Parameters.h), factory presets, undo/redo history
src/ui/          iPlug2 IGraphics controls and views (plan, arrays, graphs, Visualize tab)
plugin/          iPlug2 plug-in class (VibeReverb.cpp/.h), config.h, resources (main.rc, fonts, icon)
tests/           VibeReverbDsp static library + VibeReverbTests (plain C++, no iPlug2)
installer/       Inno Setup script VibeReverb.iss
docs/            ARCHITECTURE, USER_GUIDE, PATENTS, REFERENCES
dependencies/    local, git-ignored: iPlug2 (with VST3 and CLAP SDKs), nlohmann json
```

`dependencies/` is not versioned and must never be committed. iPlug2 there is a plain copy, not a git checkout.

## Standing rules

- **English** for code, comments, UI text, docs, commit messages and release notes, even when the request comes in another language. Comment the code.
- **Patents.** No method covered by an active patent. Every new DSP or modelling method gets an entry in [docs/PATENTS.md](docs/PATENTS.md) (origin, basis for use, patents searched) **before it is merged**. Areas deliberately avoided are listed in its section 3: in particular, the binaural model is Woodworth ITD + Brown-Duda spherical head shadow + optional torso echo only; no HRTF pinna model and no near-field compensation. No velvet-noise decorrelator.
- **Parameters are only ever appended** before `kNumParams` in `src/state/Parameters.h`. Never reorder or remove one; reuse a slot only with a state-version bump and a conversion.
- **State compatibility.** When the state layout or a parameter's meaning changes, increment `kStateVersion` and convert older states in `VibeReverb.cpp` (unserialize). Old sessions must load. A/B slots and undo snapshots store *normalized* values: convert those too.
- **Every number is editable with the keyboard** as well as with a knob or a drag (`ValueField`, click the value to type).
- Changes to parameters must be click-free (smoothing, cross-fades for structural changes).
- Keep `docs/USER_GUIDE.md`, `docs/ARCHITECTURE.md` and `docs/REFERENCES.md` in step with user-visible or DSP changes.

## Build

Requirements: Visual Studio 2026 (MSVC v145, generator "Visual Studio 18 2026"), CMake ≥ 4.2 (4.5.1 installed), iPlug2 in `dependencies/iPlug2`.

```powershell
cmake --preset vs2026
cmake --build build/vs2026 --config Release --parallel
```

Outputs in `build/vs2026/out`: `VibeReverb.vst3`, `VibeReverb.clap`, `VibeReverb.exe`. The `vs2026-deploy` preset also copies the plug-ins to the user plug-in folders.

**Occasional linker conflict:** right after a link, Windows Defender (or a host holding the plug-in) can keep the fresh `.exe`/`.vst3` locked, and the next build fails with **LNK1104** "cannot open file" or **LNK1114** "cannot overwrite the original file". It is not a code error: wait a few seconds and run the build again (close any host or standalone instance that has the plug-in loaded).

## Tests

The DSP tests build with the rest. Run them after every DSP change:

```powershell
build/vs2026/tests/Release/VibeReverbTests.exe                 # all tests
build/vs2026/tests/Release/VibeReverbTests.exe --only=<text>   # tests whose name contains <text>
build/vs2026/tests/Release/VibeReverbTests.exe --bench         # tests + CPU benchmark
```

The tests check, among others, the rendered T30 per band of the factory presets against the room model (within 15 %). Benchmark figures vary with machine load; compare runs made in the same conditions.

## Release procedure

Only when Pierre asks for a release. Feature work goes through a branch and a pull request (squash-merged); the version commit goes on `main`.

1. Bump the version everywhere (one commit, "Version X.Y.Z"):
   - `CMakeLists.txt` (`project(... VERSION X.Y.Z ...)`)
   - `plugin/config.h` (`PLUG_VERSION_HEX 0x000XYYZZ` and `PLUG_VERSION_STR`)
   - `plugin/resources/main.rc` (`FILEVERSION`, `PRODUCTVERSION`, `FileVersion`, `ProductVersion`)
   - `installer/VibeReverb.iss` (`AppVersion`)
   - `README.md` (version line, installer file name) and `docs/USER_GUIDE.md` (title, installer file name)
2. Clean Release build, then run all the tests.
3. Installer: `& "$env:LOCALAPPDATA\Programs\Inno Setup 6\ISCC.exe" installer\VibeReverb.iss` → `build/installer/VibeReverb-X.Y.Z-Setup.exe`.
4. Plug-ins zip from `build/vs2026/out` (the `.vst3` bundle, `.clap` and `.exe`):
   ```powershell
   Compress-Archive -Path build\vs2026\out\VibeReverb.vst3, build\vs2026\out\VibeReverb.clap, build\vs2026\out\VibeReverb.exe -DestinationPath build\installer\VibeReverb-X.Y.Z-plugins.zip -Force
   ```
5. Commit, tag `vX.Y.Z`, push `main` and the tag.
6. `gh release create vX.Y.Z build/installer/VibeReverb-X.Y.Z-Setup.exe build/installer/VibeReverb-X.Y.Z-plugins.zip --title "VibeReverb X.Y.Z" --notes-file <notes.md>`. Notes: a "Changes" list, whether old sessions load, and a "Downloads" list describing both files (see the 1.4.1 release).
