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

Design phase. The architecture plan is in [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) and is under review. No plugin code has been written yet.

## Building (planned)

Requirements: Windows 10/11 x64, Visual Studio 2026 (MSVC v145), CMake 4.2 or later.

iPlug2, including the VST3 and CLAP SDKs, is expected in `dependencies/iPlug2`. That folder is not versioned. Build instructions will be added at milestone M0.

## License

VibeReverb is free software, released under the **GNU General Public License v3.0**. See [LICENSE](LICENSE).

iPlug2 is distributed under its own permissive license. The VST3 SDK and the CLAP SDK are distributed under the MIT license. VST is a registered trademark of Steinberg Media Technologies GmbH.
