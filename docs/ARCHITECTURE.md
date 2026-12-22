# VibeReverb — Architecture Plan

**Plugin:** VibeReverb · **Manufacturer:** VibeOrgan · **License:** GPL v3
**Formats:** VST3, CLAP (plus a Standalone APP target for debugging) · **Platform:** Windows x64
**Toolchain:** Visual Studio 2026 (MSVC v145), CMake ≥ 4.2 (generator `Visual Studio 18 2026`), iPlug2 with the NanoVG backend
**Status:** draft for review. No plugin code is written until this plan is approved.

---

## 1. Goals

VibeReverb is a physically informed algorithmic reverb. It simulates a room from its geometry and its materials, and it keeps every acoustic quantity editable by hand.

1. Early reflections come from a **2nd-order image-source model**. Each reflection is filtered by the frequency-dependent absorption of the surfaces it hits.
2. The late reverb is a **Feedback Delay Network (FDN)** with a **Householder** feedback matrix. The order is adjustable from 4 to 32 lines.
3. The decay is **frequency dependent on 12 bands with adjustable frequencies**, chosen from band-layout presets or edited freely, with an approximate RT60 computed for each band. An attenuation equalizer inside the loop of each delay line produces a target RT60 per band.
4. Delay lines are **modulated** to avoid metallic ringing. Each output channel goes through an **all-pass diffuser**.
5. A **single listening point** carries a **microphone array**: A/B, XY, ORTF, NOS, Blumlein, Decca tree, surround tree. Spacing, angle and polar pattern are adjustable. The plugin outputs **stereo, 5.1, 7.1 or binaural**. Binaural uses a documented public-domain algorithmic head model.
6. Source and listener sit on one plan view. Both have a height. The listener has an orientation.
7. The **dry and wet signals each have a parametric equalizer**. Bands can be added anywhere, with bell, shelf, high-pass and low-pass types, and any single band can be soloed.
8. Every parameter is **automatable and click-free**.
9. The UI is light and monochrome with a **navy blue accent**, tabbed and resizable. It is usable at 800×600. It shows a **3D waterfall** of the decay and a **plan view** of the room.
10. **CPU use stays low** at 44.1, 48 and 96 kHz and above.
11. **Freedom to operate.** The plugin uses only published methods whose patents have expired or that were never patented (see §13).

Out of scope for v1: freeze, gate, ducking, macOS, AU/AAX, convolution, pinna (HRTF) modelling, multiple listeners.

---

## 2. Repository layout

```
VibeReverb/
├── LICENSE                     GPL v3
├── README.md
├── .gitignore
├── CMakeLists.txt              top level: plugin + tests
├── CMakePresets.json           "win-vs2026" preset (Visual Studio 18 2026, x64)
├── docs/
│   ├── ARCHITECTURE.md         this document
│   ├── DSP.md                  equations and references (written during M1–M6)
│   └── PATENTS.md              detailed freedom-to-operate notes (§13 grows into this)
├── dependencies/               NOT versioned (see below)
│   └── iPlug2/                 local copy of iPlug2 with VST3_SDK and CLAP_SDK
├── plugin/                     iPlug2 project: config.h, VibeReverb.h/.cpp, resources/
├── src/
│   ├── dsp/                    pure C++17, no iPlug2 dependency, unit tested
│   ├── acoustics/              room geometry, materials, Sabine/Eyring, image sources
│   ├── spatial/                mic arrays, polar patterns, head model, output formats
│   ├── state/                  parameter table, presets, undo/redo, A/B
│   └── ui/                     IGraphics controls: plan view, waterfall, EQ graph, meters
├── presets/                    factory presets as JSON
└── tests/                      doctest unit tests + offline render tools
```

**Dependencies.** iPlug2 sits in `dependencies/iPlug2`, with `IPLUG2_DIR` pointing to it. The copy on the PC is not a git checkout. It already contains `VST3_SDK` (MIT since 2026), `CLAP_SDK` and `CLAP_HELPERS` (MIT). The `dependencies/` folder is git-ignored. The repository README records the exact iPlug2 revision so that a fresh clone can rebuild (decided: local copy, no submodule). `nlohmann/json` (MIT), already present in `dependencies/json`, is used for presets. All of these licenses are compatible with GPL v3.

**Separation rule.** Everything in `src/dsp`, `src/acoustics` and `src/spatial` builds without iPlug2. It is tested by `tests/` and can be rendered offline by a command-line tool. The plugin layer only maps parameters to engine settings.

---

## 3. Signal flow

```
 input (mono or stereo)
   │
   ├─► DIRECT path: mic array / head model ─► Dry EQ ─► dry gain ──────┐
   │      (spatialized dry, see below)                                 │
   ▼                                                                   │
 input gain ─► Pre-delay ─┬─► EARLY: image-source taps ─► reflection   │
                          │        filters ─► mic array / head model ──┤
                          │                                       (wet bus, N_out ch)
                          └─► input diffusion (all-pass) ─► LATE: FDN  │
                                   ─► output matrix ─► output all-pass │
                                   ─► mic-array coherence shaping ─────┤
                                                                       ▼
                          early/late balance ─► Wet EQ ─► width ─► wet gain ─► Σ ─► out
```

* **Source.** A mono input is one point source. A stereo input is two point sources (L and R), each with a position on the plan, set by a source width parameter. Each source has its own image sources. The FDN is shared and is fed by both sources, with different input gain vectors.
* **Pre-delay** is a separate delay of 0–500 ms. It is added on top of the geometric direct-to-first-reflection gap. An option sets the gap to zero.
* **Early/late crossover in time.** The late FDN is injected with a delay equal to the arrival time of the last order-2 reflection. A short crossfade window (the *mixing time*, auto or manual) hides the seam.
* **Spatialized dry signal (decided).** The dry path is the **direct sound rendered through the same mic array or head model** as the reverb. Each capsule (or ear) receives the source with its own propagation delay and its own polar-pattern gain at the arrival angle, so the dry signal is placed consistently with the room in every output format (stereo, 5.1, 7.1, binaural).
* **Spatialization amount (0–100 %, automatable).** This one control sets how much of the *absolute* propagation is kept, for the dry **and** the wet paths together:
  * **0 % (default): normalized.** The common propagation delay (source to nearest capsule) and the common 1/r loss are removed. The dry signal comes out with no added latency and at input level. Only the *differences* between capsules (time and level) remain, which still place the source.
  * **100 %: fully spatialized.** The real propagation delay and 1/r distance loss are applied, as a microphone in the room would record them.
  * In between, the common delay and the common gain are interpolated.
  * **The reverb follows this setting.** The same common delay and gain offset are applied to the early reflections and to the late tail, so the timing and level relations between direct sound, reflections and tail are always physically correct. At 0 % the whole room response is shifted earlier by the direct-path delay; at 100 % it arrives at its true time and level.
  * Changes glide (rate-limited delay change, ramped gain), so the control is click-free and automatable.
* **Dry bypass** (option) passes the raw input, upmixed to the output format, for classic insert use.
* **Wet signal.** The wet path contains early reflections and the late reverb only. It does **not** contain the direct sound by default, since the direct sound is carried by the spatialized dry path. An option (*Include direct path in wet*) adds it to the wet signal for 100%-wet use on an aux send.

---

## 4. Room model (`src/acoustics`)

### 4.1 Geometry

| Shape | Description | Early-reflection method |
|---|---|---|
| **Shoebox** (default) | Width × Length × Height, in metres | Exact image-source method (Allen & Berry 1979) |
| **Free polygon** | 3 to 16 vertices on the plan, vertical walls, flat ceiling at height H | Image sources mirrored across each wall segment, with a visibility test (Borish 1984) |
| **Church templates** | Parametric polygons: basilica (nave + aisles), Latin cross (nave + transept + apse), rotunda (polygonal approximation of a circle). The vault is described by springing height and crown height | Polygon method. The vault is approximated by a flat ceiling at the *equivalent height* (volume ÷ floor area). The real vault volume and surface still drive the late reverb |

The geometry module computes **volume V, surface areas per surface class (walls, ceiling, floor), floor area and mean free path 4V/S**. Both the late reverb and the delay-length design use these.

Non-convex polygons (cross shapes) use a 2D segment-visibility test for each order-1 and order-2 image. The cost is bounded: at most 16 walls give 16 + 16×15 = 256 candidate horizontal images. They are evaluated off the audio thread, and only valid images are kept, with a cap of 64 taps per source.

### 4.2 Materials and absorption

* **Three surface classes**, as specified: *Walls* (one setting for all walls), *Ceiling*, *Floor*.
* Each class has **12 absorption coefficients**, one per decay band (§5.3). They can be chosen from a material library (concrete, brick, plaster, wood panel, glass, carpet, curtain, audience, stone, acoustic tile, etc.) or edited per band. A library material is defined at octave centres from 125 Hz to 4 kHz and is interpolated (and extrapolated at the ends) in log-frequency to the 12 user band frequencies.
* The library values are compiled from openly published tables, and each entry cites its source in `presets/materials.json`. Numeric measurement data is factual. Each source is still checked before inclusion.
* **Air absorption** follows ISO 9613-1, with temperature and humidity parameters. It applies to both the image-source path lengths and the late decay.

### 4.3 RT60 per band

Three **decay modes**:

1. **Physical.** RT60 per band comes from the Eyring formula (Sabine as an option) with air absorption:
   `T60(f) = 0.161·V / ( −S·ln(1 − ᾱ(f)) + 4·m(f)·V )`
2. **Manual.** Twelve RT60 values in seconds are set directly. **RT60 presets** (e.g. *Flat*, *Warm hall*, *Bright chamber*, *Stone church*) fill the 12 values in one click.
3. **Hybrid.** The physical RT60 is multiplied by a per-band trim (0.25× to 4×) plus a global *Decay* multiplier.

The plan view shows the resulting RT60 curve live. The Decay tab shows the curve too.

### 4.4 Image-source early reflections

* **Shoebox, order ≤ 2.** Per source there are 1 direct path (optional), 6 first-order images and 18 second-order images, so 25 paths.
* For each image the module computes the **arrival time** (fractional delay), the **1/r spreading gain**, the **arrival direction** (azimuth and elevation relative to the listener orientation), and the **list of surfaces hit**.
* **Reflection filter classes.** An order-2 path hits one of 8 surface combinations: ∅, W, C, F, WW, WC, WF, CF. Each class has one filter whose magnitude is the product of the reflection coefficients √(1−α) per band, fitted by a low-order (4-biquad) version of the graphic EQ design of §5.3, which is enough for the gentle curves of single reflections. Images are summed into **one multi-tap delay per class and per output channel**, then filtered once per class. The cost is 8 filters per output channel, whatever the number of images.
* **Smoothness.** When the room, the source or the listener moves, the tap delays glide (rate-limited, ≤ 1 sample/sample) and gains are ramped. A large jump crossfades between two tap sets over 30 ms.
* Surface scattering, which the pure image-source model lacks, is rendered by the **early diffuse field** of §5.7 (1.3), not by blurring each tap. With a scattering coefficient *s*, each image keeps the specular share (1 − *s*)ⁿ of its energy (n = its order); the rest goes to the diffuse field.

### 4.5 Source orientation and directivity (1.2)

* The source has a **heading** on the plan (*Source angle*, 0° = facing the back of the room, positive = clockwise seen from above, like the listener) and a **directivity** from 0 % (omni) to 100 % (cardioid). The pattern is the first-order one of the microphones, `g(θ) = p + (1 − p)·cos θ` with `p = 1 − directivity / 2`, equal to 1 on the axis.
* **Direct path and image sources.** Each path is weighted by the source's gain in the direction it leaves the source. For an image, the source's heading is mirrored by the same surfaces as its position (`ImageSource::facing`: per-axis sign flips in a shoebox, the linear part of each wall mirror on a polygon plan, a vertical flip for one ceiling or floor bounce). Since mirrors are orthogonal, the gain seen from the image towards the listener is exactly the gain along the first leg of the real reflected path. Binaural head taps use the same gains.
* **Late reverb.** The diffuse field is fed by the source's total power: a pattern with unit on-axis gain radiates `p² + (1 − p)²/3` of an omni's power (1/3 for a cardioid), so the late level is scaled by its square root (Hopkins & Stryker). Turning a directional source away from the listener therefore lowers the direct sound and the reflections behind the listener, while the tail level stays the same.
* **Normalized mode** (*Spatialization* below 100 %) ignores the directivity when it sets the common gain: it normalizes as for an omni source, so a source turned away gets quieter instead of the whole reverb being raised to compensate.
* **Stereo source.** The left and right sources stay across the source's heading (left and right as seen from the audience) and turn with it.
* The pattern is **broadband**, the same at every frequency. Real instruments are more directive at high frequencies; a frequency-dependent pattern would need a second read of each tap (split source signal) and is left for later.
* Changes go through the usual tap gain ramps and the smoothed late gain: rotating or automating the source does not click.

---

## 5. Late reverb: FDN (`src/dsp/fdn`)

### 5.1 Structure

```
x_in ─► b (input gains) ─►(+)─► z^{-m_i} ─► H_i(z) attenuation EQ ─┬─► c (output gains) ─► y
                           ▲                                        │
                           └──────────── A (Householder) ◄──────────┘
```

* **Order N ∈ {4, 8, 12, 16, 24, 32}** is an *Engine → Quality* parameter. The default is 16, and the CPU table in §11 guides the choice.
* **Feedback matrix: Householder**, `A = I − (2/N)·1·1ᵀ`. It is orthogonal (lossless), and applying it costs O(N): one sum and one scaled subtraction. For N ≥ 16, a single Householder matrix leaves a large diagonal (1 − 2/N), which mixes slowly. The *Matrix* setting therefore offers:
  * `Householder` (plain, as requested)
  * `Nested Householder` (default for N ≥ 16): the Kronecker product of small Householder matrices, e.g. H₄ ⊗ H₄. It is still orthogonal and costs O(N·log N), but it mixes much faster (Jot 1992).
  * `Hadamard` (since 1.5): every entry is ±1/√N, the most even mixing at any order (§15).
* **Delay lengths** are derived from the room: mutually prime lengths spread around the mean free path, between 0.5× and 2× of it, with a minimum of about 3 ms. They are scaled by the *Size* parameter and computed in samples for the current sample rate.

### 5.2 Delay-length changes without clicks

A change to room size or delay length never jumps. Each delay line has a **read pointer that glides** toward its new length at a bounded rate. This gives a smooth, slight Doppler effect, which is acceptable in a reverb tail. For large changes, preset loads, and changes of the FDN order, the engine runs a **second FDN instance** and **crossfades** between the two over 50–150 ms. Memory for the maximum order and maximum delays is pre-allocated, so the audio thread never allocates.

### 5.3 Frequency-dependent decay on 12 bands

* **12 bands with adjustable centre frequencies.** The default layout is 2/3-octave spacing: 63, 100, 160, 250, 400, 630, 1k, 1.6k, 2.5k, 4k, 6.3k and 10k Hz. Band 1 is a low shelf, bands 2–11 are peaking filters and band 12 is a high shelf.
* **Band-layout presets:** *2/3-octave* (default), *Octave-weighted low end* (more resolution below 500 Hz, for large rooms), *Octave-weighted high end* (more resolution above 2 kHz, for bright rooms). Any band frequency can then be moved by hand. Bands stay ordered and at least 1/3 octave apart.
* **Approximate RT60 per band.** In *Physical* and *Hybrid* modes, the RT60 of each of the 12 bands is computed with Eyring (or Sabine) plus air absorption, from the interpolated material coefficients (§4.3). This is an approximation: it assumes a diffuse field and ignores room shape beyond V and S. The *Measured T30* display of §9.3 shows the actual result.
* The band count is a single compile-time constant (`kNumDecayBands = 12`), so it can be changed later without touching the rest of the code.
* For delay line *i* of length *m_i* samples, the target gain per band in dB is
  `G_i(f_k) = −60 · m_i / (fs · T60(f_k))`
* `H_i(z)` is a **cascade of 12 biquads** (a graphic equalizer). Its gains come from the target dB values through the interaction-matrix least-squares design of *Välimäki & Liski 2017 / Prawda, Schlecht & Välimäki 2019*. That design accounts for the overlap of neighbouring bands and keeps the error under about 1 dB.
* The **coefficients are computed off the audio thread** when T60 or the band frequencies change. They are swapped in atomically and interpolated per block.
* **Stability guard.** Every band gain is clamped so that |H_i| < 1 at all frequencies. Since A is orthogonal, the loop is stable.
* **Tone correction.** An optional output EQ `T(z)` equalizes the initial spectral colour of the tail (Jot's tonal correction). The early/late spectral balance is then set by the materials and not by the loop filters.

### 5.4 Modulation

* A slow **sine or random LFO** (0.1–2 Hz, depth 0–1 ms) is applied to a subset of the delay lines, with a different phase per line. The *Modulation depth* and *Modulation rate* parameters control it.
* Modulated reads inside the feedback loop use **first-order all-pass interpolation** (Dattorro 1997). It has a flat magnitude response, so it adds no loss to the loop. In the M1 tests, cubic Lagrange interpolation shortened the decay by about 35 % at 10 kHz, because its low-pass loss is applied on every trip round the loop. All-pass interpolation produces small transients when the read position moves fast. Here the modulation is slow (below 2 Hz, at most 2 ms deep) and size changes glide at no more than 1/16 sample per sample, so these transients stay inaudible. Cubic Lagrange interpolation is kept for the pre-delay, which is outside the loop.

### 5.5 Diffusion and output all-pass

* **Input diffusion.** Four Schroeder all-passes in series before the FDN build echo density quickly. *Diffusion* sets their gain.
* **Output all-pass.** Each output channel has its own series of 2–3 all-passes, with different, mutually prime delays. They decorrelate the channels and smooth the start of the tail, as requested.

### 5.6 Output matrix and channel coherence

The FDN has N line outputs. Each output channel *j* takes a different **orthogonal output vector** cⱼ, built from columns of a Hadamard matrix, so the channels are mutually decorrelated. The mic array (§6) then sets the **target inter-channel coherence** of the late field. Two channels are mixed as `y_L' = a·y_L + b·y_R` with (a, b) chosen per frequency region by a 2-band crossover: spaced omnis are coherent at low frequencies and decorrelated at high frequencies, while coincident cardioids are partially coherent across the whole range. The *Width* control scales the side component afterwards.

### 5.7 Early diffuse field (1.3)

The image sources stop at order 2, and the FDN starts around the median order-2 arrival. Between the direct sound and the tail, real rooms are also filled by **scattered energy** (at each reflection a share *s*, the scattering coefficient, *Scattering* on the Materials tab, leaves in random directions; Kuttruff; ISO 17497-1) and by the **specular reflections of order 3 and up**. The field renders both: whatever the images leave out of the energy of the room.

* **Envelope** (energy per sample, physical time *t*, `src/dsp/EarlyDiffuse.h`):
  `E(t) = E₀ · e^(−13.8 t / T_mid) · [1 − Σₖ₌₀..₂ Pₖ(n) (1 − s)ᵏ] · W(t)`, with `Pₖ(n) = e⁻ⁿ nᵏ / k!` and `n(t) = t · c / l_mean`.
  Pₖ is the share of the paths that have met k surfaces at time t after the emission, taken as Poisson-distributed around the mean n; the sum is the specular energy of the direct sound and of orders 1 and 2, which the image sources render. E₀ = 4πc / (V·fs) × source power × common gain², the same calibration as the late reverb (§3). The higher specular orders come in over the first 5 % of *s*, so that 0 % still turns the field off without a jump. Until 1.5.0 only the scattered share, 1 − (1 − s)ⁿ, was rendered: 2 to 4 dB of the energy between 10 and 60 ms was missing (§12.1).
* **Hand-over.** W(t) is a cos² fade that starts when the FDN's first output arrives (late delay + shortest line) and lasts 35 ms + ¼ (longest − shortest line). It mirrors the measured build-up of the tail's energy, so the sum neither dips nor bumps (test: within −1.5/+2 dB of the levels around it, three room sizes).
* **Rendering.** A sparse tapped delay line (Schroeder 1962, Moorer 1979) with fixed taps: random spacing from 0.4 ms growing by 0.6 % of the tap time, random signs, left and right sources alternately. A tap of local spacing D gets the amplitude √(2·E(t)·D). The taps never move: only their gains change, smoothed (60 ms) and ramped per chunk, so every parameter is click-free.
* **Channels.** One tap set for all channels: the taps are dealt into 8 groups, and late channel *k* sums the groups with the signs of row *k* of a Sylvester–Hadamard matrix. The channels are mutually uncorrelated at full density for the cost of one set; they join the FDN outputs before the output all-passes, so the array gives them the same coherence as the tail (§5.6).
* **Spectrum.** The field at time *t* has the spectrum e^(−6.9 t / T60(f)). One 12-band cascade per input, from the FDN's attenuation design taken at the envelope's energy centroid, gives it that colour relative to the mid-band decay already in the tap gains. Filter and taps are linear and time-invariant, so the filter runs before the taps.
* **Controls.** *Scattering* (0–100 %, default 20 %; 0 turns the field off) and *Diffuse* (level, dB, Mix tab). Both are automatable.
* **Cost.** About 150 taps in a medium room, whatever the output format; on the development PC the field alone takes about 0.5 to 0.8 % of one core (`VibeReverbTests --bench`).

---

## 6. Listener, microphone arrays and output formats (`src/spatial`)

### 6.1 Listening point

There is a single listener with **X, Y, height Z, and yaw orientation**. A source has X, Y, Z, with a width for stereo sources. Both are dragged on the plan view. Height is edited in a side field or with the mouse wheel. Placement is clamped inside the room polygon.

### 6.2 Polar patterns

A first-order pattern has the form `g(θ) = p + (1 − p)·cos θ`:

| Pattern | p |
|---|---|
| Omni | 1.0 |
| Wide cardioid | 0.7 |
| Cardioid | 0.5 |
| Supercardioid | 0.37 |
| Hypercardioid | 0.25 |
| Figure-8 | 0.0 |

A *continuous* option exposes p directly. An optional high-frequency narrowing of omnis is available (a one-pole shelf with angle-dependent gain).

### 6.3 Arrays

| Format | Arrays (defaults, all editable: spacing, angle, pattern) |
|---|---|
| Stereo | A/B (spacing 0–3 m), XY (90°), ORTF (17 cm, 110°), NOS (30 cm, 90°), Blumlein (fig-8, 90°), Decca tree (L/R 2 m, C 1.5 m forward, C feeds L/R at −3 dB), Mid-Side (decoded) |
| 5.1 | **Surround tree**: Decca tree of omnis in front (L/R 2 m apart, C 1.5 m forward) plus a rear pair 2.4 m apart, 3 m behind, facing the back corners (±150°), cardioid by default. LFE = low-passed mean of the main channels (Linkwitz-Riley 24 dB/oct, 120 Hz), level adjustable, off by default |
| 7.1 | Surround tree plus a side pair (Lss/Rss, 3.2 m apart, half-way back, facing ±90°); channel order L R C LFE Lrs Rrs Lss Rss (the VST3 7.1 layout) |
| Binaural | Head model (§6.4) |

**Early reflections.** Each capsule receives each image with its **own delay** (from the capsule position) and its **own gain** (from the pattern at the arrival angle). Capsules share the per-class reflection filters, which are applied after the per-capsule tap sums.

**Late field.** Each capsule gets one decorrelated FDN output (§5.6). Its level is scaled by the capsule's **diffuse-field sensitivity** (√(p² + (1−p)²/3)). Coherence between capsules follows the array geometry.

**Output format selection.** The output format (Stereo / 5.1 / 7.1 / Binaural) is a **user parameter**. It is not inferred from the host track, as requested. The plugin declares channel I/O `1-2 2-2 1-6 2-6 1-8 2-8 6-6 8-8` (a 5.1 or 7.1 input is down-mixed to a stereo source). If the host bus has fewer channels than the chosen format, the plugin folds down with ITU-R BS.775 coefficients (7.1 → 5.1: rear and side pairs at −3 dB each; 5.1 → 2.0: C and surrounds at −3 dB, LFE left out) and shows a warning on the Microphones and Mix tabs (the header has no room left at 800 px). The standalone app stays stereo: surround formats fold down there.

### 6.4 Binaural head model (public-domain building blocks)

* **ITD.** Woodworth's spherical-head formula (1938): `τ(θ) = (a/c)·(θ + sin θ)`, with head radius *a* (default 8.75 cm, adjustable).
* **ILD and head shadow.** The one-pole/one-zero spherical head-shadow filter published by Brown & Duda (1998), using only the spherical-head part. It approximates Rayleigh's rigid-sphere solution.
* **Shoulder/torso echo** (optional, on by default). A single delayed and low-passed reflection whose delay depends on elevation: delay 2h·sin φ with h = 0.17 m × (a / 8.75 cm), gain 0.35·sin φ for sources above the ears (φ > 0), fed to the low-passed part of the ear. This is our own simple geometric approximation, not the Brown & Duda torso model.
* **Pinna model (optional, off by default): multi-echo model.** The pinna is simulated by a small number of short echoes (5 by default) added to the direct ear signal, following the reflection model of Batteau (1967) as parametrized by Brown & Duda (1998). Each echo *n* has a fixed reflection coefficient ρₙ and a delay `τₙ(θ, φ) = Aₙ·cos(θ/2)·sin(Dₙ·(90° − φ)) + Bₙ` (θ azimuth, φ elevation), read with fractional delays. These echoes create elevation-dependent spectral notches, which are the main elevation cue. A *Pinna size* parameter scales all delays (and so all notch frequencies), and a *Pinna amount* parameter sets the echo level. Cost: 5 taps per ear per image, so it is applied to the direct path and the first-order images only.
* **Not included (deliberately):** any **front/back asymmetry filter or 'tilt factor'**, any **notch-frequency tracks fitted to measured HRTFs** (polynomial notch contours), any **near-field compensation**, and any ray-traced or non-spherical head geometry (see [PATENTS.md](PATENTS.md), section 2).
* **Implementation (M6).** Each ear is two "capsules" at the centre of the head, delayed by the Woodworth path offset (ears at ±100°): a low part with gain 1 and a high part with gain α(θ) = 1.05 + 0.95·cos(θ/150° · 180°). Since the head-shadow filter H = LP + α·HP is linear in α, the ear output is high + LP(low − high), with a one-pole LP at 2c/a: one filter per ear for every image. Pinna echoes use the published Table I (ρ = 0.5, −1, 0.5, −0.25, 0.25; A = 1, 5, 5, 5, 5; B = 2, 4, 7, 11, 13; D = 1, 0.5, 0.5, 0.5, 0.5; delays in samples at 44.1 kHz, rescaled to the sample rate), azimuth folded to the front half.
* **Late reverb in binaural.** Two decorrelated FDN outputs, one per ear (both parts of an ear share it). Their coherence follows the diffuse-field coherence of two capsules at the ear positions (sin(kd)/kd), not yet the rigid-sphere curve; the frequency-dependent mix (high coherence below ~400 Hz, low above ~1.5 kHz) is left for later.

---

## 7. Equalizers (`src/dsp/eq`)

* There are two EQs, **Dry EQ** and **Wet EQ**, each with **12 band slots**. iPlug2 needs a fixed parameter count, so "adding a band" means enabling a free slot. Double-clicking anywhere on the graph enables the next free slot at that frequency and gain. Unused slots cost no CPU.
* Each band has these parameters: *On*, *Type*, *Frequency*, *Gain*, *Q*, *Slope* (filter types only).
* **Types:** bell, low shelf, high shelf, high-pass and low-pass (12/24/36/48 dB/oct as cascaded Butterworth biquads), notch, band-pass, tilt.
* **Coefficients.** RBJ "Audio EQ Cookbook" formulas, which are freely published. Bell and shelf bands use bilinear frequency warping compensation near Nyquist, so curves look the same at 44.1 kHz and 96 kHz.
* **Solo / listen.** Alt-click (or the headphone icon) on a band routes that EQ's output through a band-pass centred on the band, matched to its Q, so only that region is heard. For a HP or LP band, the region it removes is heard instead. Solo state is a UI-only action. It is not saved and not automatable, so a session never opens soloed.
* **Display.** The graph shows the response curve of each band, the summed curve, and a real-time analyzer (pre/post, FFT computed on the UI thread from an `ISender` stream).
* **Topology.** Biquads are realized in Transposed Direct Form II. Coefficients are smoothed per sample when a frequency or gain is moving. When a band type changes, the old and new filters are crossfaded.

---

## 8. Parameters, automation and smoothing (`src/state`)

### 8.1 Parameter groups (all automatable)

| Group | Parameters (approximate count) |
|---|---|
| Global | Dry and Wet levels (one Mix knob from 1.0.1 to 1.3), Early/Late balance, Pre-delay, Input gain, Output gain, Mix lock, Spatialization amount, Dry bypass, Include direct path in wet (≈ 10) |
| Room | Shape, Width, Length, Height, Size scale, polygon vertices (16 × X, Y), church template parameters, Temperature, Humidity (≈ 45) |
| Positions | Source X/Y/Z/Width, Source angle and directivity (1.2), Listener X/Y/Z/Yaw (10) |
| Materials | Wall / Ceiling / Floor material and 12 absorption values each, Early diffusion (≈ 40) |
| Decay | Decay mode, Global decay multiplier, band layout, 12 band frequencies, 12 manual RT60 values, 12 hybrid trims (≈ 39) |
| Engine | FDN order, Matrix type, Diffusion, Modulation rate and depth, Mixing time, Tone correction, Include direct path (≈ 8) |
| Spatial | Output format, Array type, Spacing, Angle, Pattern (L/R and C/rear separately), Centre level, LFE level and on/off, Width, Head radius, Torso echo, Pinna on/size/amount (≈ 17) |
| EQs | 2 × 12 slots × 6 parameters (144) |

That makes about **280 parameters**. VST3 and CLAP handle this without trouble. Parameter IDs are a stable enum. New parameters are **only appended**, never reordered, so saved sessions keep loading.

### 8.2 Threading model

* **Audio thread.** It reads parameter values, runs the smoothers and the DSP. It never allocates, never locks and never does I/O.
* **Worker thread (*Designer*).** It recomputes heavy derived data whenever relevant parameters change, debounced to about 20 ms: geometry, V/S, T60, the image-source list, FDN delay lengths, and graphic-EQ and reflection-filter coefficients. The result is published through a lock-free triple buffer and picked up at the next block boundary. *As built (1.4.2):* the worker makes the FDN attenuation filters and the reflection class filters; the geometry and the image sources, which are cheap, stay on the audio thread (§15.1, "CPU while values move").
* **UI thread.** It handles drawing, the waterfall rendering request (§9.3), presets and undo.

### 8.3 Smoothing (click-free)

| Kind | Method |
|---|---|
| Gains, mix, width | One-pole per-sample smoothing (~20 ms) |
| Filter coefficients | Per-sample linear interpolation of coefficients over the block, or crossfade on topology change |
| Delay times (pre-delay, taps, FDN lines) | Rate-limited glide; crossfade beyond a threshold |
| Discrete choices (order, array, format, shape) | Dual-engine crossfade, 50–150 ms |

---

## 9. User interface (`src/ui`)

### 9.1 Look

* A **light monochrome** palette: off-white background, greys for structure, and **navy blue** (around `#1F2F5C`) as the only accent, used for active elements, curves and the listener marker. Typography is Roboto, which iPlug2 already bundles. Flat vectors only, no bitmaps, so the UI scales cleanly.
* The window is **resizable**, from a minimum of 800×600 with comfortable margins at that size, to a default of **900×650**, and above. The layout is proportional, using iPlug2's `OnParentWindowResize` and layout functions. The size is remembered per instance.
* **Zoom.** A zoom control in the header (menu: 50 %, 63 %, 75 %, 88 %, 100 %, 125 %, 150 %, 200 %, plus *Fit to window*; Ctrl + mouse wheel also works) scales the whole UI uniformly with IGraphics' draw scale. Below 800×600 the layout no longer reflows: the UI keeps its 800×600 layout and is scaled down instead, so it fits small screens and small host windows while staying usable. The zoom level is remembered per instance and as a global default in the user settings.

### 9.1b Readability and design rules

The interface must be **beautiful and readable**. These rules are checked at every UI milestone, at 100 % zoom and at the 800×600 minimum:

* **Contrast.** All text and essential marks meet WCAG 2.1 AA contrast (≥ 4.5:1 for text, ≥ 3:1 for control outlines and curves) against the light background. The navy accent is never used for long text on grey.
* **Type scale.** Roboto, three sizes only, defined at 100 % zoom: 15 px tab and section titles (Medium), 13 px labels, 12 px values and units. Nothing smaller than 11 px at 100 %. Numbers use tabular figures so values do not jitter while dragging.
* **Spacing grid.** Everything sits on an 8 px grid, with at least 16 px between groups and a 24 px outer margin at 900×650 (16 px at 800×600). Controls are grouped in titled panels with thin 1 px grey separators, never boxes in boxes.
* **One control style.** One knob design (flat ring with navy value arc), one slider, one toggle, one drop-down, used everywhere. Every control shows its **label, value and unit** (e.g. *Pre-delay 24 ms*). Hover shows a one-line tooltip with the full name and range. Double-click resets to default; Shift-drag gives fine adjustment; a click on the value allows typing it.
* **Calm colour.** Greys for structure, navy only for what is active or selected (the current tab, the value arcs, the listener, the selected band). Error and warning states use the only other colour, a muted red, and always come with text.
* **Graphs.** Axes labelled with units, a light grid at musical or decade steps (frequency on a log axis, time in ms/s, level in dB), anti-aliased curves 1.5–2 px wide, and a value readout under the cursor.
* **Sharp at any size.** Vector drawing only, 1 px lines snapped to the pixel grid, correct rendering on high-DPI screens (125 %, 150 %, 200 % Windows scaling) and at every zoom step.
* **Design review.** A static mock-up of every tab (SVG/PNG) is produced and approved before the M5 UI work, and screenshots at 800×600 and 900×650 are attached to each UI pull request.

### 9.2 Layout

```
┌───────────────────────────────────────────────────────────────────────┐
│ VibeReverb   [Preset ▾] ◄ ►  [A|B] [↶][↷]        IN ▮▮   OUT ▮▮▮▮▮▮ │  header + meters
├───────┬──────┬─────────────┬───────────┬────┬──────────┬──────────────┤
│ Room  │Decay │ Microphones │ Equalizer │Mix │ Engine   │ Visualize    │  tabs
├───────┴──────┴─────────────┴───────────┴────┴──────────┴──────────────┤
│                                                                       │
│                      tab content                                      │
│                                                                       │
├───────────────────────────────────────────────────────────────────────┤
│ Mix ◯   Pre-delay ◯   Decay ◯   Size ◯   Width ◯             │  always-visible strip
└───────────────────────────────────────────────────────────────────────┘
```

| Tab | Content |
|---|---|
| **Room** | Plan view: room outline, editable polygon vertices, source (with stereo width), listener with orientation and mic capsules drawn to scale, order-1 and order-2 image rays shown on hover. Dimensions, shape selector, church templates, temperature and humidity |
| **Decay** | Materials for walls, ceiling and floor (library plus 12-band editors), decay mode, RT60 curve (physical / manual / hybrid), band frequency editor |
| **Microphones** | Output format, array type, spacing, angle, patterns (polar plot), width, head radius |
| **Equalizer** | Dry and Wet EQ graphs with analyzer, band editing and solo |
| **Mix** | Dry/Wet/Early/Late, pre-delay, levels, direct path, LFE |
| **Engine** | FDN order, matrix, diffusion, modulation, mixing time, tone correction, a CPU readout |
| **Visualize** | 3D waterfall and per-band energy decay curves (EDC) |

### 9.3 Visualizations

* **3D waterfall.** When the settings change (debounced to 300 ms), a background thread renders **an impulse response of the current settings** with an offline copy of the engine. The length is min(RT60max × 1.2, 12 s). It computes an STFT (2048 points, hop 512) and draws a time × frequency × level surface in isometric projection with hidden-line fill, in monochrome with a navy highlight on the current band. Rotation and zoom use the mouse. Because the render is offline, the audio thread does no extra work.
* **EDC per band.** Schroeder backward integration (Schroeder 1965) on the same impulse response, filtered into the 12 bands. The **measured T20/T30** is shown next to the target, so the user can verify the decay.
* **Plan view rays** and **meters** (peak plus RMS, input and output, per channel). Data comes from the audio thread through `ISender` queues.

### 9.4 Undo/redo and A/B

* **Undo/redo.** A snapshot stack (50 entries) of all parameter values. A snapshot is taken at the end of each UI gesture (`EndInformHostOfParamChange`) and on each preset load. Ctrl+Z and Ctrl+Y are bound when the UI has focus.
* **A/B.** Two complete states. *Copy A→B* is available. The active slot is stored in the plugin state.

---

## 10. Presets

* **Spaces (1.0):** Room, Studio, Stage, Chamber hall, Hall, Church, Cathedral, Basilica, Baroque church (Latin cross) and Rotunda (the Pantheon). Their dimensions and decay times come from published data (sources in `src/state/FactoryPresets.h`); the test "Factory spaces have plausible decay times" checks each against its published range.
* **Each space comes in three tones:** *Neutral*, *Warm* (longer lows, darker top) and *Bright* (longer highs), as decay trims in Hybrid mode. That gives 30 factory presets.
* A preset sets the room and its shape, the materials, the positions, the pre-delay and the decay. It keeps the levels and the engine settings.
* *Implemented differently from the first plan:* the presets are compiled-in C++ tables (`src/state/FactoryPresets.h`) rather than JSON files, which keeps them in step with the parameter list. User settings are saved by the host with the session (the plug-in state holds every parameter and the A/B slots, versioned). A user preset folder and a JSON format are left for a later version.

---

## 11. Performance and CPU budget

* Processing is in **float32**, block based, with no oversampling and with **denormals flushed** (FTZ/DAZ on the audio thread).
* FDN lines are processed in **groups of 4 or 8 with SSE/AVX2**, which needs no special intrinsics library: arrays are laid out as structures of arrays (SoA), and MSVC auto-vectorizes or uses `<immintrin.h>`. The Householder product costs O(N). The attenuation EQ costs 12 biquads × N, the dominant cost (192 biquads per sample at N = 16).
* **Sample-rate independence.** All times are in seconds and converted on `OnReset()`. Filters are designed with prewarping. Buffers are sized for 192 kHz at maximum size, allocated once in `OnReset()`.

Indicative budget, and what the M7 benchmark measured (engine only, one core of the development PC, 48 kHz, 64-sample blocks, `VibeReverbTests --bench`):

| Setting | Target CPU | Measured (M7) |
|---|---|---|
| FDN 8, early reflections, stereo | < 1 % | 2.3 % (not met) |
| FDN 16 (default), stereo array | < 2.5 % | 2.7 to 2.9 % (not met) |
| FDN 32, 7.1 output | < 8 % | 7.5 % (met) |
| Each doubling of sample rate | ~2× | |

The targets were set before the early reflections were per capsule. About half of the time goes to the early reflections (taps and the 7 class filters per capsule), the rest mostly to the FDN. M7 runs the class filters four at a time with SSE and processes only the tap slots, capsules, outputs and head taps in use (stereo 16 lines: 3.8 % → 2.7 %; 7.1: 8.6 % → 5.8 %). Further gains would need AVX2 (not assumed on every machine) or fewer filter sections.

The **Engine tab shows the measured DSP time** per block, so the user can pick an order that fits their machine.

---

## 12. Testing

The test framework is **doctest** (single header, MIT) in `tests/`, run by CTest and on every build in CI (GitHub Actions, Windows runner, from M1).

| Test | Check |
|---|---|
| FDN losslessness | With all T60 values set to ∞, the energy of a long run stays constant within float tolerance |
| Stability | With random parameters, the output never grows (energy check), has no NaN/Inf and no denormals |
| **RT60 accuracy** | Render the IR, apply Schroeder integration per band and measure T30. It must be within **±10 % of the target** in each of the 12 bands, at 44.1, 48 and 96 kHz, for N = 8 and 16 |
| Graphic EQ design | The magnitude error of the 12-band attenuation filter is < 1 dB at the band centres |
| Image sources | Delays and gains for a shoebox match the analytic formula; visibility is correct on a cross-shaped polygon |
| Sabine/Eyring | Known textbook cases (rectangular room, uniform α) |
| Polar patterns and arrays | Capsule gains and delays for known angles |
| Head model | ITD follows the Woodworth curve; head-shadow filter gain at 0°/90°/180° |
| EQ | The magnitude response of each type matches RBJ references; solo routing |
| Click test | Sweep each parameter quickly during a sine input; the maximum sample-to-sample derivative stays below a threshold |
| Sample-rate invariance | IR features (T60, pre-delay, first reflection) agree across sample rates |
| State | Save, load and round-trip; old-version presets still load |
| Performance | A benchmark target reports ns/sample per configuration (informational, not pass/fail) |

The offline renderer `vibereverb-render.exe` processes a WAV with a preset and writes the IR or the processed file, for listening tests and regression comparisons.

### 12.1 Comparison with real rooms (2026-12-22)

Published impulse responses, against the engine set to the same dimensions, positions and measured T30 (one absorption for all surfaces, Eyring inverted), omni pickup, Spatialization 100 %, default settings otherwise. C80 is taken from 350 Hz to 2.8 kHz and averaged over the positions. The loudspeakers of the rooms marked * are directional and modelled as cardioids (Source directivity 100 %).

| Room | Volume | Positions | T30 at 1 kHz, measured / engine | C80 error, 1.5.0 | C80 error, now |
|---|---|---|---|---|---|
| Small room, FLAIR * | 86 m³ | 15 | 0.27 / 0.28 s | −8.5 dB | −1.5 dB |
| Seminar room, HOMULA-RIR * | 268 m³ | 15 | 0.77 / 0.75 s | −6.1 dB | −3.9 dB |
| Racquetball court | 454 m³ | 8 | 4.96 / 4.78 s | −1.8 dB | −0.7 dB |
| Brahmssaal, Detmold * | 750 m³ | 5 | 1.18 / 1.19 s | −2.6 dB | −0.6 dB |
| Konzerthaus, Detmold * | 4,600 m³ | 1 | 1.61 / 1.57 s | −2.1 dB | −0.8 dB |
| Auditorium Arvedi, Cremona | 5,300 m³ | 10 | 1.51 / 1.51 s | −2.9 dB | −2.2 dB |
| Nikolauskapelle, Aachen | 3,050 m³ | 21 | 4.38 / 4.21 s | −2.9 dB | −1.8 dB |
| Chapter House, York Minster | 5,280 m³ | 18 | 5.21 / 4.97 s | −0.3 dB | +0.3 dB |
| SS. Marcellino e Pietro, Cremona | 18,000 m³ | 10 | 3.72 / 3.69 s | +3.1 dB | +4.0 dB |

The decay times were already right; the balance between early and late sound was not. Three causes, fixed in the engine:

* **Tail level.** The all-passes around the FDN (input diffusion, output) spread the sound over some 30 ms without attenuating it, so the tail was too loud for its time: +7 to +8 dB in the small room (T60 0.3 s), +3 dB in the seminar room, under 1 dB in long decays. The late gain now divides by the energy gain of each all-pass on a decaying field, g² + (1 − g²)² x / (1 − g² x) with x = e^(13.8 M / T60), and takes the decay up to the FDN's input rather than up to its first output.
* **Missing energy from 10 to 60 ms.** The specular orders 3 and up were not rendered (§5.7).
* **Colour of the start of the tail.** The time before the FDN was decayed at the mid-band rate in every band: the treble of the tail was too loud (bass too weak) by 60 · t · (1/T60(f) − 1/T_mid) dB. A 12-band cascade on the FDN's two inputs, from the attenuation design, now applies the colour. It costs about 0.2 % of a core.

With these, the energy from 60 ms on is within about 2 dB of the diffuse field in every room, at mid and high frequencies.

What remains is in the model of the room, not in the reverb. The seminar room and the Arvedi auditorium have their absorption concentrated (curtains, seats), so their measured early decay is faster than their T30 (0.73 and 0.84 of it), which one uniform absorption cannot give. SS. Marcellino e Pietro has side chapels and a deep choir that hold sound back, and the distance from its source to the front wall is a guess. The heights of the Detmold rooms are deduced from their volumes, and the boxes for the Aachen chapel and the Arvedi auditorium are approximations. Real rooms also have a denser first 40 ms (normalized echo density at 20 ms 0.66 to 1.0, engine 0.24 to 0.76 at 20 % scattering, 0.50 to 0.85 at 60 %): raising *Scattering* gets closer. Tests: *Tail level* and *Real rooms* (four of these rooms, three positions each).

Data (CC BY 4.0 unless noted; only numbers derived from them are used here): FLAIR (Zenodo 17037517), HOMULA-RIR (15053008), racquetball court (15739328), Detmold (4116247), Arvedi (20098848), Aachen (23312556), York (4040994, CC BY-NC-SA 4.0), ChurchIR (14901751).

---

## 13. Patents and freedom to operate

The record of the methods used, their origin and the reasons we believe they are free to use, the known active patents and how VibeReverb stays clear of them, and the areas avoided in v1 is in **[PATENTS.md](PATENTS.md)**. Every new DSP method must get an entry there before it is merged.

> **This is not legal advice.** A freedom-to-operate search by a patent attorney is recommended before any commercial distribution.

---

## 14. Milestones

Each milestone ends with a tagged build, passing tests and a short demo.

| # | Milestone | Content | Done when |
|---|---|---|---|
| **M0** | Skeleton | CMake + iPlug2 project, VST3 + CLAP + APP, pass-through, empty tabbed UI with theme, CI | The plugin loads in a DAW and a CLAP host and resizes from 800×600 |
| **M1** | FDN core | Delay lines, Householder (plain/nested), 12-band attenuation EQ, manual RT60 and RT60 presets, modulation, diffusers, stereo output | RT60 tests pass; CPU benchmark run |
| **M2** | Room and early reflections | Shoebox geometry, materials, Eyring/Sabine, air absorption, image sources, reflection classes, decay modes | IR tests; early and late tails blend with no audible seam |
| **M3** | Mics and stereo arrays | Listener/source positions, spatialized dry path, patterns, A/B, XY, ORTF, NOS, Blumlein, Decca, M/S, coherence shaping, width | Correct capsule tests; listening review |
| **M4** | EQs and smoothing | Dry/Wet EQ, solo, all smoothing and crossfades, full parameter set, state save/load | Click tests pass |
| **M5** | UI | Approved mock-ups of every tab, then plan view, Decay, Microphones, EQ graph, meters, presets, undo/redo, A/B | Full workflow possible from the UI |
| **M6** | Surround and binaural | 5.1/7.1 surround tree, LFE, fold-down, head model, optional pinna echoes | Format tests; listening review |
| **M7** | Shapes and visualization | Polygon and church templates with visibility, 3D waterfall, EDC display, optimization | Performance targets of §11 met |
| **M8** | Release 1.0 | 30 presets, documentation, installer (Inno Setup), `PATENTS.md` complete | Tagged v1.0.0 release on GitHub |

---

## 15. Review decisions (2026-12-16 and 2026-12-17)

1. **Default window size:** 900×650, resizable, usable down to 800×600, with a **zoom** for smaller windows.
2. **EQ slots:** 12 per EQ.
3. **FDN orders:** {4, 8, 12, 16, 24, 32}, default 16; *Nested Householder* default for N ≥ 16, plain Householder selectable.
4. **Wet path** carries no direct sound by default. **The dry signal is spatialized** through the mic array or head model (§3).
5. **iPlug2** stays a local, git-ignored copy in `dependencies/iPlug2`.
6. **Decay bands:** 12 adjustable bands with band-layout presets, RT60 presets and an approximate (Eyring/Sabine) RT60 per band.
7. **Spatialization amount:** 0 % = normalized latency and level (default), 100 % = fully spatialized; the reverb follows the same setting.
8. **Pinna:** optional Batteau / Brown & Duda multi-echo model, without the patented elements listed in [PATENTS.md](PATENTS.md), section 2.

Still open: whether the Standalone APP target ships in releases or only in development builds.

### 15.1 Implementation notes (M1 to M7, 2026-12-17)

These choices were made while building M1 and M2. They refine the plan above.

* **Keyboard entry everywhere.** Every value can be typed: click the value under a knob, or click a value field (tables of the Decay, Materials and Room tabs). Fields can also be dragged and scrolled.
* **Materials tab.** Materials have their own tab, between Room and Decay, because 3 × 12 absorption coefficients do not fit next to the RT60 editor at 800×600. The material library is a C++ table (`src/acoustics/Materials.h`) instead of `presets/materials.json`. Choosing a material fills the 12 coefficients, which stay editable; the menu then shows *Custom*.
* **Size** scales the whole room and the positions (volume × Size³). The FDN delays follow the room's mean free path 4V/S, so *Size* also lengthens them.
* **Late reverb level.** The late tail is calibrated against the room. An image-source model gives a diffuse energy of 4πc/V per second for a source of unit level at 1 m. The FDN's output is scaled to that value, with the pickup pattern's diffuse-field factor (1/3 for a cardioid) and the decay until the mixing time. The late input is delayed so that the FDN's first outputs arrive with the median order-2 reflection. The tests measure the late level within ±0.5 dB of the diffuse-field value.
* **Reflection filters.** Each class uses 7 biquads (low shelf, 5 peaks, high shelf) instead of the 4 planned. The fit error is under 1 dB, or under 10 % of the attenuation for very absorbent pairs beyond −10 dB.
* **Derived data on the audio thread.** The geometry and the image sources take a few tens of microseconds. They are recomputed on the audio thread when the settings change, at most every 5.3 ms (256 samples at 48 kHz, the same time at every rate in 1.4.2). The filter designs are heavier and moved to a worker thread in 1.4.2 (see *CPU while values move* below).
* **CPU while values move (1.4.2).** Measured in 1.4.1: while the size, the positions or the decay were automated, the engine cost 3 to 5 times its static load, and a 7.1 render at 96 kHz could exceed one core. The time went to the filter designs, not to the image sources (about 1 µs): the 12-band attenuation filters of the FDN lines (0.2 ms at order 16, mostly the stability check of each line) and the seven reflection class filters (0.2 ms), redone every 256 samples, so twice as often at 96 kHz. Three changes:
  * *Only what a change affects is recomputed.* `ReverbEngine::Changes` sorts a settings change into geometry (room, positions, array, band frequencies), decay, late level and plain values (early level, width, diffusion, modulation depth); each recomputes its own part and the cheaper parts that depend on it. A width or level change no longer recomputes the geometry; a decay change no longer recomputes the reflections. Order, matrix, modulation rates, line all-pass and pre-delay are read directly and recompute nothing.
  * *The interval is a time,* `kDesignIntervalS` = 256/48000 s, so 96 kHz does not redo the designs twice as often. At 48 kHz the output is the same as 1.4.1 (within float rounding).
  * *Design worker* (`src/dsp/DesignWorker.h`), the *Designer* thread of §8.2 for the filters: the audio thread posts the values to design (smoothed decay times, band frequencies, line lengths; class-filter targets) through a lock-free triple buffer, and the worker posts the coefficients back the same way. The audio thread never waits: it keeps the previous filters until the new ones arrive, a fraction of a millisecond later, and loads them at the next 64-sample chunk (the FDN's coefficients are copied, the class filters crossfade as before). Each request and result carries an epoch, changed by a reset, an order change or switching the worker off, so a late result is never applied to the wrong network. The plug-in starts the worker in its constructor and uses it while the host plays in real time; an offline render (host bounce), the tests and the Visualize tab's engine design inline, so that their output does not depend on thread timing. Tests: a change recomputes only its part, the interval is the same time at 48 and 96 kHz, the triple buffer, worker and inline renders agree (within −50 dB) with no click while the room moves, and switching the worker off mid-change leaves no outdated filter.
* **Pickup (M3).** The listener carries one of 7 stereo arrays (`src/spatial/MicArray.h`): A/B, XY, ORTF (default), NOS, Blumlein, Decca tree (3 capsules) and Mid-Side (decoded L = M + S, R = M − S). Choosing an array in the UI loads its usual spacing, angle and pattern; all three stay editable, and the pattern is continuous (p from 0 to 1). The Decca centre capsule has its own forward distance and level.
* **Spatialized dry signal (M3).** The direct sound is rendered like an order-0 image: one tap per source and capsule, read from the input *before* the pre-delay. In normalized mode (Spatialization 0 %) the nearest capsule has no delay (taps shorter than one sample use linear interpolation) and the loudest output channel is at input level; the gain is normalized on the sum over the capsules of each output (pattern / distance), which also covers the Decca centre and Mid-Side decoding. Air absorption on the direct path is scaled by the spatialization amount, so the dry signal is untouched at 0 %. A *Dry signal* option selects *Raw input* for classic insert use.
* **Late field per capsule (M3).** The FDN has 3 mutually orthogonal outputs (even lines, odd lines, and all lines with a third sign pattern). After the output all-passes, each output is split by a one-pole crossover; in each band a lower-triangular (Cholesky) mix gives the capsules the target coherence, and each capsule is scaled by its diffuse-field sensitivity. The coherence model is the coincident first-order formula times sin(kd)/kd (Cook et al. 1955) for spaced capsules, evaluated at kd = 0.5 below the crossover and at kd = π above it; the crossover sits at kd = 1 for the mean capsule spacing. Measured in the tests: XY cardioids 0.76 (target 0.75), Blumlein 0.02 (target 0), A/B omnis 1 m apart around 2 kHz 0.03 (target 0).
* **Deferred from §6:** the high-frequency narrowing of omnis, and separate patterns for the left/right and centre capsules.
* **Equalizers (M4).** `src/dsp/ParametricEq.*` (not `src/dsp/eq/`). Bell, notch and band-pass use the cookbook's bandwidth warping compensation (BW × w0 / sin w0); shelves use the cookbook's shelf slope. Frequency, gain and Q are smoothed (20 ms) and the coefficients are recomputed every 16 samples while they move, rather than every sample: the steps are inaudible and the cost is 16 times lower. Type, slope and on/off changes crossfade over 20 ms between two filter slots. A Q above 0.71 on a 12 dB/oct high- or low-pass gives a resonance; slopes of 24 to 48 dB/oct are pure Butterworth. Tilt is a low shelf at −g/2 and a high shelf at +g/2 at the same frequency.
* **Solo and analyzer (M4).** Solo is chosen on the Equalizer tab (Alt+click or the *Solo* button), applies only to the equalizer on screen, and is cleared when switching between Dry and Wet. The analyzer shows the equalized signal (post-EQ only): the audio thread writes it to a lock-free ring buffer of atomic floats, and the UI computes a 4096-point Hann FFT on each frame, with a fast rise and a slow fall. A pre-EQ trace is left for later.
* **EQ parameters (M4).** 2 × 12 bands × 6 fields (*On*, *Type*, *Freq*, *Gain*, *Q*, *Slope*) = 144 parameters, appended after the M3 parameters, plus *Direct in wet*. The band editor under the graph is one set of controls retargeted to the selected band.
* **Signal path (M4).** Input → room (direct sound, early reflections, late reverb) → Dry EQ and Wet EQ → Dry and Wet levels → output. *Direct in wet* adds the spatialized direct sound to the wet path, before the Wet EQ. With *Dry signal: Raw input*, the Dry EQ processes the input itself.
* **Click-free changes (M4).** Changing the array, the FDN order, the decay mode or the spatialization is tested for clicks (largest second difference of the output with a 220 Hz sine below 0.03; measured 0.002 to 0.007). The fixes this needed:
  * an FDN order change moves the *input* from the old network to the new one with an equal-power crossfade, instead of switching the output;
  * every tap (direct and reflections) changes over a 6 ms ramp: a glide for small delay changes, a crossfade between the two read positions for larger ones; a request that arrives during a ramp waits for its end;
  * the late matrices, the output mixes and the early and late gains are smoothed like the other derived values;
  * the direct path's air filter is always in circuit (flat at 0 %), and a new design crossfades from the previous one.
* **Old states.** A state saved by an earlier version has fewer parameters: the missing ones take their defaults, and the load succeeds.
* **Keyboard entry (M5).** Every number shown for a parameter can be typed: knob values, value fields, the EQ band editor, and the band frequencies on the Materials tab (now fields, as on the Decay tab). Computed read-outs (room RT60, CPU) are not editable.
* **Undo/redo (M5).** `src/state/History.h`: 50 snapshots of every parameter (normalized). An edit is recorded when no gesture is active and the values have been still for 0.4 s, so a wheel spin or a typed value is one step; every UI edit is seen through `SendParameterValueFromUI`. Changes that do not come from the UI (host automation, a state loaded by the host) are adopted without a step, so undo never reverts them. Ctrl+Z, Ctrl+Y and Ctrl+Shift+Z, and two header buttons.
* **A/B (M5).** Two complete settings; a slot never used starts as a copy of the other. Switching is one undo step. The copy button copies the current settings to the other slot. The state chunk (version 2) stores the active slot and the other slot's values after the parameters.
* **Header (M5).** Name, previous / preset / next, A|B and copy, undo and redo on the left; *Bypass* (automatable, 20 ms crossfade to the input, not part of undo or A/B), zoom and the IN/OUT meters stacked on the right, so the row fits at 800 px. Icons are drawn as vectors (no font glyphs).
* **Factory spaces from measurements (2026-12-17).** The 7 spaces are based on published data, and the tests check each one twice: the room model's RT60, then the T30 measured per band on the engine's rendered impulse response (within 15 % of the model from 100 Hz to 4 kHz).

  | Space | Based on | Size | Published | Model, mid (1–1.6 kHz) | Model, 125 Hz |
  |---|---|---|---|---|---|
  | Room | Furnished living room (Perkin et al.; BRE; Korean field study) | 5 × 6 × 2.6 m, 78 m³ | ≈ 0.5 s (0.48 s measured) | 0.48 s | 0.58 s |
  | Studio | Live room | 8 × 10 × 3.5 m, 280 m³ | 0.4–0.6 s at 500 Hz | 0.49 s | 0.59 s |
  | Stage | Scoring stage / orchestral studio | 20 × 28 × 12 m, 6,720 m³ | ≈ 0.9–1.4 s | 1.28 s | 1.06 s |
  | Chamber hall | Wigmore Hall, London (Arup, IOA 2006) | 22.9 × 12.3 × 10.2 m, 2,870 m³ | ≈ 1.5 s occupied | 1.44 s | 1.30 s |
  | Hall | Musikverein, Vienna (dimensions: Musikverein; RT: Beranek, Gade) | 48.9 × 19.1 × 17.75 m | ≈ 2.0 s occupied (3.1 s empty) | 1.90 s | 2.40 s |
  | Church | Stone church (surveys of 36 churches; Cistercian abbeys of 7,000–15,000 m³) | 14 × 35 × 15 m, 7,350 m³ | 3–5 s | 3.15 s | 3.89 s |
  | Cathedral | Large cathedral (St John Lateran 120,000 m³: 5.7 s; Murcia: 4.5 s at 125 Hz, 2.3 s at 4 kHz) | 35 × 100 × 30 m, 105,000 m³ | ≈ 5.5–6 s | 5.38 s | 7.15 s |

  The halls are set occupied (audience on the floor), as they are heard in concert. A shoebox has one material per surface class, so six composite materials were added to the library (hall walls with windows and balconies, treated studio walls, a floor with pews, open arcades and chapels, a furnished floor, an audience with aisles). They stand for a whole real surface and were fitted to the published values. Before this change the bass decay was far too long (cathedral 13 s at 125 Hz, church 6.4 s) because no surface absorbed low frequencies, and the hall was 1.9 s instead of about 2 s with the wrong dimensions.
* **Mock-ups (M5).** A canvas of the 8 tabs at 900×650 is the design review of §9.1b; the UI work after the header waits for its approval.
* **Room shapes (M7).** A *Room shape* parameter: shoebox, free polygon (3 to 16 corners stored as % of the width and length, so the box handles still resize it), basilica (nave and aisles with a semicircular apse at the front, 5 segments), Latin cross (choir one nave width deep, transept arms to the side walls) and rotunda (6 to 16 sides, an oval when width and length differ). Templates have a vault rise: barrel vault (π/4 × rise × floor area added) or dome (2/3 × rise × floor area), ceiling surface from the half-ellipse arc; the image sources use the equivalent flat ceiling V / floor area. Polygon image sources follow Borish (1984): mirror across each wall and each ordered pair, keep an image when the reflection points fall on the wall segments, and, in a non-convex plan, when no other wall cuts the path; the floor and ceiling mirrors combine exactly because the walls are vertical. The 64 images closest to the listener are kept (a fixed-size heap: no allocation on the audio thread) and each keeps its tap slot by key while things move, so delays glide and new images crossfade. Positions outside the plan are moved just inside. Factory presets reset the shape to a shoebox (the measured spaces). The Room tab has the shape menu, the template sizes and a corner editor; corners are dragged on the plan, added or removed by double-click, and typed in the corner fields. Tests: a rectangular polygon gives the 24 shoebox images, an L-shaped room hides a reflection behind its inner corner, template volumes, rendered T30 within 15 % of the room's RT60, click-free shape changes.
* **Visualize tab (M7).** The impulse response is rendered by a worker thread with its own engine (48 kHz, pre-delay included, length 1.2 × the longest RT60, at most 12 s) once the parameters have been still for 300 ms, only while the tab is open; a new change cancels a render in progress. Waterfall: 48 Hann-windowed 2048-point spectra, 120 log-spaced columns from 20 Hz to 20 kHz, drawn back to front with hidden lines; drag to turn, wheel to zoom in time. EDC per band: two cascaded RBJ band-passes (Q 4.32), Schroeder integration, T20 (−5 to −25 dB), T30 (−5 to −35 dB) and EDT (0 to −10 dB), with the target slope dotted. The wet signal is analysed before the Wet EQ. Rendering 3.3 s of response takes about 0.12 s.
* **Mix control (1.0, 2026-12-17).** One *Mix* knob replaces the Dry and Wet levels: dry gain cos(m·π/2), wet gain sin(m·π/2), so the power stays constant and both are at −3 dB at 50 %; 0 % and 100 % are exactly dry and exactly wet. The parameter takes the former *Dry* index, and the former *Wet* index is kept unused (not automatable), so that no other parameter index moves. State version 3: an older state's Dry and Wet levels are converted to the Mix value with the same wet/dry ratio (the absolute level is not kept), in both A/B slots.
* **Dry and Wet again (2026-12-21).** At Pierre's request the *Mix* knob is replaced again by two independent levels, *Dry* and *Wet* (dB, −70 = off, +6 max; defaults 0 dB and −8 dB, close to the former Mix default of 25 %). They take back their pre-1.0.1 indices and ranges, so states of versions 1 and 2 load unchanged. State version 4: a version 3 state's Mix value m becomes Dry = 20·log10 cos(m·π/2) and Wet = 20·log10 sin(m·π/2), the same gains (below −70 dB: off), in the parameters and in the other A/B slot (which stores normalized values). Both gains are smoothed over 20 ms, so automation does not click. A host automation lane recorded on *Mix* now drives *Dry*.
* **Surround and binaural (M6).** An `Output format` parameter (Stereo, 5.1, 7.1, Binaural) chooses the array; the Microphones tab shows the matching panel (stereo array, surround tree, or head and pinna). The engine renders up to 8 channels: the FDN has 7 decorrelated outputs (Walsh sign patterns), and only the capsules and late channels in use are processed (CPU at 48 kHz, 16 lines: stereo ≈ 4 %, 5.1 ≈ 7.7 %, 7.1 ≈ 9.7 %, binaural ≈ 5.9 %, with pinna ≈ 6.5 %). The Dry and Wet EQs run once per channel pair with the same settings; the analyzer shows the front pair. The Mix tab shows a peak meter per output channel. Tests: surround routing, 7 decorrelated FDN outputs, binaural ITD (29 samples at 90°, as predicted) and ILD (within 3 dB of the model at 10 kHz), pinna notches (35 dB deep with pinna, none without), BS.775 fold-down and the LFE low-pass. CLAP: iPlug2 declares 6- and 8-channel ports with no port type, so a CLAP host may not recognize them as 5.1/7.1 (VST3 declares 5.1 and 7.1 properly).
* **Time-varying matrix (1.1, 2026-12-19).** The tail sounded "boxy" in small rooms: the FDN lines follow the room's mean free path (3.8 to 13.8 ms in the 5 × 6 × 2.6 m Room), so the network's resonances are widely spaced and fixed. Rather than putting a floor on the line lengths, each pair of lines (2k, 2k + 1) is turned by a plane rotation before the Householder matrix, its angle following a slow sine (one rate per pair), after Schlecht & Habets (JASA 2015). The product stays orthogonal: the network stays lossless and the decay times are unchanged, but the resonances keep moving. Spectral roughness of the Room tail (standard deviation of the spectrum around its 1/4-octave average; white noise ≈ 5.5 dB; mean of 3 responses, a single response varies by about 1 dB): 10.2 dB with the fixed matrix, 7.3 dB at the default 1.2 rad and 2 Hz (Studio 9.1 → 6.8, Hall 6.7 → 6.0). Parameters *Matrix mod* (0–100 % of 1.5 rad, default 80 %) and *Matrix rate* (0.1–5 Hz, default 2 Hz) on the Engine tab; the rotations are recomputed every 16 samples and the depth glides over 30 ms. One impulse response of a time-varying network is one realization: the single-response RT60 tests run with a fixed matrix, and a separate test checks the T30 averaged over 4 impulses (within 10 %), the lower roughness and the absence of clicks.
* **Line all-passes (1.1, 2026-12-19).** The last quarter of each line's loop delay is a Schroeder all-pass (v = x + g·v[n−M], y = v[n−M] − g·v), placed right after the line read so that the output taps see it too. Its mean group delay is M, so the loop length the attenuation filters are designed for is unchanged, and g = 0 is exactly the 1.0 network. The all-pass keeps its length while a line glides (a new length would skip a sample) and only follows a size change that halves or doubles it; its gain glides sample by sample (50 ms over the full range), since a stepped gain clicks. Parameter *Line diffusion* (0–100 % of g = 0.6, default 50 %). Measured on the Room tail: echo density 10 ms into the late reverb 0.69 → 0.80 (noise = 1); the spectral roughness is unchanged within the 1 dB scatter, so the all-passes do not replace the time-varying matrix against the boxy colour. Their group delay ripple scatters the low-band T30 of a single response: the single-response RT60 tests run with g = 0, and the averaged T30 test runs with the default. CPU: about +0.3 % of one core at 16 lines.
* **Hadamard matrix (1.5, 2026-12-22).** At Pierre's request, a third *Matrix* choice. Orders 4, 8, 16 and 32 use Sylvester's construction (fast Walsh–Hadamard transform), 12 and 24 Paley's matrix of order 12 (H₂ ⊗ H₁₂ for 24), so every order offered has a true Hadamard matrix. At N = 16 the nested matrix H₄ ⊗ H₄ already has entries of ±1/4 only and mixes as evenly; the gain is at 8, 12, 24 and 32 lines. Echo density of the tail alone from 50 to 150 ms with every other smoothing off (Householder / nested / Hadamard, noise = 1): N8 0.30 / 0.25 / 0.31, N12 0.30 / 0.30 / 0.33, N16 0.35 / 0.41 / 0.41, N24 0.38 / 0.45 / 0.46, N32 0.33 / 0.42 / 0.44. With the default Matrix mod, Line diffusion and Diffusion the three are within 0.03 of each other in the Room and the Stage. The default stays *Nested Householder*. Sylvester's columns carry the fixed signs (−1)^(i₀i₁ + i₂i₃): without them its rows would be the Walsh patterns of the surround outputs, and a channel would be the very signal fed back into one line (also a patent matter, see PATENTS.md §2). A change of matrix, which used to switch at once, now cross-fades the feedback over 30 ms (a mean of two orthogonal matrices never amplifies). State version 5: the parameter goes from two choices to three, so normalized values (the other A/B slot) of older states are converted; the parameters themselves are stored as plain values and load unchanged. A host automation lane recorded on *Matrix* before this version holds normalized values: its *Nested* now plays *Hadamard*.

---

## References

The complete list of techniques, where each is implemented and its sources, is in [REFERENCES.md](REFERENCES.md).

* M. R. Schroeder, "Natural sounding artificial reverberation", JAES, 1962.
* M. A. Gerzon, "Synthetic stereo reverberation", Studio Sound, 1971–72.
* J. Stautner & M. Puckette, "Designing multi-channel reverberators", CMJ, 1982.
* J.-M. Jot & A. Chaigne, "Digital delay networks for designing artificial reverberators", AES 90th Convention, 1991.
* J. B. Allen & D. A. Berry, "Image method for efficiently simulating small-room acoustics", JASA, 1979.
* J. Borish, "Extension of the image model to arbitrary polyhedra", JASA, 1984.
* V. Välimäki & J. Liski, "Accurate cascade graphic equalizer", IEEE SPL, 2017.
* K. Prawda, V. Välimäki & S. J. Schlecht, "Improved reverberation time control for feedback delay networks", DAFx, 2019.
* M. R. Schroeder, "New method of measuring reverberation time", JASA, 1965.
* R. S. Woodworth, *Experimental Psychology*, 1938.
* ITU-R BS.775, "Multichannel stereophonic sound system with and without accompanying picture".
* S. H. Linkwitz, "Active crossover networks for noncoincident drivers", JAES, 1976.
* D. W. Batteau, "The role of the pinna in human localization", Proc. Royal Society B, 1967.
* C. P. Brown & R. O. Duda, "A structural model for binaural sound synthesis", IEEE TSAP, 1998.
* ISO 9613-1:1993, attenuation of sound during propagation outdoors (atmospheric absorption).
* R. Bristow-Johnson, "Cookbook formulae for audio EQ biquad filter coefficients".
* J. O. Smith III, *Physical Audio Signal Processing*, CCRMA (online book).
