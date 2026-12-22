# VibeReverb: patents and freedom to operate

This file records, for every signal-processing and modelling method used in VibeReverb 1.0, where it comes from and why we believe it can be used freely. It is the reference for contributors: **every new DSP method must get an entry here before it is merged.**

> **This is not legal advice.** It is a technical record of the methods chosen and the reasons. Patent status was checked only superficially, and claim interpretation can be disputed. Before any commercial distribution, a freedom-to-operate search by a patent attorney is recommended. Items marked **⚠ To verify** have not been checked against patent databases.

## 1. Methods used, and their basis

| Method | Origin | Basis for use |
|---|---|---|
| Comb and all-pass reverberators | Schroeder, 1961–62 | Published more than 60 years ago. Any patents expired long ago |
| Orthogonal feedback matrix / FDN | Gerzon 1971–72; Stautner & Puckette 1982; Jot & Chaigne 1991 | Published decades ago. Any patents from that period (20-year term) have expired. **⚠ To verify:** exact numbers and expiry of Jot / France Télécom filings from the early 1990s |
| Householder feedback matrix | Householder 1958 (mathematics); Jot 1992 (FDN use) | A mathematical construct that was published long ago |
| Hadamard feedback matrix (Sylvester's construction with fixed column signs, fast Walsh–Hadamard transform; Paley's matrix of order 12) | Sylvester 1867, Hadamard 1893, Paley 1933 (mathematics); Stautner & Puckette 1982 (FDN whose feedback matrix is a signed permutation of a 4 × 4 Hadamard matrix); Jot & Chaigne 1991 (any orthogonal matrix) | The matrix and its use in an FDN were published decades ago. **An active US patent (US 8,345,887, Sony) claims an FDN whose output channels are taken from the matrix output, with a Hadamard matrix in dependent claims:** VibeReverb takes its outputs before the matrix, see section 2. **⚠ To verify** by a professional before distribution |
| Frequency-dependent decay by attenuation filters in each line | Jot & Chaigne 1991 | Same as above |
| Graphic-EQ attenuation filters (least-squares interaction matrix) | Välimäki & Liski 2017; Prawda, Schlecht & Välimäki 2019 | Published as academic papers. **⚠ To verify:** whether any patent was filed. Fallback: a simpler proportional design (independent shelving and peaking per band) with a small loss of accuracy |
| All-pass fractional delay interpolation | Laakso et al. 1996; Dattorro 1997 | Published textbook method, decades old |
| Time-varying feedback matrix (slow plane rotations between pairs of lines, before the Householder matrix) | Schlecht & Habets, "Time-varying feedback matrices in feedback delay networks and their application in artificial reverberation", *J. Acoust. Soc. Am.* 138(3), 2015 | Published academic method (2015). The paper is prior art against any later claim on what it discloses. A search of Google Patents in December 2026 found no patent claiming a time-varying or modulated FDN feedback matrix (see section 2). **⚠ To verify** by a professional search before commercial distribution |
| All-pass in each FDN line (a Schroeder all-pass taking the last quarter of each line's delay) | Schroeder, "Natural sounding artificial reverberation", *J. Audio Eng. Soc.* 10(3), 1962 (all-pass); all-passes inside the feedback loop: Gardner, "A realtime multichannel room simulator", 1992, and Dattorro, "Effect design part 1", *J. Audio Eng. Soc.* 45(9), 1997 | Published methods from 1962 to 1997, long in the public domain and used in many free reverbs (Freeverb 2000). No claim on them can be in force |
| Delay-line modulation | Lexicon / Griesinger, 1980s | The 1980s patents have expired. The implementation is a generic LFO with interpolated reads. **⚠ To verify:** whether any specific modulation scheme from the 2000s (random walk with specific statistics) is still protected; we use only a sine LFO and a filtered-noise LFO |
| Image-source method | Allen & Berry 1979; Borish 1984 | Published more than 40 years ago |
| Source orientation and directivity: a broadband first-order pattern p + (1 − p) cos θ applied to the direct path and to each image source, whose heading is mirrored by the same surfaces as its position; the late reverb level scaled by the pattern's mean power over the sphere | First-order patterns: textbook (Olson 1940s); directivity factor Q and the direct/reverberant balance: Hopkins & Stryker 1948; directional sources in image-source and auralization models: Savioja, Huopaniemi, Lokki & Väänänen, "Creating interactive virtual acoustic environments", *J. Audio Eng. Soc.* 47(9), 1999; mirrored source orientation: a direct consequence of Allen & Berry 1979 | Published methods from 1948 to 1999 and textbook geometry. Searched December 2026, see section 2 (Nokia US 12,407,999, Magic Leap US 10,735,884): their claims need elements that VibeReverb does not have. **⚠ To verify** by a professional |
| Early diffuse field (1.3): a sparse tapped delay line with fixed random taps whose gains follow the scattered energy of the room, 1 − (1 − s)ⁿ of the diffuse-field energy after n reflections, faded out (cos²) as the FDN builds up; channels decorrelated by Hadamard sign rows over groups of taps; specular images reduced by (1 − s)ⁿ | Tapped delay lines: Schroeder 1962 and 1970, Moorer, "About this reverberation business", *Computer Music Journal* 3(2), 1979; scattering coefficient and the specular/scattered split: Kuttruff, *Room Acoustics*; ISO 17497-1 (2004); diffuse-field energy: Kuttruff; Hadamard/Walsh sign patterns: Sylvester 1867, Walsh 1923 | Published methods and textbook relations, decades old. A search of Google Patents in December 2026 for tapped-delay early reverberation with a scattering envelope or a crossfade into a feedback network found only expired patents (e.g. US 4,215,242, 1980; US 4,338,581, 1982) and the Neunaber patent of section 2, whose claimed topology is not used. No velvet-noise or sparse-noise decorrelator is used (section 3): the taps are a fixed FIR in the manner of Moorer 1979. **⚠ To verify** by a professional |
| Energy balance of the early and late reverb (after 1.5.0): the diffuse field also carries the specular reflections of order 3 and up, their share taken from a Poisson distribution of the number of reflections; the late gain compensates the energy spread of the all-passes around the FDN; the FDN's input is coloured by the decay per band of the time before it | Number of reflections in time and its distribution, diffuse-field energy: Kuttruff, *Room Acoustics* (first edition 1973); all-pass impulse response: Schroeder 1962; attenuation per band proportional to the delay: Jot & Chaigne 1991 | Textbook relations and arithmetic on published filters. One quick web search in December 2026 found US 7,149,314 (Creative, expired 2023: absorbent all-passes in the loop, output normalized by the loop gain; not used). US 10,559,295 (active) came up too: it concerns the *Size* control, not these methods, see section 2. **⚠ To verify** by a professional |
| Sabine and Eyring formulas, ISO 9613-1 air absorption | 1900, 1930, 1993 | Scientific formulas and a published standard |
| Schroeder backward integration (EDC) | Schroeder 1965 | Published long ago |
| Waterfall (short-time Fourier spectra), T20/T30/EDT fits | Textbook STFT; ISO 3382-1 | A standard display and a published measurement standard |
| Polygon visibility of image sources, equivalent height under a vault | Borish 1984; own volume/area approximation | Published more than 40 years ago; generic geometry |
| RBJ biquad cookbook | Bristow-Johnson, 1990s | Freely published formulas |
| Microphone patterns and arrays (A/B, XY, ORTF, NOS, Blumlein, Decca tree) | Blumlein 1931; ORTF 1960s; Decca 1950s | Recording techniques that are many decades old. Their simulation uses textbook geometry |
| Diffuse-field coherence of two microphones (sin(kd)/kd; first-order patterns) and its synthesis by a Cholesky mix of decorrelated signals | Cook et al. 1955; textbook linear algebra | Published more than 70 years ago; standard mathematics |
| Woodworth ITD | Woodworth 1938 | Published long ago |
| Surround tree, fold-down and LFE | Decca tree (1950s) with rear/side capsules (Fukada et al., OCT and Hamasaki arrangements of the 1990s use other layouts); ITU-R BS.775 (1992–2012); Linkwitz-Riley 1976 | Textbook microphone geometry, a published standard's down-mix coefficients and a classic crossover filter. We use plain omni/cardioid capsules at user positions: no specific patented array layout |
| Torso echo | Own approximation (one delayed tap, gain and delay from elevation) | Generic geometry; deliberately not the Brown & Duda torso model nor any patented torso component |
| Spherical head-shadow filter (one-pole/one-zero) | Rayleigh (rigid sphere); Brown & Duda 1998 | The 1998 paper is prior art for anything it discloses. See section 2 for the related patents and how we stay clear of them |
| Pinna multi-echo model | Batteau 1967; Brown & Duda 1998 (echo delay formula and coefficients) | Published 59 and 28 years ago: anything patented at that time has expired (20-year term), and the papers are prior art against later claims on what they disclose. **⚠ To verify:** that no later patent claims this specific combination as used here |

## 2. Known active patents to stay clear of

| Patent | Holder | Approximate expiry | What it claims (summary) | How VibeReverb avoids it |
|---|---|---|---|---|
| **US 10,142,761** "Structural modeling of the head related impulse response" | Dolby | ~2035 | HRIR built from four components: spherical head, **pinna model with front/back asymmetry (tilt factor and difference filters)**, torso, **near-field**, convolved together | No front/back asymmetry model, no tilt factor, no difference filters and no near-field component. Claim 1 requires all of them together. The optional pinna model is only the 1998 multi-echo model. Related filings in the same family (e.g. WO 2015/134658) describe **polynomial notch-frequency tracks fitted to measured data**; we do not use that technique either |
| **US 11,751,000** "Method of modeling the acoustic effects of the human head" | Google (ex-Dysonics) | ~2040 | Head modelled by **ray tracing over half-plane sections** (rectangle or trapezoid plus semicircle), with **aspect-ratio** control, a far-field shadowing filter and **near-field compensation** | Spherical head only: no ray-traced cross-sections, no aspect ratio, no near-field compensation |

**Time-varying matrix (checked 2026-12-19).** No patent found that claims a time-varying or modulated feedback matrix. Nearest documents read, none of which claims it:

| Document | Holder | Status (Google Patents) | What it claims (summary) | Relation to VibeReverb |
|---|---|---|---|---|
| US 8,204,240 "Apparatus and method for artificial reverberation" | B. C. Neunaber | Active, ~2031 | A specific FDN topology (input filters and delays, a summing feedback node, and a separate filtered and delayed output path), with **fixed** feedback weights; dependent claims 14–15 cover modulated delay times within that topology | Matrix modulation is not claimed. VibeReverb's FDN does not use the claimed topology (no summing amplifier feeding a separate filtered output delay); its delay modulation is a generic sine LFO, prior art from the 1980s. **⚠ To verify** by a professional |
| US 8,908,875 (US 2013/0202125) "Electronic device with digital reverberator" (scattering delay network) | E. De Sena et al. | Active, ~2032 | Delay lines between wall nodes joined by a **fixed** scattering matrix | Not used |
| US 2002/0067836 "Method and device for artificial reverberation" | Parthus (Ceva) | Abandoned | Unitary tapped-delay reverberator | Not in force |
| US 2024/0196159 "Rendering reverberation" | Nokia | Application | Early-reflection rendering from scene parameters; FDN with a fixed unitary matrix | Not used |

**Hadamard matrix (checked 2026-12-22).** One active patent is close:

| Document | Holder | Status (Google Patents) | What it claims (summary) | Relation to VibeReverb |
|---|---|---|---|---|
| US 8,345,887 "Computationally efficient synthetic reverberation" (priority 2007-02-23) | Sony Interactive Entertainment | Active, ~2030-08; only a US document is listed in the family | Independent claims 1 (processor), 9 (method) and 15 (system): delay lines, a matrix transform of their outputs, the transformed signals fed back to the lines' inputs, and **a subset of the elements of the matrix output** used as the multi-channel reverberation signal. Dependent claims: Hadamard matrix, 16 × 16, fast Walsh–Hadamard transform, rows with the most sign changes, 7.1 | The independent claims do not depend on the kind of matrix, so they concern the Householder matrices as much as this one. VibeReverb reads every output channel from the delay lines **before** the matrix (and before the rotations), with its own gains; no element of the matrix output is ever sent out. The column signs of our Hadamard matrix also ensure that no output pattern equals a row of the matrix (checked by a test for every order), so an output is not such an element under another name either. **Keep both properties.** **⚠ To verify** by a professional before distribution, in particular in the US |

**Room size control (checked 2026-12-22). Open point.** One active US patent is close to the *Size* knob, which has been in VibeReverb since 1.0:

| Document | Holder | Status (Google Patents) | What it claims (summary) | Relation to VibeReverb |
|---|---|---|---|---|
| US 10,559,295 "Artificial reverberator room size control" (priority 2017-12-08) | J. S. Abel | Active, ~2038 | Claim 10: a control giving a perceived room size different from a nominal one, and a network of delay lines whose nominal lengths go with the nominal size, at least one length being changed by the control (dependent: feedback filters set for the reverberation time). Claim 8: the nominal decay time adjusted by such a control, taking the decay due to air absorption into account. Claims 1, 5 and 13 concern convolution and modal filters (not used) | **Claims 8 and 10 look close to *Size*,** which scales the room, hence the FDN's delay lengths and the decay time computed with air absorption. Prior art to put to a professional: the *SIZE* control of the Lexicon 480L (manual © 1993), a room size in metres that is a master control for the reverberation time; delay lengths derived from the room's mean free path (Jot & Chaigne 1991). **⚠ To verify** by a professional, in particular for the US; the claims were read as summaries |

**Source directivity (checked 2026-12-19).** Documents read:

| Document | Holder | Status | What it claims (summary) | Relation to VibeReverb |
|---|---|---|---|---|
| US 12,407,999 "Adjustment of reverberator based on source directivity" (priority GB 2117527, Dec. 2021) | Nokia | Granted 2025-09-02 | An apparatus that obtains directivity data, derives gain data and **direction-averaged gain data**, and **generates a bitstream** carrying the averaged gain and a room parameter for a renderer (MPEG-I style encoder) | VibeReverb has no bitstream, encoder or renderer split: the pattern is a single user parameter and its mean power is computed and used inside the same plug-in. Scaling the reverberant level by the source's sound power (directivity factor) is the Hopkins–Stryker relation of 1948, prior art. **⚠ To verify** by a professional |
| US 10,735,884 and continuation US 11,770,671 "Spatial audio for interactive audio environments" (priority 2018-06-18) | Magic Leap | Active, ~2039 | Per sound source in a virtual environment: a direct signal on a first bus and a reverberation signal on a second bus based on the source location (and, in the continuation, a reverb bus gain adjusted from the source–listener distance), presented to a listener | Directivity is described in the text but not required by these claims. Not specific to this feature: the claims are broad and concern positional reverberation in general (virtual environments, wearable devices). VibeReverb's late level does not depend on the source–listener distance. **⚠ To verify** by a professional, as for the rest of the engine |

The claim summaries above were read from Google Patents in December 2026. The expiry dates are Google's estimates. **⚠ To verify** by a professional before distribution.

## 3. Areas deliberately avoided in v1

These are active areas with patents that have not been checked. They are kept out of v1 to stay safe:

* Velvet-noise and sparse-noise reverberators and their decorrelators. **⚠ To verify.**
* Directional / spatial FDNs coupled to Ambisonics or object-based rendering (MPEG-H and similar renderers).
* Personalized or measured HRTF methods, anthropometric pinna fitting, notch tracking from measured data, and HRTF interpolation.
* Machine-learning parameter estimation from recordings.
* Any "blind" RT60 estimation of the input signal.

## 4. Data used by the factory presets

The presets use dimensions and decay times from published sources (see `src/state/FactoryPresets.h`): building dimensions (Wigmore Hall, the Musikverein, the Pantheon), and measured reverberation times from papers and surveys (for example Martellotta, *Journal of Sound and Vibration*, 2016, on the Roman papal basilicas; Alberdi et al., *Acoustics*, 2024, on 66 Baroque churches). These are facts, not protected expression: only the numbers are used, and no measured impulse response or recording is included. The material absorption coefficients are generic textbook values.

## 5. Third-party code

| Component | Licence | Use |
|---|---|---|
| iPlug2 | iPlug2 licence (zlib style) | Plug-in framework and UI |
| NanoVG with OpenGL (through iPlug2) | zlib | Drawing |
| VST3 SDK | MIT | VST3 wrapper |
| CLAP SDK and helpers | MIT | CLAP wrapper |
| RtAudio, RtMidi (standalone app only) | MIT style | Audio and MIDI devices |
| ASIO support in RtAudio (standalone app only) | Steinberg ASIO SDK, GPL v3 option | ASIO devices |
| Test framework | Own code | Unit tests |

VibeReverb itself is released under the GNU General Public License v3.

## 6. Review log

| Date | Change |
|---|---|
| 2026-12-16 | First record (M1 to M5 methods) |
| 2026-12-17 | M6: head, torso and pinna models; the Dolby and Google patents of section 2 read and avoided |
| 2026-12-17 | M7: polygon image sources, vaults, impulse analysis (STFT, Schroeder EDC, ISO 3382-1 fits) |
| 2026-12-17 | M8 (1.0): church presets from published data; no new DSP method |
| 2026-12-19 | 1.1: time-varying feedback matrix (Schlecht & Habets 2015); patent search recorded in section 2 |
| 2026-12-19 | 1.1: all-pass in each FDN line (Schroeder 1962, Gardner 1992, Dattorro 1997); public domain |
| 2026-12-19 | 1.2: source orientation and directivity (textbook first-order pattern, Hopkins & Stryker 1948, Savioja et al. 1999); Nokia and Magic Leap patents read, section 2 |
| 2026-12-21 | 1.3: early diffuse field (tapped delay line after Schroeder and Moorer 1979, scattering after Kuttruff and ISO 17497-1); quick patent search recorded in section 1 |
| 2026-12-22 | Early/late energy balance after a comparison with real rooms: textbook relations; US 7,149,314 (expired) noted, section 1; US 10,559,295 (active) found close to the existing *Size* control, section 2, open point |
