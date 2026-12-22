# VibeReverb: techniques and sources

This file lists every technique used in VibeReverb 1.0, where it is implemented, and the published sources it comes from. The patent status of each method is in [PATENTS.md](PATENTS.md); the design itself is in [ARCHITECTURE.md](ARCHITECTURE.md).

Some sources were not consulted in full but are cited for the method they introduced. They are marked "(cited for the method)".

## 1. Room acoustics

| Technique | Where | Sources |
|---|---|---|
| Image-source method, shoebox, orders 1 and 2 | `src/acoustics/ImageSources.h` | Allen & Berry 1979 [1] |
| Image sources in a polygonal plan: mirrors across walls, visibility of each reflection point, walls hiding paths in non-convex rooms | `src/acoustics/Polygon.h` | Borish 1984 [2] |
| Floor and ceiling mirrors combined with the wall mirrors (vertical walls) | `src/acoustics/ImageSources.h` | Allen & Berry 1979 [1]; Borish 1984 [2] |
| Reverberation time, Sabine formula | `src/acoustics/Room.h` | Sabine 1900 [3]; Kuttruff [4] |
| Reverberation time, Eyring formula (default) | `src/acoustics/Room.h` | Eyring 1930 [5]; Kuttruff [4] |
| Air absorption: attenuation per metre from temperature, humidity and pressure, and the energy constant *m* (4mV term) | `src/acoustics/AirAbsorption.h` | ISO 9613-1:1993 [6] |
| Speed of sound from the temperature | `src/acoustics/AirAbsorption.h` | Textbook formula (c = 331.3 √(1 + T/273.15)) [4] |
| Mean free path 4V/S | `src/acoustics/Room.h` | Kuttruff [4] |
| Absorption coefficients of 22 materials (6 octave bands) | `src/acoustics/Materials.h` | Everest & Pohlmann [7]; Long [8]; university course tables (typical values, not product data) |
| Materials mapped to the 12 decay bands by interpolation in log-frequency | `src/acoustics/Materials.h` | Own (plain interpolation) |
| Vault volume: barrel vault (π/4 × rise per unit floor area), dome (2/3 × rise) | `src/acoustics/Room.h` | Elementary geometry (half-ellipse and spherical-cap approximations) |
| Ceiling area of a vault from the half-ellipse arc | `src/acoustics/Room.h` | Ramanujan's approximation of the ellipse perimeter (1914) [9] |
| Equivalent flat ceiling (volume / floor area) for the image sources under a vault | `src/acoustics/Room.h` | Own approximation |
| Reflection classes (wall, ceiling, floor, combinations) filtered by their materials and the air: reflection factor √(1 − α) per surface hit | `src/dsp/EarlyReflections.cpp` | Allen & Berry [1] (one reflection coefficient per surface), made frequency-dependent with the material tables |
| Reflection filter: low shelf, five peaking filters and a high shelf fitted by least squares to the 12 band values | `src/dsp/ReflectionEq.h` | Same design as the attenuation filters [15], [16] |

## 2. Late reverberation

| Technique | Where | Sources |
|---|---|---|
| Feedback delay network (FDN) | `src/dsp/Fdn.h` | Gerzon 1971–72 [10]; Stautner & Puckette 1982 [11]; Jot & Chaigne 1991 [12] |
| Householder feedback matrix, A = I − (2/N)·1·1ᵀ | `src/dsp/Fdn.h` | Householder 1958 [13]; Jot 1992 [14] |
| Nested Householder matrix (Kronecker product H₄ ⊗ H_{N/4}) | `src/dsp/Fdn.h` | Jot 1992 [14] |
| Hadamard feedback matrix: Sylvester's construction (4, 8, 16, 32 lines) and Paley's of order 12 (12, 24 lines) | `src/dsp/Fdn.cpp` | Sylvester 1867 [50]; Paley 1933 [51]; Stautner & Puckette 1982 [11] |
| Frequency-dependent decay: an attenuation filter per delay line, gain per band = −60 · delay / T60 dB | `src/dsp/AttenuationEq.h` | Jot & Chaigne 1991 [12] |
| Attenuation filter as a graphic equalizer, least-squares design with the band interaction matrix | `src/dsp/AttenuationEq.h` | Välimäki & Liski 2017 [15]; Prawda, Schlecht & Välimäki 2019 [16] |
| Mutually prime delay lengths spread over the room's mean free path | `src/dsp/Fdn.cpp` | Schroeder 1962 [17]; Jot & Chaigne [12] |
| Schroeder all-pass diffusers (input diffusion, output decorrelation) | `src/dsp/Allpass.h` | Schroeder 1962 [17] |
| Delay modulation by a slow sine per line (quadrature oscillator) | `src/dsp/Fdn.h` | Dattorro 1997 [18]; generic LFO |
| First-order all-pass fractional delay for modulated lines | `src/dsp/Fdn.h` | Laakso et al. 1996 [19]; Dattorro 1997 [18] |
| Cubic (and, for very short delays, linear) interpolation for gliding delays: early taps, pre-delay | `src/dsp/DelayLine.h` | Laakso et al. 1996 [19] |
| Decorrelated FDN outputs from sign patterns (Walsh functions) | `src/dsp/Fdn.cpp` | Walsh 1923 [20] (orthogonal sign sequences); Jot [14] |
| Time-varying feedback matrix: slow plane rotations between pairs of lines, before the Householder matrix (1.1) | `src/dsp/Fdn.cpp` | Schlecht & Habets 2015 [44] |
| Schroeder all-pass in each FDN line, inside the feedback loop (1.1) | `src/dsp/Fdn.cpp` | Schroeder 1962 [17]; Gardner 1992 [45]; Dattorro 1997 [18] |
| Source orientation and directivity: first-order pattern on the direct path and each image source, heading mirrored with the image; late level scaled by the radiated power (1.2) | `src/acoustics/Room.h`, `src/acoustics/ImageSources.h`, `src/dsp/EarlyReflections.cpp` | Allen & Berry 1979 [1]; Hopkins & Stryker 1948 [46]; Savioja et al. 1999 [47] |
| Early diffuse field: fixed sparse tapped delay line, gains from the share of the diffuse field that the image sources do not render (scattered energy and specular orders 3 and up, Poisson-distributed reflection count), faded into the FDN; specular images reduced by (1 − s)ⁿ (1.3) | `src/dsp/EarlyDiffuse.cpp`, `src/dsp/ReverbEngine.cpp`, `src/dsp/EarlyReflections.cpp` | Schroeder 1962 [17]; Moorer 1979 [48]; Kuttruff [4]; ISO 17497-1 [49] |
| Late level, colour and start time from the room (diffuse-field energy, mixing time, all-pass spread compensated) | `src/dsp/ReverbEngine.cpp` | Kuttruff [4] (diffuse-field energy density) |
| Click-free changes: parameter smoothing and crossfades of structural changes | `src/dsp/ReverbEngine.cpp`, `src/dsp/Smoother.h` | Standard practice (one-pole smoothing, equal-power crossfade) |

## 3. Microphones, surround and binaural

| Technique | Where | Sources |
|---|---|---|
| First-order polar patterns, p + (1 − p)·cos θ | `src/spatial/MicArray.h` | Textbook microphone theory [21] |
| Stereo arrays: A/B, XY, ORTF, NOS, Blumlein, Decca tree, Mid-Side | `src/spatial/MicArray.h` | Blumlein 1931 [22]; ORTF and NOS (1960s broadcast practice); Decca tree (1950s); Streicher & Everest [21] |
| Diffuse-field coherence of two capsules: sin(kd)/kd for omnis, extended to first-order patterns | `src/spatial/MicArray.h` | Cook et al. 1955 [23]; Elko 2001 [24] (cited for the method) |
| Coherence imposed on decorrelated late signals by a Cholesky factor, in two frequency bands | `src/dsp/ReverbEngine.cpp` | Textbook linear algebra (Cholesky decomposition) |
| Surround tree (Decca tree in front, cardioids at the rear and sides) | `src/spatial/MicArray.h` | Recording practice; plain capsules at user positions, no patented array layout (see PATENTS.md) |
| Fold-down of 5.1 and 7.1 to narrower outputs | `src/dsp/Surround.h` | ITU-R BS.775 [25] |
| LFE low-pass: 4th-order Linkwitz-Riley | `src/dsp/Surround.h` | Linkwitz 1976 [26] |
| Interaural time difference of a spherical head | `src/spatial/MicArray.h` | Woodworth 1938 [27] |
| Head shadow: one-pole/one-zero filter of the spherical head | `src/spatial/MicArray.h` | Brown & Duda 1998 [28]; Rayleigh (rigid sphere) [29] (cited for the method) |
| Torso echo: one delayed tap, gain and delay from the elevation | `src/spatial/MicArray.h` | Own approximation |
| Pinna echoes: a few short delayed taps with angle-dependent delays | `src/spatial/MicArray.h` | Batteau 1967 [30]; Brown & Duda 1998 [28] |

## 4. Filters and equalizers

| Technique | Where | Sources |
|---|---|---|
| Biquad filters, transposed direct form II | `src/dsp/Biquad.h` | Smith [31] |
| Bell, shelf, notch, band-pass, high- and low-pass coefficients | `src/dsp/Biquad.h`, `src/dsp/ParametricEq.cpp` | Bristow-Johnson, Audio EQ Cookbook [32] |
| Steep high- and low-pass (12 to 48 dB/oct) as cascaded Butterworth sections | `src/dsp/ParametricEq.cpp` | Butterworth 1930 [33] |
| Four filter chains at once with SSE | `src/dsp/EarlyReflections.cpp` | Own (vectorization) |

## 5. Analysis and display

| Technique | Where | Sources |
|---|---|---|
| Spectrum analyzer: Hann window, radix-2 FFT | `src/dsp/Spectrum.h` | Cooley & Tukey 1965 [34]; Harris 1978 [35] |
| Offline rendering of the impulse response on a worker thread | `src/dsp/ImpulseAnalysis.h`, `src/dsp/ImpulseWorker.h` | Own |
| Waterfall: short-time spectra (2048-point Hann window) on a log-frequency grid | `src/dsp/ImpulseAnalysis.h` | Textbook short-time Fourier transform [31] |
| Energy decay curve by backward integration | `src/dsp/ImpulseAnalysis.h` | Schroeder 1965 [36] |
| 1/3-octave band filtering for the decay curves | `src/dsp/ImpulseAnalysis.h` | IEC 61260 [37] (band layout); RBJ band-pass sections [32] |
| T20, T30 and EDT by line fits on the decay curve | `src/dsp/ImpulseAnalysis.h` | ISO 3382-1:2009 [38] |
| Hidden-line drawing of the waterfall (slices drawn back to front, filled) | `src/ui/Visualize.cpp` | Painter's algorithm (standard computer graphics) |

## 6. Data for the factory presets

| Space | Data used | Sources |
|---|---|---|
| Room | Furnished living room, about 0.5 s | Domestic room surveys (Perkin et al.; BRE; a Korean field study, 0.48 s) |
| Studio | Live room, 0.4 to 0.6 s at 500 Hz | Studio design practice [7] |
| Stage | Scoring stage, about 0.9 to 1.4 s | Studio design practice [7] |
| Chamber hall | Wigmore Hall, London: 22.9 × 12.3 m, 2,870 m³, about 1.5 s occupied | Arup, Proceedings of the Institute of Acoustics, 2006 |
| Hall | Musikverein, Vienna: 48.9 × 19.1 × 17.75 m, about 2.0 s occupied | Beranek [39]; Gade [40] |
| Church | Stone church, 3 to 5 s | Surveys of 36 churches; Cistercian abbeys of 7,000 to 15,000 m³ |
| Cathedral | St John Lateran (120,000 m³, 5.7 s); Murcia (4.5 s at 125 Hz, 2.3 s at 4 kHz) | Martellotta 2016 [41]; Girón et al., Institute of Acoustics [42] |
| Basilica | Roman papal basilicas, 4 to 7 s empty | Martellotta 2016 [41] |
| Baroque church | Latin cross churches, long decays | Alberdi et al. 2024 [43] |
| Rotunda | The Pantheon, Rome: 43.3 m diameter, walls and dome of about 21.7 m | Building dimensions (public data); the decay is the room model's, as no ISO 3382 measurement was found |

## 7. Bibliography

Links: a DOI where the work has one (it leads to the publisher's page), the AES E-Library page for AES papers, or the official page of a standard. "Free copy" links point to a copy published by the author or a university. Books and some old works have no link. Some publisher pages require a subscription.

1. J. B. Allen & D. A. Berry, "Image method for efficiently simulating small-room acoustics", *J. Acoust. Soc. Am.* 65(4), 1979. [doi:10.1121/1.382599](https://doi.org/10.1121/1.382599)
2. J. Borish, "Extension of the image model to arbitrary polyhedra", *J. Acoust. Soc. Am.* 75(6), 1984. [doi:10.1121/1.390983](https://doi.org/10.1121/1.390983)
3. W. C. Sabine, *Reverberation*, The American Architect, 1900 (in *Collected Papers on Acoustics*, 1922).
4. H. Kuttruff, *Room Acoustics*, CRC Press (6th ed., 2016).
5. C. F. Eyring, "Reverberation time in 'dead' rooms", *J. Acoust. Soc. Am.* 1(2), 1930. [doi:10.1121/1.1915175](https://doi.org/10.1121/1.1915175)
6. ISO 9613-1:1993, *Acoustics — Attenuation of sound during propagation outdoors — Part 1: Calculation of the absorption of sound by the atmosphere*. [iso.org](https://www.iso.org/standard/17426.html)
7. F. A. Everest & K. C. Pohlmann, *Master Handbook of Acoustics*, McGraw-Hill.
8. M. Long, *Architectural Acoustics*, 2nd ed., Academic Press, 2014.
9. S. Ramanujan, "Modular equations and approximations to π", *Quarterly Journal of Mathematics* 45, 1914.
10. M. A. Gerzon, "Synthetic stereo reverberation", *Studio Sound*, 1971–72.
11. J. Stautner & M. Puckette, "Designing multi-channel reverberators", *Computer Music Journal* 6(1), 1982. [doi:10.2307/3680358](https://doi.org/10.2307/3680358) · [free copy](https://www.ee.columbia.edu/~dpwe/e4896/papers/StautP82-reverb.pdf)
12. J.-M. Jot & A. Chaigne, "Digital delay networks for designing artificial reverberators", 90th AES Convention, paper 3030, 1991. [AES E-Library](https://aes2.org/publications/elibrary-page/?id=5663)
13. A. S. Householder, "Unitary triangularization of a nonsymmetric matrix", *Journal of the ACM* 5(4), 1958. [doi:10.1145/320941.320947](https://doi.org/10.1145/320941.320947)
14. J.-M. Jot, *Étude et réalisation d'un spatialisateur de sons par modèles physiques et perceptifs*, PhD thesis, Télécom Paris, 1992 (cited for the method).
15. V. Välimäki & J. Liski, "Accurate cascade graphic equalizer", *IEEE Signal Processing Letters* 24(2), 2017. [doi:10.1109/LSP.2016.2645280](https://doi.org/10.1109/LSP.2016.2645280)
16. K. Prawda, V. Välimäki & S. J. Schlecht, "Improved reverberation time control for feedback delay networks", DAFx 2019, Birmingham, pp. 299–306. [DAFx paper archive](https://dafx.de/paper-archive/details/JbPmKKJc3yrN_fd36-MBoQ)
17. M. R. Schroeder, "Natural sounding artificial reverberation", *J. Audio Eng. Soc.* 10(3), 1962. [AES E-Library](https://aes2.org/publications/elibrary-page/?id=849) · [free copy](https://hajim.rochester.edu/ece/sites/zduan/teaching/ece472/reading/Schroeder_1962.pdf)
18. J. Dattorro, "Effect design, Part 1: Reverberator and other filters", *J. Audio Eng. Soc.* 45(9), 1997. [AES E-Library](https://aes2.org/publications/elibrary-page/?id=10160) · [free copy](https://ccrma.stanford.edu/~dattorro/EffectDesignPart1.pdf)
19. T. I. Laakso, V. Välimäki, M. Karjalainen & U. K. Laine, "Splitting the unit delay", *IEEE Signal Processing Magazine* 13(1), 1996. [doi:10.1109/79.482137](https://doi.org/10.1109/79.482137)
20. J. L. Walsh, "A closed set of normal orthogonal functions", *American Journal of Mathematics* 45, 1923. [doi:10.2307/2387224](https://doi.org/10.2307/2387224)
21. R. Streicher & F. A. Everest, *The New Stereo Soundbook*, Audio Engineering Associates.
22. A. D. Blumlein, British patent 394,325, 1931 (expired; cited for the method).
23. R. K. Cook, R. V. Waterhouse, R. D. Berendt, S. Edelman & M. C. Thompson, "Measurement of correlation coefficients in reverberant sound fields", *J. Acoust. Soc. Am.* 27(6), 1955. [doi:10.1121/1.1908122](https://doi.org/10.1121/1.1908122)
24. G. W. Elko, "Spatial coherence functions for differential microphones in isotropic noise fields", in *Microphone Arrays*, Springer, 2001 (cited for the method). [doi:10.1007/978-3-662-04619-7_4](https://doi.org/10.1007/978-3-662-04619-7_4)
25. ITU-R BS.775, *Multichannel stereophonic sound system with and without accompanying picture*. [itu.int](https://www.itu.int/rec/R-REC-BS.775)
26. S. H. Linkwitz, "Active crossover networks for noncoincident drivers", *J. Audio Eng. Soc.* 24(1), 1976. [AES E-Library](https://aes2.org/publications/elibrary-page/?id=2649)
27. R. S. Woodworth, *Experimental Psychology*, Holt, 1938.
28. C. P. Brown & R. O. Duda, "A structural model for binaural sound synthesis", *IEEE Transactions on Speech and Audio Processing* 6(5), 1998. [doi:10.1109/89.709673](https://doi.org/10.1109/89.709673)
29. Lord Rayleigh, *The Theory of Sound*, 1877–78 (cited for the method).
30. D. W. Batteau, "The role of the pinna in human localization", *Proceedings of the Royal Society B* 168, 1967. [doi:10.1098/rspb.1967.0058](https://doi.org/10.1098/rspb.1967.0058)
31. J. O. Smith III, *Introduction to Digital Filters* and *Spectral Audio Signal Processing*, CCRMA, Stanford (free online books). [Digital Filters](https://ccrma.stanford.edu/~jos/filters/) · [Spectral Audio Signal Processing](https://ccrma.stanford.edu/~jos/sasp/)
32. R. Bristow-Johnson, "Cookbook formulae for audio EQ biquad filter coefficients" (Audio EQ Cookbook). [W3C note](https://www.w3.org/TR/audio-eq-cookbook/)
33. S. Butterworth, "On the theory of filter amplifiers", *Wireless Engineer* 7, 1930.
34. J. W. Cooley & J. W. Tukey, "An algorithm for the machine calculation of complex Fourier series", *Mathematics of Computation* 19, 1965. [doi:10.1090/S0025-5718-1965-0178586-1](https://doi.org/10.1090/S0025-5718-1965-0178586-1)
35. F. J. Harris, "On the use of windows for harmonic analysis with the discrete Fourier transform", *Proceedings of the IEEE* 66(1), 1978. [doi:10.1109/PROC.1978.10837](https://doi.org/10.1109/PROC.1978.10837)
36. M. R. Schroeder, "New method of measuring reverberation time", *J. Acoust. Soc. Am.* 37(3), 1965. [doi:10.1121/1.1909343](https://doi.org/10.1121/1.1909343)
37. IEC 61260-1:2014, *Electroacoustics — Octave-band and fractional-octave-band filters — Part 1: Specifications*. [iec.ch](https://webstore.iec.ch/en/publication/5063)
38. ISO 3382-1:2009, *Acoustics — Measurement of room acoustic parameters — Part 1: Performance spaces*. [iso.org](https://www.iso.org/standard/40979.html)
39. L. Beranek, *Concert Halls and Opera Houses: Music, Acoustics, and Architecture*, Springer, 2nd ed., 2004.
40. A. C. Gade, "Acoustics in halls for speech and music", in *Springer Handbook of Acoustics*, 2007.
41. F. Martellotta, "Understanding the acoustics of Papal Basilicas in Rome by means of a coupled-volumes approach", *Journal of Sound and Vibration* 382, 2016. [doi:10.1016/j.jsv.2016.07.007](https://doi.org/10.1016/j.jsv.2016.07.007)
42. S. Girón, L. Álvarez-Morales, M. Galindo & T. Zamarreño, "Acoustic evaluation of the cathedrals of Murcia and Toledo, Spain", Proceedings of the Institute of Acoustics.
43. E. Alberdi, M. Galindo, Á. L. León-Rodríguez & J. León, "Acoustics in Baroque Catholic Church Spaces", *Acoustics* 6(4), 2024. [doi:10.3390/acoustics6040051](https://doi.org/10.3390/acoustics6040051)
44. S. J. Schlecht & E. A. P. Habets, "Time-varying feedback matrices in feedback delay networks and their application in artificial reverberation", *J. Acoust. Soc. Am.* 138(3), 2015.
45. W. G. Gardner, "A realtime multichannel room simulator", *J. Acoust. Soc. Am.* 92(4), 1992 (abstract, 124th ASA meeting).
46. H. F. Hopkins & N. R. Stryker, "A proposed loudness-efficiency rating for loudspeakers and the determination of system power requirements for enclosures", *Proc. IRE* 36(3), 1948.
47. L. Savioja, J. Huopaniemi, T. Lokki & R. Väänänen, "Creating interactive virtual acoustic environments", *J. Audio Eng. Soc.* 47(9), 1999.
48. J. A. Moorer, "About this reverberation business", *Computer Music Journal* 3(2), 1979, pp. 13–28.
49. ISO 17497-1:2004, *Acoustics — Sound-scattering properties of surfaces — Part 1: Measurement of the random-incidence scattering coefficient in a reverberation room*.
50. J. J. Sylvester, "Thoughts on inverse orthogonal matrices, simultaneous sign-successions, and tessellated pavements in two or more colours", *Philosophical Magazine* 34, 1867.
51. R. E. A. C. Paley, "On orthogonal matrices", *Journal of Mathematics and Physics* 12, 1933.
