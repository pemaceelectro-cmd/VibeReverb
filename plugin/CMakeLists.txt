# VibeReverb plug-in targets: VibeReverb-app (standalone, for debugging),
# VibeReverb-vst3 and VibeReverb-clap. Output goes to <build>/out.

set(VR_SRC_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../src")

iplug_add_plugin(VibeReverb
  SOURCES
    VibeReverb.cpp
    VibeReverb.h
    config.h
    resources/resource.h
    ${VR_SRC_DIR}/state/Parameters.cpp
    ${VR_SRC_DIR}/state/Parameters.h ${VR_SRC_DIR}/state/FactoryPresets.h
    ${VR_SRC_DIR}/dsp/Smoother.h
    ${VR_SRC_DIR}/dsp/DelayLine.h ${VR_SRC_DIR}/dsp/Biquad.h ${VR_SRC_DIR}/dsp/Allpass.h
    ${VR_SRC_DIR}/dsp/DecayBands.h
    ${VR_SRC_DIR}/dsp/AttenuationEq.h ${VR_SRC_DIR}/dsp/AttenuationEq.cpp
    ${VR_SRC_DIR}/dsp/Fdn.h ${VR_SRC_DIR}/dsp/Fdn.cpp
    ${VR_SRC_DIR}/dsp/DesignWorker.h ${VR_SRC_DIR}/dsp/DesignWorker.cpp
    ${VR_SRC_DIR}/dsp/ReverbEngine.h ${VR_SRC_DIR}/dsp/ReverbEngine.cpp
    ${VR_SRC_DIR}/dsp/ReflectionEq.h ${VR_SRC_DIR}/dsp/ReflectionEq.cpp
    ${VR_SRC_DIR}/dsp/EarlyReflections.h ${VR_SRC_DIR}/dsp/EarlyReflections.cpp
    ${VR_SRC_DIR}/dsp/EarlyDiffuse.h ${VR_SRC_DIR}/dsp/EarlyDiffuse.cpp
    ${VR_SRC_DIR}/dsp/ParametricEq.h ${VR_SRC_DIR}/dsp/ParametricEq.cpp ${VR_SRC_DIR}/dsp/Spectrum.h
    ${VR_SRC_DIR}/acoustics/Vec3.h ${VR_SRC_DIR}/acoustics/AirAbsorption.h ${VR_SRC_DIR}/acoustics/Materials.h
    ${VR_SRC_DIR}/acoustics/Room.h ${VR_SRC_DIR}/acoustics/ImageSources.h
    ${VR_SRC_DIR}/ui/DecayGraph.h ${VR_SRC_DIR}/ui/DecayGraph.cpp
    ${VR_SRC_DIR}/ui/PlanView.h ${VR_SRC_DIR}/ui/PlanView.cpp
    ${VR_SRC_DIR}/ui/ArrayView.h ${VR_SRC_DIR}/ui/ArrayView.cpp
    ${VR_SRC_DIR}/ui/EqGraph.h ${VR_SRC_DIR}/ui/EqGraph.cpp
    ${VR_SRC_DIR}/ui/Visualize.h ${VR_SRC_DIR}/ui/Visualize.cpp
    ${VR_SRC_DIR}/dsp/Surround.h ${VR_SRC_DIR}/dsp/ImpulseAnalysis.h
    ${VR_SRC_DIR}/spatial/MicArray.h
    ${VR_SRC_DIR}/ui/Theme.h
    ${VR_SRC_DIR}/ui/Controls.h
    ${VR_SRC_DIR}/ui/Controls.cpp
  RESOURCES
    resources/fonts/Roboto-Regular.ttf
    resources/fonts/Roboto-Bold.ttf
  FORMATS APP VST3 CLAP
)

# Engine and UI sources live in src/ (see docs/ARCHITECTURE.md, section 2).
target_include_directories(_VibeReverb-base INTERFACE "${VR_SRC_DIR}")
