# VibeReverb DSP tests: plain C++, no iPlug2 dependency.
add_library(VibeReverbDsp STATIC
  ../src/dsp/AttenuationEq.cpp
  ../src/dsp/DesignWorker.cpp
  ../src/dsp/Fdn.cpp
  ../src/dsp/ReverbEngine.cpp
  ../src/dsp/ReflectionEq.cpp
  ../src/dsp/EarlyReflections.cpp
  ../src/dsp/EarlyDiffuse.cpp
  ../src/dsp/ParametricEq.cpp
)
target_include_directories(VibeReverbDsp PUBLIC ../src)
target_compile_features(VibeReverbDsp PUBLIC cxx_std_17)
if(MSVC)
  target_compile_options(VibeReverbDsp PRIVATE /W4 /fp:fast)
endif()

add_executable(VibeReverbTests DspTests.cpp TestFramework.h)
target_link_libraries(VibeReverbTests PRIVATE VibeReverbDsp)

add_test(NAME VibeReverbTests COMMAND VibeReverbTests)
