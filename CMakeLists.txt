# VibeReverb - top-level build script.
#
# Usage (Visual Studio 2026, CMake >= 4.2):
#   cmake --preset vs2026
#   cmake --build --preset vs2026-release
#
# iPlug2 (with the VST3 and CLAP SDKs) is expected in dependencies/iPlug2.
# Pass -DIPLUG2_DIR=<path> to use another copy.

cmake_minimum_required(VERSION 3.21)
project(VibeReverb VERSION 1.2.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(IPLUG2_DIR "${CMAKE_CURRENT_SOURCE_DIR}/dependencies/iPlug2" CACHE PATH "iPlug2 root directory")
if(NOT EXISTS "${IPLUG2_DIR}/iPlug2.cmake")
  message(FATAL_ERROR "iPlug2 not found in ${IPLUG2_DIR}. See README.md.")
endif()

# Do not copy plug-ins into the user's VST3/CLAP folders unless asked to.
option(IPLUG_DEPLOY_PLUGINS "Deploy built plugins to system directories" OFF)

include(${IPLUG2_DIR}/iPlug2.cmake)
find_package(iPlug2 REQUIRED)

enable_testing()

# DSP engine + unit tests (no iPlug2 dependency).
add_subdirectory(tests)

add_subdirectory(plugin)
