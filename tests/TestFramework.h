// VibeReverb - minimal test framework (no external dependency).
//
//   TEST_CASE("name") { CHECK(a == b); CHECK_MSG(x < 1, "x = %g", x); }
//
// Every test runs in registration order; the process returns 1 if any check failed.
#pragma once

#include <cstdio>
#include <functional>
#include <string>
#include <vector>

namespace vrtest {

struct TestCase
{
  std::string name;
  std::function<void()> fn;
};

inline std::vector<TestCase>& Registry()
{
  static std::vector<TestCase> tests;
  return tests;
}

inline int& FailureCount()
{
  static int failures = 0;
  return failures;
}

inline int& CheckCount()
{
  static int checks = 0;
  return checks;
}

struct Registrar
{
  Registrar(const char* name, std::function<void()> fn) { Registry().push_back({ name, std::move(fn) }); }
};

} // namespace vrtest

#define VR_CONCAT_INNER(a, b) a##b
#define VR_CONCAT(a, b) VR_CONCAT_INNER(a, b)

#define TEST_CASE(name)                                                                       \
  static void VR_CONCAT(vrTestFn_, __LINE__)();                                               \
  static vrtest::Registrar VR_CONCAT(vrTestReg_, __LINE__)(name, &VR_CONCAT(vrTestFn_, __LINE__)); \
  static void VR_CONCAT(vrTestFn_, __LINE__)()

#define CHECK_MSG(cond, ...)                                                                  \
  do {                                                                                        \
    vrtest::CheckCount()++;                                                                   \
    if (!(cond)) {                                                                            \
      vrtest::FailureCount()++;                                                               \
      std::printf("  FAILED %s:%d: %s -- ", __FILE__, __LINE__, #cond);                       \
      std::printf(__VA_ARGS__);                                                               \
      std::printf("\n");                                                                      \
    }                                                                                         \
  } while (0)

#define CHECK(cond) CHECK_MSG(cond, "%s", "")
