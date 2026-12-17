// VibeReverb - spectrum analyzer support (docs/ARCHITECTURE.md, section 7).
//
// SpectrumTap: a lock-free ring buffer. The audio thread pushes the mono sum of
// a signal; the UI thread reads the latest samples whenever it draws. A torn
// read only shows as a slightly wrong frame of the analyzer, never as a crash.
//
// ComputeSpectrumDb: Hann window and FFT (iterative radix-2), magnitude in dB
// per bin, normalized so that a full-scale sine reads 0 dB.
#pragma once

#include <array>
#include <atomic>
#include <cmath>
#include <complex>
#include <cstdint>
#include <vector>

namespace vr::dsp {

class SpectrumTap
{
public:
  static constexpr int kSize = 8192; // power of 2

  /** Audio thread. */
  void Push(const float* left, const float* right, int n)
  {
    uint32_t w = mWrite.load(std::memory_order_relaxed);
    for (int i = 0; i < n; i++, w++)
      mBuffer[w & (kSize - 1)].store(0.5f * (left[i] + right[i]), std::memory_order_relaxed);
    mWrite.store(w, std::memory_order_release);
  }

  /** UI thread: the latest n samples (n <= kSize), oldest first. */
  void Read(float* out, int n) const
  {
    const uint32_t end = mWrite.load(std::memory_order_acquire);
    for (int i = 0; i < n; i++)
      out[i] = mBuffer[(end - static_cast<uint32_t>(n) + static_cast<uint32_t>(i)) & (kSize - 1)].load(std::memory_order_relaxed);
  }

  /** Samples written so far (to tell whether audio is running). */
  uint32_t Written() const { return mWrite.load(std::memory_order_acquire); }

private:
  std::array<std::atomic<float>, kSize> mBuffer {};
  std::atomic<uint32_t> mWrite { 0 };
};

/** In-place iterative radix-2 FFT (size a power of 2). */
inline void Fft(std::vector<std::complex<float>>& x)
{
  const size_t n = x.size();
  for (size_t i = 1, j = 0; i < n; i++)
  {
    size_t bit = n >> 1;
    for (; j & bit; bit >>= 1)
      j ^= bit;
    j ^= bit;
    if (i < j)
      std::swap(x[i], x[j]);
  }
  for (size_t len = 2; len <= n; len <<= 1)
  {
    const double ang = -2. * 3.14159265358979323846 / static_cast<double>(len);
    const std::complex<float> wl(static_cast<float>(std::cos(ang)), static_cast<float>(std::sin(ang)));
    for (size_t i = 0; i < n; i += len)
    {
      std::complex<float> w(1.f, 0.f);
      for (size_t k = 0; k < len / 2; k++)
      {
        const std::complex<float> u = x[i + k];
        const std::complex<float> v = x[i + k + len / 2] * w;
        x[i + k] = u + v;
        x[i + k + len / 2] = u - v;
        w *= wl;
      }
    }
  }
}

/** Magnitude spectrum in dB (n / 2 bins) of the samples, with a Hann window. */
inline void ComputeSpectrumDb(const std::vector<float>& samples, std::vector<float>& db)
{
  const size_t n = samples.size();
  std::vector<std::complex<float>> x(n);
  for (size_t i = 0; i < n; i++)
  {
    const double w = 0.5 - 0.5 * std::cos(2. * 3.14159265358979323846 * i / static_cast<double>(n));
    x[i] = std::complex<float>(static_cast<float>(samples[i] * w), 0.f);
  }
  Fft(x);
  db.resize(n / 2);
  // A full-scale sine gives |X| = n / 4 with a Hann window.
  const float scale = 4.f / static_cast<float>(n);
  for (size_t k = 0; k < n / 2; k++)
    db[k] = 20.f * std::log10(std::abs(x[k]) * scale + 1e-9f);
}

} // namespace vr::dsp
