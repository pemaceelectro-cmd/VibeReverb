// VibeReverb - worker thread for the Visualize tab (docs/ARCHITECTURE.md, sections 8.2 and 9.3).
//
// Request() hands over new settings; a render already running is cancelled and
// restarted with them. The thread renders the impulse response offline (its own
// engine, at 48 kHz whatever the host rate), analyses it and publishes the
// result, which the UI reads with Latest(). The audio thread is never involved.
#pragma once

#include "dsp/ImpulseAnalysis.h"

#include <atomic>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <thread>

namespace vr::dsp {

class ImpulseWorker
{
public:
  static constexpr double kFs = 48000.;

  ~ImpulseWorker()
  {
    {
      std::lock_guard<std::mutex> lock(mMutex);
      mQuit = true;
      mGeneration++;
    }
    mCv.notify_all();
    if (mThread.joinable())
      mThread.join();
  }

  /** New settings to render (the thread starts on the first request). */
  void Request(const ReverbSettings& settings)
  {
    {
      std::lock_guard<std::mutex> lock(mMutex);
      mPending = settings;
      mHasPending = true;
      mGeneration++;
      mBusy = true;
      if (!mThread.joinable())
        mThread = std::thread([this]() { Run(); });
    }
    mCv.notify_all();
  }

  /** The latest finished analysis (null before the first one). */
  std::shared_ptr<const ImpulseAnalysis> Latest() const
  {
    std::lock_guard<std::mutex> lock(mMutex);
    return mResult;
  }

  /** True from a request until its result is published. */
  bool Busy() const { return mBusy.load(); }

private:
  void Run()
  {
    for (;;)
    {
      ReverbSettings settings;
      unsigned generation = 0;
      {
        std::unique_lock<std::mutex> lock(mMutex);
        mCv.wait(lock, [this]() { return mQuit || mHasPending; });
        if (mQuit)
          return;
        settings = mPending;
        mHasPending = false;
        generation = mGeneration;
      }
      auto cancelled = [this, generation]() { return mGeneration.load() != generation; };
      BandArray target {};
      const std::vector<float> ir = RenderImpulse(settings, kFs, LengthFor(settings), cancelled, &target);
      if (ir.empty() || cancelled())
        continue;
      auto result = std::make_shared<ImpulseAnalysis>(AnalyzeImpulse(ir, kFs, settings.bandFreqs, target));
      std::lock_guard<std::mutex> lock(mMutex);
      if (mGeneration.load() == generation)
      {
        mResult = std::move(result);
        mBusy = false;
      }
    }
  }

  static double LengthFor(const ReverbSettings& s)
  {
    return ImpulseLengthS(acoustics::EffectiveRt60(s.decayMode, s.room, s.bandFreqs, s.rt60, s.trims, s.decayScale), s.preDelayMs);
  }

  mutable std::mutex mMutex;
  std::condition_variable mCv;
  std::thread mThread;
  ReverbSettings mPending;
  bool mHasPending = false;
  bool mQuit = false;
  std::atomic<unsigned> mGeneration { 0 };
  std::atomic<bool> mBusy { false };
  std::shared_ptr<const ImpulseAnalysis> mResult;
};

} // namespace vr::dsp
