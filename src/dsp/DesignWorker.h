// VibeReverb - worker thread for the filter designs of the engine (docs/ARCHITECTURE.md, section 8.2).
//
// While the decay, the room or the positions move, the engine needs new filter
// designs every few milliseconds: the 12-band attenuation filters of every FDN
// line (about 0.2 ms at order 16) and the seven class filters of the early
// reflections (about 0.2 ms). Done on the audio thread, they take a large share
// of a block. This thread makes them instead:
//
//   audio thread: Post(request) ---> [triple buffer] ---> worker: Design
//   audio thread: Fetch(result) <--- [triple buffer] <--- worker: Publish
//
// The audio thread never waits, locks or allocates: each direction goes through
// a lock-free triple buffer that holds the latest value (an older request not yet
// taken is simply replaced by the newer one), and the thread is woken by a
// condition variable that the audio thread only notifies. A result arrives a
// fraction of a millisecond later; the engine keeps the previous filters in the
// meantime (the values are smoothed, so they are close).
//
// Offline (tests, host bounce, the Visualize tab's engine) the engine makes the
// designs itself, so that a render does not depend on thread timing.
#pragma once

#include "dsp/AttenuationEq.h"
#include "dsp/EarlyReflections.h"
#include "dsp/Fdn.h"

#include <atomic>
#include <condition_variable>
#include <mutex>
#include <thread>

namespace vr::dsp {

/**
 * Single-producer, single-consumer "latest value" mailbox (lock-free triple buffer).
 * The writer fills WriteBuffer() and calls Publish(); the reader calls Fetch(),
 * which returns true and moves Read() to the newest published value if there is one.
 */
template <class T>
class TripleBuffer
{
public:
  T& WriteBuffer() { return mBuf[mBack]; }
  void Publish() { mBack = mMiddle.exchange(mBack | kFresh, std::memory_order_acq_rel) & kIndex; }

  bool Fetch()
  {
    if ((mMiddle.load(std::memory_order_acquire) & kFresh) == 0)
      return false;
    mFront = mMiddle.exchange(mFront, std::memory_order_acq_rel) & kIndex;
    return true;
  }
  const T& Read() const { return mBuf[mFront]; }

private:
  static constexpr int kIndex = 3, kFresh = 4;
  T mBuf[3] {};
  int mBack = 0, mFront = 1;      // owned by the writer and the reader
  std::atomic<int> mMiddle { 2 }; // index of the spare buffer, plus kFresh when it holds a new value
};

class DesignWorker
{
public:
  /** FDN attenuation filters for one network. */
  struct FdnRequest
  {
    unsigned epoch = 0;   // the engine's epoch: results of an older one are dropped
    unsigned id = 0;      // increasing within an epoch
    double fs = 48000.;
    BandArray freqs {}, rt60 {};
    double meanDelay = 1.;
    int order = 0;
    double delays[Fdn::kMaxOrder] {};
  };
  struct FdnResult
  {
    unsigned epoch = 0, id = 0;
    AttenuationDesign design;
    FdnCoeffs coeffs;
  };

  /** Class filters of the early reflections. */
  struct ClassRequest
  {
    unsigned epoch = 0, id = 0;
    double fs = 48000.;
    EarlyReflections::ClassTargets targets;
  };
  struct ClassResult
  {
    unsigned epoch = 0, id = 0;
    EarlyReflections::ClassDesigns designs {};
  };

  /** Starts the thread. Not real-time safe. */
  DesignWorker();
  /** Stops and joins the thread. */
  ~DesignWorker();
  DesignWorker(const DesignWorker&) = delete;
  DesignWorker& operator=(const DesignWorker&) = delete;

  // --- Audio thread (real-time safe) ---
  /** Fill the request in place, then Post it. */
  FdnRequest& FdnRequestBuffer() { return mFdnRequests.WriteBuffer(); }
  void PostFdn() { mFdnRequests.Publish(); Wake(); }
  ClassRequest& ClassRequestBuffer() { return mClassRequests.WriteBuffer(); }
  void PostClasses() { mClassRequests.Publish(); Wake(); }
  /** The newest results, if any arrived since the last call. */
  const FdnResult* FetchFdn() { return mFdnResults.Fetch() ? &mFdnResults.Read() : nullptr; }
  const ClassResult* FetchClasses() { return mClassResults.Fetch() ? &mClassResults.Read() : nullptr; }

  /** Designs made so far (for the tests and the benchmark). */
  unsigned DesignCount() const { return mDesignCount.load(std::memory_order_relaxed); }

private:
  void Wake();
  void Run();

  TripleBuffer<FdnRequest> mFdnRequests;
  TripleBuffer<FdnResult> mFdnResults;
  TripleBuffer<ClassRequest> mClassRequests;
  TripleBuffer<ClassResult> mClassResults;

  std::mutex mMutex;
  std::condition_variable mCv;
  std::atomic<bool> mWake { false };
  std::atomic<bool> mQuit { false };
  std::atomic<unsigned> mDesignCount { 0 };
  std::thread mThread;
};

} // namespace vr::dsp
