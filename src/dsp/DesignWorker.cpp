// VibeReverb - worker thread for the filter designs of the engine (see DesignWorker.h).
#include "dsp/DesignWorker.h"

#include <chrono>

namespace vr::dsp {

DesignWorker::DesignWorker()
{
  mThread = std::thread([this]() { Run(); });
}

DesignWorker::~DesignWorker()
{
  {
    std::lock_guard<std::mutex> lock(mMutex);
    mQuit = true;
  }
  mCv.notify_all();
  if (mThread.joinable())
    mThread.join();
}

void DesignWorker::Wake()
{
  // No lock on the audio thread: a wake-up that slips in just before the worker
  // waits is caught by the wait's time-out (a late design, never a lost one).
  mWake.store(true, std::memory_order_release);
  mCv.notify_one();
}

void DesignWorker::Run()
{
  for (;;)
  {
    {
      std::unique_lock<std::mutex> lock(mMutex);
      mCv.wait_for(lock, std::chrono::milliseconds(20), [this]() { return mQuit.load() || mWake.load(); });
      if (mQuit)
        return;
      mWake.store(false, std::memory_order_relaxed);
    }

    if (mFdnRequests.Fetch())
    {
      const FdnRequest& rq = mFdnRequests.Read();
      FdnResult& out = mFdnResults.WriteBuffer();
      out.epoch = rq.epoch;
      out.id = rq.id;
      out.design = AttenuationDesigner::Design(rq.freqs, rq.rt60, rq.fs, rq.meanDelay);
      Fdn::ComputeCoeffs(out.design, rq.delays, rq.order, out.coeffs);
      mFdnResults.Publish();
      mDesignCount.fetch_add(1, std::memory_order_relaxed);
    }
    if (mClassRequests.Fetch())
    {
      const ClassRequest& rq = mClassRequests.Read();
      ClassResult& out = mClassResults.WriteBuffer();
      out.epoch = rq.epoch;
      out.id = rq.id;
      EarlyReflections::DesignClasses(rq.targets, rq.fs, out.designs);
      mClassResults.Publish();
      mDesignCount.fetch_add(1, std::memory_order_relaxed);
    }
  }
}

} // namespace vr::dsp
