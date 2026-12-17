// VibeReverb - undo/redo history (docs/ARCHITECTURE.md, section 9.4).
//
// A stack of snapshots of every parameter (normalized values). The UI pushes a
// snapshot when an edit has ended; undo and redo move along the stack. A new
// edit after an undo drops the snapshots that could have been redone.
// UI thread only. Independent of iPlug2.
#pragma once

#include <cstddef>
#include <vector>

namespace vr {

class ParamHistory
{
public:
  using Snapshot = std::vector<double>;
  static constexpr size_t kMaxUndo = 50;

  /** Starts a new history whose only entry is the current state. */
  void Reset(const Snapshot& current)
  {
    mStack.assign(1, current);
    mPos = 0;
  }

  bool Empty() const { return mStack.empty(); }
  const Snapshot& Current() const { return mStack[mPos]; }

  /** Records a new state after an edit. Returns false if nothing changed. */
  bool Push(const Snapshot& s)
  {
    if (mStack.empty())
    {
      Reset(s);
      return false;
    }
    if (mStack[mPos] == s)
      return false;
    mStack.resize(mPos + 1);
    mStack.push_back(s);
    if (mStack.size() > kMaxUndo + 1)
      mStack.erase(mStack.begin());
    mPos = mStack.size() - 1;
    return true;
  }

  /** The state changed without a UI edit (host automation, state load): adopt it silently. */
  void ReplaceCurrent(const Snapshot& s)
  {
    if (mStack.empty())
      Reset(s);
    else
      mStack[mPos] = s;
  }

  bool CanUndo() const { return mPos > 0; }
  bool CanRedo() const { return mPos + 1 < mStack.size(); }

  /** The state to restore, or null. */
  const Snapshot* Undo() { return CanUndo() ? &mStack[--mPos] : nullptr; }
  const Snapshot* Redo() { return CanRedo() ? &mStack[++mPos] : nullptr; }

private:
  std::vector<Snapshot> mStack;
  size_t mPos = 0;
};

} // namespace vr
