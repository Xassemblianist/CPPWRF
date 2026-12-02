// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// ensemble.mode = batched (cases/ensemble.cpp, docs/ENSEMBLE.md): the members of an ensemble step in lockstep, one
// host thread each, on one shared stream, and a parallel_for / column_for that every member reaches is launched once
// for all of them: one kernel whose blocks of member m run member m's own functor (its own fields, its own fatal
// slot) over the range of the single launch, with the single launch's thread mapping in x and y (core/backend.hpp,
// k3d_batch / k2d_batch). Nothing is reduced across members and no member reads another's memory, so every member
// computes what its single run computes, value for value.
//
// The Rendezvous below is the host side. A member thread inside a time step (StepGuard) hands each launch to it
// (submit) and waits; when every member inside the step has handed one, the last one to arrive (the leader) launches
// them, grouped by kernel and range (members whose launches differ, e.g. a scheme one member calls and another does
// not, are launched in separate groups, each member's launches staying in the member's order), and all go on. The
// steps start together (step_begin waits for every member still running), so members whose kernel sequences differed
// within a step meet again at the next one. A member's other device work (copies, reductions, other launches) goes on
// the shared stream directly, between its batched launches: in its own order, since it waits for each launch it hands
// over. A member that waits longer than the timeout for the others launches what has been handed (a group without
// the late members, who join a later round): a safety net, results do not depend on the grouping.
#include <condition_variable>
#include <cstddef>
#include <exception>
#include <mutex>
#include <vector>

namespace cppwrf::ebatch {

// one member's launch: what the leader needs to launch it with the same launch of the other members
struct Entry {
  const void* key = nullptr;                              // the batched kernel (one per functor type and kind)
  void (*fire)(const Entry* const* es, int n) = nullptr;  // launches the n entries (same key and range) as one kernel
  const void* functor = nullptr;                          // the member's functor (valid until its submit returns)
  int slot = 0;                                           // the member's fatal slot (core/backend.hpp)
  int r[6] = {0, 0, 0, 0, 0, 0};                          // the range (Range3D i0, i1, j0, j1, k0, k1; Range2D: four)
  int member = 0;                                         // set by submit
};

struct Stats {
  long rounds = 0;     // the rounds fired (every member inside the step handed a launch, or a timeout)
  long launches = 0;   // the kernels launched (groups)
  long entries = 0;    // the member launches in them
  long full = 0;       // groups with every running member
  long timeouts = 0;   // rounds fired by a timeout
  long split = 0;      // rounds with more than one group (the members' launches differed)
};

class Rendezvous {
 public:
  // members: the threads that will take part (each calls leave at its end); timeout_ms: see above
  explicit Rendezvous(int members, int timeout_ms = 2000);
  Rendezvous(const Rendezvous&) = delete;
  Rendezvous& operator=(const Rendezvous&) = delete;
  // member m starts a step: waits for every member that has not left
  void step_begin(int m);
  // member m's step ended (also on an error inside it)
  void step_end(int m);
  // member m runs no more steps (done, stopped or failed; idempotent; ends its step if it is in one)
  void leave(int m);
  // member m's launch (inside its step): returns when it has been launched (an error of its launch is rethrown here)
  void submit(int m, Entry e);
  // member m's grid and time step (nx, ny, nz, dt in a fixed form): every member's must be member 1's
  // (false: they differ; the first caller sets them)
  bool same_shape(const std::vector<long long>& sig);
  Stats stats() const;
  int members() const { return n_; }

 private:
  void release_begin();                          // under mu_
  void fire_round(std::unique_lock<std::mutex>&);  // under mu_: launches the pending entries, grouped
  void maybe_fire(std::unique_lock<std::mutex>&);  // fires when every member inside the step has handed a launch

  mutable std::mutex mu_;
  std::condition_variable cv_;
  int n_;
  int timeout_ms_;
  std::vector<char> live_, in_step_, at_begin_;
  int live_count_, in_step_count_ = 0, begin_count_ = 0;
  long begin_gen_ = 0;
  std::vector<Entry> pending_;
  std::vector<char> has_pending_;
  std::vector<std::exception_ptr> err_;
  int arrived_ = 0;
  Stats st_;
  std::vector<long long> sig_;
};

// the calling thread's member of a rendezvous while it is inside a time step, else none (launches go directly)
struct Participant {
  Rendezvous* rv = nullptr;
  int member = 0;
};
inline thread_local Participant t_part;
inline bool active() { return t_part.rv != nullptr; }
inline void submit(const Entry& e) { t_part.rv->submit(t_part.member, e); }

// a member's time step: step_begin, the thread's launches handed to the rendezvous, step_end (no-op without one)
class StepGuard {
 public:
  StepGuard(Rendezvous* rv, int m) : rv_(rv), m_(m) {
    if (!rv_) return;
    rv_->step_begin(m_);
    t_part = Participant{rv_, m_};
  }
  ~StepGuard() {
    if (!rv_) return;
    t_part = Participant{};
    rv_->step_end(m_);
  }
  StepGuard(const StepGuard&) = delete;
  StepGuard& operator=(const StepGuard&) = delete;

 private:
  Rendezvous* rv_;
  int m_;
};

// a member thread's part: leave at its end, on every way out (no-op without a rendezvous)
class MemberGuard {
 public:
  MemberGuard(Rendezvous* rv, int m) : rv_(rv), m_(m) {}
  ~MemberGuard() {
    if (rv_) rv_->leave(m_);
  }
  MemberGuard(const MemberGuard&) = delete;
  MemberGuard& operator=(const MemberGuard&) = delete;

 private:
  Rendezvous* rv_;
  int m_;
};

}  // namespace cppwrf::ebatch
