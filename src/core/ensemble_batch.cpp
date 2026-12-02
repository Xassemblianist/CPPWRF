// SPDX-License-Identifier: GPL-3.0-or-later
#include "core/ensemble_batch.hpp"

#include <chrono>
#include <stdexcept>
#include <string>

namespace cppwrf::ebatch {

Rendezvous::Rendezvous(int members, int timeout_ms)
    : n_(members),
      timeout_ms_(timeout_ms),
      live_(std::size_t(members), 1),
      in_step_(std::size_t(members), 0),
      at_begin_(std::size_t(members), 0),
      live_count_(members),
      pending_(std::size_t(members)),
      has_pending_(std::size_t(members), 0),
      err_(std::size_t(members)) {
  if (members < 1) throw std::invalid_argument("ebatch::Rendezvous: at least one member");
}

void Rendezvous::release_begin() {
  ++begin_gen_;
  for (int m = 0; m < n_; ++m)
    if (at_begin_[std::size_t(m)]) {
      at_begin_[std::size_t(m)] = 0;
      in_step_[std::size_t(m)] = 1;
      ++in_step_count_;
    }
  begin_count_ = 0;
  cv_.notify_all();
}

void Rendezvous::step_begin(int m) {
  std::unique_lock<std::mutex> lk(mu_);
  if (m < 0 || m >= n_ || !live_[std::size_t(m)] || in_step_[std::size_t(m)] || at_begin_[std::size_t(m)])
    throw std::logic_error("ebatch::Rendezvous::step_begin: member " + std::to_string(m) + " cannot start a step");
  at_begin_[std::size_t(m)] = 1;
  ++begin_count_;
  // every running member at the start of a step, and none still inside the previous one: they start together
  if (begin_count_ == live_count_ && in_step_count_ == 0) {
    release_begin();
    return;
  }
  const long gen = begin_gen_;
  cv_.wait(lk, [&] { return begin_gen_ != gen; });
}

void Rendezvous::step_end(int m) {
  std::unique_lock<std::mutex> lk(mu_);
  if (m < 0 || m >= n_ || !in_step_[std::size_t(m)]) return;
  in_step_[std::size_t(m)] = 0;
  --in_step_count_;
  maybe_fire(lk);
  if (in_step_count_ == 0 && begin_count_ > 0 && begin_count_ == live_count_) release_begin();
}

void Rendezvous::leave(int m) {
  std::unique_lock<std::mutex> lk(mu_);
  if (m < 0 || m >= n_ || !live_[std::size_t(m)]) return;
  if (in_step_[std::size_t(m)]) {
    in_step_[std::size_t(m)] = 0;
    --in_step_count_;
  }
  if (at_begin_[std::size_t(m)]) {  // (not possible from a waiting thread; kept consistent)
    at_begin_[std::size_t(m)] = 0;
    --begin_count_;
  }
  live_[std::size_t(m)] = 0;
  --live_count_;
  maybe_fire(lk);
  if (in_step_count_ == 0 && begin_count_ > 0 && begin_count_ == live_count_) release_begin();
}

void Rendezvous::maybe_fire(std::unique_lock<std::mutex>& lk) {
  if (arrived_ > 0 && arrived_ >= in_step_count_) fire_round(lk);
}

void Rendezvous::fire_round(std::unique_lock<std::mutex>&) {
  // groups of equal launches (kernel and range), in member order; each group one kernel
  std::vector<std::vector<int>> groups;
  for (int m = 0; m < n_; ++m) {
    if (!has_pending_[std::size_t(m)]) continue;
    const Entry& e = pending_[std::size_t(m)];
    bool placed = false;
    for (auto& g : groups) {
      const Entry& f = pending_[std::size_t(g.front())];
      bool same = f.key == e.key && f.fire == e.fire;
      for (int q = 0; same && q < 6; ++q) same = f.r[q] == e.r[q];
      if (same) {
        g.push_back(m);
        placed = true;
        break;
      }
    }
    if (!placed) groups.push_back({m});
  }
  ++st_.rounds;
  if (groups.size() > 1) ++st_.split;
  std::vector<const Entry*> es;
  for (const auto& g : groups) {
    es.clear();
    for (int m : g) es.push_back(&pending_[std::size_t(m)]);
    try {
      es.front()->fire(es.data(), int(es.size()));
    } catch (...) {
      const std::exception_ptr ep = std::current_exception();
      for (int m : g) err_[std::size_t(m)] = ep;
    }
    ++st_.launches;
    st_.entries += long(g.size());
    if (int(g.size()) == live_count_) ++st_.full;
  }
  for (int m = 0; m < n_; ++m) has_pending_[std::size_t(m)] = 0;
  arrived_ = 0;
  cv_.notify_all();
}

void Rendezvous::submit(int m, Entry e) {
  std::unique_lock<std::mutex> lk(mu_);
  if (m < 0 || m >= n_ || !live_[std::size_t(m)])
    throw std::logic_error("ebatch::Rendezvous::submit: member " + std::to_string(m) + " is not running");
  e.member = m;
  if (!in_step_[std::size_t(m)]) {  // outside a step: launched at once, alone
    const Entry* p = &e;
    e.fire(&p, 1);
    return;
  }
  if (has_pending_[std::size_t(m)]) throw std::logic_error("ebatch::Rendezvous::submit: a launch already pending");
  pending_[std::size_t(m)] = e;
  has_pending_[std::size_t(m)] = 1;
  ++arrived_;
  maybe_fire(lk);
  while (has_pending_[std::size_t(m)]) {
    if (cv_.wait_for(lk, std::chrono::milliseconds(timeout_ms_)) == std::cv_status::timeout &&
        has_pending_[std::size_t(m)]) {
      ++st_.timeouts;
      fire_round(lk);
    }
  }
  if (std::exception_ptr ep = err_[std::size_t(m)]) {
    err_[std::size_t(m)] = nullptr;
    std::rethrow_exception(ep);
  }
}

bool Rendezvous::same_shape(const std::vector<long long>& sig) {
  std::lock_guard<std::mutex> lk(mu_);
  if (sig_.empty()) {
    sig_ = sig;
    return true;
  }
  return sig_ == sig;
}

Stats Rendezvous::stats() const {
  std::lock_guard<std::mutex> lk(mu_);
  return st_;
}

}  // namespace cppwrf::ebatch
