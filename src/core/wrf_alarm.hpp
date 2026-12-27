// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// WRF's I/O alarms (external/esmf_time_f90: ESMF_Alarm.F90, ESMF_Clock.F90; share/set_timekeeping.F with
// inc/set_timekeeping_alarms.inc; frame/module_domain.F domain_alarm_create) of a clock that runs forward, on the exact
// time since the simulation start (wrf_time::Interval).
#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <iterator>
#include <utility>
#include <vector>

#include "core/wrf_time.hpp"

namespace cppwrf::wrf_time {

constexpr std::int64_t kForever = 1700000000;  // set_timekeeping.F:67: the interval of an alarm without one

struct Alarm {
  Interval ring_time;     // RingTime: the pending first ring, while ring_time_set
  bool ring_time_set = false;
  Interval interval;      // RingInterval
  Interval prev;          // PrevRingTime
  Interval stop;          // StopTime (the end is inclusive), while stop_set
  bool stop_set = false;
  bool ringing = false;

  // a stream's alarm in the generated set_timekeeping_alarms.inc: iv_s <= 0: no interval (WRF's forever one); end_s < 0:
  // no end (WRF: run length + forever). ESMF_ClockAddAlarm sets PrevRingTime to the first RingTime; the ringer is on at
  // the start only with an interval and without a begin
  static Alarm create(const Interval& start, std::int64_t iv_s, std::int64_t begin_s, std::int64_t end_s) {
    Alarm a;
    a.interval = make(iv_s > 0 ? iv_s : kForever);
    a.ring_time = start + make(begin_s);
    a.ring_time_set = true;
    a.prev = a.ring_time;
    a.stop_set = end_s >= 0;
    if (a.stop_set) a.stop = start + make(end_s);
    a.ringing = iv_s > 0 && iv_s != kForever && begin_s == 0;  // interval .NE. padding_interval
    return a;
  }

  // input_wrf (share/input_wrf.F:287-337) for a history stream of a run resumed at `now`: secs =
  // WRF_ALARM_SECS_TIL_NEXT_RING_nn becomes the first ring and the interval. ESMF_AlarmSet drops the StopTime and leaves
  // PrevRingTime. A negative value leaves the alarm as set_timekeeping created it, but for the ringer
  void restore_output(const Interval& now, std::int64_t secs, bool ring) {
    if (secs >= 0) {
      interval = make(secs);
      ring_time = now + interval;
      ring_time_set = true;
      if (!mut("keepstop")) stop_set = false;
    }
    ringing = ring;
  }

  // input_wrf (share/input_wrf.F:236-279) for an auxiliary input stream: the time left is the first ring alone, the
  // interval stays the namelist's
  void restore_input(const Interval& now, std::int64_t secs, bool ring) {
    const Interval own = interval;
    restore_output(now, secs, ring);
    interval = own;
  }

  // ESMF_ClockAdvance for a step of dt that ends at `now`: true when the alarm rings. A first ring sets PrevRingTime to
  // the time it was noticed; a later one adds one interval, however many the step passed. The ringer stays on until it
  // is turned off. Is_alarm_tstep (frame/module_domain.F:2484), asked before the step, has the same conditions
  bool advance(const Interval& now, const Interval& dt) {
    const bool past_stop = stop_set && now > stop;
    if (past_stop) return false;
    if (ring_time_set && ring_time <= now && now < ring_time + dt) {
      prev = now;
      ring_time_set = false;
    } else if (prev + interval <= now) {
      prev = prev + interval;
    } else {
      return false;
    }
    ringing = true;
    return true;
  }

  // output_wrf (share/output_wrf.F:413-435): WRF_ALARM_SECS_TIL_NEXT_RING_nn; both differences' whole seconds
  std::int64_t secs_til_next(const Interval& now) const {
    if (std::llabs(interval.S) >= kForever) return interval.S;
    return interval.S - (now - prev).S;
  }
};

// an alarm and its rings by time step: the model asks about the step it is going to take (the diagnostics' flags) and
// about the one before it (a nest's deferred frames)
class AlarmSchedule {
 public:
  AlarmSchedule() = default;
  explicit AlarmSchedule(const Alarm& at_start) : first_(at_start), now_(at_start) {}

  // step n (the next one) ends at `now`
  void advance(long n, const Interval& now, const Interval& dt) {
    if (now_.advance(now, dt)) rings_.push_back({n, now_});
  }
  bool ringing_at_start() const { return first_.ringing; }
  bool rings_at(long n) const {
    const auto it = last_ring(n);
    return it != rings_.begin() && std::prev(it)->first == n;
  }
  // the alarm as step n left it (n: the start step, or a step advance() was called for)
  const Alarm& at(long n) const {
    const auto it = last_ring(n);
    return it == rings_.begin() ? first_ : std::prev(it)->second;
  }

 private:
  using Ring = std::pair<long, Alarm>;
  std::vector<Ring>::const_iterator last_ring(long n) const {  // past the last ring at or before step n
    return std::upper_bound(rings_.begin(), rings_.end(), n, [](long s, const Ring& r) { return s < r.first; });
  }
  Alarm first_, now_;
  std::vector<Ring> rings_;
};

}  // namespace cppwrf::wrf_time
