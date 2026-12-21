// SPDX-License-Identifier: GPL-3.0-or-later
// wrf_time::whole_intervals: adjust_io_timestr's WRFU_TimeIntervalDIVQuot(CT - ST, TI) * TI (share/module_io_domain.F:446,
// external/esmf_time_f90/ESMF_TimeInterval.F90:741) in seconds, against its repeated subtraction on the exact clock of an
// adaptive time step.
#include <cstdio>

#include "core/wrf_time.hpp"

using namespace cppwrf::wrf_time;

int main() {
  int fails = 0;
  auto check = [&](const Interval& t, std::int64_t iv, std::int64_t want) {
    std::int64_t n = 0;  // ESMF_TimeIntervalDIVQuot
    if (iv > 0)
      for (Interval r = t; r >= make(iv); r = r - make(iv)) ++n;
    const std::int64_t got = whole_intervals(t, iv);
    const bool ok = got == want && got == n * iv;
    std::printf("%s %lld %lld/%lld s, interval %lld s: %lld\n", ok ? "ok  " : "FAIL", (long long)t.S, (long long)t.Sn,
                (long long)t.Sd, (long long)iv, (long long)got);
    fails += !ok;
  };
  check(make(0), 60, 0);
  check(make(59, 99, 100), 60, 0);
  check(make(60), 60, 60);
  check(make(65), 60, 60);
  check(make(3661, 1, 3), 600, 3600);
  check(make(54, 6, 11) + make(5, 5, 11), 60, 60);  // 60 s in elevenths of a second
  check(make(65), 0, 0);                            // no interval: WRF's forever interval
  return fails ? 1 : 0;
}
