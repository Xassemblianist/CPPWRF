// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// The wrfbdy record and dtbc of a time of the run, as med_latbound_in (share/mediation_integrate.F:1485-1536) gets
// them: from the file's first record on, the next record while the current time >= next_bdy_time; dtbc = 0 at a
// this_bdy_time exactly, otherwise its running sum goes on (from 0 at the simulation start, start_em.F:370). A file may
// so begin before the simulation start: `offset` is the start minus the first record's time (a uniform interval).
#include <cmath>
#include <stdexcept>
#include <string>

namespace cppwrf::cases {

struct BdyClock {
  double interval = 0.0;  // seconds
  double offset = 0.0;    // the simulation start - this_bdy_time of record 0, >= 0

  int record(double t) const { return int(std::floor((t + offset) / interval + 1e-9)); }
  // dtbc at t seconds after the simulation start, before the step's dtbc + dt
  double dtbc(double t) const {
    const int r = record(t);
    // the interval the run started inside of: no this_bdy_time was met, the sum is the time since the start
    if (r == record(0.0) && double(r) * interval != offset) return t;
    return t + offset - double(r) * interval;
  }
};

}  // namespace cppwrf::cases
