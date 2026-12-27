// SPDX-License-Identifier: GPL-3.0-or-later
// wrf_time::Alarm / AlarmSchedule (core/wrf_alarm.hpp) against WRF 4.8.0's own compiled alarms: the ringer and the
// seconds to the next ring after every step of tests/data/wrf_alarm/alarms.txt (gen_alarms.F90: history windows, late
// first rings, begins without an interval, fractional time steps, runs resumed from the restart file's attributes).
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "core/wrf_alarm.hpp"

using namespace cppwrf::wrf_time;

int main() {
  std::ifstream f("tests/data/wrf_alarm/alarms.txt");
  if (!f) {
    std::printf("FAIL no tests/data/wrf_alarm/alarms.txt (run from the repository root)\n");
    return 1;
  }
  long s = 0, sn = 0, sd = 1, nstep = 0, nrst = 0, iv = 0, begin = 0, end = 0;
  int cases = 0, runs = 0, fails = 0;
  long values = 0, rings = 0;
  Alarm at_restart;  // the uninterrupted run's alarm after step nrst
  std::string line;
  while (std::getline(f, line)) {
    std::istringstream in(line);
    std::string tag;
    if (!(in >> tag)) continue;
    if (tag == "C") {
      if (!(in >> s >> sn >> sd >> nstep >> nrst >> iv >> begin >> end)) return std::printf("FAIL %s\n", line.c_str()), 1;
      ++cases;
      continue;
    }
    std::vector<std::string> want;
    for (std::string w; in >> w;) want.push_back(w);
    const Interval dt = make(s, sn, sd);
    const bool resumed = tag == "B";
    const long n0 = resumed ? nrst : 0;
    Alarm a = Alarm::create(dt * int(n0), iv, begin, end);
    if (resumed) a.restore_output(dt * int(n0), at_restart.secs_til_next(dt * int(n0)), at_restart.ringing);
    AlarmSchedule sch(a);
    for (long n = n0 + 1; n <= nstep; ++n) sch.advance(n, dt * int(n), dt);
    bool ok = long(want.size()) == nstep - n0 + 1;
    for (long n = n0; ok && n <= nstep; ++n) {
      const bool ring = n == n0 ? sch.ringing_at_start() : sch.rings_at(n);
      const std::string got = std::to_string(sch.at(n).secs_til_next(dt * int(n))) + (ring ? "*" : "");
      ++values;
      rings += ring;
      if (got != want[std::size_t(n - n0)]) {
        std::printf("FAIL dt %ld+%ld/%ld s, interval %ld, begin %ld, end %ld, %s, step %ld: %s, WRF %s\n", s, sn, sd, iv,
                    begin, end, resumed ? "resumed" : "uninterrupted", n, got.c_str(), want[std::size_t(n - n0)].c_str());
        ok = false;
      }
    }
    if (!resumed) {
      at_restart = sch.at(nrst);
      at_restart.ringing = nrst == 0 ? sch.ringing_at_start() : sch.rings_at(nrst);
    }
    ++runs;
    fails += !ok;
  }
  std::printf("%d cases, %d runs, %ld values, %ld rings, %d runs differ\n", cases, runs, values, rings, fails);
  if (cases < 200 || rings < 1000) return std::printf("FAIL the table is short\n"), 1;
  return fails ? 1 : 0;
}
