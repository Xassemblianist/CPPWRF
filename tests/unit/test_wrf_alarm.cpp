// SPDX-License-Identifier: GPL-3.0-or-later
// wrf_time::Alarm / AlarmSchedule (core/wrf_alarm.hpp) against WRF 4.8.0's own compiled alarms: the ringer and the
// seconds to the next ring after every step of tests/data/wrf_alarm/alarms.txt (gen_alarms.F90: history windows, late
// first rings, begins without an interval, fractional time steps, runs resumed from the restart file's attributes).
#include <cstdio>
#include <fstream>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "core/wrf_alarm.hpp"

using namespace cppwrf::wrf_time;

int main() {
  // No history of old rings, even for an interval shorter than a step.
  AlarmSchedule dense(Alarm::create(make(0), 1, 0, -1));
  for (long n = 1; n <= 4096; ++n) dense.advance(n, make(2 * n), make(2));
  if (!dense.rings_at(4096) || !dense.rings_at(4095) ||
      dense.at(4095).prev.S != 4095) return std::printf("FAIL rolling alarm window\n"), 1;
  bool stops = false;
  try { dense.rings_at(4094); } catch (const std::logic_error&) { stops = true; }
  if (!stops) return std::printf("FAIL a ring of an older step is answered\n"), 1;
  std::ifstream f("tests/data/wrf_alarm/alarms.txt");
  if (!f) {
    std::printf("FAIL no tests/data/wrf_alarm/alarms.txt (run from the repository root)\n");
    return 1;
  }
  long s = 0, sn = 0, sd = 1, nstep = 0, nrst = 0, iv = 0, begin = 0, end = 0;
  int cases = 0, runs = 0, fails = 0;
  long values = 0, rings = 0;
  Alarm at_restart;  // the uninterrupted run's alarm after step nrst
  std::set<std::string> rows;
  std::string line, expected = "C";
  while (std::getline(f, line)) {
    std::istringstream in(line);
    std::string tag;
    if (!(in >> tag)) continue;
    if (tag != expected) return std::printf("FAIL expected %s, got %s\n", expected.c_str(), line.c_str()), 1;
    expected = tag == "C" ? "A" : tag == "A" ? "B" : "C";
    if (tag == "C") {
      if (!rows.insert(line).second) return std::printf("FAIL duplicate %s\n", line.c_str()), 1;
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
    bool ok = long(want.size()) == nstep - n0 + 1;
    for (long n = n0; ok && n <= nstep; ++n) {
      if (n != n0) sch.advance(n, dt * int(n), dt);
      const bool ring = n == n0 ? sch.ringing_at_start() : sch.rings_at(n);
      if (!resumed && n == nrst) {
        at_restart = sch.at(n);
        at_restart.ringing = ring;
      }
      const std::string got = std::to_string(sch.at(n).secs_til_next(dt * int(n))) + (ring ? "*" : "");
      ++values;
      rings += ring;
      if (got != want[std::size_t(n - n0)]) {
        std::printf("FAIL dt %ld+%ld/%ld s, interval %ld, begin %ld, end %ld, %s, step %ld: %s, WRF %s\n", s, sn, sd, iv,
                    begin, end, resumed ? "resumed" : "uninterrupted", n, got.c_str(), want[std::size_t(n - n0)].c_str());
        ok = false;
      }
    }
    ++runs;
    fails += !ok;
  }
  std::printf("%d cases, %d runs, %ld values, %ld rings, %d runs differ\n", cases, runs, values, rings, fails);
  // gen_alarms.F90: seven steps, seventeen windows, two restart points, each with A then B.
  if (expected != "C" || cases != 7 * 17 * 2 || runs != 2 * cases || rings < 1000) return std::printf("FAIL the table is short\n"), 1;
  return fails ? 1 : 0;
}
