// SPDX-License-Identifier: GPL-3.0-or-later
// module_cumulus_driver.F's schedule with the adaptive time step (phys/driver/cu_schedule.hpp): the driver works on a
// copy of grid%cudtacttime and RETURNs before the copy-back when the scheme does not run, so an activation time of 0
// (a restart file written without the adaptive step) stays 0 on a skipped call and the first call that runs sets it
// from that call's time; a call that runs moves it cudt minutes on. Without the adaptive step: every stepcu-th step.
#include <cstdio>
#include <string>

#include "phys/driver/cu_schedule.hpp"

using cppwrf::real;
using cppwrf::phys::cu_run_param;

namespace {
int fails = 0;
void check(bool ok, const std::string& what) {
  std::printf("%s %s\n", ok ? "ok  " : "FAIL", what.c_str());
  fails += !ok;
}
}  // namespace

int main() {
  // a resumed adaptive run: itimestep 7, cudt 5 min (stepcu 10), the file's CUDTACTTIME 0, now 600 s
  real act = 0;
  bool run = cu_run_param(true, 7, 5.0, 10, real(600), act);
  // WRF: cudtacttime_pass = 600 + 300 = 900 > 600: no run, RETURN before the copy-back: grid%cudtacttime stays 0
  check(!run && act == real(0), "skipped call keeps the 0 activation time");
  run = cu_run_param(true, 8, 5.0, 10, real(660), act);
  check(!run && act == real(0), "next skipped call: again from the call's own time (still 0)");
  // a call that runs: itimestep 1 (or cudt 0): the copy (660 + 300) goes back
  act = 0;
  run = cu_run_param(true, 1, 5.0, 10, real(0), act);
  check(run && act == real(300), "first step runs and sets 300 s");
  run = cu_run_param(true, 2, 5.0, 10, real(60), act);
  check(!run && act == real(300), "before the activation time: no run, 300 kept");
  run = cu_run_param(true, 6, 5.0, 10, real(300), act);
  check(run && act == real(600), "at the activation time: runs, moves it to 600 s");
  // the fixed time step: every stepcu-th step, the activation time untouched
  act = real(123);
  check(!cu_run_param(false, 9, 5.0, 10, real(0), act) && cu_run_param(false, 10, 5.0, 10, real(0), act) &&
            act == real(123),
        "fixed step: step 10 of stepcu 10 runs, 9 does not");
  check(cu_run_param(false, 9, 0.0, 1, real(0), act), "cudt 0: every step");
  std::printf("%s\n", fails ? "FAILED" : "PASSED");
  return fails ? 1 : 0;
}
