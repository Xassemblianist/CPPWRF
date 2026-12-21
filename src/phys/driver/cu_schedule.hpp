// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// module_cumulus_driver.F:803-863, 1632-1633: whether the cumulus scheme runs this step, and the adaptive time step's
// activation time. The driver works on a copy (cudtacttime_pass): its first call with the adaptive time step sets the
// copy when it is 0, a call that runs moves it cudt minutes on from now, and only a call that runs copies it back to
// grid%cudtacttime (a skipped call RETURNs before the copy-back, so a 0 read from a restart file stays 0 until then)

#include "core/precision.hpp"

namespace cppwrf::phys {

inline bool cu_run_param(bool adapt_step_flag, long itimestep, double cudt, int stepcu, real curr_secs,
                         real& cudtacttime) {
  real pass = cudtacttime;
  if (adapt_step_flag && pass == real(0.)) pass = curr_secs + real(cudt) * real(60.);
  bool run_param = itimestep == 1 || cudt == 0 || stepcu == 1;
  if (!run_param && !adapt_step_flag) run_param = itimestep % stepcu == 0;
  if (!run_param && adapt_step_flag && curr_secs >= pass) {
    run_param = true;
    pass = curr_secs + real(cudt) * real(60);
  }
  if (run_param) cudtacttime = pass;
  return run_param;
}

}  // namespace cppwrf::phys
