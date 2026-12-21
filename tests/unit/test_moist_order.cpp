// SPDX-License-Identifier: GPL-3.0-or-later
// dyn::State::add_scalar: the moist species in WRF's moist-array order (Registry.EM_COMMON: qv, qc, qr, qi, qi2,
// qi3, qs, qg, qh), in which WRF's sums over them run; another order ([moist] species = qv,qc,qr,qs,qi,...) is
// refused. Number concentrations and other scalars after them keep any order.
#include <cstdio>
#include <stdexcept>
#include <string>
#include <vector>

#include "core/grid.hpp"
#include "dyn/state.hpp"

using namespace cppwrf;

namespace {
int fails = 0;
bool accepted(const std::vector<std::string>& names) {
  Grid g;
  g.nx = 2; g.ny = 2; g.nz = 2;
  dyn::State s(g);
  try {
    for (const std::string& n : names) s.add_scalar(g, n, true);
  } catch (const std::runtime_error& e) {
    std::printf("     (%s)\n", e.what());
    return false;
  }
  return true;
}
void check(bool ok, const std::string& what) {
  std::printf("%s %s\n", ok ? "ok  " : "FAIL", what.c_str());
  fails += !ok;
}
}  // namespace

int main() {
  check(accepted({"qv", "qc", "qr", "qi", "qs", "qg"}), "WSM6's qv,qc,qr,qi,qs,qg");
  check(accepted({"qv", "qc", "qr", "qi", "qs", "qg", "qni", "qns", "qnr", "qng"}), "Morrison's list");
  check(accepted({"qv", "qc", "qr", "qi", "qs", "qg", "qh", "qndrop", "qnr", "qni", "qns", "qng", "qnh", "qnn",
                  "qvolg", "qvolh"}),
        "NSSL's list (its number species in its own order)");
  check(accepted({"qv", "qc", "qr", "qi", "qt"}), "Ferrier-Aligo's list");
  check(!accepted({"qv", "qc", "qr", "qs", "qi", "qg"}), "qs before qi refused");
  check(!accepted({"qc", "qv"}), "qc before qv refused");
  std::printf("%s\n", fails ? "FAILED" : "PASSED");
  return fails ? 1 : 0;
}
