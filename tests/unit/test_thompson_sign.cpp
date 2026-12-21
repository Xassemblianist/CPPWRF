// SPDX-License-Identifier: GPL-3.0-or-later
// Thompson's SIGN(1.0, SNGL(rate)) (module_mp_thompson.F:2944, 2948), called from the conservation block as
// rate = MIN(|a|, |b|) * SIGN(1.0, SNGL(rate)): gfortran 14.2 -O2 (with -fdefault-real-8 -fdefault-double-8 and
// without) gives -0 for a rate of -0, +0 for +0; the real*4 build also -1 for a negative rate below REAL's range.
#include <cmath>
#include <cstdio>

#include "core/precision.hpp"
#include "phys/mp_thompson/thompson.hpp"

int main() {
  using cppwrf::phys::mp_thompson::thompson_sign1;
  int fails = 0;
  const struct {
    double rate, sign;
  } rows[] = {{-0.0, -1.0}, {0.0, 1.0}, {-1e-50, -1.0}, {1e-50, 1.0}, {-2.0, -1.0}, {2.0, 1.0}};
  for (const auto& r : rows) {
    const double got = thompson_sign1(r.rate), limited = std::fabs(r.rate) * got;
    const bool ok = got == r.sign && std::signbit(limited) == std::signbit(r.rate);
    std::printf("%s SIGN(1.0, SNGL(%g)) = %g\n", ok ? "ok  " : "FAIL", r.rate, got);
    fails += !ok;
  }
  return fails ? 1 : 0;
}
