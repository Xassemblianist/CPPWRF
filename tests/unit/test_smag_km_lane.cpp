// SPDX-License-Identifier: GPL-3.0-or-later
// smag_km's tmp**0.5 (module_diffusion_em.F, km_opt = 3) per lane of the vectorised i loop, as WRF's gfortran object
// code (module_diffusion_em.o, gfortran 14.2 -O2 -ftree-vectorize -funroll-loops):
//   -r8, both branches: sqrtpd for the iteration pairs, pow for an odd last iteration;
//   real*4, mix_isotropic = 0: sqrtps for the groups of 4 and the 2-lane epilogue, powf for an odd last iteration;
//   real*4, mix_isotropic = 1: sqrtps for the groups of 4, powf for the n mod 4 remaining iterations.
// The argument (def2 - BN2 / pr with zero deformation, pr = 1) is one where pow(x, 0.5) and sqrt(x) differ in the last
// bit, and the unit mixing length and c_s make XKMH = tmp exactly, for loop lengths 1 to 9.
#include <cmath>
#include <cstdio>
#include <cstring>
#include <type_traits>
#include <vector>

#include "core/backend.hpp"
#include "dyn/diffusion/km_kh.hpp"

namespace {
namespace df = cppwrf::dyn::diffusion;
using cppwrf::real;

// read through a volatile: the compiler would fold pow of a constant correctly rounded (MPFR), as sqrt
real arg_value() {
  volatile real x = std::is_same_v<real, float> ? real(0x1.006ee6p+0)  // powf 0x1.00376ep+0, sqrtf 0x1.00376cp+0
                                                : real(0x1.00000152a7fbp+0);  // glibc pow and sqrt differ in the last bit
  return x;
}

// iteration i of n takes sqrt (a vector lane) in WRF's build of the working precision
bool wrf_sqrt_lane(int i, int n, int isotropic) {
  if (std::is_same_v<real, float> && isotropic != 0) return i < (n & ~3);
  return i < (n & ~1);
}

int check(int ni, int isotropic, real x) {
  const int nx = ni + 1, ny = 2, nz = 1;
  const int sj = nx, sk = nx * ny;
  const std::size_t n3 = std::size_t(nx) * ny * (nz + 1);
  std::vector<real> zero(n3, real(0)), bn2(n3, -x), rdzw(n3, real(1)), msf(std::size_t(nx) * ny, real(1));
  std::vector<real> xkmh(n3, real(7)), xkmv(n3, real(7)), xkhh(n3, real(7)), xkhv(n3, real(7));
  auto c3 = [&](std::vector<real>& v) { return cppwrf::View3<const real>{v.data(), sj, sk}; };
  auto w3 = [&](std::vector<real>& v) { return cppwrf::View3<real>{v.data(), sj, sk}; };
  cppwrf::BView2<const real> m2{msf.data(), 1, nx};
  df::KSmagKm kk{c3(zero), c3(zero), c3(zero), c3(zero), c3(zero), c3(zero), c3(bn2), c3(rdzw),
                 m2,       m2,       w3(xkmh), w3(xkmv), w3(xkhh), w3(xkhv),
                 real(1), real(1), real(1.0e-3), real(1), real(1), real(1), isotropic, 0, ni, nz};
  for (int i = 0; i < ni; ++i) kk(i, 0, 0);
  int fails = 0;
  for (int i = 0; i < ni; ++i) {
    const bool vec = wrf_sqrt_lane(i, ni, isotropic);
    const real want = vec ? std::sqrt(x) : ::rpow(x, real(0.5));
    const real got = xkmh[std::size_t(i)];
    if (std::memcmp(&got, &want, sizeof(real)) != 0) {
      std::printf("isotropic %d, i loop of %d, lane %d: XKMH %a, expected %a (%s)\n", isotropic, ni, i, double(got),
                  double(want), vec ? "sqrt" : "pow");
      ++fails;
    }
  }
  return fails;
}
}  // namespace

int main() {
  const real x = arg_value();
  if (std::sqrt(x) == ::rpow(x, real(0.5))) {
    std::printf("FAIL: pow(%a, 0.5) equals sqrt here; the test argument does not tell the lanes apart\n", double(x));
    return 1;
  }
  int fails = 0;
  for (int iso = 0; iso <= 1; ++iso)
    for (int ni = 1; ni <= 9; ++ni) fails += check(ni, iso, x);
  if (fails) {
    std::printf("FAIL (%d)\n", fails);
    return 1;
  }
  std::printf("PASS\n");
  return 0;
}
