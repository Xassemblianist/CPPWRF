// SPDX-License-Identifier: GPL-3.0-or-later
// tke_km's MAX(tke(i,k,j), tke_seed) (module_diffusion_em.F 2208, 2238; km_opt = 2) on a signed-zero tie as WRF's
// gfortran object code (tools/data/varmax_{r8,r8d8,r4}.json.gz): tke -0.0 against tke_seed +0.0 (tke_seed is 0 with
// isfflx = 1 or a surface drag / heat flux) returns
//   isotropic = 0: tke (-0.0) at every point (scalar loop);
//   isotropic = 1: tke_seed (+0.0) in the vectorised loop's lanes (iteration pairs; quads in the real*4 build), tke
//     (-0.0) in the scalar remainder.
// The isotropic kernel shows it in xkmh = c_k * SQRT(MAX(..)) * l_scale (the MIN with the bound keeps a zero): five
// points in i (lanes 0-3 vectorised, lane 4 the remainder in both builds). The helper is also checked on the device
// (GPU builds) bit for bit against the host.
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

#include "core/backend.hpp"
#include "dyn/diffusion/km_kh.hpp"

namespace {
namespace df = cppwrf::dyn::diffusion;
using cppwrf::real;

bool neg_zero(real x) { return x == real(0) && std::signbit(x); }
bool pos_zero(real x) { return x == real(0) && !std::signbit(x); }

constexpr int kNi = 5;
// helper cases n = 0..3: isotropic n / 2, lane_i 0 (n even) or 4 (n odd), ni = kNi, tke -0, tke_seed +0
constexpr int kCases = 4;
CPPWRF_HD inline int iso_of(int n) { return n / 2; }
CPPWRF_HD inline int lane_of(int n) { return (n & 1) ? kNi - 1 : 0; }
// -0 (tke) but for the isotropic vectorised lane, +0 (tke_seed)
inline bool want_neg(int n) { return !(iso_of(n) == 1 && lane_of(n) == 0); }

struct K {
  real* out;
  CPPWRF_HD void operator()(int i, int) const {
    out[i] = df::tke_km_max_seed(-real(0), real(0), iso_of(i), lane_of(i), kNi);
  }
};

int check_helper(const char* where, const real* r) {
  int fails = 0;
  for (int n = 0; n < kCases; ++n) {
    if (want_neg(n) ? !neg_zero(r[n]) : !pos_zero(r[n])) {
      std::printf("%s: tke_km_max_seed(-0, +0) isotropic %d lane %d of %d gave %g (signbit %d), expected %s\n", where,
                  iso_of(n), lane_of(n), kNi, double(r[n]), int(std::signbit(r[n])), want_neg(n) ? "-0 (tke)" : "+0 (tke_seed)");
      ++fails;
    }
  }
  return fails;
}

int check_kernel() {
  constexpr int nx = kNi, ny = 1, nz = 4;
  const int sj = nx, sk = nx * ny;
  const std::size_t n3 = std::size_t(nx) * ny * (nz + 1);
  std::vector<real> bn2(n3, real(0)), tke(n3, -real(0)), p8w(n3, real(100000)), t8w(n3, real(300)),
      theta(n3, real(300)), rdz(n3, real(0.01)), rdzw(n3, real(0.01)), msf(std::size_t(nx) * ny, real(1));
  std::vector<real> xkmh(n3, real(7)), xkmv(n3, real(7)), xkhh(n3, real(7)), xkhv(n3, real(7));
  auto c3 = [&](std::vector<real>& v) { return cppwrf::View3<const real>{v.data(), sj, sk}; };
  auto w3 = [&](std::vector<real>& v) { return cppwrf::View3<real>{v.data(), sj, sk}; };
  cppwrf::BView2<const real> m2{msf.data(), 1, nx};
  df::KTkeKm kk{c3(bn2),  c3(tke),  c3(p8w),  c3(t8w),  c3(theta), c3(rdz),     c3(rdzw),
                m2,       m2,       w3(xkmh), w3(xkmv), w3(xkhh),  w3(xkhv),    real(1000), real(1000), real(10),
                real(0.15), real(1) / real(3), real(0.1), real(0), 1, 0, kNi, nz};
  for (int i = 0; i < nx; ++i) kk(i, 0);
  int fails = 0;
  for (int k = 0; k < nz; ++k)
    for (int i = 0; i < nx; ++i) {
      const real v = xkmh[std::size_t(i + k * sk)];
      const bool neg = (i == kNi - 1);  // the scalar remainder returns tke (-0)
      if (neg ? !neg_zero(v) : !pos_zero(v)) {
        std::printf("kernel: isotropic xkmh(i=%d, k=%d) = %g (signbit %d), expected %s\n", i, k, double(v),
                    int(std::signbit(v)), neg ? "-0" : "+0");
        ++fails;
      }
    }
  return fails;
}
}  // namespace

int main() {
  real host[kCases];
  for (int n = 0; n < kCases; ++n) K{host}(n, 0);
  int fails = check_helper("host", host) + check_kernel();
#if defined(CPPWRF_USE_GPU)
  real* dout = static_cast<real*>(cppwrf::dev_alloc(sizeof host));
  cppwrf::column_for(cppwrf::Range2D{0, kCases, 0, 1}, K{dout});
  real dev[kCases];
  cppwrf::copy_to_host(dev, dout, sizeof dev);
  cppwrf::dev_free(dout);
  fails += check_helper("device", dev);
  for (int n = 0; n < kCases; ++n)
    if (std::memcmp(&dev[n], &host[n], sizeof(real)) != 0) {
      std::printf("device case %d differs from the host\n", n);
      ++fails;
    }
#endif
  if (fails) {
    std::printf("FAIL (%d)\n", fails);
    return 1;
  }
  std::printf("PASS\n");
  return 0;
}
