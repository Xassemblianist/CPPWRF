// SPDX-License-Identifier: GPL-3.0-or-later
// New Tiedtke's MIN / MAX on a NaN and on a signed zero as WRF's gfortran object code (tools/data/varmaxc_*.json.gz:
// the operand maxsd / minsd returns, site by site), not glibc's NaN-ignoring fmin / fmax: cuadjtqn (cu_ntiedtke.F90
// 3330-3395) on one level, in double and float, on the host and (GPU builds) on the device (the operands passed
// through bit for bit against the host).
//   kcall 1, psp NaN, pq 0.9: zqsat = min(0.5, zqsat) returns the NaN zqsat (F90 3334: the variable is minsd's source),
//     the condensation test fails and pt, pq stay as they were (glibc's fmin gave 0.5, zcond > 0 and an adjustment).
//   kcall 2 and 0, psp NaN: zqsat = min(0.5, zqsat) returns 0.5 there (F90 3364, 3372, 3385, 3392): pt, pq finite.
//   kcall 2, psp +Inf, pq -0: zqsat = +0, zcond = -0 and min(zcond, 0.) returns the constant +0 (F90 3368, 3376),
//     so pq = -0 - (+0) stays -0 (the variable would give -0 - (-0) = +0).
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>

#include "core/backend.hpp"
#include "phys/cu_ntiedtke/ntiedtke.hpp"

namespace {
namespace nt = cppwrf::phys::cu_ntiedtke;

constexpr int kCases = 4;

// one level (kk = 1) of cuadjtqn; out = {pt, pq} after the call
template <class T>
CPPWRF_HD void one_case(const nt::NtConst<T>& c, int n, T inf, T nan, T* out) {
  T psp = nan, t0 = T(285.), q0 = T(0.9);
  int kcall = 1;
  if (n == 1) kcall = 2;
  if (n == 2) kcall = 0;
  if (n == 3) {
    kcall = 2;
    psp = inf;
    t0 = T(250.);
    q0 = -T(0.);
  }
  T bt[64] = {}, bq[64] = {};
#if defined(CPPWRF_DEVICE_CODE)
  cppwrf::ColPtr<T> pt{bt}, pq{bq};
#else
  cppwrf::ColPtr<T> pt = bt, pq = bq;
#endif
  pt[1] = t0;
  pq[1] = q0;
  nt::cuadjtqn(c, 1, psp, pt, pq, true, kcall);
  out[0] = pt[1];
  out[1] = pq[1];
}

template <class T>
struct K {
  nt::NtConst<T> c;
  T inf, nan;
  T* out;
  CPPWRF_HD void operator()(int i, int) const { one_case(c, i, inf, nan, out + 2 * i); }
};

template <class T>
bool same_bits(T a, T b) {
  return std::memcmp(&a, &b, sizeof(T)) == 0;
}

template <class T>
int check(const char* what, const char* type, const T* r) {
  int fails = 0;
  auto fail = [&](int n, const char* msg) {
    std::printf("%s %s case %d: %s (pt %.9g, pq %.9g)\n", what, type, n, msg, double(r[2 * n]), double(r[2 * n + 1]));
    ++fails;
  };
  if (!same_bits(r[0], T(285.)) || !same_bits(r[1], T(0.9))) fail(0, "kcall 1, psp NaN: pt, pq must stay unchanged");
  for (int n = 1; n <= 2; ++n)
    if (!std::isfinite(r[2 * n]) || !std::isfinite(r[2 * n + 1])) fail(n, "psp NaN: zqsat = 0.5, pt, pq finite");
  if (!same_bits(r[6], T(250.)) || !same_bits(r[7], -T(0.))) fail(3, "kcall 2, psp +Inf, pq -0: pt 250, pq -0");
  return fails;
}

template <class T>
int run(const char* type) {
  const nt::NtConst<T> c = nt::make_ntconst<T>(T(1004.5), T(287.), T(461.6), T(2.5e6), T(2.85e6), T(3.5e5), T(9.81));
  const T inf = std::numeric_limits<T>::infinity(), nan = std::numeric_limits<T>::quiet_NaN();
  T host[2 * kCases];
  for (int n = 0; n < kCases; ++n) one_case(c, n, inf, nan, host + 2 * n);
  int fails = check("host", type, host);
#if defined(CPPWRF_USE_GPU)
  T* dout = static_cast<T*>(cppwrf::dev_alloc(sizeof host));
  cppwrf::column_for(cppwrf::Range2D{0, kCases, 0, 1}, K<T>{c, inf, nan, dout});
  T dev[2 * kCases];
  cppwrf::copy_to_host(dev, dout, sizeof dev);
  cppwrf::dev_free(dout);
  fails += check("device", type, dev);
  // device against host bit for bit where the results are operands passed through (cases 0 and 3); cases 1 and 2
  // compute (libm exp, a * b + c that a fast build contracts into an FMA): finite on both, checked above
  for (int i : {0, 1, 6, 7})
    if (!same_bits(dev[i], host[i])) {
      std::printf("device %s value %d differs from the host: %.17g vs %.17g\n", type, i, double(dev[i]),
                  double(host[i]));
      ++fails;
    }
#endif
  return fails;
}
}  // namespace

int main() {
  const int fails = run<double>("double") + run<float>("float");
  if (fails) {
    std::printf("FAIL (%d)\n", fails);
    return 1;
  }
  std::printf("PASS\n");
  return 0;
}
