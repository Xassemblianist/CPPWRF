// SPDX-License-Identifier: GPL-3.0-or-later
// c_min_r4first / c_max_r4first (core/backend.hpp): the MIN / MAX whose tie side differs between WRF's real*8 and
// real*4 objects (tools/varmax.py). The build decides the side, not the operands' type: b on a tie or a NaN in the
// FP64 build (CPPWRF_DOUBLE), a in the FP32 build, for float and double operands alike (NSSL's
// xl2p = MAX(0.0d0, ...) is DOUBLE PRECISION in the real*4 WRF, a double in the FP32 build). Host and (GPU builds)
// device, bit for bit: a signed-zero tie and a NaN against a number, both operand orders.
#include <cstdio>
#include <cstring>
#include <limits>

#include "core/backend.hpp"

namespace {
constexpr int kOut = 8;

template <class T>
CPPWRF_HD void eval(T* r) {
  const T pz = T(0), nz = -T(0), one = T(1), nan = std::numeric_limits<T>::quiet_NaN();
  r[0] = c_max_r4first(pz, nz);
  r[1] = c_max_r4first(nz, pz);
  r[2] = c_min_r4first(pz, nz);
  r[3] = c_min_r4first(nz, pz);
  r[4] = c_max_r4first(one, nan);
  r[5] = c_max_r4first(nan, one);
  r[6] = c_min_r4first(one, nan);
  r[7] = c_min_r4first(nan, one);
}

template <class T>
struct K {
  T* out;
  CPPWRF_HD void operator()(int, int) const { eval(out); }
};

template <class T>
bool same_bits(T a, T b) {
  return std::memcmp(&a, &b, sizeof(T)) == 0;
}

template <class T>
int check(const char* what, const char* type, const T* r) {
#if defined(CPPWRF_DOUBLE)
  const bool first = false;  // FP64 build: b
#else
  const bool first = true;  // FP32 build: a
#endif
  const T pz = T(0), nz = -T(0), one = T(1), nan = std::numeric_limits<T>::quiet_NaN();
  const T want[kOut] = {first ? pz : nz, first ? nz : pz, first ? pz : nz, first ? nz : pz,
                        first ? one : nan, first ? nan : one, first ? one : nan, first ? nan : one};
  int fails = 0;
  for (int i = 0; i < kOut; ++i)
    if (!same_bits(r[i], want[i])) {
      std::printf("%s %s case %d: %g, want %g (%s build: the %s operand on a tie / NaN)\n", what, type, i,
                  double(r[i]), double(want[i]), first ? "FP32" : "FP64", first ? "first" : "second");
      ++fails;
    }
  return fails;
}

template <class T>
int run(const char* type) {
  T host[kOut];
  eval(host);
  int fails = check("host", type, host);
#if defined(CPPWRF_USE_GPU)
  T* dout = static_cast<T*>(cppwrf::dev_alloc(sizeof host));
  cppwrf::column_for(cppwrf::Range2D{0, 1, 0, 1}, K<T>{dout});
  T dev[kOut];
  cppwrf::copy_to_host(dev, dout, sizeof dev);
  cppwrf::dev_free(dout);
  fails += check("device", type, dev);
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
