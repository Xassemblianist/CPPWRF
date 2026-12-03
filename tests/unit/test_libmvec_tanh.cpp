// SPDX-License-Identifier: GPL-3.0-or-later
// The vector tanh / tanhf of src/core/libmvec_tanh.hpp (glibc 2.41 libmvec's _ZGVbN2v_tanh_sse4 and
// _ZGVbN4v_tanhf_sse4, re-implemented one lane at a time; WRF's vectorised blending loop of the SMS-3DTKE length scales)
// against the system's libmvec, bit for bit:
//  tanhf: every 61st float bit pattern (about 7*10^7: all signs, exponents, NaN / Inf / denormal classes) and the edges
//         of the interval table and of the range mask (`test_libmvec_tanh all`: every 2^32 input);
//  tanh:  2^22 random bit patterns, 2^22 uniform arguments in (-30, 30), 2^20 in (-1e-3, 1e-3), every interval's ends
//         and the special values; two different arguments per vector call (lanes independent);
// and cppwrf::vm::tanh's lanes (pairs from the start of a loop, the odd last iteration scalar; float: groups of 4).
// Both ports use IEEE operations only (no rcpps): any x86-64 CPU. On a glibc other than 2.41 the differences are
// reported, not failed (test_libmvec_f4).
#include <gnu/libc-version.h>

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

#include "core/backend.hpp"

#if defined(__x86_64__) && !defined(CPPWRF_NO_LIBMVEC)
#include <emmintrin.h>
#include <xmmintrin.h>

extern "C" __m128d _ZGVbN2v_tanh(__m128d);
extern "C" __m128 _ZGVbN4v_tanhf(__m128);

static std::uint32_t fbits(float v) {
  std::uint32_t b;
  std::memcpy(&b, &v, sizeof b);
  return b;
}
static float ffrom(std::uint32_t b) {
  float v;
  std::memcpy(&v, &b, sizeof v);
  return v;
}
static std::uint64_t dbits(double v) {
  std::uint64_t b;
  std::memcpy(&b, &v, sizeof b);
  return b;
}
static double dfrom(std::uint64_t b) {
  double v;
  std::memcpy(&v, &b, sizeof v);
  return v;
}
static bool same_f(float a, float b) { return fbits(a) == fbits(b) || (a != a && b != b); }
static bool same_d(double a, double b) { return dbits(a) == dbits(b) || (a != a && b != b); }

static long check_f(const std::vector<std::uint32_t>& in) {
  long diff = 0;
  for (std::size_t n = 0; n + 4 <= in.size(); n += 4) {
    alignas(16) float x[4], y[4];
    for (int l = 0; l < 4; ++l) x[l] = ffrom(in[n + std::size_t(l)]);
    _mm_store_ps(y, _ZGVbN4v_tanhf(_mm_load_ps(x)));
    for (int l = 0; l < 4; ++l) {
      const float p = cppwrf::mvec_tanh::tanhf(x[l]);
      if (!same_f(p, y[l]) && diff++ < 5)
        std::printf("  tanhf(%a = 0x%08x): port %a, libmvec %a\n", double(x[l]), fbits(x[l]), double(p), double(y[l]));
    }
  }
  std::printf("tanhf: %zu inputs, %ld differ\n", in.size() / 4 * 4, diff);
  return diff;
}

static long check_d(const std::vector<double>& in) {
  long diff = 0;
  for (std::size_t n = 0; n + 2 <= in.size(); n += 2) {
    alignas(16) double x[2] = {in[n], in[n + 1]}, y[2];
    _mm_store_pd(y, _ZGVbN2v_tanh(_mm_load_pd(x)));
    for (int l = 0; l < 2; ++l) {
      const double p = cppwrf::mvec_tanh::tanh(x[l]);
      if (!same_d(p, y[l]) && diff++ < 5) std::printf("  tanh(%a): port %a, libmvec %a\n", x[l], p, y[l]);
    }
  }
  std::printf("tanh: %zu inputs, %ld differ\n", in.size() / 2 * 2, diff);
  return diff;
}

int main(int argc, char** argv) {
  const bool strict = std::strcmp(gnu_get_libc_version(), "2.41") == 0;
  if (!strict)
    std::printf("glibc %s, not 2.41: the differences from the system's libmvec are reported, not failed\n",
                gnu_get_libc_version());
  long fails = 0;
  if (argc > 1 && std::strcmp(argv[1], "all") == 0) {
    long d = 0;
#pragma omp parallel for schedule(dynamic, 1) reduction(+ : d)
    for (std::int64_t c = 0; c < (std::int64_t(1) << 16); ++c)
      for (std::uint32_t k = 0; k < (1u << 16); k += 4) {
        alignas(16) float x[4], y[4];
        for (std::uint32_t l = 0; l < 4; ++l) x[l] = ffrom(std::uint32_t(c << 16) + k + l);
        _mm_store_ps(y, _ZGVbN4v_tanhf(_mm_load_ps(x)));
        for (int l = 0; l < 4; ++l)
          if (!same_f(cppwrf::mvec_tanh::tanhf(x[l]), y[l])) ++d;
      }
    std::printf("tanhf: all 2^32 inputs, %ld differ\n", d);
    if (!strict) d = 0;
    std::printf("%s\n", d ? "test_libmvec_tanh all FAILED" : "test_libmvec_tanh all passed");
    return d ? 1 : 0;
  }
  {
    std::vector<std::uint32_t> in;
    for (std::uint64_t b = 0; b < (1ull << 32); b += 61) in.push_back(std::uint32_t(b));
    // the interval edges ((bits & 0x7ff80000) - 0x3cf80000 in steps of 0x80000, the clamp at 0x4280000) and the mask
    for (std::uint32_t e = 0x3cf80000u; e <= 0x3cf80000u + 0x4300000u; e += 0x80000u)
      for (std::uint32_t d : {0u, 1u, 0x7ffffu})
        for (std::uint32_t sg : {0u, 0x80000000u}) in.push_back((e + d) | sg);
    for (std::uint32_t c : {0x00000000u, 0x80000000u, 0x00000001u, 0x007fffffu, 0x00800000u, 0x7effffffu, 0x7f000000u,
                            0x7f07ffffu, 0x7f080000u, 0x7f7fffffu, 0x7f800000u, 0xff800000u, 0x7fc00000u, 0xffc00000u,
                            0x7f800001u})
      in.push_back(c);
    while (in.size() % 4) in.push_back(0x3f000000u);
    fails += check_f(in);
  }
  {
    std::uint64_t s = 0;
    auto sm = [&s] {  // splitmix64
      std::uint64_t z = (s += 0x9e3779b97f4a7c15ull);
      z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ull;
      z = (z ^ (z >> 27)) * 0x94d049bb133111ebull;
      return z ^ (z >> 31);
    };
    auto unif = [&](double lo, double hi) { return lo + (hi - lo) * double(sm() >> 11) * 0x1p-53; };
    std::vector<double> in;
    for (int n = 0; n < (1 << 22); ++n) in.push_back(dfrom(sm()));
    for (int n = 0; n < (1 << 22); ++n) in.push_back(unif(-30.0, 30.0));
    for (int n = 0; n < (1 << 20); ++n) in.push_back(unif(-1e-3, 1e-3));
    // the interval edges ((hi & 0x7ffe0000) - 0x3fbe0000 in steps of 0x20000, the clamp at 0x760000) and the mask
    for (std::uint64_t e = 0x3fbe0000ull; e <= 0x3fbe0000ull + 0x780000ull; e += 0x20000ull)
      for (std::uint64_t d : {0ull, 1ull, 0x1ffffffffffffull})
        for (std::uint64_t sg : {0ull, 0x8000000000000000ull}) in.push_back(dfrom(((e << 32) + d) | sg));
    for (std::uint64_t c : {0x0ull, 0x8000000000000000ull, 0x1ull, 0x000fffffffffffffull, 0x0010000000000000ull,
                            0x7fdfffffffffffffull, 0x7fe0000000000000ull, 0x7fe1ffffffffffffull, 0x7fe2000000000000ull,
                            0x7fefffffffffffffull, 0x7ff0000000000000ull, 0xfff0000000000000ull, 0x7ff8000000000000ull,
                            0xfff8000000000000ull, 0x7ff0000000000001ull})
      in.push_back(dfrom(c));
    if (in.size() % 2) in.push_back(0.5);
    fails += check_d(in);
  }
  if (!strict) fails = 0;
  // vm::tanh's lanes: an n-trip loop calls the vector function in pairs (FP64) / groups of 4 (FP32) from the start,
  // the rest through the scalar tanh
  long lanes = 0;
  for (int n = 1; n <= 9; ++n)
    for (int i = 0; i < n; ++i) {
      const double x = 0.123456789 + 0.37 * i;
      const bool vec = n > 1 && !((n & 1) && i == n - 1);
      if (dbits(cppwrf::vm::tanh(x, i, n)) != dbits(vec ? cppwrf::mvec_tanh::tanh(x) : std::tanh(x))) ++lanes;
#if defined(CPPWRF_MVEC_F4_PASS)
      const float xf = float(x);
      const bool vec4 = i < (n & ~3);
      if (fbits(cppwrf::vm::tanh(xf, i, n)) != fbits(vec4 ? cppwrf::mvec_tanh::tanhf(xf) : std::tanh(xf))) ++lanes;
#endif
    }
  std::printf("vm::tanh lanes: %ld differ\n", lanes);
  fails += lanes;
  std::printf("%s\n", fails ? "test_libmvec_tanh FAILED" : "test_libmvec_tanh passed");
  return fails ? 1 : 0;
}
#else
int main() {
  std::printf("test_libmvec_tanh: no x86-64 libmvec build (skipped)\n");
  return 0;
}
#endif
