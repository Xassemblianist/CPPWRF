// SPDX-License-Identifier: GPL-3.0-or-later
// The Pleim-Xiu LSM's PXSNOW (module_sf_pxlsm.F 1929-1998; src/phys/lsm_px/px.hpp pxsnow) bit for bit against WRF
// 4.8.0's subroutine, compiled verbatim by gfortran 14.2 with WRF's flags (-O2 -ftree-vectorize -funroll-loops;
// -fdefault-real-8 for the FP64 table) on glibc 2.41, called with ASNOW = REAL(K) / 100.0 (K = 1..8000, 0.01-80 mm),
// ALB 0.2, SNOALB 0.7 for each SNUP below. Each row: the FNV-1a hash of the bits of SNOWC and SNOWALB (little-endian,
// in K order). The FP32 rows need EXP(-SALP) as real*4 folds it (SALP = 2.6 rounded to REAL first: 0x3d981cc0); with
// exp(-2.6) rounded to float (0x3d981cbf) SNOWC differs on 1573 of the 72000 inputs (e.g. SNUP 0.01, ASNOW 0.72 mm:
// 0x3e344ba4 against WRF's 0x3e344ba8). The real cases do not show it: their snow (P4: 146 land points, up to 8.6 mm)
// is constant over the run and none of its points sits that close to a rounding tie.
#include <cstdio>
#include <cstring>

#include "core/precision.hpp"
#include "phys/lsm_px/px.hpp"

using cppwrf::real;
namespace px = cppwrf::phys::pxlsm;

namespace {
const real kSnup[9] = {real(0.01), real(0.015), real(0.02), real(0.03), real(0.035),
                       real(0.04), real(0.08),  real(0.4),  real(0.8)};
#if defined(CPPWRF_DOUBLE)
const unsigned long long kHash[9] = {
    0x31ab80f979f1abd2ULL, 0xaa77aca620787c58ULL, 0x99217d6b6f9cd992ULL, 0xfb1c22f67595476cULL, 0x5cf06a09ff1fd12bULL,
    0xe12d4396a8e09050ULL, 0xe01535e96014a559ULL, 0x710a33ba5313f014ULL, 0x80f8f66f58e1e5edULL};
#else
const unsigned long long kHash[9] = {
    0x74ac3bac92ffc394ULL, 0xe02737031d970c55ULL, 0x81bf5205db86c69fULL, 0x32323e787803d942ULL, 0x4b8e836126cb4f7aULL,
    0x367755ecdffee76bULL, 0xc99f2d548143ecc0ULL, 0x991f6b5197d747dcULL, 0xa6b359fc9c6edb06ULL};
#endif

void mix(unsigned long long& h, real v) {
  unsigned char b[sizeof(real)];
  std::memcpy(b, &v, sizeof(real));
  for (unsigned char x : b) h = (h ^ x) * 0x100000001b3ULL;
}
}  // namespace

int main() {
  int fails = 0;
  for (int s = 0; s < 9; ++s) {
    unsigned long long h = 0xcbf29ce484222325ULL;
    for (int k = 1; k <= 8000; ++k) {
      volatile real kk = real(k);  // REAL(K) / 100.0 at run time, as the driver computes it
      const real asnow = kk / real(100.0);
      real snow = 0, snowh = 0, snowc = 0, hc = 0, fra = 0, salb = 0;
      px::pxsnow(asnow, kSnup[s], real(0.2), real(0.7), snow, snowh, snowc, hc, fra, salb);
      mix(h, snowc);
      mix(h, salb);
    }
    if (h != kHash[s]) {
      ++fails;
      std::printf("FAIL snup %.9g: hash %016llx (want %016llx)\n", double(kSnup[s]), h, kHash[s]);
    }
  }
  std::printf("%s\n", fails ? "test_px_snow FAILED" : "test_px_snow passed");
  return fails ? 1 : 0;
}
