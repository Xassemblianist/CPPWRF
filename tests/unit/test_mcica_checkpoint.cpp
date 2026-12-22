// SPDX-License-Identifier: GPL-3.0-or-later AND LicenseRef-AER-RRTMG
// The parallel McICA subcolumns (CPPWRF_MCICA_PAR, kissvec.hpp): every subcolumn drawn from its generator checkpoint
// (mcica_checkpoint: the permuted seed after isub * D integer updates, in closed form) gives the same cloud flags as
// the serial generator (mcica_subcolumns, WRF's generate_stochastic_clouds order), byte for byte:
//  1. the checkpoint states against the serial updates for D = 1 and the D of 30 .. 128 layers (icld 1 / 2 and
//     4 / 5), subcolumns 0 .. 255, seeds from init_from_pressure, the extremes below the MWC moduli and states at or
//     above them (the serial fallback);
//  2. the flags of all 112 (SW) / 140 (LW) subcolumns for icld 1 .. 5 and 30, 45, 61, 128 layers, cloud fractions
//     with clear, partial and overcast layers, alpha from 0 to 1;
//  3. alpha of icld 4 in the FP64 build: WRF's real*8 loop over ilev = 2 .. nlay uses libmvec's 2-lane exp on level
//     pairs from its start and the scalar exp in an odd last trip (fcontract mcica_subcol_sw M3); icld 5 and the
//     FP32 build the scalar exp. Checked against _ZGVbN2v_exp / exp directly, with arguments where the two differ.
//     The host's libmvec is the reference only on glibc 2.41 (WRF's references; the CUDA FP64 build's glibc::mvec
//     port): on another glibc (2.39's _ZGVbN2v_exp differs in the last bit) the lane mismatches are reported and the
//     test exits 77 (skipped) when they are its only failures, as test_libm_special.
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <gnu/libc-version.h>
#include <random>
#include <vector>

#include "core/backend.hpp"
#include "phys/ra_rrtmg_common/kissvec.hpp"

// the host's libmvec as the reference: core/backend.hpp declares it in the CPU builds only, the CUDA FP64 build
// computes the lanes with its own port (glibc::mvec), which is what is checked there
#if defined(CPPWRF_DOUBLE) && defined(__x86_64__) && !defined(CPPWRF_NO_LIBMVEC)
#include <emmintrin.h>
extern "C" __m128d _ZGVbN2v_exp(__m128d);
#define TEST_LIBMVEC 1
#endif

using namespace cppwrf;
using namespace cppwrf::phys;

static int fails = 0;
static int lane_fails = 0;  // alpha of icld 4 against the host libmvec (meaningful on glibc 2.41 only)

namespace {

bool same(const KissRng& a, const KissRng& b) {
  return a.seed1 == b.seed1 && a.seed2 == b.seed2 && a.seed3 == b.seed3 && a.seed4 == b.seed4;
}

void check_states(const KissRng& s0, int d, const McicaJumps& t) {
  KissRng serial = s0;
  for (int j = 0; j < (1 << kMcicaJumpLevels); ++j) {
    const KissRng cp = mcica_checkpoint(s0, j, t);
    if (!same(cp, serial)) {
      if (fails++ < 10)
        std::printf("FAIL state d=%d j=%d seeds %08x %08x %08x %08x: %08x %08x %08x %08x vs serial %08x %08x %08x %08x\n",
                    d, j, s0.seed1, s0.seed2, s0.seed3, s0.seed4, cp.seed1, cp.seed2, cp.seed3, cp.seed4,
                    serial.seed1, serial.seed2, serial.seed3, serial.seed4);
      return;
    }
    for (int n = 0; n < d; ++n) serial.advance();
  }
}

void check_flags(std::mt19937& gen, int icld, int nsub, int nlay) {
  std::uniform_real_distribution<double> U(0.0, 1.0);
  std::vector<rb> cldf(nlay), alpha(nlay, rb(0.0));
  for (int l = 0; l < nlay; ++l) {
    const double r = U(gen);
    cldf[l] = r < 0.35 ? rb(0.0) : r < 0.5 ? rb(1.0) : rb(U(gen));
    alpha[l] = l == 0 ? rb(0.0) : rb(U(gen));
  }
  KissRng s0;
  s0.init_from_pressure(rb(100000.0 * (0.9 + 0.1 * U(gen))), rb(99000.0 * (0.9 + 0.1 * U(gen))),
                        rb(98000.0 * (0.9 + 0.1 * U(gen))), rb(97000.0 * (0.9 + 0.1 * U(gen))));
  s0.permute(nsub == 140 ? 150 : 1);
  auto cf = [&](int l) { return cldf[l]; };
  auto al = [&](int l) { return alpha[l]; };
  std::vector<unsigned char> ser(std::size_t(nsub) * nlay, 2), par(std::size_t(nsub) * nlay, 3);
  KissRng rng = s0;
  mcica_subcolumns(icld, rng, nsub, nlay, cf, al,
                   [&](int is, int l, bool c) { ser[std::size_t(is) * nlay + l] = c; });
  const McicaJumps t = mcica_jumps(mcica_draws(icld, nlay));
  // subcolumns in reverse order: no state is carried from one to the next
  for (int is = nsub - 1; is >= 0; --is) {
    KissRng r = mcica_checkpoint(s0, is, t);
    mcica_subcolumn(icld, r, is, nlay, cf, al, [&](int i2, int l, bool c) { par[std::size_t(i2) * nlay + l] = c; });
  }
  long ncld = 0;
  for (std::size_t q = 0; q < ser.size(); ++q) {
    ncld += ser[q] == 1;
    if (ser[q] != par[q]) {
      if (fails++ < 10)
        std::printf("FAIL flags icld=%d nsub=%d nlay=%d subcolumn %d layer %d: serial %d parallel %d\n", icld, nsub,
                    nlay, int(q / nlay), int(q % nlay), ser[q], par[q]);
      return;
    }
  }
  if (ncld == 0 || ncld == long(ser.size())) {
    ++fails;
    std::printf("FAIL flags icld=%d nsub=%d nlay=%d: no mix of clear and cloudy (%ld)\n", icld, nsub, nlay, ncld);
  }
}

}  // namespace

int main() {
  std::mt19937 gen(20261212);
  // 1. checkpoint states
  std::vector<KissRng> seeds;
  {
    std::uniform_real_distribution<double> U(0.0, 1.0);
    for (int q = 0; q < 6; ++q) {
      KissRng s;
      s.init_from_pressure(rb(80000.0 + 25000.0 * U(gen)), rb(80000.0 + 25000.0 * U(gen)),
                           rb(80000.0 + 25000.0 * U(gen)), rb(80000.0 + 25000.0 * U(gen)));
      seeds.push_back(s);
    }
    KissRng lo{0u, 1u, 0u, 0u}, hi{0xffffffffu, 0xffffffffu, kKissM3 - 1u, kKissM4 - 1u};
    seeds.push_back(lo);
    seeds.push_back(hi);
    // at or above a modulus: mcica_checkpoint takes the serial updates
    KissRng over3{12345u, 678u, kKissM3, 5u}, over4{12345u, 678u, 5u, 0xfffffff0u};
    if (kiss_jump_ok(over3) || kiss_jump_ok(over4) || !kiss_jump_ok(hi)) {
      ++fails;
      std::printf("FAIL kiss_jump_ok\n");
    }
    seeds.push_back(over3);
    seeds.push_back(over4);
  }
  int nd = 0;
  for (int d : {1, 30, 45, 61, 90, 122, 128, 256}) {
    const McicaJumps t = mcica_jumps(d);
    for (const KissRng& s : seeds) check_states(s, d, t);
    ++nd;
  }
  // 2. cloud flags
  int nflag = 0;
  for (int icld = 1; icld <= 5; ++icld)
    for (int nsub : {112, 140})
      for (int nlay : {30, 45, 61, 128})
        for (int rep = 0; rep < 3; ++rep) {
          check_flags(gen, icld, nsub, nlay);
          ++nflag;
        }
  // 3. alpha's exp per level
  int ndiff = 0, nalpha = 0;
  for (int nlay : {2, 3, 4, 45, 46, 61}) {
    for (int l = 1; l < nlay; ++l) {
      for (int q = 0; q < 64; ++q) {
        const double xd = -(double(q) * 0.0371 + 0.013 * l);  // -(dz * Zo_inv): 0 .. about -2.5
        const rb x = rb(xd);
        rb want4 = libm::exp(x);
#if defined(TEST_LIBMVEC)
        const int n = nlay - 1, i = l - 1;
        const bool lane = n > 1 && !((n & 1) && i == n - 1);  // pairs from ilev = 2, an odd last trip scalar
        if (lane) want4 = _mm_cvtsd_f64(_ZGVbN2v_exp(_mm_set1_pd(x)));
        ndiff += want4 != libm::exp(x);
#endif
        const rb got4 = mcica_alpha_exp(4, x, l, nlay), got5 = mcica_alpha_exp(5, x, l, nlay);
        ++nalpha;
        const bool bad4 = std::memcmp(&got4, &want4, sizeof(rb)) != 0, bad5 = got5 != libm::exp(x);
        if (bad4 || bad5) {
          lane_fails += bad4 && !bad5;
          if (fails++ < 10)
            std::printf("FAIL alpha nlay=%d l=%d x=%a: icld 4 %a (want %a), icld 5 %a\n", nlay, l, double(x),
                        double(got4), double(want4), double(got5));
        }
      }
    }
  }
#if defined(TEST_LIBMVEC)
  if (ndiff == 0) {
    ++fails;
    ++lane_fails;
    std::printf("FAIL alpha: no argument where libmvec's exp and exp differ (the check would not see the lanes)\n");
  }
#endif
  std::printf("mcica_checkpoint: %d D values x %zu seeds x 256 subcolumns, %d flag sets, %d alpha values (%d where "
              "the lanes differ from exp): %s\n",
              nd, seeds.size(), nflag, nalpha, ndiff, fails ? "FAIL" : "ok");
  if (fails && fails == lane_fails && std::strcmp(gnu_get_libc_version(), "2.41") != 0) {
    std::printf("test_mcica_checkpoint SKIPPED (77): glibc %s, not the reference glibc 2.41: %d icld 4 alpha values "
                "differ from this host's libmvec lanes (every other check passed)\n", gnu_get_libc_version(), lane_fails);
    return 77;
  }
  return fails ? 1 : 0;
}
