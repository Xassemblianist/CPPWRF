// SPDX-License-Identifier: GPL-3.0-or-later AND LicenseRef-AER-RRTMG
#pragma once

#include "core/backend.hpp"
#include "phys/ra_rrtmg_common/parkind.hpp"
#include <cmath>
#include <cstdint>

namespace cppwrf::phys {

// Marsaglia's 32-bit KISS ("Keep It Simple Stupid") PRNG
// Bit-exact equivalent to WRF module_ra_rrtmg_lw / module_ra_rrtmg_sw kissvec.
struct KissRng {
  uint32_t seed1{0};
  uint32_t seed2{0};
  uint32_t seed3{0};
  uint32_t seed4{0};

  // WRF McICA seed derivation from bottom 4 layer mid-pressures (in Pa)
  // Fortran: seed1 = (pmid(1) - int(pmid(1))) * 1000000000_im
  CPPWRF_HD void init_from_pressure(rb pmid0, rb pmid1, rb pmid2, rb pmid3) {
    seed1 = static_cast<uint32_t>((pmid0 - static_cast<int64_t>(pmid0)) * rb(1.0e9));
    seed2 = static_cast<uint32_t>((pmid1 - static_cast<int64_t>(pmid1)) * rb(1.0e9));
    seed3 = static_cast<uint32_t>((pmid2 - static_cast<int64_t>(pmid2)) * rb(1.0e9));
    seed4 = static_cast<uint32_t>((pmid3 - static_cast<int64_t>(pmid3)) * rb(1.0e9));
  }

  // Advance PRNG by one step and return uniform float in [0, 1): kissvec's
  // ran_arr = kiss * 2.328306e-10_rb + 0.5_rb in rb
  CPPWRF_HD rb step() {
    advance();
    uint32_t kiss_u = seed1 + seed2 + (seed3 << 16) + seed4;
    int32_t kiss = static_cast<int32_t>(kiss_u);
    return rb(kiss) * rb(2.328306e-10) + rb(0.5);
  }

  // the integer state update of one draw (kissvec's seed updates, 32-bit wraparound)
  CPPWRF_HD void advance() {
    seed1 = 69069u * seed1 + 1327217885u;
    seed2 ^= (seed2 << 13);
    seed2 ^= (seed2 >> 17);
    seed2 ^= (seed2 << 5);
    seed3 = 18000u * (seed3 & 65535u) + (seed3 >> 16);
    seed4 = 30903u * (seed4 & 65535u) + (seed4 >> 16);
  }

  // Advance PRNG by count steps without returning values (e.g. changeSeed = 150)
  CPPWRF_HD void permute(int count) {
    for (int i = 0; i < count; ++i) step();
  }
};

// ---- jumps of the integer state (the parallel subcolumns' checkpoints) ----
// No floating-point value feeds back into the state, so the state at the start of subcolumn j is n = j*D integer
// updates after the permuted seed (D: the draws of one subcolumn, mcica_draws). The n-fold update in closed form:
//  seed1: the LCG s -> 69069 s + 1327217885 (mod 2^32), composed as an affine map;
//  seed2: the xorshift, linear over GF(2): a 32 x 32 bit matrix (column b = the image of bit b);
//  seed3 / seed4: the multiply-with-carry W -> a (W & 0xffff) + (W >> 16) is W -> a W mod (a 2^16 - 1) for every
//  W < a 2^16 - 1 (a 2^16 = 1 + m), and it keeps W below that modulus; the seeds of init_from_pressure are < 1e9,
//  below both moduli (a state at or above one takes the serial updates instead, KissRng::jump_ok).
constexpr uint32_t kKissM3 = 18000u * 65536u - 1u;
constexpr uint32_t kKissM4 = 30903u * 65536u - 1u;
struct KissJump {
  uint32_t a1, c1;  // seed1 -> a1 seed1 + c1
  uint32_t k3, k4;  // seed3 -> k3 seed3 mod kKissM3, seed4 -> k4 seed4 mod kKissM4
  uint32_t xs[32];  // seed2 -> xor of xs[b] over the set bits b
};
CPPWRF_HD inline uint32_t kiss_xs_apply(const uint32_t* m, uint32_t x) {
  uint32_t r = 0u;
  for (int b = 0; b < 32; ++b)
    if ((x >> b) & 1u) r ^= m[b];
  return r;
}
CPPWRF_HD inline uint32_t kiss_mulmod(uint32_t a, uint32_t b, uint32_t m) {
  return uint32_t((uint64_t(a) * uint64_t(b)) % uint64_t(m));
}
// g after f
CPPWRF_HD inline KissJump kiss_jump_compose(const KissJump& f, const KissJump& g) {
  KissJump r{};
  r.a1 = g.a1 * f.a1;
  r.c1 = g.a1 * f.c1 + g.c1;
  r.k3 = kiss_mulmod(f.k3, g.k3, kKissM3);
  r.k4 = kiss_mulmod(f.k4, g.k4, kKissM4);
  for (int b = 0; b < 32; ++b) r.xs[b] = kiss_xs_apply(g.xs, f.xs[b]);
  return r;
}
// n integer updates (n >= 0)
CPPWRF_HD inline KissJump kiss_jump_pow(long n) {
  KissJump one{}, r{};
  one.a1 = 69069u; one.c1 = 1327217885u; one.k3 = 18000u; one.k4 = 30903u;
  r.a1 = 1u; r.c1 = 0u; r.k3 = 1u; r.k4 = 1u;
  for (int b = 0; b < 32; ++b) {
    uint32_t x = 1u << b;
    x ^= (x << 13);
    x ^= (x >> 17);
    x ^= (x << 5);
    one.xs[b] = x;
    r.xs[b] = 1u << b;
  }
  while (n > 0) {
    if (n & 1) r = kiss_jump_compose(r, one);
    one = kiss_jump_compose(one, one);
    n >>= 1;
  }
  return r;
}
CPPWRF_HD inline bool kiss_jump_ok(const KissRng& s) { return s.seed3 < kKissM3 && s.seed4 < kKissM4; }
CPPWRF_HD inline void kiss_jump(KissRng& s, const KissJump& j) {
  s.seed1 = j.a1 * s.seed1 + j.c1;
  s.seed2 = kiss_xs_apply(j.xs, s.seed2);
  s.seed3 = kiss_mulmod(j.k3, s.seed3, kKissM3);
  s.seed4 = kiss_mulmod(j.k4, s.seed4, kKissM4);
}

// draws of one McICA subcolumn (generate_stochastic_clouds, irng = 0): icld 3 one, icld 4 / 5 two per layer (CDF
// and CDF2), icld 1 / 2 one per layer; nlay is RRTMG's layer count of the call (the buffer layers above the top too)
CPPWRF_HD inline int mcica_draws(int icld, int nlay) {
  return icld == 3 ? 1 : (icld == 4 || icld == 5) ? 2 * nlay : nlay;
}
// j[k] = the d * 2^k-fold update (subcolumn indices below 2^kMcicaJumpLevels)
constexpr int kMcicaJumpLevels = 8;
struct McicaJumps {
  int d;
  KissJump j[kMcicaJumpLevels];
};
CPPWRF_HD inline McicaJumps mcica_jumps(int d) {
  McicaJumps t{};
  t.d = d;
  t.j[0] = kiss_jump_pow(d);
  for (int k = 1; k < kMcicaJumpLevels; ++k) t.j[k] = kiss_jump_compose(t.j[k - 1], t.j[k - 1]);
  return t;
}
// the state at the start of subcolumn isub: s0 (the permuted seed) after isub * t.d updates
CPPWRF_HD inline KissRng mcica_checkpoint(KissRng s0, int isub, const McicaJumps& t) {
  if (kiss_jump_ok(s0)) {
    for (int k = 0; k < kMcicaJumpLevels; ++k)
      if ((isub >> k) & 1) kiss_jump(s0, t.j[k]);
  } else {
    for (long n = long(isub) * t.d; n > 0; --n) s0.advance();
  }
  return s0;
}

constexpr int kMcicaMaxLayers = 128;  // RRTMG_LW/SW_MAX_LAYERS (layer heights of the exponential overlaps)

// generate_stochastic_clouds (module_ra_rrtmg_lw.F / _sw.F, irng = 0): the cloud overlap (icld = cldovrlp)
// 1 random, 2 maximum-random, 3 maximum, 4 exponential, 5 exponential-random. cldf(l): layer cloud fraction
// (0 below cldmin), alpha(l): exponential overlap parameter of layer l (icld 4/5, l >= 1), out(isub, l, cloudy).
// The random numbers are drawn subcolumn by subcolumn, level by level (icld 3: one per subcolumn; icld 4/5:
// CDF then CDF2 at every level), and each level's CDF transform reads the previous level's final CDF.
// mcica_subcolumn: subcolumn isub from the generator state at its start (rng: advanced by mcica_draws(icld, nlay)).
template <class CF, class AL, class OUT>
CPPWRF_HD void mcica_subcolumn(int icld, KissRng& rng, int isub, int nlay, CF cldf, AL alpha, OUT out) {
  rb cdf_prev = rb(0.0), cldf_prev = rb(0.0);
  const rb r3 = icld == 3 ? rng.step() : rb(0.0);
  for (int l = 0; l < nlay; ++l) {
    const rb cf = cldf(l);
    rb cdf;
    if (icld == 3) {
      cdf = r3;
    } else if (icld == 4 || icld == 5) {
      cdf = rng.step();
      const rb cdf2 = rng.step();
      if (l > 0 && cdf2 < alpha(l)) cdf = cdf_prev;
    } else {
      cdf = rng.step();
      if (icld == 2 && l > 0) {
        if (cdf_prev > rb(1.0) - cldf_prev) cdf = cdf_prev;
        else cdf = cdf * (rb(1.0) - cldf_prev);
      }
    }
    out(isub, l, cdf >= rb(1.0) - cf);
    cdf_prev = cdf;
    cldf_prev = cf;
  }
}
template <class CF, class AL, class OUT>
CPPWRF_HD void mcica_subcolumns(int icld, KissRng& rng, int nsub, int nlay, CF cldf, AL alpha, OUT out) {
  for (int isub = 0; isub < nsub; ++isub) mcica_subcolumn(icld, rng, isub, nlay, cldf, alpha, out);
}

// the exponential overlap parameter alpha of layer l >= 1 (icld 4 / 5) from arg = -(hgt(l) - hgt(l-1)) * Zo_inv.
// WRF's real*8 build computes icld 4's loop (ilev = 2 .. nlay, nlay - 1 trips) with libmvec's 2-lane exp on level
// pairs from its start and the scalar exp in an odd last trip (vm::exp); icld 5's loop and the real*4 build: the
// scalar exp at every level.
CPPWRF_HD inline rb mcica_alpha_exp(int icld, rb arg, int l, int nlay) {
#if defined(CPPWRF_DOUBLE)
  if (icld == 4) return vm::exp(arg, l - 1, nlay - 1);
#else
  (void)icld; (void)l; (void)nlay;
#endif
  return libm::exp(arg);
}

// a bitwise OR into a per-column flag word that several subcolumns (threads) set
CPPWRF_HD inline void mcica_atomic_or(int* p, int v) {
#if defined(CPPWRF_DEVICE_CODE)
  atomicOr(p, v);
#else
#pragma omp atomic
  *p |= v;
#endif
}

// CPPWRF_MCICA_PAR (read once): 0 = the subcolumns one after another in the column prep; else (default) the parallel
// form: the column prep stores the permuted seed and alpha, each subcolumn starts from its checkpoint
int mcica_par_env();

// decorr_len of mcica_subcol_lw / _sw: idcor 1 from latitude (degrees) and day of year, else 2500 m
CPPWRF_HD inline rb mcica_decorr_len(int idcor, int juldat, rb lat) {
  if (idcor != 1) return rb(2500.0);
  constexpr rb am1 = rb(1.4315), am2 = rb(2.1219), am4 = -rb(25.584), amr = rb(7.0);
  const rb am3 = juldat > 181 ? -rb(4.0) * amr / rb(365.0) * rb(juldat - 272) : rb(4.0) * amr / rb(365.0) * rb(juldat - 91);
  const rb d = lat - am3;
  return (am1 + am2 * libm::exp(-(d * d) / (am4 * am4))) * rb(1.e3);
}

}  // namespace cppwrf::phys
