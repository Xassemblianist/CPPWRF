// SPDX-License-Identifier: GPL-3.0-or-later
// WRF v4.8.0 dyn_em/module_stoch.F (stoch.hpp): INITIALIZE_STOCH, SETUP_RAND_PERTURB, UPDATE_STOCH, RAND_PERT_UPDATE,
// do_fftback_along_x / _y, findindex, gauss_noise, rand_seed, as WRF's default (real*4) serial build computes them:
// every REAL a float, each operation as written (gfortran -O2 without FMA on x86-64; the object calls the scalar
// powf, expf, logf and sincosf: glibc's, src/core/glibc_mathf.hpp), DO loops in WRF's order. Fortran indices
// (1-based) are kept: A2(il, ik) = a[(il - 1) + ide * (ik - 1)], A3(il, ilev, ik) likewise with ilev in 1..nsl.
#include "phys/stoch/stoch.hpp"

#include <cmath>
#include <cstring>
#include <stdexcept>

#include "core/glibc_mathf.hpp"
#include "phys/fdda/fftpack5.hpp"

namespace cppwrf::phys::stoch {

namespace {
constexpr float RPI = 3.141592653589793f;  // module_stoch.F:84 (REAL parameter)
constexpr float CP = 1006.0f;              // :85
constexpr float T0 = 300.0f;               // :86
// gfortran folds 2*RPI, RPI**2 (correctly rounded in REAL) and 2*RPI**2 / 4*RPI**2 (exact multiples)
constexpr float kTwoPi = 2.0f * RPI;
const float kRpi2 = RPI * RPI;  // a single IEEE float product: the correctly rounded square
std::uint64_t rotl(std::uint64_t x, int k) { return (x << k) | (x >> (64 - k)); }
// libgfortran random.c: xor_keys (scramble_seed / unscramble_seed)
constexpr std::uint64_t kXorKeys[4] = {0xbd0c5b6e50c2df49ULL, 0xd46061cd46e1df38ULL, 0xbb4f4d4ed6103544ULL,
                                       0x114a583d0756ad39ULL};
}  // namespace

// ---- libgfortran RANDOM_SEED / RANDOM_NUMBER ----
void GfortranRandom::put(const std::int32_t* seed) {
  // random_seed_i4: seed's word (SZ - 1 - i) to the i-th 32-bit word of the state (little endian), then scramble
  std::uint32_t w[8];
  for (int i = 0; i < kSeedSize; ++i) w[i] = static_cast<std::uint32_t>(seed[kSeedSize - 1 - i]);
  std::memcpy(s_, w, sizeof(w));
  for (int i = 0; i < 4; ++i) s_[i] ^= kXorKeys[i];
}

void GfortranRandom::get(std::int32_t* seed) const {
  std::uint64_t u[4];
  for (int i = 0; i < 4; ++i) u[i] = s_[i] ^ kXorKeys[i];
  std::uint32_t w[8];
  std::memcpy(w, u, sizeof(w));
  for (int i = 0; i < kSeedSize; ++i) seed[kSeedSize - 1 - i] = static_cast<std::int32_t>(w[i]);
}

std::uint64_t GfortranRandom::next() {  // xoshiro256** (prng_next)
  const std::uint64_t result = rotl(s_[1] * 5, 7) * 9;
  const std::uint64_t t = s_[1] << 17;
  s_[2] ^= s_[0];
  s_[3] ^= s_[1];
  s_[1] ^= s_[2];
  s_[0] ^= s_[3];
  s_[2] ^= t;
  s_[3] = rotl(s_[3], 45);
  return result;
}

float GfortranRandom::r4() {  // random_r4 -> rnumber_4: the upper 24 of the upper 32 bits, times 2**-32
  const std::uint32_t high = static_cast<std::uint32_t>(next() >> 32);
  const std::uint32_t v = high & (~std::uint32_t(0) << 8);
  return static_cast<float>(v) * 0x1.p-32f;
}

// ---- StochPhysics ----
StochPhysics::StochPhysics(const StochOptions& o, int ide, int jde, int nsl, int time_step, float dx, float dy,
                           std::array<int, 4> start)
    : o_(o), ide_(ide), jde_(jde), nsl_(nsl), time_step_(time_step), dx_(dx), dy_(dy), start_(start) {
  const std::size_t n2 = std::size_t(ide) * std::size_t(jde), n3 = n2 * std::size_t(nsl);
  for (Pattern* p : {&psi, &t, &sppt, &rand, &spp_conv, &spp_pbl, &spp_lsm}) {
    p->amp.assign(n2, 0.0f);
    p->forcc.assign(n2, 0.0f);
    p->forcs.assign(n2, 0.0f);
  }
  rand_real_.assign(n3, 0.0f);
  rand_imag_.assign(n3, 0.0f);
  vertstrucc.assign(n3, 0.0f);
  vertstrucs.assign(n3, 0.0f);
  vertampt.assign(std::size_t(nsl), 0.0f);
  vertampuv.assign(std::size_t(nsl), 0.0f);
  if (o.skebs) {
    ru_tendf_stoch.assign(n3, 0.0f);
    rv_tendf_stoch.assign(n3, 0.0f);
    rt_tendf_stoch.assign(n3, 0.0f);
  }
  if (o.sppt) rstoch.assign(n3, 0.0f);
  if (o.rand_perturb) rand_pert.assign(n3, 0.0f);
  if (o.spp_on()) {
    pattern_spp_conv.assign(n3, 0.0f);
    pattern_spp_pbl.assign(n3, 0.0f);
    pattern_spp_lsm.assign(n3, 0.0f);
  }
}

// rand_seed (module_stoch.F:1516-1548); seed_dim = 8: the loop i = 1, 5, 4
void StochPhysics::rand_seed(int iseed1, Pattern& p) const {
  // fctime: default-integer expression, stored in INTEGER*8
  const std::int64_t fctime = std::int64_t(start_[0] * (start_[1] * 100 + start_[2]) + start_[3]);
  // iseed1*nens*1000000 is a default-integer product (gfortran: two's complement wrap-around)
  const std::int32_t prod = static_cast<std::int32_t>(static_cast<std::uint32_t>(iseed1) *
                                                      static_cast<std::uint32_t>(o_.nens) * 1000000u);
  const std::int32_t first = static_cast<std::int32_t>(static_cast<std::uint32_t>(iseed1) +
                                                       static_cast<std::uint32_t>(o_.nens) * 1000000u);
  p.seed.fill(0);
  for (int i = 1; i <= GfortranRandom::kSeedSize - 3; i += 4) {
    p.seed[std::size_t(i - 1)] = first;
    p.seed[std::size_t(i)] = static_cast<std::int32_t>((fctime + prod) % 19211);
    p.seed[std::size_t(i + 1)] = static_cast<std::int32_t>((fctime + prod) % 71209);
    p.seed[std::size_t(i + 2)] = static_cast<std::int32_t>((fctime + prod) % 11279);
  }
}

// SETUP_RAND_PERTURB (module_stoch.F:527-842). Its dummies KMAXFORCTH / LMAXFORCTH receive the namelist's kmaxforct /
// lmaxforct and KMAXFORCT / LMAXFORCT are grid%KMAXFORCTH / LMAXFORCTH (INITIALIZE_STOCH's argument order).
void StochPhysics::setup_rand_perturb(char variable, int vertstruc, Pattern& p, std::vector<float>& vertamp,
                                      float gridpt_stddev, float l_rand_perturb, float tau_rand_perturb,
                                      float tot_backscat, float ztau, float rexponent) {
  const int KMAX = jde_, LMAX = ide_;
  const float RY = float(KMAX) * dy_, RX = float(LMAX) * dx_;
  lensav_ = 4 * (KMAX + LMAX) + int(glibcf::logf(float(KMAX))) + int(glibcf::logf(float(LMAX))) + 8;
  wsave1_.assign(std::size_t(lensav_), 0.0f);
  wsave2_.assign(std::size_t(lensav_), 0.0f);
  namespace fp = ::cppwrf::phys::fftpack5;
  fp::cfft1i<float>(LMAX, wsave1_.data(), lensav_, 0);
  fp::cfft1i<float>(KMAX, wsave2_.data(), lensav_, 0);
  // findindex
  wavenumber_k_.assign(std::size_t(KMAX), 0);
  wavenumber_l_.assign(std::size_t(LMAX), 0);
  for (int IK = 1; IK <= KMAX / 2 + 1; ++IK) wavenumber_k_[std::size_t(IK - 1)] = IK - 1;
  for (int IK = KMAX; IK >= KMAX / 2 + 2; --IK) wavenumber_k_[std::size_t(IK - 1)] = IK - KMAX - 1;
  for (int IL = 1; IL <= LMAX / 2 + 1; ++IL) wavenumber_l_[std::size_t(IL - 1)] = IL - 1;
  for (int IL = LMAX; IL >= LMAX / 2 + 2; --IL) wavenumber_l_[std::size_t(IL - 1)] = IL - LMAX - 1;

  const int KMINFORCT = o_.kminforct, LMINFORCT = o_.lminforct;
  int KMAXFORCT = std::min(ide_ / 2, jde_ / 2) - 5;
  int LMAXFORCT = KMAXFORCT;
  if (KMAXFORCT > o_.kmaxforct) KMAXFORCT = o_.kmaxforct;
  if (LMAXFORCT > o_.lmaxforct) LMAXFORCT = o_.lmaxforct;
  kmaxforcth_ = KMAXFORCT;
  lmaxforcth_ = LMAXFORCT;

  const float fstep = float(time_step_);
  float ALPH = fstep / ztau;  // approximation of 1.-exp(-itime_step/ZTAU_PSI)
  const float ZSIGMA2 = 1.0f / (12.0f * ALPH);
  const bool rnd = variable == 'P' || variable == 'R' || variable == 'S' || variable == 'Q' || variable == 'O';
  float kappat = 0, phi = 0;
  if (rnd) {
    kappat = l_rand_perturb * l_rand_perturb;
    phi = glibcf::expf(-fstep / tau_rand_perturb);
    ALPH = 1.0f - phi;
  }
  p.alph = ALPH;

  // normalization: ZCHI(IL+1, IK+1) over the wave numbers IK = 0..jde, IL = 0..ide
  std::vector<float> zchi(std::size_t(ide_) * std::size_t(jde_), 0.0f);
  auto ZCHI = [&](int il, int ik) -> float& { return zchi[std::size_t(il - 1) + std::size_t(ide_) * std::size_t(ik - 1)]; };
  float ZGAMMAN = 0.0f;
  const float c2 = 2.0f * kRpi2, c4 = 4.0f * kRpi2;
  for (int IK = 0; IK <= jde_; ++IK)
    for (int IL = 0; IL <= ide_; ++IL) {
      const float r2 = ((float(IK) / RY * float(IK)) / RY) + ((float(IL) / RX * float(IL)) / RX);
      const float s = std::sqrt(r2);
      if ((s < (float(KMAXFORCT) + 0.5f) / RX && s >= (float(KMINFORCT) - 0.5f) / RX) ||
          (s < (float(LMAXFORCT) + 0.5f) / RY && s >= (float(LMINFORCT) - 0.5f) / RY)) {
        if (IK > 0 || IL > 0) {
          if (IL + 1 > ide_ || IK + 1 > jde_)  // outside WRF's ZCHI(ids:ide, jds:jde)
            throw std::runtime_error("stochastic physics: forcing wave number outside the domain's spectrum");
          if (variable == 'W') {
            ZCHI(IL + 1, IK + 1) = glibcf::powf(r2, rexponent / 2.0f);
            ZGAMMAN = ZGAMMAN + glibcf::powf(r2, rexponent + 1.0f);
          } else if (variable == 'T') {
            ZCHI(IL + 1, IK + 1) = glibcf::powf(r2, rexponent / 2.0f);
            ZGAMMAN = ZGAMMAN + glibcf::powf(r2, rexponent);
          } else if (rnd) {
            ZCHI(IL + 1, IK + 1) = glibcf::expf(-((c2 * kappat) * r2));
            ZGAMMAN = ZGAMMAN + glibcf::expf(-((c4 * kappat) * r2));
          }
        }
      }
    }
  ZGAMMAN = 4.0f * ZGAMMAN;
  float ZCONSTF0 = 0;
  if (variable == 'W')
    ZCONSTF0 = std::sqrt((ALPH * tot_backscat) / ((fstep * ZSIGMA2) * ZGAMMAN)) / kTwoPi;
  else if (variable == 'T')
    ZCONSTF0 = std::sqrt(((T0 * ALPH) * tot_backscat) / (((fstep * CP) * ZSIGMA2) * ZGAMMAN));
  else if (rnd)
    ZCONSTF0 = gridpt_stddev * std::sqrt((1.0f - phi * phi) / (2.0f * ZGAMMAN));

  // the amplitudes of the four quadrants
  auto AMP = [&](int il, int ik) -> float& { return p.amp[std::size_t(il - 1) + std::size_t(ide_) * std::size_t(ik - 1)]; };
  std::fill(p.amp.begin(), p.amp.end(), 0.0f);
  for (int IK = 1; IK <= jde_; ++IK)
    for (int IL = 1; IL <= ide_; ++IL)
      if (IL <= LMAX / 2 + 1 && IK <= KMAX / 2 + 1) AMP(IL, IK) = ZCONSTF0 * ZCHI(IL, IK);
  for (int IK = 1; IK <= jde_; ++IK)
    for (int IL = 1; IL <= ide_; ++IL)
      if (IL > LMAX / 2 + 1 && IK <= KMAX / 2 + 1) AMP(IL, IK) = ZCONSTF0 * ZCHI(LMAX - IL + 2, IK);
  for (int IK = 1; IK <= jde_; ++IK)
    for (int IL = 1; IL <= ide_; ++IL)
      if (IK > KMAX / 2 + 1 && IL <= LMAX / 2) AMP(IL, IK) = ZCONSTF0 * ZCHI(IL, KMAX - IK + 2);
  for (int IK = 1; IK <= jde_; ++IK)
    for (int IL = 1; IL <= ide_; ++IL)
      if (IK > KMAX / 2 + 1 && IL > LMAX / 2) AMP(IL, IK) = ZCONSTF0 * ZCHI(LMAX - IL + 2, KMAX - IK + 2);

  std::fill(vertamp.begin(), vertamp.end(), 1.0f);
  if (vertstruc == 1) {
    std::fill(vertstrucc.begin(), vertstrucc.end(), 0.0f);
    std::fill(vertstrucs.begin(), vertstrucs.end(), 0.0f);
    const float RHOKLMAX = std::sqrt(float(KMAX * KMAX) / (dy_ * dy_) + float(LMAX * LMAX) / (dx_ * dx_));
    const float ZREF = 32.0f;
    for (int ILEV = 1; ILEV <= nsl_; ++ILEV)  // INITIALIZE_STOCH's kts..kte = kps..kpe = 1..e_vert
      for (int IK = 1; IK <= jde_; ++IK)
        for (int IL = 1; IL <= ide_; ++IL) {
          const std::size_t n = std::size_t(IL - 1) + std::size_t(ide_) * (std::size_t(ILEV - 1) + std::size_t(nsl_) * std::size_t(IK - 1));
          const int m = IL <= LMAX / 2 ? IL + 1 : LMAX - IL + 2;
          const float RHOKL = std::sqrt(float((IK + 1) * (IK + 1)) / (dy_ * dy_) + float(m * m) / (dx_ * dx_));
          const float EPS = (((RHOKLMAX - RHOKL) / RHOKLMAX) * (float(ILEV) / ZREF)) * RPI;
          vertstrucc[n] = glibcf::cosf(EPS * float(m));
          vertstrucs[n] = IL <= LMAX / 2 ? glibcf::sinf(EPS * float(m)) : -glibcf::sinf(EPS * float(m));
        }
  }
}

// UPDATE_STOCH (module_stoch.F:848-953) with gauss_noise (:1488-1514), one tile = the domain
void StochPhysics::update_stoch(Pattern& p, std::array<std::int32_t, 8>& seed) {
  const int KMAX = jde_, LMAX = ide_;
  GfortranRandom rng;
  rng.put(seed.data());
  std::vector<float> zs(std::size_t(ide_) * std::size_t(jde_)), zc(zs.size());
  auto gauss = [&]() {
    float x, y, r;
    for (;;) {
      x = rng.r4();
      y = rng.r4();
      x = 2.0f * x - 1.0f;
      y = 2.0f * y - 1.0f;
      r = x * x + y * y;
      if (r > 0.0f && r < 1.0f) break;
    }
    const float coeff = std::sqrt((-2.0f * glibcf::logf(r)) / r);
    return coeff * x;
  };
  const float thresh = 3.0f;
  for (int IK = 1; IK <= jde_; ++IK)
    for (int IL = 1; IL <= ide_; ++IL) {
      float z;
      do z = gauss(); while (!(std::fabs(z) < thresh));
      zs[std::size_t(IL - 1) + std::size_t(ide_) * std::size_t(IK - 1)] = z;
      do z = gauss(); while (!(std::fabs(z) < thresh));
      zc[std::size_t(IL - 1) + std::size_t(ide_) * std::size_t(IK - 1)] = z;
    }
  auto ix = [&](int il, int ik) { return std::size_t(il - 1) + std::size_t(ide_) * std::size_t(ik - 1); };
  const float a = 1.0f - p.alph;
  for (int IK = 1; IK <= jde_; ++IK) {
    if (IK <= KMAX / 2 + 1 && IK > 1) {
      for (int IL = 1; IL <= ide_; ++IL) {
        const std::size_t n = ix(IL, IK);
        p.forcc[n] = a * p.forcc[n] + p.amp[n] * zc[n];
        p.forcs[n] = a * p.forcs[n] + p.amp[n] * zs[n];
      }
    } else if (IK == 1) {
      for (int IL = 1; IL <= ide_; ++IL) {
        const std::size_t n = ix(IL, IK);
        if (IL <= LMAX / 2 + 1) {
          p.forcc[n] = a * p.forcc[n] + p.amp[n] * zc[n];
          p.forcs[n] = a * p.forcs[n] + p.amp[n] * zs[n];
        } else {
          p.forcc[n] = a * p.forcc[n] + p.amp[n] * zc[ix(LMAX - IL + 2, IK)];
          p.forcs[n] = a * p.forcs[n] - p.amp[n] * zs[ix(LMAX - IL + 2, IK)];
        }
      }
    }
  }
  for (int IK = 1; IK <= jde_; ++IK)
    if (IK > KMAX / 2 + 1)
      for (int IL = 1; IL <= ide_; ++IL) {
        const std::size_t n = ix(IL, IK);
        const std::size_t m = IL == 1 ? ix(1, KMAX - IK + 2) : ix(LMAX - IL + 2, KMAX - IK + 2);
        p.forcc[n] = a * p.forcc[n] + p.amp[n] * zc[m];
        p.forcs[n] = a * p.forcs[n] - p.amp[n] * zs[m];
      }
  rng.get(seed.data());
}

// do_fftback_along_x / _y (module_stoch.F:1354-1452): cfft1b on every level, row by row then column by column
void StochPhysics::fftback_x() {
  namespace fp = ::cppwrf::phys::fftpack5;
  const int KMAX = jde_, LMAX = ide_, lenwrk = 2 * KMAX * LMAX;
  std::vector<float> work(static_cast<std::size_t>(lenwrk)), c(2 * static_cast<std::size_t>(ide_));
  for (int k = 1; k <= nsl_; ++k)
    for (int j = 1; j <= jde_; ++j) {
      const std::size_t base = std::size_t(ide_) * (std::size_t(k - 1) + std::size_t(nsl_) * std::size_t(j - 1));
      for (int i = 0; i < ide_; ++i) {
        c[2 * std::size_t(i)] = rand_real_[base + std::size_t(i)];
        c[2 * std::size_t(i) + 1] = rand_imag_[base + std::size_t(i)];
      }
      fp::cfft1b<float>(LMAX, 1, c.data(), LMAX, wsave1_.data(), lensav_, work.data(), lenwrk, 0);
      for (int i = 0; i < ide_; ++i) {
        rand_real_[base + std::size_t(i)] = c[2 * std::size_t(i)];
        rand_imag_[base + std::size_t(i)] = c[2 * std::size_t(i) + 1];
      }
    }
}

void StochPhysics::fftback_y() {
  namespace fp = ::cppwrf::phys::fftpack5;
  const int KMAX = jde_, LMAX = ide_, lenwrk = 2 * KMAX * LMAX;
  std::vector<float> work(static_cast<std::size_t>(lenwrk)), c(2 * static_cast<std::size_t>(jde_));
  const std::size_t sj = std::size_t(ide_) * std::size_t(nsl_);
  for (int k = 1; k <= nsl_; ++k)
    for (int i = 1; i <= ide_; ++i) {
      const std::size_t base = std::size_t(i - 1) + std::size_t(ide_) * std::size_t(k - 1);
      for (int j = 0; j < jde_; ++j) {
        c[2 * std::size_t(j)] = rand_real_[base + sj * std::size_t(j)];
        c[2 * std::size_t(j) + 1] = rand_imag_[base + sj * std::size_t(j)];
      }
      fp::cfft1b<float>(KMAX, 1, c.data(), KMAX, wsave2_.data(), lensav_, work.data(), lenwrk, 0);
      for (int j = 0; j < jde_; ++j) {
        rand_real_[base + sj * std::size_t(j)] = c[2 * std::size_t(j)];
        rand_imag_[base + sj * std::size_t(j)] = c[2 * std::size_t(j) + 1];
      }
    }
}

// RAND_PERT_UPDATE (module_stoch.F:1098-1349), the serial path (one tile; the 'R' of the spin-up leaves RAND_REAL /
// RAND_IMAG as they are)
void StochPhysics::rand_pert_update(char variable, Pattern& p, std::array<std::int32_t, 8>& seed, int vertstruc,
                                    std::vector<float>& rand_pert, float thresh_fact, float gridpt_stddev,
                                    const std::vector<float>& vertamp) {
  const float RY = float(jde_) * dy_, RX = float(ide_) * dx_;
  if (variable != 'V') update_stoch(p, seed);
  auto i2 = [&](int il, int ik) { return std::size_t(il - 1) + std::size_t(ide_) * std::size_t(ik - 1); };
  auto i3 = [&](int il, int ilev, int ik) {
    return std::size_t(il - 1) + std::size_t(ide_) * (std::size_t(ilev - 1) + std::size_t(nsl_) * std::size_t(ik - 1));
  };
  if (variable == 'T' || variable == 'U' || variable == 'V') {
    const float cu = kTwoPi / RY, cv = kTwoPi / RX;
    for (int IK = 1; IK <= jde_; ++IK)
      for (int ILEV = 1; ILEV <= nsl_; ++ILEV)
        for (int IL = 1; IL <= ide_; ++IL) {
          const std::size_t n = i3(IL, ILEV, IK), m = i2(IL, IK);
          if (variable == 'T') {
            rand_real_[n] = p.forcc[m];
            rand_imag_[n] = p.forcs[m];
          } else if (variable == 'U') {
            const float wk = float(wavenumber_k_[std::size_t(IK - 1)]);
            rand_real_[n] = (cu * wk) * p.forcs[m];
            rand_imag_[n] = -((cu * wk) * p.forcc[m]);
          } else {
            const float wl = float(wavenumber_l_[std::size_t(IL - 1)]);
            rand_real_[n] = -((cv * wl) * p.forcs[m]);
            rand_imag_[n] = (cv * wl) * p.forcc[m];
          }
        }
  }
  if (vertstruc != 0) {  // WRF updates RAND_REAL first and then uses the updated value for RAND_IMAG (:1226-1229)
    for (int ILEV = 1; ILEV <= nsl_; ++ILEV)
      for (int IL = 1; IL <= ide_; ++IL)
        for (int IK = 1; IK <= jde_; ++IK) {
          const std::size_t n = i3(IL, ILEV, IK);
          const float va = vertamp[std::size_t(ILEV - 1)];
          rand_real_[n] = va * (rand_real_[n] * vertstrucc[n] - rand_imag_[n] * vertstrucs[n]);
          rand_imag_[n] = va * (rand_real_[n] * vertstrucs[n] + rand_imag_[n] * vertstrucc[n]);
        }
  }
  fftback_x();
  fftback_y();
  const float thresh = thresh_fact * gridpt_stddev;
  for (int k = 1; k <= nsl_; ++k)  // kts..min(kte, num_stoch_levels): k_end = kpe = e_vert
    for (int i = 1; i <= ide_; ++i)
      for (int j = 1; j <= jde_; ++j) {
        const std::size_t n = i3(i, k, j);
        const float x = rand_real_[n];
        const float lo = x < thresh ? x : thresh;  // MIN(RAND_REAL, thresh)
        rand_pert[n] = lo > -1.0f * thresh ? lo : -1.0f * thresh;  // MAX(.., -1.0*thresh)
      }
}

void StochPhysics::init(bool restart) {
  // INITIALIZE_STOCH (module_stoch.F:99-522): hrrr_cycling = .true. (default): SKEBS / SPPT / RAND_PERTURB seeds only
  // when not restarting, as the SPP seeds
  if (o_.skebs) {
    if (!restart) rand_seed(o_.iseed_skebs, psi);
    setup_rand_perturb('W', o_.skebs_vertstruc, psi, vertampuv, o_.gridpt_stddev_sppt, o_.lengthscale_sppt,
                       o_.timescale_sppt, o_.tot_backscat_psi, o_.ztau_psi, o_.rexponent_psi);
    setup_rand_perturb('T', o_.skebs_vertstruc, t, vertampt, o_.gridpt_stddev_sppt, o_.lengthscale_sppt,
                       o_.timescale_sppt, o_.tot_backscat_t, o_.ztau_t, o_.rexponent_t);
  }
  if (o_.sppt) {
    if (!restart) rand_seed(o_.iseed_sppt, sppt);
    setup_rand_perturb('P', o_.sppt_vertstruc, sppt, vertampt, o_.gridpt_stddev_sppt, o_.lengthscale_sppt,
                       o_.timescale_sppt, o_.tot_backscat_psi, o_.ztau_psi, o_.rexponent_psi);
  }
  if (o_.rand_perturb) {
    if (!restart) rand_seed(o_.iseed_rand_pert, rand);
    setup_rand_perturb('R', o_.rand_pert_vertstruc, rand, vertampt, o_.gridpt_stddev_rand_pert,
                       o_.lengthscale_rand_pert, o_.timescale_rand_pert, o_.tot_backscat_psi, o_.ztau_psi,
                       o_.rexponent_psi);
    // the spin-up (:228-252, ten RAND_PERT_UPDATE('R') when not restarting) changes nothing: start_em runs before the
    // first solve_em has set the tiles, so grid%num_tiles = 0 and RAND_PERT_UPDATE's tile loops (UPDATE_STOCH, the
    // cutoff into RAND_PERT) run no iteration; its transforms act on RAND_REAL / RAND_IMAG, which 'R' does not fill
    // and every later call overwrites (WRF's wrfout at the start: ISEEDARR_RAND_PERTURB is rand_seed's)
  }
  if (o_.spp_conv) {
    if (!restart) rand_seed(o_.iseed_spp_conv, spp_conv);
    setup_rand_perturb('S', o_.vertstruc_spp_conv, spp_conv, vertampt, o_.gridpt_stddev_spp_conv,
                       o_.lengthscale_spp_conv, o_.timescale_spp_conv, o_.tot_backscat_psi, o_.ztau_psi,
                       o_.rexponent_psi);
  }
  if (o_.spp_pbl) {
    if (!restart) rand_seed(o_.iseed_spp_pbl, spp_pbl);
    setup_rand_perturb('Q', o_.vertstruc_spp_pbl, spp_pbl, vertampt, o_.gridpt_stddev_spp_pbl,
                       o_.lengthscale_spp_pbl, o_.timescale_spp_pbl, o_.tot_backscat_psi, o_.ztau_psi,
                       o_.rexponent_psi);
  }
  if (o_.spp_lsm) {
    if (!restart) rand_seed(o_.iseed_spp_lsm, spp_lsm);
    setup_rand_perturb('O', o_.vertstruc_spp_lsm, spp_lsm, vertampt, o_.gridpt_stddev_spp_lsm,
                       o_.lengthscale_spp_lsm, o_.timescale_spp_lsm, o_.tot_backscat_psi, o_.ztau_psi,
                       o_.rexponent_psi);
  }
}

void StochPhysics::step() {
  // module_first_rk_step_part2.F:155-381 (grid%id == 1)
  if (o_.skebs) {
    rand_pert_update('T', t, psi.seed, o_.skebs_vertstruc, rt_tendf_stoch, o_.stddev_cutoff_sppt,
                     o_.gridpt_stddev_sppt, vertampuv);
    rand_pert_update('U', psi, psi.seed, o_.skebs_vertstruc, ru_tendf_stoch, o_.stddev_cutoff_sppt,
                     o_.gridpt_stddev_sppt, vertampuv);
    rand_pert_update('V', psi, psi.seed, o_.skebs_vertstruc, rv_tendf_stoch, o_.stddev_cutoff_sppt,
                     o_.gridpt_stddev_sppt, vertampt);
  }
  if (o_.sppt)
    rand_pert_update('T', sppt, sppt.seed, o_.sppt_vertstruc, rstoch, o_.stddev_cutoff_sppt, o_.gridpt_stddev_sppt,
                     vertampt);
  if (o_.rand_perturb)
    rand_pert_update('T', rand, rand.seed, o_.rand_pert_vertstruc, rand_pert, o_.stddev_cutoff_rand_pert,
                     o_.gridpt_stddev_rand_pert, vertampt);
  if (o_.spp_conv)
    rand_pert_update('T', spp_conv, spp_conv.seed, o_.vertstruc_spp_conv, pattern_spp_conv,
                     o_.stddev_cutoff_spp_conv, o_.gridpt_stddev_spp_conv, vertampt);
  if (o_.spp_pbl)
    rand_pert_update('T', spp_pbl, spp_pbl.seed, o_.vertstruc_spp_pbl, pattern_spp_pbl, o_.stddev_cutoff_spp_pbl,
                     o_.gridpt_stddev_spp_pbl, vertampt);
  if (o_.spp_lsm)
    rand_pert_update('T', spp_lsm, spp_lsm.seed, o_.vertstruc_spp_lsm, pattern_spp_lsm, o_.stddev_cutoff_spp_lsm,
                     o_.gridpt_stddev_spp_lsm, vertampt);
}

const std::vector<float>* StochPhysics::field(const std::string& n) const {
  return const_cast<StochPhysics*>(this)->field(n);
}

std::vector<float>* StochPhysics::field(const std::string& n) {
  auto on = [](std::vector<float>& v) { return v.empty() ? nullptr : &v; };
  if (n == "RU_TENDF_STOCH") return on(ru_tendf_stoch);
  if (n == "RV_TENDF_STOCH") return on(rv_tendf_stoch);
  if (n == "RT_TENDF_STOCH") return on(rt_tendf_stoch);
  if (n == "RSTOCH") return on(rstoch);
  if (n == "RAND_PERT") return on(rand_pert);
  if (n == "PATTERN_SPP_CONV") return on(pattern_spp_conv);
  if (n == "PATTERN_SPP_PBL") return on(pattern_spp_pbl);
  if (n == "PATTERN_SPP_LSM") return on(pattern_spp_lsm);
  const bool any = o_.any();
  if (n == "VERTSTRUCC") return any ? &vertstrucc : nullptr;
  if (n == "VERTSTRUCS") return any ? &vertstrucs : nullptr;
  if (n == "VERTAMPT") return any ? &vertampt : nullptr;
  if (n == "VERTAMPUV") return o_.skebs ? &vertampuv : nullptr;
  struct P { const char *c, *s, *a; Pattern* p; bool on; };
  const P ps[] = {{"SPSTREAMFORCC", "SPSTREAMFORCS", "SPSTREAM_AMP", &psi, o_.skebs != 0},
                  {"SPTFORCC", "SPTFORCS", "SPT_AMP", &t, o_.skebs != 0},
                  {"SPPTFORCC", "SPPTFORCS", "SPPT_AMP", &sppt, o_.sppt != 0},
                  {"SPFORCC", "SPFORCS", "SP_AMP", &rand, o_.rand_perturb != 0},
                  {"SPFORCC2", "SPFORCS2", "SP_AMP2", &spp_conv, o_.spp_on()},
                  {"SPFORCC3", "SPFORCS3", "SP_AMP3", &spp_pbl, o_.spp_on()},
                  {"SPFORCC4", "SPFORCS4", "SP_AMP4", &spp_lsm, o_.spp_on()}};
  for (const P& p : ps) {
    if (!p.on) continue;
    if (n == p.c) return &p.p->forcc;
    if (n == p.s) return &p.p->forcs;
    if (n == p.a) return &p.p->amp;
  }
  return nullptr;
}

Pattern* StochPhysics::pattern_of_seed(const std::string& n) {
  if (n == "ISEEDARR_SKEBS") return &psi;
  if (n == "ISEEDARR_SPPT") return &sppt;
  if (n == "ISEEDARR_RAND_PERTURB") return &rand;
  if (n == "ISEEDARRAY_SPP_CONV") return &spp_conv;
  if (n == "ISEEDARRAY_SPP_PBL") return &spp_pbl;
  if (n == "ISEEDARRAY_SPP_LSM") return &spp_lsm;
  return nullptr;
}

}  // namespace cppwrf::phys::stoch
