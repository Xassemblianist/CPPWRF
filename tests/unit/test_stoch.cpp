// SPDX-License-Identifier: GPL-3.0-or-later
// Stochastic physics (src/phys/stoch: WRF 4.8.0's module_stoch.F with FFTPACK5's cfft1i / cfft1b and gfortran's
// RANDOM_SEED / RANDOM_NUMBER) bit for bit against WRF's own objects: tests/phys/stoch/oracle.F90, linked with
// main/libwrflib.a and libfftpack.a of WRF 4.8.0's real*4 build (gfortran 14.2, libgfortran 14), ran INITIALIZE_STOCH
// with every scheme on (skebs, sppt, rand_perturb, spp_conv / spp_pbl / spp_lsm), then steps of
// first_rk_step_part2's RAND_PERT_UPDATE calls, UPDATE_STOCH_TEN and perturb_physics_tend on deterministic tendencies.
// Its output stream (oracle.bin) is reproduced here in the same order; each row of kCases: the domain, the steps, the
// vertical structure option and nens, and the FNV-1a hash of the whole stream (and its length). With an argument the
// stream is written to that file (cmp against the oracle's).
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

#include "phys/stoch/stoch.hpp"

using namespace cppwrf::phys::stoch;

namespace {
struct Case {
  int nx, ny, nz, steps, vs, nens;
  unsigned long long hash;
  std::size_t bytes;
};
// oracle_r4 NX NY NZ STEPS VS NENS (tests/phys/stoch/README): sizes with generic factors (31 prime, 26 = 2 * 13),
// radix 2/3/5 (45 = 3 * 3 * 5, 40 = 2 * 4 * 5), random-phase vertical structure on / off, nens 1 and 3 (overflowing
// iseed * nens * 1000000)
const Case kCases[] = {
    {31, 26, 6, 4, 1, 1, 0x4907066426b5db37ULL, 1093928},
    {45, 40, 5, 3, 0, 3, 0x90572a1803323e91ULL, 1599200},
};

struct Out {
  std::vector<unsigned char> b;
  void add(const void* p, std::size_t n) {
    const auto* c = static_cast<const unsigned char*>(p);
    b.insert(b.end(), c, c + n);
  }
  void f(float x) { add(&x, 4); }
  void i(std::int32_t x) { add(&x, 4); }
};

std::vector<unsigned char> run(const Case& c) {
  const int ide = c.nx, jde = c.ny, nsl = c.nz;
  StochOptions o;
  o.skebs = o.sppt = o.rand_perturb = o.spp_conv = o.spp_pbl = o.spp_lsm = 1;
  o.nens = c.nens;
  o.skebs_vertstruc = c.vs;
  o.rand_pert_vertstruc = c.vs;
  o.vertstruc_spp_pbl = c.vs;
  StochPhysics s(o, ide, jde, nsl, 90, 15000.f, 15000.f, {2026, 10, 12, 0});
  s.init(false);
  Out out;
  out.i(GfortranRandom::kSeedSize);
  auto w2 = [&](const std::vector<float>& a) { for (float x : a) out.f(x); };
  auto w3 = [&](const std::vector<float>& a) { for (float x : a) out.f(x); };
  auto seeds = [&] {
    for (const Pattern* p : {&s.psi, &s.sppt, &s.rand, &s.spp_conv, &s.spp_pbl, &s.spp_lsm})
      for (std::int32_t x : p->seed) out.i(x);
  };
  for (const Pattern* p : {&s.psi, &s.t, &s.sppt, &s.rand, &s.spp_conv, &s.spp_pbl, &s.spp_lsm}) w2(p->amp);
  w3(s.vertstrucc);
  w3(s.vertstrucs);
  for (const Pattern* p : {&s.psi, &s.t, &s.sppt, &s.rand, &s.spp_conv, &s.spp_pbl, &s.spp_lsm}) out.f(p->alph);
  w2(s.rand.forcc);
  w2(s.rand.forcs);
  w3(s.rand_pert);
  seeds();

  // the oracle's tendencies over ims:ime = -2:ide+3 etc.; only ids:ide x kds:kde x jds:jde are written
  const int nz = nsl;
  std::vector<float> c1h(std::size_t(nz) + 1), c2h(std::size_t(nz) + 1);
  for (int k = 1; k <= nz; ++k) {
    c1h[std::size_t(k)] = 1.0f - float(k) * 0.0625f;
    c2h[std::size_t(k)] = float(k) * 512.0f;
  }
  auto mu = [](int i, int j) { return float((i * 37 + j * 101) % 257 - 128) * 0.25f; };
  auto mub = [](int i, int j) { return 80000.0f + float((i * 13 + j * 7) % 1001) * 4.0f; };
  auto fmod_ = [](int a, int b) { return a % b; };
  for (int step = 1; step <= c.steps; ++step) {
    s.step();
    w3(s.rt_tendf_stoch); w3(s.ru_tendf_stoch); w3(s.rv_tendf_stoch);
    w3(s.rstoch); w3(s.rand_pert);
    w3(s.pattern_spp_conv); w3(s.pattern_spp_pbl); w3(s.pattern_spp_lsm);
    w2(s.psi.forcc); w2(s.psi.forcs); w2(s.t.forcc); w2(s.t.forcs); w2(s.sppt.forcc); w2(s.sppt.forcs);
    seeds();
    const std::size_t n3 = std::size_t(ide) * std::size_t(nz) * std::size_t(jde);
    std::vector<float> ru(n3), rv(n3), tt(n3), qv(n3);
    auto at = [&](int i, int k, int j) { return std::size_t(i - 1) + std::size_t(ide) * (std::size_t(k - 1) + std::size_t(nz) * std::size_t(j - 1)); };
    for (int j = 1; j <= jde; ++j)
      for (int k = 1; k <= nz; ++k)
        for (int i = 1; i <= ide; ++i) {
          ru[at(i, k, j)] = float(fmod_(i * 7 + k * 3 + j * 11 + step, 61) - 30) * 0x1p-12f;
          rv[at(i, k, j)] = float(fmod_(i * 5 + k * 13 + j * 3 + step, 59) - 29) * 0x1p-12f;
          tt[at(i, k, j)] = float(fmod_(i * 3 + k * 7 + j * 5 + step, 53) - 26) * 0x1p-14f;
          qv[at(i, k, j)] = float(fmod_(i * 11 + k * 5 + j * 7 + step, 47) - 23) * 0x1p-20f;
        }
    // UPDATE_STOCH_TEN (kte = kde = nz: k = 1..nz-1; kh = min(k, kte_stoch = nsl) = k)
    const auto& us = s.ru_tendf_stoch; const auto& vs = s.rv_tendf_stoch; const auto& ts = s.rt_tendf_stoch;
    for (int j = 1; j <= jde - 1; ++j)
      for (int k = 1; k <= nz - 1; ++k)
        for (int i = 1; i <= ide; ++i)
          ru[at(i, k, j)] = ru[at(i, k, j)] + us[at(i, k, j)] * ((c1h[std::size_t(k)] * mu(i, j)) + (c1h[std::size_t(k)] * mub(i, j) + c2h[std::size_t(k)]));
    for (int j = 1; j <= jde; ++j)
      for (int k = 1; k <= nz - 1; ++k)
        for (int i = 1; i <= ide - 1; ++i)
          rv[at(i, k, j)] = rv[at(i, k, j)] + vs[at(i, k, j)] * ((c1h[std::size_t(k)] * mu(i, j)) + (c1h[std::size_t(k)] * mub(i, j) + c2h[std::size_t(k)]));
    for (int j = 1; j <= jde - 1; ++j)
      for (int k = 1; k <= nz - 1; ++k)
        for (int i = 1; i <= ide - 1; ++i)
          tt[at(i, k, j)] = tt[at(i, k, j)] + ts[at(i, k, j)] * ((c1h[std::size_t(k)] * mu(i, j)) + (c1h[std::size_t(k)] * mub(i, j) + c2h[std::size_t(k)]));
    // perturb_physics_tend (clamp of rstoch at k = 1..min(kte - 1, kte_stoch - 1), then the tendencies)
    std::vector<float> rs = s.rstoch;
    const float thresh = o.stddev_cutoff_sppt * o.gridpt_stddev_sppt;
    for (int j = 1; j <= jde; ++j)
      for (int k = 1; k <= nz - 1; ++k)
        for (int i = 1; i <= ide; ++i) {
          float& r = rs[at(i, k, j)];
          if (r < -thresh) r = -thresh;
          if (r > thresh) r = thresh;
        }
    for (int j = 1; j <= jde - 1; ++j)
      for (int k = 1; k <= nz - 1; ++k)
        for (int i = 1; i <= ide; ++i) ru[at(i, k, j)] = ru[at(i, k, j)] * (1.0f + rs[at(i, k, j)]);
    for (int j = 1; j <= jde; ++j)
      for (int k = 1; k <= nz - 1; ++k)
        for (int i = 1; i <= ide - 1; ++i) rv[at(i, k, j)] = rv[at(i, k, j)] * (1.0f + rs[at(i, k, j)]);
    for (int j = 1; j <= jde - 1; ++j)
      for (int k = 1; k <= nz - 1; ++k)
        for (int i = 1; i <= ide - 1; ++i) {
          qv[at(i, k, j)] = qv[at(i, k, j)] * (1.0f + rs[at(i, k, j)]);
          tt[at(i, k, j)] = tt[at(i, k, j)] * (1.0f + rs[at(i, k, j)]);
        }
    for (const auto* a : {&ru, &rv, &tt, &qv}) w3(*a);
  }
  return out.b;
}

unsigned long long fnv(const std::vector<unsigned char>& b) {
  unsigned long long h = 0xcbf29ce484222325ULL;
  for (unsigned char c : b) { h ^= c; h *= 0x100000001b3ULL; }
  return h;
}
}  // namespace

int main(int argc, char** argv) {
  int fail = 0;
  for (std::size_t n = 0; n < sizeof(kCases) / sizeof(kCases[0]); ++n) {
    const Case& c = kCases[n];
    const std::vector<unsigned char> b = run(c);
    if (argc > 1) {
      char name[512];
      std::snprintf(name, sizeof(name), "%s.%zu", argv[1], n);
      if (FILE* f = std::fopen(name, "wb")) { std::fwrite(b.data(), 1, b.size(), f); std::fclose(f); }
    }
    const unsigned long long h = fnv(b);
    const bool ok = h == c.hash && b.size() == c.bytes;
    std::printf("stoch %d x %d x %d, %d steps, vertstruc %d, nens %d: %zu bytes, hash 0x%016llx %s\n", c.nx, c.ny,
                c.nz, c.steps, c.vs, c.nens, b.size(), h, ok ? "OK" : "DIFFERS");
    fail += !ok;
  }
  return fail ? 1 : 0;
}
