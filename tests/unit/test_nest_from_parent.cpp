// SPDX-License-Identifier: GPL-3.0-or-later
// The pointwise parts of the start of a nest without an input file (src/cases/nest_from_parent.hpp): the centre
// coordinates of start_em.F:373-519 for the four parities of (ide, jde), and pb / t_init / alb of start_em.F:697-713.
// The expected values of run() are WRF's expressions written out; the base state and the SINT interpolation are also
// compared with the results of WRF's Fortran (hashes below). No WRF run is compared here.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <type_traits>
#include <vector>

#include "cases/nest_from_parent.hpp"
#include "nest/nest_move.hpp"
#include "phys/driver/suite.hpp"

namespace fp = cppwrf::cases::from_parent;

template <class T>
int run(const char* kind) {
  int bad = 0;
  auto check = [&](const char* what, T got, T want) {
    if (!(got == want)) {
      std::printf("FAIL %s %s: %.17g, expected %.17g\n", kind, what, double(got), double(want));
      ++bad;
    }
  };
  // ide, jde as in the proposed WRF cases; a point's value is not linear in i, j, so a wrong point shows
  auto val = [](int i, int j) { return T(38) + T(0.0137) * T(i * i) + T(0.0071) * T(j * j * j) / T(7); };
  auto field = [&](int nx, int ny) {
    std::vector<T> a;
    for (int j = 1; j <= ny; ++j)
      for (int i = 1; i <= nx; ++i) a.push_back(val(i, j));
    return a;
  };
  check("ide 16, jde 16", fp::centre(field(15, 15), 15, 15), val(8, 8));
  check("ide 13, jde 16", fp::centre(field(12, 15), 12, 15), (val(6, 8) + val(7, 8)) * T(0.50));
  check("ide 16, jde 13", fp::centre(field(15, 12), 15, 12), (val(8, 6) + val(8, 7)) * T(0.50));
  check("ide 13, jde 13", fp::centre(field(12, 12), 12, 12), (val(6, 6) + val(7, 6) + val(6, 7) + val(7, 7)) * T(0.25));

  // the troposphere, the isothermal layer (tiso) and the stratosphere (p < p_strat)
  const fp::BaseProfile<T> q{T(290), T(100000), T(50), T(200), T(-11), T(5500), T(5000)};
  const T mub = T(93217.3);
  const T r_d = T(287), cp = T(7) * r_d / T(2), cv = cp - r_d;
  int branch[3] = {0, 0, 0};
  for (int k = 0; k < 200; ++k) {
    const T c3h = T(1) - T(k) / T(200), c4h = T(12) * c3h * (T(1) - c3h);
    T pb, ti, al;
    fp::base_from_mub(q, mub, c3h, c4h, pb, ti, al);
    const T p = c3h * mub + c4h + q.p_top;
    T temp = std::max(q.tiso, q.t00 + q.a * cppwrf::libm::log(p / q.p00));
    int b = temp > q.tiso ? 0 : 1;
    if (p < q.p_strat) { temp = q.tiso + q.a_strat * cppwrf::libm::log(p / q.p_strat); b = 2; }
    ++branch[b];
    const T t = temp * cppwrf::libm::pow(q.p00 / p, r_d / cp) - T(300);
    check("pb", pb, p);
    check("t_init", ti, t);
    check("alb", al, (r_d / T(100000)) * (t + T(300)) * cppwrf::libm::pow(p / T(100000), -cv / cp));
  }
  for (int b = 0; b < 3; ++b)
    if (branch[b] == 0) { std::printf("FAIL %s: branch %d of the base temperature not reached\n", kind, b); ++bad; }
  // max_dom = 1 keeps the input's T_INIT (start_em.F:686-696): 7 K here, not the profile's
  check("alb of T_INIT", fp::base_alb(T(95000), T(7)),
        (r_d / T(100000)) * (T(7) + T(300)) * cppwrf::libm::pow(T(95000) / T(100000), -cv / cp));
  return bad;
}

// The values of WRF's own Fortran: tests/unit/nest_from_parent_oracle.sh compiles share/sint.F, interp_fcn_sint of
// share/interp_fcn.F and start_em.F's lines 703-709 (WRF 4.8.0, gfortran, the same at -O0 and -O2) and prints the FNV-1a
// hash of the results' bits. [0] mass points, [1] x-staggered, [2] y-staggered; ratios 2 to 12.
constexpr std::uint64_t sint_r8[3][11] = {
        {0x3f42592cde9a3328ull, 0xe428a1cabfb162b8ull, 0x68a15cf85d73532bull, 0x51a6090788250ca0ull,
         0x4f262a375b71cba4ull, 0x3b49b0848a5410d4ull, 0x25acb44f820d3da7ull, 0xe7a3b46aa746615dull,
         0xe224c2c2ba7fb3faull, 0xf6aedfef68e22e2dull, 0x5f5e95306db619e4ull},
        {0xedca463e905c1d5dull, 0x4a96827bb3b2a1c2ull, 0xef3af50ba1763417ull, 0x2be1c33733f1150cull,
         0x45dfb964f3524f2full, 0x84aa863987b2fae0ull, 0x92a3087efb8123aaull, 0x89e0be0af8e6fa7bull,
         0xd89bf9b27df842ceull, 0x9c47ae500ecdcdb5ull, 0xbcc60481cdbed6efull},
        {0x805b3b49904a62dbull, 0xd79cd0d549e48a9eull, 0xb2cbc032a240b5fbull, 0x7a462d42a66d550eull,
         0xf113059b33aaa37dull, 0x546e47a82a97fe91ull, 0x3a7333c315c90be7ull, 0xfce8f105a8da3f85ull,
         0x207ed6e78de172b1ull, 0x6508a7e17442446ull, 0xb30ee973b7a6157full},
};
constexpr std::uint64_t sint_r4[3][11] = {
        {0x6c80bf64cf68ebf0ull, 0xaa4ad6f24b38d5edull, 0x4b0e795f6b85028dull, 0x7a421aca26247392ull,
         0x48ef4322069d213eull, 0xffd34600667eabf0ull, 0x14f0627be0f823f5ull, 0x23a17ce318d616aull,
         0x4da707108f5bf8f1ull, 0xf935a45ae6fc1b5full, 0x7187a212cf661b38ull},
        {0x4ac869615be57c2bull, 0x35a44db461964780ull, 0x7809ce2550c42e43ull, 0x8d3c7ef4f9d2d9aeull,
         0xadf0a153fc485f7ull, 0xaafedecc09208503ull, 0x5a52b5b5ae25cbbull, 0xbf6dfc19ce3bf2deull,
         0x18d74befa3f4f3e6ull, 0x756874ccd15a35dull, 0x6fdb2af59e13bdcdull},
        {0x73a5e5ccbb73d19dull, 0xb9c60020574ae47dull, 0x31d384cb4bbdcd8eull, 0xde71d10c7bb8ef41ull,
         0x1ec50826b8f369b7ull, 0x574ec5840bd1a21ull, 0x4ab2a12f6a38991cull, 0x6175add1a816bb86ull,
         0xe8df76a359f07339ull, 0xc07f8a36828dc851ull, 0xf060dabec17563a7ull},
};
constexpr std::uint64_t base_r8 = 0x5b83789ced18f3e3ull, base_r4 = 0x1b495aa8bdfbe3aaull;

template <class T>
struct Hash {
  std::uint64_t h = 0xcbf29ce484222325ull;
  void add(T v) {
    std::conditional_t<sizeof(T) == 8, std::uint64_t, std::uint32_t> u;
    std::memcpy(&u, &v, sizeof u);
    h = (h ^ u) * 0x100000001b3ull;
  }
};

// pb, t_init and alb of the column of run() against WRF's lines
template <class T>
int wrf_base(const char* kind, std::uint64_t want) {
  const fp::BaseProfile<T> q{T(290), T(100000), T(50), T(200), T(-11), T(5500), T(5000)};
  Hash<T> h;
  for (int k = 0; k < 200; ++k) {
    const T c3h = T(1) - T(k) / T(200), c4h = T(12) * c3h * (T(1) - c3h);
    T pb, ti, al;
    fp::base_from_mub(q, T(93217.3), c3h, c4h, pb, ti, al);
    h.add(pb); h.add(ti); h.add(al);
  }
  if (h.h == want) return 0;
  std::printf("FAIL %s: the base state differs from start_em.F's\n", kind);
  return 1;
}

// interp_fcn_sint of a parent field that varies in both directions: every point of the nest, all masks 1 (a nest's
// start). With masks narrower than WRF's memory a ratio of 8 left the last staggered point uninterpolated, with a
// memory end not rounded up to a multiple of the ratio a ratio of 12 the last six
template <class T>
int wrf_sint(const char* kind, const std::uint64_t (&want)[3][11]) {
  using namespace cppwrf;
  int bad = 0;
  for (int ratio = 2; ratio <= 12; ++ratio)
    for (int s = 0; s < 3; ++s) {
      Grid cg, ng;
      cg.nx = cg.ny = 20;
      ng.nx = ng.ny = 4 * ratio;
      cg.nz = ng.nz = 1;
      nest::move::Geo G;
      G.nide = ng.nx + 1;
      G.njde = ng.ny + 1;
      G.ipos = G.jpos = 8;
      G.nri = G.nrj = ratio;
      nest::move::Masks M;
      M.reset(ng.nx, ng.ny);
      for (auto& v : M.m) std::fill(v.begin(), v.end(), 1);
      const Stagger sg = s == 0 ? Stagger::M : s == 1 ? Stagger::U : Stagger::V;
      const Layout Lc = Layout::make(cg, sg, 2), Ln = Layout::make(ng, sg, 2);
      std::vector<T> c(Lc.total, T(0)), n(Ln.total, T(-999));
      for (int j = 0; j < Lc.ny; ++j)
        for (int i = 0; i < Lc.nx; ++i) c[Lc.index(i, j, 0)] = T((i * i * 7 + j * j * j * 5 + i * j * 11) % 101) / T(8);
      const auto mask = s == 0 ? nest::move::Masks::NOSTAG : s == 1 ? nest::move::Masks::XSTAG : nest::move::Masks::YSTAG;
      nest::move::interp_fcn_sint<T>({c.data(), &Lc}, {n.data(), &Ln}, 1, M, mask, s == 1, s == 2, G);
      Hash<T> h;
      for (int j = 0; j < Ln.ny; ++j)
        for (int i = 0; i < Ln.nx; ++i) h.add(n[Ln.index(i, j, 0)]);
      if (h.h != want[s][ratio - 2]) {
        std::printf("FAIL %s: interp_fcn_sint, ratio %d, stagger %d differs from WRF's\n", kind, ratio, s);
        ++bad;
      }
    }
  return bad;
}

// start_em's stop on t_2 = 0 (569-603): only a domain with an input file, not in a restart
int old_thm() {
  int bad = 0;
  for (int file = 0; file < 2; ++file)
    for (int rst = 0; rst < 2; ++rst)
      for (double t : {0.0, 1e-30, 187.5})
        if (fp::old_thm(file == 1, rst == 1, t) != (file == 1 && rst == 0 && t == 0.0)) {
          std::printf("FAIL old_thm(%d, %d, %g)\n", file, rst, t);
          ++bad;
        }
  return bad;
}

// input_wrf.F:642-650, 825-880: the land-use categories of an input without the attributes
int landuse_defaults() {
  struct Row { const char* mminlu; int water, ice, urban, ncat; };
  int bad = 0;
  for (const Row& r : {Row{"USGS", 16, 24, 1, 24}, Row{"UMD  ", 14, 14, 13, 24},
                       Row{"MODIFIED_IGBP_MODIS_NOAH", 17, 15, 13, 20}, Row{"", 16, 24, 1, 24}}) {
    using namespace cppwrf::phys::driver;
    if (landuse_default(r.mminlu, "ISWATER") != r.water || landuse_default(r.mminlu, "ISICE") != r.ice ||
        landuse_default(r.mminlu, "ISURBAN") != r.urban || num_land_cat_default(r.mminlu) != r.ncat) {
      std::printf("FAIL land-use defaults of '%s'\n", r.mminlu);
      ++bad;
    }
  }
  return bad;
}

int main() {
  const int bad = run<double>("real*8") + run<float>("real*4") + wrf_base<double>("real*8", base_r8) +
                  wrf_base<float>("real*4", base_r4) + wrf_sint<double>("real*8", sint_r8) +
                  wrf_sint<float>("real*4", sint_r4) + old_thm() + landuse_defaults();
  std::printf(bad ? "%d failures\n" : "OK\n", bad);
  return bad != 0;
}
