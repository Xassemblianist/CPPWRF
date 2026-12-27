// SPDX-License-Identifier: GPL-3.0-or-later
// The pointwise parts of the start of a nest without an input file (src/cases/nest_from_parent.hpp): the centre
// coordinates of start_em.F:373-519 for the four parities of (ide, jde), and pb / t_init / alb of start_em.F:697-713.
// No WRF run is compared here: the expected values are WRF's expressions written out.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

#include "cases/nest_from_parent.hpp"
#include "nest/nest_move.hpp"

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

// interp_fcn_sint on staggered fields, ratios 2 to 11 (at 12 WRF itself leaves the last point uninterpolated). A parent field that does not change along the staggered
// direction gives a nest field that does not either; with masks narrower than WRF's memory a ratio of 8 left the last
// staggered point uninterpolated, and 9 read beyond them (share/interp_fcn.F:920-985)
int edges() {
  using namespace cppwrf;
  int bad = 0;
  for (int ratio = 2; ratio <= 11; ++ratio)
    for (int dir = 0; dir < 2; ++dir) {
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
      const Stagger sg = dir == 0 ? Stagger::U : Stagger::V;
      const Layout Lc = Layout::make(cg, sg, 2), Ln = Layout::make(ng, sg, 2);
      std::vector<real> c(Lc.total, real(0)), n(Ln.total, real(-999));
      for (int j = 0; j < Lc.ny; ++j)
        for (int i = 0; i < Lc.nx; ++i) {
          const int q = dir == 0 ? j : i;
          c[Lc.index(i, j, 0)] = real(8 * q + (q % 3));
        }
      nest::move::interp_fcn_sint<real>({c.data(), &Lc}, {n.data(), &Ln}, 1, M,
                                        dir == 0 ? nest::move::Masks::XSTAG : nest::move::Masks::YSTAG, dir == 0, dir == 1, G);
      for (int a = 0; a <= 4 * ratio; ++a)
        for (int b = 0; b < 4 * ratio; ++b) {
          const real got = dir == 0 ? n[Ln.index(a, b, 0)] : n[Ln.index(b, a, 0)];
          const real want = dir == 0 ? n[Ln.index(ratio, b, 0)] : n[Ln.index(b, ratio, 0)];
          if (!(got == want) || got == real(-999)) ++bad;
        }
      if (bad) {
        std::printf("FAIL interp_fcn_sint ratio %d, %s: %d points\n", ratio, dir == 0 ? "x" : "y", bad);
        return bad;
      }
    }
  return 0;
}

int main() {
  const int bad = run<double>("real*8") + run<float>("real*4") + edges();
  std::printf(bad ? "%d failures\n" : "OK\n", bad);
  return bad != 0;
}
