// SPDX-License-Identifier: GPL-3.0-or-later
// The dycore's latency forms against the forms they replace, bit for bit:
//  (a) cal_deform_and_div's edge copies (deform_edge_copies: one thread per (edge position, level), KEdgeCopy) against
//      the per-column loops they replaced (kept below as the reference, launched as before with column_for_whole), on
//      random fields including the halos, for periodic, specified, open, nested and symmetric sides and a 2-D domain;
//  (b) the chunked column sweeps of KCoefW, KMuTCol, KWSolve and KWW (dyn/dyn_gather.hpp, the builds with
//      CPPWRF_LOCAL_ROUNDING) against their level loops (set_dyn_gather(false)): whole model runs (3-D, moist, terrain
//      free, several level counts so that the chunks and the levels after them are both used, nz 16 without a
//      remainder; symmetric / periodic sides and, nz 17, specified sides on both axes for KMuTCol's spec-zone chunk),
//      every prognostic and the omega and sumflux fields compared byte for byte. In the fast CUDA FP32 build both runs
//      take the level loops;
//  (c) the acoustic step's value-neutral forms (dyn_gather.hpp kSs*: no calc_p_rho after a stage's last substep,
//      calc_p_rho's loads first, the per-stage map-factor ratios and advance_w's c2a*rdnw/mh) against the run with
//      all of them off, each alone and all together, on the runs of (b) (whole RK3 steps: p and al after the
//      stage's calc_p_rho_phi, read by the next stage and step), every prognostic, p, al, omega and sumflux fields
//      compared byte for byte.
#include <cstdio>
#include <cstring>
#include <random>
#include <string>
#include <vector>

#include "cases/model.hpp"
#include "core/backend.hpp"
#include "core/field.hpp"
#include "core/precision.hpp"
#include "dyn/diffusion/deform_div.hpp"
#include "dyn/dyn_gather.hpp"

using namespace cppwrf;
namespace dif = cppwrf::dyn::diffusion;
static int fails = 0;

namespace {

template <int R> std::vector<char> bytes(const FieldT<R>& f) {
  std::vector<real> h;
  f.download(h);
  std::vector<char> c(h.size() * sizeof(real));
  std::memcpy(c.data(), h.data(), c.size());
  return c;
}

void randomize(Field3& f, unsigned seed) {
  std::mt19937 gen(seed);
  std::uniform_real_distribution<double> d(-1.0, 1.0);
  std::vector<real> h(f.layout().total);
  for (real& x : h) x = real(d(gen));
  copy_to_dev(const_cast<void*>(f.base()), h.data(), f.bytes());
}

// the copies as they were before KEdgeCopy (a column loop per edge position)
void reference_copies(const dif::DiffusionParams& p, View3<real> defor12, View3<real> defor13, View3<real> defor23,
                      int nx, int ny, int nz) {
  const bool bxs = !p.periodic_x && (p.specified || p.open_xs || p.nested);
  const bool bxe = !p.periodic_x && (p.specified || p.open_xe || p.nested);
  const bool bys = !p.periodic_y && (p.specified || p.open_ys || p.nested);
  const bool bye = !p.periodic_y && (p.specified || p.open_ye || p.nested);
  const int nyv = p.two_d ? ny : ny + 1;
  if (p.periodic_x) {
    column_for_whole(tile::edge_rows(tile::Edge::East, 0, nyv), [=] CPPWRF_HD (int, int j) {
      for (int k = 0; k < nz; ++k) defor12(nx, j, k) = defor12(0, j, k);
    });
  } else if (bxs) {
    column_for_whole(tile::edge_rows(tile::Edge::West, 0, nyv), [=] CPPWRF_HD (int, int j) {
      for (int k = 0; k < nz; ++k) defor12(0, j, k) = defor12(1, j, k);
    });
  }
  if (p.periodic_y) {
    column_for_whole(tile::edge_cols(tile::Edge::North, 0, nx + 1), [=] CPPWRF_HD (int i, int) {
      for (int k = 0; k < nz; ++k) defor12(i, ny, k) = defor12(i, 0, k);
    });
  } else if (bys) {
    column_for_whole(tile::edge_cols(tile::Edge::South, 0, nx + 1), [=] CPPWRF_HD (int i, int) {
      for (int k = 0; k < nz; ++k) defor12(i, 0, k) = defor12(i, 1, k);
    });
  }
  if (bxe)
    column_for_whole(tile::edge_rows(tile::Edge::East, 0, nyv), [=] CPPWRF_HD (int, int j) {
      for (int k = 0; k < nz; ++k) defor12(nx, j, k) = defor12(nx - 1, j, k);
    });
  if (bye)
    column_for_whole(tile::edge_cols(tile::Edge::North, 0, nx + 1), [=] CPPWRF_HD (int i, int) {
      for (int k = 0; k < nz; ++k) defor12(i, ny, k) = defor12(i, ny - 1, k);
    });
  if (p.periodic_x)
    column_for_whole(tile::edge_rows(tile::Edge::East, 0, ny), [=] CPPWRF_HD (int, int j) {
      for (int k = 0; k <= nz; ++k) defor13(nx, j, k) = defor13(0, j, k);
    });
  if (p.periodic_y)
    column_for_whole(tile::edge_cols(tile::Edge::North, 0, nx), [=] CPPWRF_HD (int i, int) {
      for (int k = 0; k <= nz; ++k) defor23(i, ny, k) = defor23(i, 0, k);
    });
  const bool exe = !p.periodic_x, eye = !p.periodic_y;
  if (bxs)
    column_for_whole(tile::edge_rows(tile::Edge::West, 0, nyv), [=] CPPWRF_HD (int, int j) {
      for (int k = 0; k <= nz; ++k) {
        defor13(0, j, k) = defor13(1, j, k);
        defor23(0, j, k) = defor23(1, j, k);
      }
    });
  if (bys)
    column_for_whole(tile::edge_cols(tile::Edge::South, 0, nx + 1), [=] CPPWRF_HD (int i, int) {
      for (int k = 0; k <= nz; ++k) {
        defor13(i, 0, k) = defor13(i, 1, k);
        defor23(i, 0, k) = defor23(i, 1, k);
      }
    });
  if (exe)
    column_for_whole(tile::edge_rows(tile::Edge::East, 0, nyv), [=] CPPWRF_HD (int, int j) {
      for (int k = 0; k <= nz; ++k) {
        defor13(nx, j, k) = defor13(nx - 1, j, k);
        defor23(nx, j, k) = defor23(nx - 1, j, k);
      }
    });
  if (eye)
    column_for_whole(tile::edge_cols(tile::Edge::North, 0, nx + 1), [=] CPPWRF_HD (int i, int) {
      for (int k = 0; k <= nz; ++k) {
        defor13(i, ny, k) = defor13(i, ny - 1, k);
        defor23(i, ny, k) = defor23(i, ny - 1, k);
      }
    });
}

void test_edge_copies() {
  struct Side { const char* name; bool px, py, spec, oxs, oxe, oys, oye, nest; int ny; };
  const Side sides[] = {
      {"periodic x, y", true, true, false, false, false, false, false, false, 9},
      {"periodic x, symmetric y", true, false, false, false, false, false, false, false, 9},
      {"specified", false, false, true, false, false, false, false, false, 9},
      {"nested", false, false, false, false, false, false, false, true, 9},
      {"open xs, ye", false, false, false, true, false, false, true, false, 9},
      {"open xe, ys", false, false, false, false, true, true, false, false, 9},
      {"symmetric", false, false, false, false, false, false, false, false, 9},
      {"2-D periodic", true, true, false, false, false, false, false, false, 1},
      {"2-D open x", false, true, false, true, true, false, false, false, 1},
  };
  int n = 0;
  for (const Side& s : sides) {
    Grid g;
    g.nx = 13; g.ny = s.ny; g.nz = 7; g.dx = g.dy = 1000.0;
    Grid gp = g;
    gp.nz = g.nz + 1;
    dif::DiffusionParams p;
    p.periodic_x = s.px; p.periodic_y = s.py; p.specified = s.spec; p.nested = s.nest;
    p.open_xs = s.oxs; p.open_xe = s.oxe; p.open_ys = s.oys; p.open_ye = s.oye;
    p.two_d = g.ny == 1;
    Field3 a12(g, Stagger::U, "d12"), a13(gp, Stagger::U, "d13"), a23(gp, Stagger::V, "d23");
    Field3 b12(g, Stagger::U, "d12"), b13(gp, Stagger::U, "d13"), b23(gp, Stagger::V, "d23");
    randomize(a12, 11); randomize(a13, 12); randomize(a23, 13);
    randomize(b12, 11); randomize(b13, 12); randomize(b23, 13);
    const auto before = bytes(a12), before13 = bytes(a13);
    dif::deform_edge_copies(p, a12.view(), a13.view(), a23.view(), g.nx, g.ny, g.nz);
    reference_copies(p, b12.view(), b13.view(), b23.view(), g.nx, g.ny, g.nz);
    dev_sync();
    const bool same = bytes(a12) == bytes(b12) && bytes(a13) == bytes(b13) && bytes(a23) == bytes(b23);
    if (!same) {
      std::printf("FAIL edge copies (%s): KEdgeCopy differs from the column loops\n", s.name);
      ++fails;
    }
    if (bytes(a12) == before && bytes(a13) == before13) {  // every case copies something
      std::printf("FAIL edge copies (%s): nothing copied\n", s.name);
      ++fails;
    }
    ++n;
  }
  std::printf("edge copies: %d side configurations compared\n", n);
}

cases::Model run(const std::string& ini, bool gather, int ss = dyn::kSsDefault) {
  dyn::set_dyn_gather(gather);
  dyn::set_ss_opt(ss);
  cases::Model M = cases::Model::build(io::Config::from_string(ini));
  for (int n = 0; n < M.nsteps; ++n) M.rk->step(*M.st, *M.tend, *M.base);
  dev_sync();
  return M;
}

// bcs: "symmetric" (bc_x symmetric, bc_y periodic) or "specified" (both axes: KMuTCol's spec-zone chunk, which writes
// ww_m in the outermost row)
std::string sweep_ini(int nz, bool spec) {
  return "[run]\ncase = warm_bubble\nrun_time = 40\n[domain]\nnx = 20\nny = 16\nnz = " + std::to_string(nz) +
         "\ndx = 500\ndy = 500\nztop = 12000\n" +
         (spec ? "bc_x = specified\nbc_y = specified\n" : "bc_x = symmetric\nbc_y = periodic\n") +
         "[time]\ndt = 4\n[dyn]\nkhdif = 10\nkvdif = 10\ndamp_opt = 3\n[moist]\nspecies = qv\n";
}

int compare_states(const dyn::State& a, const dyn::State& b, const std::string& what) {
  struct F3 { const char* n; const Field3 *x, *y; };
  const F3 f3[] = {{"u", &a.u_2, &b.u_2}, {"v", &a.v_2, &b.v_2}, {"w", &a.w_2, &b.w_2}, {"t", &a.t_2, &b.t_2},
                   {"ph", &a.ph_2, &b.ph_2}, {"p", &a.p, &b.p}, {"al", &a.al, &b.al}, {"ww", &a.ww, &b.ww},
                   {"ru_m", &a.ru_m, &b.ru_m}, {"rv_m", &a.rv_m, &b.rv_m}, {"ww_m", &a.ww_m, &b.ww_m},
                   {"qv", &a.q_2[a.P_QV], &b.q_2[b.P_QV]}};
  int bad = 0;
  for (const F3& f : f3)
    if (bytes(*f.x) != bytes(*f.y)) {
      std::printf("FAIL %s: %s differs\n", what.c_str(), f.n);
      ++bad;
    }
  if (bytes(a.mu_2) != bytes(b.mu_2) || bytes(a.muts) != bytes(b.muts)) {
    std::printf("FAIL %s: mu differs\n", what.c_str());
    ++bad;
  }
  return bad;
}

// (c): each kSs form alone and all of them against none, gather on (the default)
void test_ss_forms(int nz, bool spec) {
  const std::string ini = sweep_ini(nz, spec);
  const cases::Model A = run(ini, true, 0);
  const struct { int bits; const char* n; } arms[] = {{dyn::kSsSkipLastPRho, "skip_last_prho"},
                                                      {dyn::kSsPRhoLoadFirst, "prho_loadfirst"},
                                                      {dyn::kSsMsfRatio, "msf_ratio"},
                                                      {dyn::kSsCoefRatio, "coef_ratio"},
                                                      {dyn::kSsDefault, "all"}};
  for (const auto& arm : arms) {
    const cases::Model B = run(ini, true, arm.bits);
    const std::string what = std::string("ss forms nz ") + std::to_string(nz) + (spec ? " specified " : " symmetric ") +
                             arm.n;
    const int bad = compare_states(*A.st, *B.st, what);
    fails += bad;
    std::printf("%s (%ld steps): %s\n", what.c_str(), A.nsteps, bad ? "DIFFER" : "byte-identical");
  }
}

void test_sweeps(int nz, const char* bcs = "symmetric") {
  const bool spec = std::string(bcs) == "specified";
  const std::string ini = sweep_ini(nz, spec);
  const cases::Model A = run(ini, false), B = run(ini, true);
  const dyn::State &a = *A.st, &b = *B.st;
  struct F3 { const char* n; const Field3 *x, *y; };
  const F3 f3[] = {{"u", &a.u_2, &b.u_2}, {"v", &a.v_2, &b.v_2}, {"w", &a.w_2, &b.w_2}, {"t", &a.t_2, &b.t_2},
                   {"ph", &a.ph_2, &b.ph_2}, {"p", &a.p, &b.p}, {"al", &a.al, &b.al}, {"ww", &a.ww, &b.ww},
                   {"ru_m", &a.ru_m, &b.ru_m}, {"rv_m", &a.rv_m, &b.rv_m}, {"ww_m", &a.ww_m, &b.ww_m}};
  int bad = 0;
  for (const F3& f : f3)
    if (bytes(*f.x) != bytes(*f.y)) {
      std::printf("FAIL sweeps nz %d %s: %s differs between the level loops and the chunks\n", nz, bcs, f.n);
      ++bad;
    }
  if (bytes(a.mu_2) != bytes(b.mu_2) || bytes(a.muts) != bytes(b.muts)) {
    std::printf("FAIL sweeps nz %d %s: mu differs\n", nz, bcs);
    ++bad;
  }
  std::vector<real> w;
  a.w_2.download(w);
  bool moved = false;
  for (real x : w) moved = moved || x != real(0);
  if (!moved) {
    std::printf("FAIL sweeps nz %d %s: w stayed 0 (the run exercises nothing)\n", nz, bcs);
    ++bad;
  }
  if (spec) {  // ww_m (written in the spec zone by KMuTCol's spec-zone chunk) moved: the comparison above covers it
    std::vector<real> wm;
    a.ww_m.download(wm);
    bool edge = false;
    for (real x : wm) edge = edge || x != real(0);
    if (!edge) {
      std::printf("FAIL sweeps nz %d %s: ww_m stayed 0\n", nz, bcs);
      ++bad;
    }
  }
  fails += bad;
  std::printf("sweeps nz %d %s (%ld steps): %s\n", nz, bcs, A.nsteps, bad ? "DIFFER" : "byte-identical");
}

}  // namespace

int main() {
  test_edge_copies();
  const bool saved = dyn::dyn_gather();
  for (int nz : {45, 17, 9, 16}) test_sweeps(nz);
  test_sweeps(17, "specified");
  const int saved_ss = dyn::ss_opt_flags().load();
  test_ss_forms(45, false);
  test_ss_forms(17, true);
  dyn::set_ss_opt(saved_ss);
  dyn::set_dyn_gather(saved);
#if defined(CPPWRF_LOCAL_ROUNDING)
  std::printf("chunked sweeps compiled in (CPPWRF_LOCAL_ROUNDING)\n");
#else
  std::printf("chunked sweeps not compiled in this build (both runs take the level loops)\n");
#endif
  std::printf("test_dyn_gather (%s, %s): %s\n", backend_name(), precision_name, fails ? "FAILED" : "OK");
  return fails ? 1 : 0;
}
