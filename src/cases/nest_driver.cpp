// SPDX-License-Identifier: GPL-3.0-or-later
#include "cases/nest_from_parent.hpp"
#include "cases/nest_driver.hpp"
#include "cases/nest_move.hpp"

#include <cstdlib>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <iterator>
#include <map>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <type_traits>

#include "core/backend.hpp"
#include "core/constants.hpp"
#include "core/halo.hpp"
#include "core/strings.hpp"
#include "io/option_tiers.hpp"
#include "io/verified_combos.hpp"
#include "core/tiles.hpp"
#include "nest/nest_bdy.hpp"
#include "nest/nest_couple.hpp"
#include "nest/nest_feedback.hpp"
#include "nest/nest_init.hpp"
#include "nest/nest_interp.hpp"
#include "nest/nest_move.hpp"

#ifdef CPPWRF_HAVE_NETCDF
#include "io_netcdf/wrf_readers.hpp"
#include "wrf_io/output_queue.hpp"
#include <netcdf.h>
#endif

namespace cppwrf::cases {

namespace {

std::string make_dom_tag(int dom_id) {
  char buf[16];
  std::snprintf(buf, sizeof(buf), "d%02d", dom_id);
  return std::string(buf);
}

// The scalars of a parent and its nest that WRF's nest functions pair: the generated nest_forcedown / feedbackup
// code loops over the moist, scalar and tracer 4D arrays by index, the same on both domains (check_a_mundo and
// module_configure give every domain the same packages). WRF's tke_2 is a 3D state array without nest functions,
// not one of these scalars; CPPWRF's tke scalar exists on a domain with km_opt = 2 only (a nest may have another
// km_opt than its parent), so the pairs are by name without it: (parent index, nest index).
std::vector<std::pair<int, int>> nest_scalar_pairs(const dyn::State& p, const dyn::State& c) {
  std::vector<int> pi, ci;
  for (int s = 0; s < p.n_scalars(); ++s)
    if (s != p.P_TKE) pi.push_back(s);
  for (int s = 0; s < c.n_scalars(); ++s)
    if (s != c.P_TKE) ci.push_back(s);
  bool same = pi.size() == ci.size();
  for (std::size_t n = 0; same && n < pi.size(); ++n)
    same = p.q_names[std::size_t(pi[n])] == c.q_names[std::size_t(ci[n])];
  if (!same) {
    auto list = [](const dyn::State& st, const std::vector<int>& ix) {
      std::string r;
      for (int s : ix) r += (r.empty() ? "" : ",") + st.q_names[std::size_t(s)];
      return r;
    };
    throw std::runtime_error("a nest's moist species / scalars (" + list(c, ci) + ") differ from its parent's (" +
                             list(p, pi) + "): WRF runs the same packages on every domain");
  }
  std::vector<std::pair<int, int>> r;
  for (std::size_t n = 0; n < pi.size(); ++n) r.emplace_back(pi[n], ci[n]);
  return r;
}

// fine_input_stream = 2: med_interp_domain's interp_fcn (share/interp_fcn.F interp_fcn_sint, every imask 1: the
// nest at its start, share/mediation_integrate.F:663-685) of the parent's field over the nest's points of its
// stagger (host copies of the whole allocations, nest/nest_move.hpp; the memory beyond keeps its values)
template <class F>
void fis_sint(const F& pf, F& nf, const Grid& cg, const NestDomainSpec& cs, bool xstag, bool ystag) {
  namespace mv = nest::move;
  std::vector<real> ph, nh;
  pf.download(ph);
  nf.download(nh);
  std::vector<real> out = nh;
  const Layout &PL = pf.layout(), &NL = nf.layout();
  const mv::HView<real> c{ph.data(), &PL}, n{out.data(), &NL};
  mv::Masks M;
  M.reset(cg.nx, cg.ny);
  for (auto& v : M.m) std::fill(v.begin(), v.end(), 1);
  mv::Geo G;
  G.nide = cg.nx + 1;
  G.njde = cg.ny + 1;
  G.ipos = cs.i_parent_start;
  G.jpos = cs.j_parent_start;
  G.nri = G.nrj = cs.parent_grid_ratio;
  const int nk = std::max(1, NL.nz);
  mv::interp_fcn_sint(c, n, nk, M, mv::Masks::NOSTAG, xstag, ystag, G);
  const int ni = cg.nx + (xstag ? 1 : 0), nj = cg.ny + (ystag ? 1 : 0);
  for (int k = 0; k < nk; ++k)
    for (int j = 0; j < nj; ++j)
      for (int i = 0; i < ni; ++i) nh[NL.index(i, j, k)] = out[NL.index(i, j, k)];
  copy_to_dev(const_cast<void*>(nf.base()), nh.data(), nh.size() * sizeof(real));
}

#ifdef CPPWRF_HAVE_NETCDF
struct BaseParams {
  double t00, p00, a, tiso, a_strat, p_strat;
};

BaseParams read_base_params_nc(const std::string& path) {
  // read once per file (a moving nest's start_domain runs at every move)
  static std::mutex mu;
  static std::map<std::string, BaseParams> cache;
  {
    const std::lock_guard<std::mutex> lk(mu);
    auto it = cache.find(path);
    if (it != cache.end()) return it->second;
  }
  int nc = 0;
  if (nc_open(path.c_str(), NC_NOWRITE, &nc) != NC_NOERR)
    throw std::runtime_error("nest_driver: cannot open " + path);
  auto get = [&](const char* name) {
    int v = 0;
    double x = 0;
    if (nc_inq_varid(nc, name, &v) != NC_NOERR || nc_get_var_double(nc, v, &x) != NC_NOERR) {
      nc_close(nc);
      throw std::runtime_error(std::string("nest_driver: wrfinput lacks base-state parameter ") + name);
    }
    return x;
  };
  BaseParams b{get("T00"), get("P00"), get("TLP"), get("TISO"), get("TLP_STRAT"), get("P_STRAT")};
  nc_close(nc);
  const std::lock_guard<std::mutex> lk(mu);
  cache.emplace(path, b);
  return b;
}

// Re-run WRF start_em base-state, hydrostatic al/p, optional press_adj on mu_2, halo fills,
// and surface w initialization after terrain blending (child, press_adj=true) or feedback (parent, press_adj=false).
// start_em's base state from the terrain height (dyn_em/start_em.F:569-654 and, with max_dom > 1, 698-737): pb,
// t_init, alb, mub, phb over the domain's points (k, j, i), the base fields' halos filled from the edge points
struct StartEmBase {
  BaseParams bp;
  std::vector<double> ht_2d, pb, alb, t_init, mub, phb;
};
StartEmBase start_em_base(const io::Config& cfg, Model& m) {
  const std::string dir = cfg.get_string("real.dir");
  const std::string wi = dir + "/" + cfg.get_string("real.wrfinput", "wrfinput_d01");
  const BaseParams bp = read_base_params_nc(wi);
  const Grid& g = m.g;
  const int nx = g.nx, ny = g.ny, nz = g.nz;
  const int hypso = m.ap.hypsometric_opt;
  dyn::BaseState& b = *m.base;

  // A decomposed run: the worker's buffers laid out as whole fields (tile::local_whole; the points it does not hold
  // are 0 and their columns' results are not used: every column is computed from its own values, and the fills
  // below store the points the worker holds)
  std::vector<real> h_ht;
  const Layout Lht = tile::local_whole(b.ht, h_ht);

  StartEmBase out;
  out.bp = bp;
  std::vector<double>& ht_2d = out.ht_2d;
  ht_2d.assign(std::size_t(nx) * ny, 0.0);
  for (int j = 0; j < ny; ++j)
    for (int i = 0; i < nx; ++i)
      ht_2d[std::size_t(j) * nx + i] = static_cast<double>(h_ht[Lht.index(i, j, 0)]);

  std::vector<double>&pb = out.pb, &alb = out.alb, &t_init = out.t_init, &mub = out.mub, &phb = out.phb;
  pb.assign(std::size_t(nx) * ny * nz, 0.0);
  alb.assign(pb.size(), 0.0);
  t_init.assign(pb.size(), 0.0);
  mub.assign(std::size_t(nx) * ny, 0.0);
  phb.assign(std::size_t(nx) * ny * (nz + 1), 0.0);
  if (!cfg.get_bool("real.input_from_file", true)) {
    // start_em without its terrain block (569-654): MUB and PHB stay the domain's (interpolated, or fed back), then
    // 697-713
    std::vector<real> h_mub, h_phb;
    const Layout Lmb = tile::local_whole(b.mub, h_mub), Lpb = tile::local_whole(b.phb, h_phb);
    const from_parent::BaseProfile<real> q{real(bp.t00), real(bp.p00), real(bp.a), real(bp.tiso), real(bp.a_strat),
                                           real(bp.p_strat), real(b.p_top)};
    for (int j = 0; j < ny; ++j)
      for (int i = 0; i < nx; ++i) {
        const real mb = h_mub[Lmb.index(i, j, 0)];
        mub[std::size_t(j) * nx + i] = mb;
        for (int k = 0; k <= nz; ++k) phb[(std::size_t(k) * ny + j) * nx + i] = h_phb[Lpb.index(i, j, k)];
        for (int k = 0; k < nz; ++k) {
          const std::size_t n = (std::size_t(k) * ny + j) * nx + i;
          real pbk, ti, al0;
          from_parent::base_from_mub(q, mb, real(b.c3h[k]), real(b.c4h[k]), pbk, ti, al0);
          pb[n] = pbk;
          t_init[n] = ti;
          alb[n] = al0;
        }
      }
  } else if constexpr (std::is_same_v<real, float>) {
    // WRF real*4: start_em's locals and the base-state fields are REAL (every operation rounded to binary32, each
    // stored value read back as stored; the vectors hold the binary32 values exactly), as real_case.cpp's start.
    // With max_dom > 1 start_em recomputes pb, t_init and alb from MUB (rebalance = 0: phb is the first pass's);
    // in REAL c3h*MUB + c4h + p_top is c3h*(p_surf - p_top) + c4h + p_top, so the values are the first pass's.
    constexpr float g = 9.81f, r_d = 287.f, cp = 7.f * r_d / 2.f, cv = cp - r_d, cvpm = -cv / cp, rcp = r_d / cp;
    constexpr float p1000mb = 100000.f, t0 = 300.f;
    const float t00 = float(bp.t00), p00 = float(bp.p00), a = float(bp.a), tiso = float(bp.tiso),
                a_strat = float(bp.a_strat), p_strat = float(bp.p_strat), p_top = float(b.p_top);
    auto f = [](double x) { return float(x); };
    for (int j = 0; j < ny; ++j)
      for (int i = 0; i < nx; ++i) {
        const std::size_t ij = std::size_t(j) * nx + i;
        const float ht = f(ht_2d[ij]);
        const float p_surf = p00 * libm::exp(-t00 / a + libm::pow((t00 / a) * (t00 / a) - 2.f * g * ht / a / r_d, 0.5f));
        for (int k = 0; k < nz; ++k) {
          const std::size_t n = (std::size_t(k) * ny + j) * nx + i;
          const float pbk = f(b.c3h[k]) * (p_surf - p_top) + f(b.c4h[k]) + p_top;
          float temp = std::max(tiso, t00 + a * libm::log(pbk / p00));
          if (pbk < p_strat) temp = tiso + a_strat * libm::log(pbk / p_strat);
          const float ti = temp * libm::pow(p00 / pbk, rcp) - t0;
          pb[n] = pbk;
          t_init[n] = ti;
          alb[n] = (r_d / p1000mb) * (ti + t0) * libm::pow(pbk / p1000mb, cvpm);
        }
        const float mb = p_surf - p_top;
        mub[ij] = mb;
        phb[ij] = ht * g;
        for (int k = 1; k <= nz; ++k) {
          const std::size_t n = (std::size_t(k) * ny + j) * nx + i, nm = (std::size_t(k - 1) * ny + j) * nx + i;
          if (hypso == 1) {
            phb[n] = f(phb[nm]) - f(b.dnw[k - 1]) * (f(b.c1h[k - 1]) * mb + f(b.c2h[k - 1])) * f(alb[nm]);
          } else {
            const float pfu = f(b.c3f[k]) * mb + f(b.c4f[k]) + p_top;
            const float pfd = f(b.c3f[k - 1]) * mb + f(b.c4f[k - 1]) + p_top;
            const float phm = f(b.c3h[k - 1]) * mb + f(b.c4h[k - 1]) + p_top;
            phb[n] = f(phb[nm]) + f(alb[nm]) * phm * libm::log(pfd / pfu);
          }
        }
        for (int k = 0; k < nz; ++k) {
          const std::size_t n = (std::size_t(k) * ny + j) * nx + i;
          const float pbk = f(b.c3h[k]) * mb + f(b.c4h[k]) + p_top;
          float temp = std::max(tiso, t00 + a * libm::log(pbk / p00));
          if (pbk < p_strat) temp = tiso + a_strat * libm::log(pbk / p_strat);
          const float ti = temp * libm::pow(p00 / pbk, rcp) - t0;
          pb[n] = pbk;
          t_init[n] = ti;
          alb[n] = (r_d / p1000mb) * (ti + t0) * libm::pow(pbk / p1000mb, cvpm);
        }
      }
  } else {
    const double t00 = bp.t00, p00 = bp.p00, a = bp.a, tiso = bp.tiso, a_strat = bp.a_strat, p_strat = bp.p_strat;
    for (int j = 0; j < ny; ++j)
      for (int i = 0; i < nx; ++i) {
        const std::size_t ij = std::size_t(j) * nx + i;
        const double ht = ht_2d[ij];
        const double p_surf =
            p00 * libm::exp(-t00 / a + libm::pow((t00 / a) * (t00 / a) - 2. * cst::g * ht / a / cst::r_d, 0.5));  // **0.5
        for (int k = 0; k < nz; ++k) {
          const std::size_t n = (std::size_t(k) * ny + j) * nx + i;
          pb[n] = double(b.c3h[k]) * (p_surf - b.p_top) + double(b.c4h[k]) + b.p_top;
          double temp = std::max(tiso, t00 + a * libm::log(pb[n] / p00));
          if (pb[n] < p_strat) temp = tiso + a_strat * libm::log(pb[n] / p_strat);
          t_init[n] = temp * libm::pow(p00 / pb[n], cst::r_d / cst::cp) - cst::t0;
          alb[n] = (cst::r_d / cst::p1000mb) * (t_init[n] + cst::t0) * libm::pow(pb[n] / cst::p1000mb, cst::cvpm);
        }
        mub[ij] = p_surf - b.p_top;
        phb[ij] = ht * cst::g;
        for (int k = 1; k <= nz; ++k) {
          const std::size_t n = (std::size_t(k) * ny + j) * nx + i;
          const std::size_t nm = (std::size_t(k - 1) * ny + j) * nx + i;
          if (hypso == 1) {
            phb[n] = phb[nm] - double(b.dnw[k - 1]) * (double(b.c1h[k - 1]) * mub[ij] + double(b.c2h[k - 1])) * alb[nm];
          } else {
            const double pfu = double(b.c3f[k]) * mub[ij] + double(b.c4f[k]) + b.p_top;
            const double pfd = double(b.c3f[k - 1]) * mub[ij] + double(b.c4f[k - 1]) + b.p_top;
            const double phm = double(b.c3h[k - 1]) * mub[ij] + double(b.c4h[k - 1]) + b.p_top;
            phb[n] = phb[nm] + alb[nm] * phm * libm::log(pfd / pfu);
          }
        }
        for (int k = 0; k < nz; ++k) {
          const std::size_t n = (std::size_t(k) * ny + j) * nx + i;
          pb[n] = double(b.c3h[k]) * mub[ij] + double(b.c4h[k]) + b.p_top;
          alb[n] = (cst::r_d / cst::p1000mb) * (t_init[n] + cst::t0) * libm::pow(pb[n] / cst::p1000mb, cst::cvpm);
        }
      }
  }

  auto cl = [](int a, int lo, int hi) { return a < lo ? lo : (a > hi ? hi : a); };
  auto m2 = [&](const std::vector<double>& v) {
    return [&v, nx, ny, cl](int i, int j, int) { return v[std::size_t(cl(j, 0, ny - 1)) * nx + cl(i, 0, nx - 1)]; };
  };
  auto m3 = [&](const std::vector<double>& v, int nk) {
    return [&v, nx, ny, nk, cl](int i, int j, int k) {
      return v[(std::size_t(cl(k, 0, nk - 1)) * ny + cl(j, 0, ny - 1)) * nx + cl(i, 0, nx - 1)];
    };
  };

  b.ht.fill_host_halo(m2(ht_2d));
  b.mub.fill_host_halo(m2(mub));
  b.pb.fill_host_halo(m3(pb, nz));
  b.alb.fill_host_halo(m3(alb, nz));
  b.t_init.fill_host_halo(m3(t_init, nz));
  b.phb.fill_host_halo(m3(phb, nz + 1));
  return out;
}

void recompute_start_domain(const io::Config& cfg, Model& m, const BaseField2* ht_fine_for_press_adj) {
  const Grid& g = m.g;
  const int nx = g.nx, ny = g.ny, nz = g.nz;
  const int hypso = m.ap.hypsometric_opt;
  dyn::BaseState& b = *m.base;
  dyn::State& s = *m.st;
  const StartEmBase sb = start_em_base(cfg, m);
  const std::vector<double>&ht_2d = sb.ht_2d, &pb = sb.pb, &alb = sb.alb, &mub = sb.mub, &phb = sb.phb;

  std::vector<real> h_ph, h_mu, h_thm;
  const Layout Lph = tile::local_whole(s.ph_2, h_ph);
  const Layout Lmu = tile::local_whole(s.mu_2, h_mu);
  const Layout Lm = tile::local_whole(s.t_2, h_thm);
  real corner = h_thm[Lm.index(0, 0, nz - 1)];
  if (tile::tiled()) {  // the value of the patch with the domain's first point, on every worker
    const tile::PatchBox o = tile::own_box(g);
    tile::from_owner(o.i0 == 0 && o.j0 == 0, &corner, sizeof corner);
  }
  if (from_parent::old_thm(cfg.get_bool("real.input_from_file", true), !cfg.get_string("run.restart_file", "").empty(),
                           corner))
    throw std::runtime_error(from_parent::old_thm_message);

  auto idx3 = [&](int i, int j, int k) { return (std::size_t(k) * ny + j) * nx + i; };
  std::vector<double> al(pb.size()), p(pb.size());
  if constexpr (std::is_same_v<real, float>) {  // start_em.F 808-853 in REAL, as real_case.cpp
    constexpr float r_d = 287.f, cp = 7.f * r_d / 2.f, cpovcv = cp / (cp - r_d), p1000mb = 100000.f, t0 = 300.f;
    const float p_top = float(b.p_top);
    auto f = [](double x) { return float(x); };
    for (int k = 0; k < nz; ++k)
      for (int j = 0; j < ny; ++j)
        for (int i = 0; i < nx; ++i) {
          const std::size_t n = idx3(i, j, k), n1 = idx3(i, j, k + 1);
          const float mu = h_mu[Lmu.index(i, j, 0)], mb = f(mub[std::size_t(j) * nx + i]);
          const float ph0 = h_ph[Lph.index(i, j, k)], ph1 = h_ph[Lph.index(i, j, k + 1)];
          const float thm = h_thm[Lm.index(i, j, k)], albk = f(alb[n]);
          float a;
          if (hypso == 2) {
            const float pfu = f(b.c3f[k + 1]) * (mb + mu) + f(b.c4f[k + 1]) + p_top;
            const float pfd = f(b.c3f[k]) * (mb + mu) + f(b.c4f[k]) + p_top;
            const float phm = f(b.c3h[k]) * (mb + mu) + f(b.c4h[k]) + p_top;
            a = (ph1 - ph0 + f(phb[n1]) - f(phb[n])) / phm / libm::log(pfd / pfu) - albk;
          } else {
            const float c1 = f(b.c1h[k]);
            a = -1.f / ((c1 * mb + f(b.c2h[k])) + c1 * mu) * (albk * (c1 * mu) + f(b.rdnw[k]) * (ph1 - ph0));
          }
          al[n] = a;
          p[n] = p1000mb * libm::pow((r_d * (t0 + thm)) / (p1000mb * (a + albk)), cpovcv) - f(pb[n]);
        }
  } else
  for (int k = 0; k < nz; ++k)
    for (int j = 0; j < ny; ++j)
      for (int i = 0; i < nx; ++i) {
        const std::size_t n = idx3(i, j, k), n1 = idx3(i, j, k + 1);
        const double mu = static_cast<double>(h_mu[Lmu.index(i, j, 0)]);
        const double mt = mub[std::size_t(j) * nx + i] + mu;
        const double ph0 = static_cast<double>(h_ph[Lph.index(i, j, k)]);
        const double ph1 = static_cast<double>(h_ph[Lph.index(i, j, k + 1)]);
        const double thm = static_cast<double>(h_thm[Lm.index(i, j, k)]);
        double a;
        if (hypso == 2) {
          const double pfu = double(b.c3f[k + 1]) * mt + double(b.c4f[k + 1]) + b.p_top;
          const double pfd = double(b.c3f[k]) * mt + double(b.c4f[k]) + b.p_top;
          const double phm = double(b.c3h[k]) * mt + double(b.c4h[k]) + b.p_top;
          a = (ph1 - ph0 + phb[n1] - phb[n]) / phm / libm::log(pfd / pfu) - alb[n];
        } else {
          // start_em.F:812: (c1h mub + c2h) + c1h mu_1, not c1h (mub + mu_1) + c2h
          const double mb = mub[std::size_t(j) * nx + i];
          a = -1.0 / ((double(b.c1h[k]) * mb + double(b.c2h[k])) + double(b.c1h[k]) * mu) *
              (alb[n] * (double(b.c1h[k]) * mu) + double(b.rdnw[k]) * (ph1 - ph0));
        }
        al[n] = a;
        p[n] = cst::p1000mb * libm::pow((cst::r_d * (cst::t0 + thm)) / (cst::p1000mb * (a + alb[n])), cst::cpovcv) -
               pb[n];
      }

  s.al.fill_host([&](int i, int j, int k) { return al[idx3(i, j, k)]; });
  s.p.fill_host([&](int i, int j, int k) { return p[idx3(i, j, k)]; });
  s.alt.fill_host([&](int i, int j, int k) {  // start_em.F:856, for the first history frame
    return double(real(al[idx3(i, j, k)]) + real(alb[idx3(i, j, k)]));
  });

  // start_em.F lines 988-996: IF (press_adj) mu_2(i,j) += al(i,1,j) / (alt(i,1,j) * alb(i,1,j)) * g * (ht - ht_fine)
  if (ht_fine_for_press_adj != nullptr) {
    std::vector<real> h_ht_fine;
    const Layout Lhf = tile::local_whole(*ht_fine_for_press_adj, h_ht_fine);
    std::vector<double> mu_adj(std::size_t(nx) * ny);
    for (int j = 0; j < ny; ++j)
      for (int i = 0; i < nx; ++i) {
        const std::size_t ij = std::size_t(j) * nx + i;
        const std::size_t n0 = idx3(i, j, 0);
        const double mu = static_cast<double>(h_mu[Lmu.index(i, j, 0)]);
        const double htf = static_cast<double>(h_ht_fine[Lhf.index(i, j, 0)]);
        const double alt0 = al[n0] + alb[n0];
        if constexpr (std::is_same_v<real, float>) {  // REAL: alt = al + alb rounded, g = 9.81
          const float a0 = float(al[n0]), b0 = float(alb[n0]), alt0f = a0 + b0;
          mu_adj[ij] = float(mu) + a0 / (alt0f * b0) * 9.81f * (float(ht_2d[ij]) - float(htf));
        } else {
          mu_adj[ij] = mu + al[n0] / (alt0 * alb[n0]) * cst::g * (ht_2d[ij] - htf);
        }
      }
    s.mu_2.fill_host([&](int i, int j, int) { return mu_adj[std::size_t(j) * nx + i]; });
  }

  // a decomposed run: the points of the other workers inside this worker's allocation (the host fills above set
  // them from the worker's own copies of the neighbours' columns, which the nest's start has left behind)
  tile::exchange_all();
  fill_halos({&s.u_2, &s.v_2, &s.w_2, &s.t_2, &s.ph_2, &s.al, &s.p}, g);
  fill_halo(s.mu_2, g);
  for (int q = 0; q < s.n_scalars(); ++q) {
    fill_halo(s.q_2[q], g);
    s.q_1[q].copy_from(s.q_2[q]);
  }
  s.u_1.copy_from(s.u_2);
  s.v_1.copy_from(s.v_2);
  s.t_1.copy_from(s.t_2);
  s.ph_1.copy_from(s.ph_2);
  s.mu_1.copy_from(s.mu_2);
  dyn::set_w_surface(s.w_1, s.u_1, s.v_1, b, g, true);
  dyn::set_w_surface(s.w_2, s.u_2, s.v_2, b, g, true);
  tile::exchange_all();  // w's surface values
}

}  // namespace

namespace nestmove {

// start_domain(nest, .FALSE.) after a move (share/mediation_nest_move.F:264-271, DM_PARALLEL without STUBMPI: WRF
// dmpar, the reference build; grid%moved = .TRUE., not a restart, first_trip_for_this_domain = .TRUE.), the
// dynamics' part of dyn_em/start_em.F over the domain's points:
//  - 569-654 and 698-737: the base state from HGT over the whole patch (the points that kept their values get their
//    values again; the new points from their interpolated HGT);
//  - 655-683: t_1 = t_2 and mu_1 = mu_2 where imask_nostag = 1, ph_1 = ph_2 everywhere;
//  - 809-856: al from ph_1, mu_1 (hypsometric_opt), p from t_1 (use_theta_m = 1: qvf = 1), p_hyd = p + pb,
//    alt = al + alb; 861-871: p_hyd_w from p_surf of HGT (a real run);
//  - press_adj is .FALSE. for a moved nest, set_w_surface runs only at the start of the simulation.
// These compute the patch's points; then set_physical_bc2d / 3d fill the halo of the fields start_em lists (below).
StartMoved start_domain_moved(const io::Config& cfg, Model& m, const std::vector<unsigned char>& strip) {
  const Grid& g = m.g;
  const int nx = g.nx, ny = g.ny, nz = g.nz;
  const int hypso = m.ap.hypsometric_opt;
  dyn::BaseState& b = *m.base;
  dyn::State& s = *m.st;
  if (strip.size() != std::size_t(nx) * ny) throw std::logic_error("start_domain_moved: the mask's size");
  const StartEmBase sb = start_em_base(cfg, m);
  const std::vector<double>&ht_2d = sb.ht_2d, &pb = sb.pb, &alb = sb.alb, &mub = sb.mub, &phb = sb.phb;
  const BaseParams& bp = sb.bp;

  std::vector<real> t1, t2, ph1, ph2, mu1, mu2, hal, hp, halt;
  s.t_1.download(t1); s.t_2.download(t2);
  s.ph_1.download(ph1); s.ph_2.download(ph2);
  s.mu_1.download(mu1); s.mu_2.download(mu2);
  s.al.download(hal); s.p.download(hp); s.alt.download(halt);
  const Layout &Lt = s.t_1.layout(), &Lph = s.ph_1.layout(), &Lmu = s.mu_1.layout(), &Lal = s.al.layout(),
               &Lp = s.p.layout(), &Lalt = s.alt.layout();
  auto in_strip = [&](int i, int j) { return strip[std::size_t(j) * nx + i] != 0; };
  // 655-683
  for (int j = 0; j < ny; ++j)
    for (int k = 0; k < nz; ++k)
      for (int i = 0; i < nx; ++i)
        if (in_strip(i, j)) t1[Lt.index(i, j, k)] = t2[Lt.index(i, j, k)];
  for (int j = 0; j < ny; ++j)
    for (int k = 0; k <= nz; ++k)
      for (int i = 0; i < nx; ++i) ph1[Lph.index(i, j, k)] = ph2[Lph.index(i, j, k)];
  for (int j = 0; j < ny; ++j)
    for (int i = 0; i < nx; ++i)
      if (in_strip(i, j)) mu1[Lmu.index(i, j, 0)] = mu2[Lmu.index(i, j, 0)];

  auto idx3 = [&](int i, int j, int k) { return (std::size_t(k) * ny + j) * nx + i; };
  StartMoved r;
  r.p_hyd.assign(std::size_t(nx) * ny * nz, 0.0);
  r.p_hyd_w.assign(std::size_t(nx) * ny * (nz + 1), 0.0);
  if constexpr (std::is_same_v<real, float>) {  // WRF real*4: every operation in REAL, as recompute_start_domain
    constexpr float gr = 9.81f, r_d = 287.f, cp = 7.f * r_d / 2.f, cpovcv = cp / (cp - r_d), p1000mb = 100000.f,
                    t0 = 300.f;
    const float p_top = float(b.p_top);
    const float t00 = float(bp.t00), p00 = float(bp.p00), a = float(bp.a);
    auto f = [](double x) { return float(x); };
    for (int k = 0; k < nz; ++k)
      for (int j = 0; j < ny; ++j)
        for (int i = 0; i < nx; ++i) {
          const std::size_t n = idx3(i, j, k), n1 = idx3(i, j, k + 1);
          const float mu = mu1[Lmu.index(i, j, 0)], mb = f(mub[std::size_t(j) * nx + i]);
          const float ph0 = ph1[Lph.index(i, j, k)], phu = ph1[Lph.index(i, j, k + 1)];
          const float thm = t1[Lt.index(i, j, k)], albk = f(alb[n]);
          float al;
          if (hypso == 2) {
            const float pfu = f(b.c3f[k + 1]) * (mb + mu) + f(b.c4f[k + 1]) + p_top;
            const float pfd = f(b.c3f[k]) * (mb + mu) + f(b.c4f[k]) + p_top;
            const float phm = f(b.c3h[k]) * (mb + mu) + f(b.c4h[k]) + p_top;
            al = (phu - ph0 + f(phb[n1]) - f(phb[n])) / phm / libm::log(pfd / pfu) - albk;
          } else {
            const float c1 = f(b.c1h[k]);
            al = -1.f / ((c1 * mb + f(b.c2h[k])) + c1 * mu) * (albk * (c1 * mu) + f(b.rdnw[k]) * (phu - ph0));
          }
          const float p = p1000mb * libm::pow((r_d * (t0 + thm)) / (p1000mb * (al + albk)), cpovcv) - f(pb[n]);
          hal[Lal.index(i, j, k)] = al;
          hp[Lp.index(i, j, k)] = p;
          r.p_hyd[n] = double(p + f(pb[n]));
          halt[Lalt.index(i, j, k)] = al + albk;
        }
    for (int j = 0; j < ny; ++j)
      for (int i = 0; i < nx; ++i) {
        const float ht = f(ht_2d[std::size_t(j) * nx + i]);
        const float p_surf = p00 * libm::exp(-t00 / a + libm::pow((t00 / a) * (t00 / a) - 2.f * gr * ht / a / r_d, 0.5f));
        float w = hp[Lp.index(i, j, 0)] + f(b.c3f[0]) * (p_surf - p_top) + f(b.c4f[0]) + p_top;
        r.p_hyd_w[idx3(i, j, 0)] = w;
        for (int k = 1; k <= nz; ++k) {
          w = 2.f * (hp[Lp.index(i, j, k - 1)] + f(pb[idx3(i, j, k - 1)])) - w;
          r.p_hyd_w[idx3(i, j, k)] = w;
        }
      }
  } else {
    const double t00 = bp.t00, p00 = bp.p00, a = bp.a;
    for (int k = 0; k < nz; ++k)
      for (int j = 0; j < ny; ++j)
        for (int i = 0; i < nx; ++i) {
          const std::size_t n = idx3(i, j, k), n1 = idx3(i, j, k + 1);
          const double mu = double(mu1[Lmu.index(i, j, 0)]);
          const double mt = mub[std::size_t(j) * nx + i] + mu;
          const double ph0 = double(ph1[Lph.index(i, j, k)]), phu = double(ph1[Lph.index(i, j, k + 1)]);
          const double thm = double(t1[Lt.index(i, j, k)]);
          double al;
          if (hypso == 2) {
            const double pfu = double(b.c3f[k + 1]) * mt + double(b.c4f[k + 1]) + b.p_top;
            const double pfd = double(b.c3f[k]) * mt + double(b.c4f[k]) + b.p_top;
            const double phm = double(b.c3h[k]) * mt + double(b.c4h[k]) + b.p_top;
            al = (phu - ph0 + phb[n1] - phb[n]) / phm / libm::log(pfd / pfu) - alb[n];
          } else {  // start_em.F:812: (c1h mub + c2h) + c1h mu_1
            const double mb = mub[std::size_t(j) * nx + i];
            al = -1.0 / ((double(b.c1h[k]) * mb + double(b.c2h[k])) + double(b.c1h[k]) * mu) *
                 (alb[n] * (double(b.c1h[k]) * mu) + double(b.rdnw[k]) * (phu - ph0));
          }
          const double p =
              cst::p1000mb * libm::pow((cst::r_d * (cst::t0 + thm)) / (cst::p1000mb * (al + alb[n])), cst::cpovcv) - pb[n];
          hal[Lal.index(i, j, k)] = real(al);
          hp[Lp.index(i, j, k)] = real(p);
          r.p_hyd[n] = p + pb[n];
          halt[Lalt.index(i, j, k)] = real(al + alb[n]);
        }
    for (int j = 0; j < ny; ++j)
      for (int i = 0; i < nx; ++i) {
        const double ht = ht_2d[std::size_t(j) * nx + i];
        const double p_surf =
            p00 * libm::exp(-t00 / a + libm::pow((t00 / a) * (t00 / a) - 2. * cst::g * ht / a / cst::r_d, 0.5));
        double w = double(hp[Lp.index(i, j, 0)]) + double(b.c3f[0]) * (p_surf - b.p_top) + double(b.c4f[0]) + b.p_top;
        r.p_hyd_w[idx3(i, j, 0)] = w;
        for (int k = 1; k <= nz; ++k) {
          w = 2. * (double(hp[Lp.index(i, j, k - 1)]) + pb[idx3(i, j, k - 1)]) - w;
          r.p_hyd_w[idx3(i, j, k)] = w;
        }
      }
  }
  copy_to_dev(const_cast<void*>(s.t_1.base()), t1.data(), s.t_1.bytes());
  copy_to_dev(const_cast<void*>(s.ph_1.base()), ph1.data(), s.ph_1.bytes());
  copy_to_dev(const_cast<void*>(s.mu_1.base()), mu1.data(), s.mu_1.bytes());
  copy_to_dev(const_cast<void*>(s.al.base()), hal.data(), s.al.bytes());
  copy_to_dev(const_cast<void*>(s.p.base()), hp.data(), s.p.bytes());
  copy_to_dev(const_cast<void*>(s.alt.base()), halt.data(), s.alt.bytes());

  // start_em.F:1479-1507, 1669-1785, 1822-1829, 1975-2024: set_physical_bc3d / 2d over the whole patch (its = ips,
  // ite = ipe: start_em.F:163) of the fields below; config_flags%nested: open_xs / xe / ys / ye copy the edge points
  // outward into the halo (share/module_bc.F:388-427, 867-923; x, then y over the whole memory row). The base
  // state's ht, mub, phb, pb, alb, t_init got theirs in start_em_base. p, ph0 and the other fields keep their halo
  // (shifted) values. moist (1..num_moist), scalar (1..num_scalar) and tke_2: q_2's moist species, WRF scalars and
  // TKE (not the tracers, which start_em does not touch).
  {
    if (!g.flat_x() || !g.flat_y()) throw std::logic_error("start_domain_moved: a nest without specified boundaries");
    std::vector<HaloField> hf;
    for (Field3* f : {&s.u_1, &s.u_2, &s.v_1, &s.v_2, &s.w_1, &s.w_2, &s.ph_1, &s.ph_2, &s.t_1, &s.t_2})
      hf.emplace_back(*f);
    hf.emplace_back(s.mu_1);
    hf.emplace_back(s.mu_2);
    for (Field3* f : {&s.php, &s.al, &s.alt})
      if (f->layout().total > 0) hf.emplace_back(*f);
    for (int q = 0; q < s.n_scalars(); ++q)
      if ((q < s.n_moist || s.wrf_scalar(q) || q == s.P_TKE) && s.q_2[std::size_t(q)].layout().total > 0)
        hf.emplace_back(s.q_2[std::size_t(q)]);
    for (BaseField2* f : {&b.msftx, &b.msfty, &b.msfux, &b.msfuy, &b.msfvx, &b.msfvy, &b.sina, &b.cosa, &b.e, &b.f})
      if (!f->uniform() && f->layout().total > 0) hf.emplace_back(*f);
    fill_halos(hf, g);
  }
  return r;
}

}  // namespace nestmove

namespace {
#endif

}  // namespace

bool has_nests(const io::Config& root_cfg) {
  return root_cfg.get_int("domains.max_dom", 1) > 1;
}

std::vector<NestDomainSpec> parse_nest_specs(const io::Config& root_cfg) {
  const int max_dom = static_cast<int>(root_cfg.get_int("domains.max_dom", 1));
  if (max_dom < 1) throw std::runtime_error("domains.max_dom must be >= 1");

  // Mark all [domains] and [d0N] keys accessed on root_cfg (a [d0N] key reaches the domain's configuration below,
  // whose DomainRunner::start() rejects an unknown one); a [domains] key must be one of those read here
  static const char* const kDomainsKeys[] = {"max_dom", "feedback", "smooth_option", "spec_bdy_width", "blend_width",
                                             "parent_id", "i_parent_start", "j_parent_start", "parent_grid_ratio",
                                             "parent_time_step_ratio", "num_moves", "move_id", "move_interval",
                                             "move_cd_x", "move_cd_y", "vortex_following", "track_level"};
  for (const std::string& k : root_cfg.keys()) {
    if (k.rfind("domains.", 0) == 0) {
      const std::string n = k.substr(8);
      const bool dom = n.size() > 4 && n[0] == 'd' && std::isdigit(n[1]) && std::isdigit(n[2]) && n[3] == '_';
      if (!dom && std::find(std::begin(kDomainsKeys), std::end(kDomainsKeys), n) == std::end(kDomainsKeys))
        throw std::runtime_error("unknown configuration key '" + k + "'");
    }
    if (k.rfind("domains.", 0) == 0 || (k.size() >= 4 && k[0] == 'd' && std::isdigit(k[1]) && std::isdigit(k[2]) && k[3] == '.')) {
      root_cfg.mark_accessed(k);
    }
  }

  // Noah-MP with nests: stock WRF 4.8.0 -r8 aborts at the nest's start (med_nest_initial's interp_mask_field writes
  // the INTEGER cropcat, pgsxy, IRNUMSI / MI / FI through a REAL dummy: 8 bytes a point into 4-byte integers). The
  // FP64 build matches WRF with the Registry fix (interp_fcni / copy_fcni for those fields, docs/STATUS.md). Stock
  // real*4 passes them through the same REAL arguments (4 bytes: no overrun); with opt_crop = opt_irr = 0 its wrfout
  // and wrfrst equal the fixed build's, and the FP32 build matches WRF real*4 (suite cases NMPN3 / NMPN3R FP32).
  // With crops or irrigation real*4 interpolates the integers' bit patterns as REAL: not proven, refused
  if (std::is_same_v<real, float> && max_dom > 1)
    for (const std::string& k : root_cfg.keys()) {
      const bool crop_irr = (k.size() >= 9 && k.compare(k.size() - 9, 9, ".opt_crop") == 0) ||
                            (k.size() >= 8 && k.compare(k.size() - 8, 8, ".opt_irr") == 0);
      if (crop_irr && root_cfg.get_int(k, 0) != 0)
        throw std::runtime_error("nested runs with Noah-MP crops or irrigation (opt_crop / opt_irr != 0) are supported "
                                 "in FP64 only (WRF real*4 interpolates those integer fields' bits as REAL; no real*4 "
                                 "reference)");
    }
  // the proven RUC nest: 9 soil levels with the revised MM5 surface layer (RUCN3); MYJSFC / the MYJ PBL and 6 levels
  // are not proven on nests
  if (max_dom > 1 && root_cfg.get_int("phys.sf_surface_physics", 0) == 3 &&
      (root_cfg.get_int("phys.num_soil_layers", 0) != 9 || root_cfg.get_int("phys.sf_sfclay_physics", 0) != 1 ||
       root_cfg.get_int("phys.bl_pbl_physics", 0) == 2))
    throw std::runtime_error("nested runs with the RUC LSM (sf_surface_physics = 3) are supported with 9 soil levels "
                             "and sf_sfclay_physics = 1 only (not MYJSFC / the MYJ PBL or 6 levels: not proven on nests)");
  // the Pleim-Xiu LSM is proven on one domain only (no nested reference: the nest interpolation of LANDUSEF,
  // SOILCTOP / SOILCBOT, IMPERV and CANFRA and their feedback are not ported)
  if (max_dom > 1)
    for (const std::string& k : root_cfg.keys())
      if ((k == "phys.sf_surface_physics" || (k.size() > 18 && k.compare(k.size() - 18, 18, "sf_surface_physics") == 0)) &&
          root_cfg.get_int(k, 0) == 7)
        throw std::runtime_error("nested runs with the Pleim-Xiu LSM (sf_surface_physics = 7) are not supported (proven "
                                 "on one domain only)");
  // the Goddard 4-ice microphysics is proven on one domain only (its RE_*_GSFC, ACPHYS*: no nest interpolation or
  // feedback in WRF's Registry; not proven)
  // IEVA is proven on one domain only (no nested reference)
  if (max_dom > 1 && root_cfg.get_int("dyn.zadvect_implicit", 0) > 0)
    throw std::runtime_error("nested runs with dyn.zadvect_implicit = 1 (IEVA) are not supported (proven on one domain "
                             "only)");
  // the lightning diagnostics are proven on one domain only (suite cases LTN*)
  if (max_dom > 1)
    for (const std::string& k : root_cfg.keys())
      if (k.size() >= 16 && k.compare(k.size() - 16, 16, "lightning_option") == 0 && root_cfg.get_int(k, 0) != 0)
        throw std::runtime_error("nested runs with lightning_option are not supported (proven on one domain only)");
  if (max_dom > 1 && root_cfg.get_int("phys.mp_physics", 0) == 7)
    throw std::runtime_error("nested runs with the Goddard 4-ice microphysics (mp_physics = 7) are not supported "
                             "(proven on one domain only)");
  // the Ferrier-Aligo microphysics is proven with one nest (FEN3, FEN3R: RHgrd_out on domain 1 only, fer_hires_init's
  // CBFR the last initialised domain's, set at each nest opening below); with deeper or more nests WRF's order of
  // start_domain calls (a resumed run opens a nest's own nests at its first step) is not reproduced
  if (max_dom > 2 && root_cfg.get_int("phys.mp_physics", 0) == 5)
    throw std::runtime_error("nested runs with the Ferrier-Aligo microphysics (mp_physics = 5) are supported with "
                             "max_dom = 2 only (proven with one nest)");
  // the NOAA/GSL drag (gwd_opt = 3) is proven on one domain only (its static fields' nest interpolation, gwd_used = 3
  // on a nest with gwd_opt = 0: not proven)
  if (max_dom > 1)
    for (const std::string& k : root_cfg.keys())
      if ((k == "dyn.gwd_opt" || (k.size() > 7 && k.compare(k.size() - 7, 7, "gwd_opt") == 0)) &&
          root_cfg.get_int(k, 0) == 3)
        throw std::runtime_error("nested runs with the NOAA/GSL drag (gwd_opt = 3) are not supported (proven on one "
                                 "domain only)");
  // the Shin-Hong PBL (bl_pbl_physics = 11) is proven on one domain only
  if (max_dom > 1 && root_cfg.get_int("phys.bl_pbl_physics", 0) == 11)
    throw std::runtime_error("nested runs with the Shin-Hong PBL (bl_pbl_physics = 11) are not supported (proven on "
                             "one domain only)");
  const int def_feedback = static_cast<int>(root_cfg.get_int("domains.feedback", 1));
  const int def_smooth = static_cast<int>(root_cfg.get_int("domains.smooth_option", 2));  // WRF Registry default
  const int def_spec_bdy = static_cast<int>(root_cfg.get_int("domains.spec_bdy_width", 5));
  const int def_blend = static_cast<int>(root_cfg.get_int("domains.blend_width", 5));

  // WRF has one feedback, smooth_option, spec_bdy_width and blend_width for the run (one Registry entry each;
  // share/interp_fcn.F reads domain 1's: nl_get_smooth_option(1, ...), nl_get_spec_zone(1, ...)), and the files'
  // FEEDBACK / SMOOTH_OPTION attributes hold one value: a domain's own value ([d0N] / domains.d0N_) is no WRF run
  auto run_wide_check = [&](const std::string& tag, const char* name, int v, int def) {
    if (v != def)
      throw std::runtime_error(tag + ": " + name + " = " + std::to_string(v) + " differs from [domains] " + name +
                               " = " + std::to_string(def) + ": WRF has one value of " + name +
                               " for the whole run; set it in [domains]");
  };

  std::vector<NestDomainSpec> specs(max_dom);
  // WRF's REAL grid%dt of each domain (set_timekeeping.F: a nest's = its parent's grid%dt / parent_time_step_ratio)
  std::vector<real> wrf_dt(max_dom, real(0));

  for (int id = 1; id <= max_dom; ++id) {
    NestDomainSpec& sp = specs[id - 1];
    sp.dom_id = id;
    sp.tag = make_dom_tag(id);
    const std::string pfx = sp.tag + ".";
    const std::string dpfx = "domains." + sp.tag + "_";

    auto get_int_dom = [&](const std::string& name, int def_val) -> int {
      if (root_cfg.has(pfx + name)) return static_cast<int>(root_cfg.get_int(pfx + name));
      if (root_cfg.has(dpfx + name)) return static_cast<int>(root_cfg.get_int(dpfx + name));
      if (id == 2 && root_cfg.has("domains." + name)) return static_cast<int>(root_cfg.get_int("domains." + name));
      return def_val;
    };

    if (id == 1) {
      sp.parent_id = 0;
      sp.i_parent_start = 1;
      sp.j_parent_start = 1;
      sp.parent_grid_ratio = 1;
      sp.parent_time_step_ratio = 1;
      sp.feedback = def_feedback;
      sp.smooth_option = def_smooth;
      // domain 1's own values of the run-wide options (map_key below would drop or forward them): refused as a
      // nest's are
      run_wide_check(sp.tag, "feedback", get_int_dom("feedback", def_feedback), def_feedback);
      run_wide_check(sp.tag, "smooth_option", get_int_dom("smooth_option", def_smooth), def_smooth);
      run_wide_check(sp.tag, "spec_bdy_width", get_int_dom("spec_bdy_width", def_spec_bdy), def_spec_bdy);
      run_wide_check(sp.tag, "blend_width", get_int_dom("blend_width", def_blend), def_blend);
    } else {
      sp.parent_id = get_int_dom("parent_id", id - 1);
      if (sp.parent_id < 1 || sp.parent_id >= id)
        throw std::runtime_error("invalid parent_id for domain " + sp.tag);
      sp.i_parent_start = get_int_dom("i_parent_start", 1);
      sp.j_parent_start = get_int_dom("j_parent_start", 1);
      sp.parent_grid_ratio = get_int_dom("parent_grid_ratio", 1);  // Registry defaults
      sp.parent_time_step_ratio = get_int_dom("parent_time_step_ratio", 1);
      sp.feedback = get_int_dom("feedback", def_feedback);
      sp.smooth_option = get_int_dom("smooth_option", def_smooth);
      sp.spec_bdy_width = get_int_dom("spec_bdy_width", def_spec_bdy);
      sp.blend_width = get_int_dom("blend_width", def_blend);
      // one value for the run (run_wide_check above)
      run_wide_check(sp.tag, "feedback", sp.feedback, def_feedback);
      run_wide_check(sp.tag, "smooth_option", sp.smooth_option, def_smooth);
      run_wide_check(sp.tag, "spec_bdy_width", sp.spec_bdy_width, def_spec_bdy);
      run_wide_check(sp.tag, "blend_width", sp.blend_width, def_blend);
      // med_initialdata_input (inc/fine_stream_input.inc): input_input for 0, input_auxinput<N> for N; check_a_mundo
      // requires io_form_auxinput2 /= 0 for N /= 0 (the translator checks it)
      sp.fine_input_stream = get_int_dom("fine_input_stream", 0);
      // (the CPPWRF configuration's default is a file; tools/wrf2cppwrf.py writes the namelist's value, WRF's default
      // .false. included)
      for (const std::string& k : {pfx + "input_from_file", dpfx + "input_from_file"})
        if (root_cfg.has(k)) {
          sp.input_from_file = root_cfg.get_bool(k);
          break;
        }
      if (!sp.input_from_file) sp.fine_input_stream = 0;  // no input is read (mediation_integrate.F:696-730)
      if (sp.fine_input_stream != 0 && sp.fine_input_stream != 2)
        throw std::runtime_error(sp.tag + ": fine_input_stream = " + std::to_string(sp.fine_input_stream) +
                                 " is not supported (0 and 2 are ported)");
    }

    // Build per-domain io::Config
    std::string ext_cfg_path;
    if (root_cfg.has(pfx + "config")) ext_cfg_path = root_cfg.get_string(pfx + "config");
    else if (root_cfg.has(dpfx + "config")) ext_cfg_path = root_cfg.get_string(dpfx + "config");

    std::vector<std::string> ov;
    double child_dt = 0.0;
    if (id >= 2) {
      const NestDomainSpec& parent_sp = specs[sp.parent_id - 1];
      // WRF: every domain's step comes from the namelist's time_step (domain 1's) over the parent_time_step_ratios;
      // there is no fallback. A nested run takes [time] dt explicitly (domain 1 alone falls back to the wrfinput's DT,
      // which a nest's step would otherwise not see); the adaptive time step replaces it by the starting step
      if (!parent_sp.cfg.has("time.dt") && !root_cfg.get_bool("time.adaptive", false))
        throw std::runtime_error(sp.tag + ": a nested run needs [time] dt (WRF's time_step): a nest's step is its "
                                 "parent's divided by parent_time_step_ratio");
      const double parent_dt = parent_sp.cfg.get_double("time.dt", 60.0);
      child_dt = parent_dt / sp.parent_time_step_ratio;
      // WRF's REAL grid%dt: the parent's REAL grid%dt / parent_time_step_ratio (set_timekeeping.F:368), while the clock
      // steps by the exact parent's step / ratio (time.dt, time.dt_den below). time.dt rounded to real is that grid%dt
      // when the parent's dt is a real value (domain 1, a nest of domain 1, any domain of the FP64 build: time.dt is
      // the parent's double dt / ratio there); a deeper FP32 nest under a parent whose dt is not (d01 20 s, ratios 3, 3:
      // real(20 / 9) != real(real(20 / 3) / 3)) gets WRF's grid%dt as time.dt_wrf, the model's dt (Grid::dt; the
      // clock keeps time.dt, Grid::clock_dt)
      wrf_dt[id - 1] = (sp.parent_id == 1 ? real(parent_dt) : wrf_dt[sp.parent_id - 1]) / real(sp.parent_time_step_ratio);
      // (the adaptive time step: each nest's dt comes from adapt_timestep, AdaptNestScope)
      if (wrf_dt[id - 1] != real(child_dt) && !root_cfg.get_bool("time.adaptive", false)) {
        std::ostringstream oss;
        oss.precision(17);
        oss << "time.dt_wrf=" << double(wrf_dt[id - 1]);
        ov.push_back(oss.str());
      }
      const long long parent_out_iv = parent_sp.cfg.get_int("output.out_interval", 1);
      const long long parent_diag_iv = parent_sp.cfg.get_int("output.diag_interval", 10);

      ov.push_back("real.wrfinput=wrfinput_" + sp.tag);
      ov.push_back("real.nested=true");
      ov.push_back("real.grid_id=" + std::to_string(id));  // grid%id (Ferrier-Aligo's GID)
      // input_wrf.F compares them with the nest's wrfinput (I_PARENT_START, J_PARENT_START)
      ov.push_back("real.i_parent_start=" + std::to_string(sp.i_parent_start));
      ov.push_back("real.j_parent_start=" + std::to_string(sp.j_parent_start));
      ov.push_back("real.spec_bdy_width=" + std::to_string(sp.spec_bdy_width));
      // obs nudging: the domain's id (OBS_DOMAIN<id>01, nudob's INEST), nest level (fddaobs_init's levidn), ratio to its
      // parent and domain 1's obs_twindo (a nest's window when its own obs_twindo is 0); only for a nest that nudges
      const std::string obs_on = root_cfg.has(pfx + "fdda_obs_nudge_opt")    ? root_cfg.get_string(pfx + "fdda_obs_nudge_opt")
                                 : root_cfg.has(dpfx + "fdda_obs_nudge_opt") ? root_cfg.get_string(dpfx + "fdda_obs_nudge_opt")
                                 : root_cfg.has("fdda.obs_nudge_opt")         ? root_cfg.get_string("fdda.obs_nudge_opt")
                                                                              : "0";
      if (std::stoi(obs_on) != 0) {
        ov.push_back("fdda.obs_grid_id=" + std::to_string(id));
        int lev = 1;
        for (int p = sp.parent_id; p > 1; p = specs[p - 1].parent_id) ++lev;
        ov.push_back("fdda.obs_levidn=" + std::to_string(lev));
        ov.push_back("fdda.obs_parent_grid_ratio=" + std::to_string(sp.parent_grid_ratio));
        if (root_cfg.has("fdda.obs_twindo")) ov.push_back("fdda.obs_twindo_cg=" + root_cfg.get_string("fdda.obs_twindo"));
      }
      {
        std::ostringstream oss;
        oss.precision(17);
        oss << "time.dt=" << child_dt;
        ov.push_back(oss.str());
        // the clock's step: the parent's / parent_time_step_ratio exactly (set_timekeeping.F:365-367), whose
        // denominator the model reads (Model::dt_clock)
        ov.push_back("time.dt_den=" + std::to_string(parent_sp.cfg.get_int("time.dt_den", 1) * sp.parent_time_step_ratio));
      }
      // check_a_mundo: a nest's namelist dx / dy is dx(1) / dy(1) over the accumulated parent_grid_ratio
      // (get_moad_factor), whatever the namelist gives; input_wrf compares the nest's wrfinput with it
      int factor = sp.parent_grid_ratio;
      for (int p = sp.parent_id; p > 1; p = specs[p - 1].parent_id) factor *= specs[p - 1].parent_grid_ratio;
      // in the build's REAL (check_a_mundo: dx(i) = dx(1) / REAL(factor), dx(1) the namelist's REAL)
      for (const char* k : {"real.dx", "real.dy"})
        if (root_cfg.has(k)) {
          std::ostringstream oss;
          oss.precision(17);
          oss << k << "=" << double(real(root_cfg.get_wrf_real(k)) / real(factor));
          ov.push_back(oss.str());
        }
      ov.push_back("output.out_interval=" + std::to_string(parent_out_iv * sp.parent_time_step_ratio));
      ov.push_back("output.diag_interval=" + std::to_string(parent_diag_iv * sp.parent_time_step_ratio));
      // a resumed run: this domain's restart file next to the root's (wrfrst_d01_<date> -> wrfrst_d0N_<date>)
      const std::string rf = root_cfg.get_string("run.restart_file", "");
      const std::string key = "wrfrst_d01_";
      const std::size_t at = rf.rfind(key);
      if (!rf.empty()) {
        if (at == std::string::npos)
          throw std::runtime_error("nested runs resume from WRF restart files (run.restart_file = wrfrst_d01_<date>)");
        const std::string nf = rf.substr(0, at) + "wrfrst_" + sp.tag + "_" + rf.substr(at + key.size());
        // by content, not by name (a CPPWRF restart file renamed wrfrst_d0N_*: FLAG_RESTART without Times); an
        // unreadable file is left to the reader's own error
        for (const std::string& f : {rf, nf})
          if (restart_file_kind(f) == 0)
            throw std::runtime_error("nested runs resume from WRF restart files: " + f + " is not one (no FLAG_RESTART "
                                     "and Times: CPPWRF's own restart files of nested runs are not read)");
        ov.push_back("run.restart_file=" + nf);
      }
    }

    // Map shorthand keys in [d0N] or domains.d0N_* to standard Model/DomainRunner sections
    auto map_key = [&](const std::string& sub, const std::string& val) {
      // a nest's time step is its parent's / parent_time_step_ratio (set_timekeeping.F:365-368): the clock's
      // time.dt_den above and time.dt; an override of the clock's denominator or WRF's time step would advance the
      // dynamics by another step than the clock
      if (id >= 2 && (sub == "time_dt" || sub == "time_dt_wrf" || sub == "time_dt_den" || sub == "time.dt" ||
                      sub == "time.dt_wrf" || sub == "time.dt_den"))
        throw std::runtime_error(sp.tag + "." + sub + " = " + val + ": a nest's time step is its parent's / "
                                 "parent_time_step_ratio (" + sp.tag + ".dt alone is accepted when it is that value)");
      if (sub == "config" || sub == "parent_id" || sub == "i_parent_start" || sub == "j_parent_start" ||
          sub == "parent_grid_ratio" || sub == "parent_time_step_ratio" || sub == "feedback" ||
          sub == "smooth_option" || sub == "blend_width" || sub == "fine_input_stream" || sub == "corral_dist" ||
          sub == "vortex_interval" ||
          sub == "max_vortex_speed" || sub == "time_to_move") {
        return;  // corral_dist, vortex_interval, max_vortex_speed, time_to_move: moving nests (cases/nest_move.cpp)
      }
      if (sub == "input_from_file") {
        if (id == 1) throw std::runtime_error("d01.input_from_file: set real.input_from_file");
        if (!sp.input_from_file) ov.push_back("real.input_from_file=false");
        return;
      }
      if (sub == "spec_bdy_width") ov.push_back("real.spec_bdy_width=" + val);
      else if (sub == "wrfinput" || sub == "wrfbdy" || sub == "dir" || sub == "bdy_interval" || sub == "nested" ||
               sub == "e_we" || sub == "e_sn" || sub == "e_vert" || sub == "wrflowinp" || sub == "wrffdda" ||
               sub == "wrfsfdda")
        ov.push_back("real." + sub + "=" + val);
      else if (sub == "dt" && id >= 2 && std::abs(std::stod(val) - child_dt) > 1e-9 * child_dt)
        // WRF: a nest's time step is its parent's divided by parent_time_step_ratio (the namelist value is ignored)
        throw std::runtime_error(sp.tag + ".dt = " + val + " differs from the parent's dt / parent_time_step_ratio");
      else if (sub == "dt" && id >= 2)
        return;  // the same within rounding: the exact parent's dt / ratio (time.dt above) is kept
      else if (sub == "dt" || sub == "time_step_sound")
        ov.push_back("time." + sub + "=" + val);
      else if (sub == "out_interval" || sub == "diag_interval" || sub == "format" || sub == "out_dir" ||
               sub == "restart_interval" || sub == "auxhist22_interval" || sub == "auxhist23_interval")
        // auxhist22 / 23_interval: this domain's z / p_lev_diags interval (tools/wrf2cppwrf.py writes it when it
        // differs from domain 1's)
        ov.push_back("output." + (sub == "out_dir" ? std::string("dir") : sub) + "=" + val);
      else if (sub == "nx" || sub == "ny" || sub == "nz" || sub == "dx" || sub == "dy")
        ov.push_back("domain." + sub + "=" + val);
      else if (sub.rfind("phys_", 0) == 0)  // per-domain physics (WRF max_domains options: cu_physics, radt, ...)
        ov.push_back("phys." + sub.substr(5) + "=" + val);
      else if (sub.rfind("time_", 0) == 0)  // per-domain adaptive time step options ([d0N] time_target_cfl, ...)
        ov.push_back("time." + sub.substr(5) + "=" + val);
      else if (sub.rfind("fdda_", 0) == 0)  // per-domain grid nudging (&fdda max_domains options)
        ov.push_back("fdda." + sub.substr(5) + "=" + val);
      else if (sub.find('.') != std::string::npos)
        ov.push_back(sub + "=" + val);
      else
        ov.push_back("dyn." + sub + "=" + val);
    };

    for (const std::string& k : root_cfg.keys()) {
      if (k.rfind(pfx, 0) == 0) {
        map_key(k.substr(pfx.size()), root_cfg.get_string(k));
      } else if (k.rfind(dpfx, 0) == 0) {
        map_key(k.substr(dpfx.size()), root_cfg.get_string(k));
      }
    }

    // check_a_mundo's adaptive-step cudt reset tests domain 1's cu_physics on every domain (init_real_physics)
    if (id >= 2 && root_cfg.get_bool("time.adaptive", false))
      ov.push_back("real.cu_physics_d01=" + std::to_string(specs[0].cfg.get_int("phys.cu_physics", 0)));
    // the moving-nest switches reach every domain's configuration, an external one too: their verification tiers
    // (io::check_option_tiers, the files' CPPWRF_UNVERIFIED_OPTIONS)
    for (const char* k : {"domains.num_moves", "domains.vortex_following"})
      if (root_cfg.has(k)) ov.push_back(std::string(k) + "=" + root_cfg.get_string(k));
    if (!ext_cfg_path.empty()) {
      sp.cfg = io::Config::load(ext_cfg_path, ov);
    } else {
      // Serialize non-domain-specific keys from root_cfg as base INI
      std::ostringstream base_ini;
      for (const std::string& k : root_cfg.keys()) {
        // domains.num_moves and domains.vortex_following stay in every domain's configuration: their verification
        // tier (io::check_option_tiers, the files' CPPWRF_UNVERIFIED_OPTIONS)
        if (k.rfind("domains.", 0) == 0 && k != "domains.num_moves" && k != "domains.vortex_following") continue;
        if (k.size() >= 4 && k[0] == 'd' && std::isdigit(k[1]) && std::isdigit(k[2]) && k[3] == '.') continue;
        if (id >= 2 && (k == "real.wrfbdy" || k == "real.bdy_interval" || k == "real.dx" || k == "real.dy" ||
                        k == "real.e_we" || k == "real.e_sn" || k == "real.e_vert" || k == "real.wrflowinp" ||
                        k == "real.wrffdda" || k == "real.wrfsfdda" || k == "real.input_from_file"))
          continue;  // domain 1's (a nest's come from its [d0N] section)
        auto dot = k.find('.');
        if (dot != std::string::npos) {
          base_ini << "[" << k.substr(0, dot) << "]\n" << k.substr(dot + 1) << " = " << root_cfg.get_string(k) << "\n";
        }
      }
      sp.cfg = io::Config::from_string(base_ini.str(), ov);
    }
    if (max_dom > 1) sp.cfg.set("real.several_domains", "true");  // start_em's max_dom test (real_case.cpp)
    if (sp.cfg.has("real.several_domains")) sp.cfg.mark_accessed("real.several_domains");
    if (sp.fine_input_stream == 2) sp.cfg.set("real.thm_from_parent", "true");  // start_em's test of t_2 (real_case.cpp)
    if (sp.cfg.has("real.thm_from_parent")) sp.cfg.mark_accessed("real.thm_from_parent");
    // a domain's own configuration file cannot say it alone: the driver has to know before it builds the nest
    if (id >= 2 && sp.cfg.get_bool("real.input_from_file", true) != sp.input_from_file)
      throw std::runtime_error(sp.tag + ": real.input_from_file of its configuration file differs from [" + sp.tag +
                               "] input_from_file: set the latter");
    if (sp.cfg.has("output.dir")) sp.cfg.mark_accessed("output.dir");
    // run.tiles: main reads it from the root configuration (every domain in the same tiles); a domain's copy is unread
    if (sp.cfg.has("run.tiles")) sp.cfg.mark_accessed("run.tiles");
    // obs_nudge_opt is a max_domains option: a domain without observation nudging reads none of the [fdda] obs keys
    // that another domain's nudging puts into the shared configuration (WRF ignores them there too)
    if (sp.cfg.get_int("fdda.obs_nudge_opt", 0) == 0)
      for (const std::string& k : sp.cfg.keys())
        if (k.rfind("fdda.obs_", 0) == 0 || k == "fdda.max_obs" || k == "fdda.fdda_end") sp.cfg.mark_accessed(k);
    if (sp.cfg.has("real.cu_physics_d01")) sp.cfg.mark_accessed("real.cu_physics_d01");  // read by column physics only
    if (sp.cfg.has("domains.num_moves")) sp.cfg.mark_accessed("domains.num_moves");
    if (sp.cfg.has("domains.vortex_following")) sp.cfg.mark_accessed("domains.vortex_following");
  }

  // med_restart_out writes every domain when d01's restart alarm rings (restart_interval is one value); each
  // domain's own alarm (DomainRunner) rings on its own clock (restart_flag, its WRF_ALARM_SECS_TIL_NEXT_RING_51)
  auto rst_interval = [](const io::Config& c) {
    return c.get_double("restart.interval", c.get_double("output.restart_interval", 0.0));
  };
  const double rst1 = rst_interval(specs[0].cfg);
  for (const NestDomainSpec& sp : specs)
    if (rst_interval(sp.cfg) != rst1)
      throw std::runtime_error(sp.tag + ": the restart interval differs from d01's (WRF's restart_interval is one value)");

  // spectral nudging (grid_fdda = 2) in a nested run: no case runs it (its cases are domain 1 without nests); refused
  // on every domain as tools/wrf2cppwrf.py refuses it
  if (max_dom > 1)
    for (const NestDomainSpec& sp : specs)
      if (sp.cfg.get_int("fdda.grid_fdda", 0) == 2)
        throw std::runtime_error(sp.tag + ": fdda.grid_fdda = 2 (spectral nudging) with nests (domains.max_dom = " +
                                 std::to_string(max_dom) + ") is not supported by CPPWRF (domain 1 without nests only)");

  return specs;
}

void med_nest_initial(const io::Config& parent_cfg, Model& parent,
                      const NestDomainSpec& child_spec, Model& child) {
#ifndef CPPWRF_HAVE_NETCDF
  (void)parent_cfg; (void)parent; (void)child_spec; (void)child;
  throw std::runtime_error("med_nest_initial requires NetCDF support");
#else
  if (!child_spec.input_from_file) {
    // mediation_integrate.F:771-852 for a nest without an input file: no terrain blending, no adjust_tempqv and no
    // press_adj change of mu (start_em.F:893-894 needs input_from_file); med_nest_feedback, then the starts. WRF
    // feeds the nest back as interpolated, here it has been started by its build. Of the fields fed back the nest's start
    // changes W (set_w_surface), PB / ALB (from the same MUB), SH2O and XICEM (phy_init); the parent's start below sets
    // them again from U, V, HT, MUB, SMOIS, TSLB and XICE, which the nest's start leaves alone. The evidence:
    // dropin_qk_* (frozen soil; W, PB, ALB, SH2O, XICEM of both domains in the first frame) and dropin_q3c_*
    if (child_spec.feedback != 0) med_nest_feedback(parent, child, child_spec);
    recompute_start_domain(child_spec.cfg, child, nullptr);
    const tile::Use use_parent(parent.g);
    recompute_start_domain(parent_cfg, parent, nullptr);
    dev_sync();
    return;
  }
  const Grid& cg = child.g;
  const int nx = cg.nx, ny = cg.ny, nz = cg.nz;
  const int ipos = child_spec.i_parent_start;
  const int jpos = child_spec.j_parent_start;
  const int nri = child_spec.parent_grid_ratio;
  const int nrj = child_spec.parent_grid_ratio;

  // 1. med_interp_domain(parent, child): SINT-interpolate parent ht, mub, phb onto child
  BaseField2 ht_int(cg, Stagger::M, "ht_int", false), mub_int(cg, Stagger::M, "mub_int", false);
  BaseField3 phb_int(cg, Stagger::W, "phb_int", false);
  {
    const tile::Use use(cg);  // the nest's patch; the parent's fields as wholes
    const nest::WholeField<2> p_ht(parent.base->ht), p_mub(parent.base->mub);
    const nest::WholeField<3> p_phb(parent.base->phb);
    auto c_ht = nest::const_view2(p_ht);
    auto n_ht = nest::mut_view2(ht_int);
    parallel_for(Range3D{0, nx, 0, ny, 0, 1},
                 nest::KSintView2D<decltype(c_ht), decltype(n_ht)>{c_ht, n_ht, ipos, jpos, nri, nrj, false, false});

    auto c_mub = nest::const_view2(p_mub);
    auto n_mub = nest::mut_view2(mub_int);
    parallel_for(Range3D{0, nx, 0, ny, 0, 1},
                 nest::KSintView2D<decltype(c_mub), decltype(n_mub)>{c_mub, n_mub, ipos, jpos, nri, nrj, false, false});

    auto c_phb = nest::const_view3(p_phb);
    auto n_phb = nest::mut_view3(phb_int);
    parallel_for(Range3D{0, nx, 0, ny, 0, nz + 1},
                 nest::KSintView3D<decltype(c_phb), decltype(n_phb)>{c_phb, n_phb, ipos, jpos, nri, nrj, false, false});
  }

  // 2. The nest's input as WRF's med_initialdata_input leaves it: wrfinput_d0N read, then start_domain(nest) (input
  // from file, not a restart: start_em recomputes the base state mub, phb, pb, t_init and alb from the file's terrain,
  // start_em.F 590-650), as the child's own start did. HT is the file's; mub_save (adjust_tempqv's old mub) and the
  // mub / phb blend_terrain blends are the recomputed ones, not the file's MUB / PHB (equal only when real.exe ran in
  // the same precision)
  const std::string dir = child_spec.cfg.get_string("real.dir");
  const std::string wi = dir + "/" + child_spec.cfg.get_string("real.wrfinput", "wrfinput_" + child_spec.tag);
  // a decomposed run reads the worker's patch and halo of the 3-D variables
  const io_netcdf::WrfInputData d = io_netcdf::read_wrfinput(wi, [](int fnx, int fny) {
    if (!tile::tiled()) return io_netcdf::Window{};
    const tile::PatchBox w = tile::input_window(fnx, fny);
    return io_netcdf::Window{w.i0, w.i1, w.j0, w.j1};
  });

  auto cl = [](int a, int lo, int hi) { return a < lo ? lo : (a > hi ? hi : a); };
  auto m2 = [&](const std::vector<double>& v) {
    return [&v, nx, ny, cl](int i, int j, int) { return v[std::size_t(cl(j, 0, ny - 1)) * nx + cl(i, 0, nx - 1)]; };
  };

  BaseField2 ht_fine(cg, Stagger::M, "ht_fine", false), save_mub(cg, Stagger::M, "save_mub", false);
  ht_fine.fill_host_halo(m2(d.hgt));
  {
    std::vector<real> h;
    child.base->mub.download(h);
    copy_to_dev(save_mub.data() - save_mub.layout().offset, h.data(), h.size() * sizeof(real));
  }
  child.base->ht.fill_host_halo(m2(d.hgt));

  // p: kept from the child's own start (WRF: med_initialdata_input runs start_domain(nest) after reading
  // wrfinput, which recomputes p from theta_m and al before adjust_tempqv)
  child.st->w_2.fill_host([](int, int, int) { return 0.0; });
  child.st->w_1.fill_host([](int, int, int) { return 0.0; });

  // 2b. fine_input_stream = 2 (share/mediation_wrfmain.F:73-75, inc/fine_stream_input.inc: input_auxinput2 on the
  // nest's wrfinput): only the Registry i2 fields are read (the terrain, map factors, land-use, soil and surface
  // fields, the vertical coordinate's C1H ... C4F and the base-state parameters); the ones the model holds from the
  // file but stream 2 does not read keep med_interp_domain's values (mediation_integrate.F:685: interp_fcn of the
  // parent's u_2, v_2, w_2, ph_2, t_2, mu_2, the moist / scalar / tracer arrays and T2, Q2, TH2, PSFC, U10, V10,
  // WATER_DEPTH). The base state (PHB, MUB, PB, ALB, T_INIT) is start_em's from the nest's own HGT either way
  // (start_em.F:569-654, input_from_file). Then med_initialdata_input's start_domain(nest) (press_adj .FALSE.) gives
  // al and p of that state, which adjust_tempqv reads, and mub_save = its mub (mediation_integrate.F:735-742). The
  // history fields the model does not carry: WrfHistory::fine_input_stream2. A resumed run reads its restart files
  // instead (WRF reads no input then), as with stream 0.
  if (child_spec.fine_input_stream == 2 && child_spec.cfg.get_string("run.restart_file", "").empty()) {
    if (tile::tiled())
      throw std::runtime_error(child_spec.tag + ": fine_input_stream = 2 in a decomposed run (run.tiles, MPI ranks) "
                               "is not supported");
    if (child.suite == nullptr || parent.suite == nullptr)
      throw std::runtime_error(child_spec.tag + ": fine_input_stream = 2 needs column physics on both domains (proven "
                               "with the P4 physics)");
    // the Registry i0 (not i2) scalars of a microphysics with number concentrations (Thompson's qni / qnr, Morrison,
    // WDM, NSSL, P3 ...): taken from the parent's interpolation on a stream-2 nest, which no case proves
    for (int s = 0; s < child.st->n_scalars(); ++s) {
      const std::string& qn = child.st->q_names[std::size_t(s)];
      if (s != child.st->P_TKE && qn != "qv" && qn != "qc" && qn != "qr" && qn != "qi" && qn != "qs" && qn != "qg" &&
          qn != "qh")
        throw std::runtime_error(child_spec.tag + ": fine_input_stream = 2 with the scalar " + qn + " (a microphysics "
                                 "with number concentrations, or another scalar) is not supported (not proven on a "
                                 "nest initialised from input stream 2)");
    }
    if (const phys::driver::PhysicsSuite* su = child.suite.get()) {
      const auto& o = su->options();
      const dyn::PhysicsCoupling* pc = child.rk->physics();
      const int mp = pc ? pc->params().mp_physics : 0;
      std::string bad;
      if (o.sf_urban_physics != 0) bad = "sf_urban_physics = " + std::to_string(o.sf_urban_physics);
      else if (o.sf_lake_physics != 0) bad = "sf_lake_physics = " + std::to_string(o.sf_lake_physics);
      else if (o.sf_surface_physics != 0 && o.sf_surface_physics != 1 && o.sf_surface_physics != 2)
        bad = "sf_surface_physics = " + std::to_string(o.sf_surface_physics);
      else if (o.bl_pbl_physics == 5 || o.bl_pbl_physics == 6)
        bad = "bl_pbl_physics = " + std::to_string(o.bl_pbl_physics);
      else if (mp == 28 || mp == 38)
        bad = "mp_physics = " + std::to_string(mp);
      if (!bad.empty())
        throw std::runtime_error(child_spec.tag + ": fine_input_stream = 2 with " + bad + " is not supported (its "
                                 "stream-0-only input fields or its state's initialisation are not proven on a nest "
                                 "initialised from input stream 2)");
    }
    // init_domain_constants: a nest's rdx = 1./dx, rdy = 1./dy (nest_init_utils.F:19-20); stream 2 (Registry i2)
    // does not read RDX / RDY, which the model took from the nest's wrfinput
    // (BaseState's 1.0 / dx when the file has none)
    auto inv_ok = [](double r, double d) { return r == double(real(1) / real(d)) || r == 1.0 / d; };
    if (!inv_ok(child.base->rdx, cg.dx) || !inv_ok(child.base->rdy, cg.dy))
      throw std::runtime_error(child_spec.tag + ": fine_input_stream = 2 with a wrfinput whose RDX / RDY are not 1/dx, "
                               "1/dy of the domain (wrf.exe takes 1/dx there) is not supported");
    const tile::Use use(cg);
    dyn::State &ps = *parent.st, &cs = *child.st;
    fis_sint(ps.u_2, cs.u_2, cg, child_spec, true, false);
    fis_sint(ps.v_2, cs.v_2, cg, child_spec, false, true);
    fis_sint(ps.w_2, cs.w_2, cg, child_spec, false, false);
    fis_sint(ps.ph_2, cs.ph_2, cg, child_spec, false, false);
    fis_sint(ps.t_2, cs.t_2, cg, child_spec, false, false);
    fis_sint(ps.mu_2, cs.mu_2, cg, child_spec, false, false);
    for (const auto& [pq, cq] : nest_scalar_pairs(ps, cs))  // TKE (tke_2: no input stream, no interpolation) aside
      fis_sint(ps.q_2[std::size_t(pq)], cs.q_2[std::size_t(cq)], cg, child_spec, false, false);
    if (child.suite) {
      phys::driver::PhysicsSuite &psu = *parent.suite, &csu = *child.suite;
      for (auto [pf, cf] : {std::pair{&psu.t2, &csu.t2}, {&psu.q2, &csu.q2}, {&psu.th2, &csu.th2},
                            {&psu.psfc, &csu.psfc}, {&psu.u10, &csu.u10}, {&psu.v10, &csu.v10},
                            {&psu.water_depth, &csu.water_depth}})
        fis_sint(*pf, *cf, cg, child_spec, false, false);
      const int sfclay = csu.options().sf_sfclay_physics;
      if (sfclay == 2 || sfclay == 4) {  // phy_init (myjsfcinit, qnsesfcinit): u10e = u10, v10e = v10
        csu.u10e.copy_from(csu.u10);
        csu.v10e.copy_from(csu.v10);
      }
    }
    // med_initialdata_input's start_domain(nest): start_em's base state from HGT, t_1 / ph_1 / mu_1, al, p
    recompute_start_domain(child_spec.cfg, child, nullptr);
    std::vector<real> hm;
    child.base->mub.download(hm);
    const Layout& Lm = child.base->mub.layout();
    save_mub.fill_host_halo([&](int i, int j, int) { return hm[Lm.index(i, j, 0)]; });
  }

  // 3. blend_terrain(ht, mub, phb) when the nest's input says save_topo_from_real = 1 (Registry i02: read from
  // wrfinput_d0N; 0 when the variable is missing; real.exe writes 1, wrf.exe 0)
  int save_topo_from_real = 0;
  {
    int nc = 0, v = 0;
    if (nc_open(wi.c_str(), NC_NOWRITE, &nc) == NC_NOERR) {
      if (nc_inq_varid(nc, "SAVE_TOPO_FROM_REAL", &v) == NC_NOERR) nc_get_var_int(nc, v, &save_topo_from_real);
      nc_close(nc);
    }
  }
  const tile::Use use_child(cg);
  if (save_topo_from_real == 1) {
    nest::blend_terrain_field2(ht_int, child.base->ht, nx, ny, child_spec.spec_bdy_width, child_spec.blend_width);
    nest::blend_terrain_field2(mub_int, child.base->mub, nx, ny, child_spec.spec_bdy_width, child_spec.blend_width);
    nest::blend_terrain_field3(phb_int, child.base->phb, nx, ny, nz + 1, child_spec.spec_bdy_width,
                               child_spec.blend_width);
  }

  // 3a. the moist / scalar species the nest's input does not hold: med_interp_domain gave the nest the parent's
  // (inc/nest_interpdown_interp.inc: moist and scalar, interp_fcn, before the input is read; mediation_integrate.F:685),
  // and reading a variable the file lacks leaves the array as it is (ext_ncd_read_field returns before it touches the
  // field). The child's own start took 0 for them (real_case.cpp), which is the value without a parent. Stream 2 reads
  // none of them (2b); mp_physics 28's aerosols: 3b
  if (child_spec.fine_input_stream != 2) {
    const tile::Use use(cg);
    int nc = -1;
    if (nc_open(wi.c_str(), NC_NOWRITE, &nc) != NC_NOERR)
      throw std::runtime_error(child_spec.tag + ": cannot open " + wi);
    dyn::State &ps = *parent.st, &cs = *child.st;
    for (const auto& [pq, cq] : nest_scalar_pairs(ps, cs)) {
      const std::string name = wrfinput_scalar_name(cs.q_names[std::size_t(cq)]);
      int v = 0;
      if (name.empty() || cq == cs.P_QV || cq == cs.P_QNWFA || cq == cs.P_QNIFA || cq == cs.P_QNBCA ||
          nc_inq_varid(nc, name.c_str(), &v) == NC_NOERR)
        continue;
      const nest::WholeField<3> P(ps.q_2[std::size_t(pq)]);
      auto& nq = cs.q_2[std::size_t(cq)];
      std::vector<real> own;
      if (cq == cs.P_QNN) nq.download(own);
      auto c = nest::const_view3(P);
      auto n = nest::mut_view3(nq);
      parallel_for(Range3D{0, nx, 0, ny, 0, nz},
                   nest::KSintView3D<decltype(c), decltype(n)>{c, n, ipos, jpos, nri, nrj, false, false});
      if (cq == cs.P_QNN) {
        // start_em (start_em.F:1802-1810): a QNCCN whose MAXVAL over the domain is below 1 becomes ccn_conc, which the
        // child's own start set
        std::vector<real> h;
        nq.download(h);
        const Layout& L = nq.layout();
        double mx = -1.0;
        for (int k = 0; k < nz; ++k)
          for (int j = L.j0(); j < L.j1(); ++j)
            for (int i = L.i0(); i < L.i1(); ++i) mx = std::max(mx, double(h[L.index(i, j, k)]));
        if (tile::max(mx) < 1.0) copy_to_dev(nq.data() - L.offset, own.data(), nq.bytes());
      }
      nest::exchange_field(nq);
    }
    nc_close(nc);
  }

  // 3b. aerosol-aware Thompson (mp_physics 28): med_interp_domain gives the nest the parent's QNWFA, QNIFA, QNBCA
  // (scalars, Registry i0rhusdf: interp_fcn) and QNWFA2D / QNIFA2D (i01rhdu: interp_fcn); the nest's input then
  // replaces the variables wrfinput_d0N holds, and the nest's thompson_init (start_domain) keeps nonzero aerosols
  // (MAXVAL(nwfa) >= eps) or, all below eps, makes its own profile. The child's own init (init_real_aerosols) made
  // its profiles from its input as that start_domain does: the variables missing from wrfinput_d0N come from the
  // parent instead
  // (a run of zero steps, run.run_time = 0, builds no time integration: child.rk / parent.rk are null)
  if (dyn::PhysicsCoupling* cpc = child.rk ? child.rk->physics() : nullptr; cpc && cpc->params().mp_physics == 28) {
    dyn::PhysicsCoupling* ppc = parent.rk ? parent.rk->physics() : nullptr;
    if (!ppc || ppc->params().mp_physics != 28)
      throw std::runtime_error(child_spec.tag + ": mp_physics = 28 on a nest needs it on the parent");
    int nc = -1;
    const bool open = nc_open(wi.c_str(), NC_NOWRITE, &nc) == NC_NOERR;
    auto in_file = [&](const char* name) {
      int v = 0;
      return open && nc_inq_varid(nc, name, &v) == NC_NOERR;
    };
    const tile::Use use(cg);
    for (auto [pq, cq, name] : {std::tuple{parent.st->P_QNWFA, child.st->P_QNWFA, "QNWFA"},
                                std::tuple{parent.st->P_QNIFA, child.st->P_QNIFA, "QNIFA"},
                                std::tuple{parent.st->P_QNBCA, child.st->P_QNBCA, "QNBCA"}}) {
      if (pq < 0 || cq < 0 || in_file(name)) continue;
      const nest::WholeField<3> P(parent.st->q_2[std::size_t(pq)]);
      auto c = nest::const_view3(P);
      auto n = nest::mut_view3(child.st->q_2[std::size_t(cq)]);
      parallel_for(Range3D{0, nx, 0, ny, 0, nz},
                   nest::KSintView3D<decltype(c), decltype(n)>{c, n, ipos, jpos, nri, nrj, false, false});
      nest::exchange_field(child.st->q_2[std::size_t(cq)]);
    }
    // QNWFA2D / QNIFA2D: med_initialdata_input reads the file's, then its start_domain(nest) runs thompson_init on the
    // nest's input state. A QNWFA all below eps there (the file's: real.exe's aer_init_opt = 0 writes zeros) gives
    // the nest its own profile and QNWFA2D its emission, as the child's own init (init_real_aerosols on the same
    // input) did: the child's QNWFA2D then stays, whatever the file or the parent hold. Otherwise QNWFA2D is the
    // file's if present (the child's init may have put the emission of its own profile there), else the parent's;
    // thompson_init leaves QNIFA2D alone, so it is the file's (the child's) if present, else the parent's
    const bool nest_profile = in_file("QNWFA") && cpc->nwfa_profile;
    for (auto [pf, cf, name] : {std::tuple{&ppc->qnwfa2d, &cpc->qnwfa2d, "QNWFA2D"},
                                std::tuple{&ppc->qnifa2d, &cpc->qnifa2d, "QNIFA2D"}}) {
      const bool wfa = cf == &cpc->qnwfa2d;
      if ((in_file(name) || (wfa && nest_profile)) && tile::tiled())
        throw std::runtime_error(child_spec.tag + ": mp_physics = 28 with " + name + " or QNWFA in the nest's input "
                                 "is not supported in a decomposed run");
      if (wfa && nest_profile) continue;
      if (in_file(name)) {
        if (!wfa) continue;
        std::vector<double> v(std::size_t(nx) * ny, 0.0);
        int id = 0;
        nc_inq_varid(nc, name, &id);
        nc_get_var_double(nc, id, v.data());
        cf->fill_host([&v, nx](int i, int j, int) { return v[std::size_t(j) * nx + i]; });
        continue;
      }
      const nest::WholeField<2> P(*pf);
      auto c = nest::const_view2(P);
      auto n = nest::mut_view2(*cf);
      parallel_for(Range3D{0, nx, 0, ny, 0, 1},
                   nest::KSintView2D<decltype(c), decltype(n)>{c, n, ipos, jpos, nri, nrj, false, false});
      nest::exchange_field(*cf);
    }
    if (open) nc_close(nc);
  }

  // 3c. the lake model: med_interp_domain gives the nest the parent's lake state (Registry i012rhd
  // interp_mask_water_field with LU_INDEX and ISLAKE). With LAKEFLAG = 1 inputs no LU_INDEX is ISLAKE (real.exe moves
  // the lakes to LAKEMASK), so every nest point takes the parent's value at the coarse point equal to or below / left
  // of it. The nest's lakeini (start_domain, not a restart) then sets its lake points and the defval fields; at the
  // other points SAVEDTKE12D, T_GRND2D, WATSAT3D, CSOL3D, TKMG3D, TKDRY3D, TKSATU3D, ZI3D and H2OSOI_VOL3D keep the
  // parent's values. The child's own init ran lakeini already (init_lake keeps those fields off the lakes), so they
  // are set here at the nest's non-lake points
  if (child.suite && child.suite->lake_) {
    if (!parent.suite || !parent.suite->lake_)
      throw std::runtime_error(child_spec.tag + ": sf_lake_physics = 1 on a nest needs it on the parent");
    if (tile::tiled())
      throw std::runtime_error(child_spec.tag + ": the lake model on a nest is not supported in a decomposed run");
    {  // the interp_mask_water_field branches with nest points of category ISLAKE are not proven
      int nc = -1, v = 0, islake = -1;
      std::vector<double> lu(std::size_t(nx) * ny, 0.0);
      bool has = false;
      if (nc_open(wi.c_str(), NC_NOWRITE, &nc) == NC_NOERR) {
        if (nc_get_att_int(nc, NC_GLOBAL, "ISLAKE", &islake) == NC_NOERR && nc_inq_varid(nc, "LU_INDEX", &v) == NC_NOERR)
          has = nc_get_var_double(nc, v, lu.data()) == NC_NOERR;
        nc_close(nc);
      }
      if (!has)
        throw std::runtime_error(child_spec.tag + ": the lake model on a nest needs LU_INDEX and ISLAKE in " + wi);
      for (double x : lu)
        if (std::lround(x) == islake)
          throw std::runtime_error(child_spec.tag + ": the lake model on a nest with LU_INDEX = ISLAKE points is not "
                                   "supported (interp_mask_water_field's lake branches are not proven)");
    }
    const phys::driver::PhysicsSuite::LakeFields& pl = *parent.suite->lake_;
    phys::driver::PhysicsSuite::LakeFields& cl_ = *child.suite->lake_;
    std::vector<real> mask;
    child.suite->lakemask.download(mask);
    const Layout& LM = child.suite->lakemask.layout();
    // WRF's coarse point of nest point n (1-based) for the ratio r and the nest's start pos (1-based); 0-based here
    auto coarse = [](int n0, int r, int pos) {
      const int n = n0 + 1;
      return ((r % 2 == 0) ? (n + r / 2 - 1) / r : (n + (r - 1) / 2) / r) + pos - 2;
    };
    auto copy = [&](const auto& pf, auto& cf) {
      std::vector<real> ph, ch;
      pf.download(ph);
      cf.download(ch);
      const Layout& PL = pf.layout();
      const Layout& CL = cf.layout();
      const int nk = std::max(1, CL.nz);
      for (int j = CL.j0(); j < CL.j1(); ++j)
        for (int i = CL.i0(); i < CL.i1(); ++i) {
          if (mask[LM.index(i, j, 0)] == real(1)) continue;  // lakeini's lake point
          const int ci = coarse(i, nri, ipos), cj = coarse(j, nrj, jpos);
          for (int k = 0; k < nk; ++k) ch[CL.index(i, j, k)] = ph[PL.index(ci, cj, k)];
        }
      copy_to_dev(cf.data() - CL.offset, ch.data(), cf.bytes());
    };
    copy(pl.savedtke12d, cl_.savedtke12d);
    copy(pl.t_grnd2d, cl_.t_grnd2d);
    copy(pl.watsat3d, cl_.watsat3d);
    copy(pl.csol3d, cl_.csol3d);
    copy(pl.tkmg3d, cl_.tkmg3d);
    copy(pl.tkdry3d, cl_.tkdry3d);
    copy(pl.tksatu3d, cl_.tksatu3d);
    copy(pl.zi3d, cl_.zi3d);
    copy(pl.h2osoi_vol3d, cl_.h2osoi_vol3d);
  }

  // 3d. Noah-MP: med_interp_domain gives the nest the parent's ZSNSOXY (Registry i02rhd interp_mask_field with
  // LU_INDEX and ISWATER, share/interp_fcn.F:4075); the nest's NoahmpSnowInit (start_domain) then sets the slots from
  // its top snow layer down and leaves the ones above it (NoahmpSnowInitMod.F90:108-111; TSNO, SNICE and SNLIQ it
  // zeroes). The child's own init left those slots as they were (zero): they take the parent's interpolated values
  // here. The parent's LU_INDEX is its IVGTYP (NINT(LU_INDEX); Noah-MP refuses NLCD40; the one place they part, the
  // parent's lakeini making a lake point with XICE > 0.5 and LU_INDEX /= ISWATER water, is refused on nested runs by
  // phy_init_after_feedback, which runs on the parent too, before any step); the nest's is not yet its
  // input's but med_interp_domain's (interp_fcnm_lu, earlier in the list): the parent's at the coarse cell holding
  // the nest point (checked against WRF -r8 at the 31 mixed land / water points of NMPSN). ZSNSO is on the input
  // stream (Registry zsnsoxy i02rhd): when the nest's wrfinput has it (real.exe and cppwrf-real write it with
  // sf_surface_physics = 4), med_initialdata_input's input_input reads it over med_interp_domain's values
  // (mediation_integrate.F:685, 723), and the child's own init took the file's values already (NMPSZ)
  bool zsnso_in_input = false;
  if (child.suite && child.suite->options().sf_surface_physics == 4) {
    int nc = -1, v = 0;
    if (nc_open(wi.c_str(), NC_NOWRITE, &nc) != NC_NOERR)
      throw std::runtime_error(child_spec.tag + ": cannot open " + wi);
    zsnso_in_input = nc_inq_varid(nc, "ZSNSO", &v) == NC_NOERR;
    nc_close(nc);
  }
  if (child.suite && child.suite->options().sf_surface_physics == 4) {
    if (!parent.suite || parent.suite->options().sf_surface_physics != 4)
      throw std::runtime_error(child_spec.tag + ": Noah-MP on a nest needs it on the parent");
    if (tile::tiled())
      throw std::runtime_error(child_spec.tag + ": Noah-MP on a nest is not supported in a decomposed run");
  }
  if (child.suite && child.suite->options().sf_surface_physics == 4 && !zsnso_in_input) {
    phys::driver::PhysicsSuite& cs = *child.suite;
    phys::driver::PhysicsSuite& ps = *parent.suite;
    std::vector<real> pz, cz;
    std::vector<int> plu, cisn;
    ps.zsnsoxy.download(pz);
    cs.zsnsoxy.download(cz);
    ps.ivgtyp.download(plu);
    cs.isnowxy.download(cisn);
    const Layout& PZ = ps.zsnsoxy.layout();
    const Layout& CZ = cs.zsnsoxy.layout();
    const Layout& PI = ps.ivgtyp.layout();
    const Layout& CI = cs.isnowxy.layout();
    const int iswater = cs.options().iswater;
    const int nsnow = phys::noahmp::kMaxSnowLayers;
    for (int j = CZ.j0(); j < CZ.j1(); ++j)
      for (int i = CZ.i0(); i < CZ.i1(); ++i) {
        const int top = nsnow + cisn[CI.index(i, j, 0)];  // the first slot NoahmpSnowInit sets
        if (top <= 0) continue;
        // interp_mask_field's coarse point (ci, cj) and weights, WRF's 1-based ni = i + 1, nj = j + 1
        const int ni = i + 1, nj = j + 1;
        const int ci = (nri % 2 == 0 ? (ni + nri / 2 - 1) / nri : (ni + (nri - 1) / 2) / nri) + ipos - 1;
        const int cj = (nrj % 2 == 0 ? (nj + nrj / 2 - 1) / nrj : (nj + (nrj - 1) / 2) / nrj) + jpos - 1;
        const real dx = nri % 2 == 0 ? (real((ni + (nri - 1) / 2) % nri) + real(0.5)) / real(nri)
                                     : real((ni + (nri - 1) / 2) % nri) / real(nri);
        const real dy = nrj % 2 == 0 ? (real((nj + (nrj - 1) / 2) % nrj) + real(0.5)) / real(nrj)
                                     : real((nj + (nrj - 1) / 2) % nrj) / real(nrj);
        auto lu = [&](int a, int b) { return plu[PI.index(a - 1, b - 1, 0)]; };
        auto c = [&](int a, int b, int k) { return pz[PZ.index(a - 1, b - 1, k)]; };
        const bool w00 = lu(ci, cj) == iswater, w10 = lu(ci + 1, cj) == iswater, w01 = lu(ci, cj + 1) == iswater,
                   w11 = lu(ci + 1, cj + 1) == iswater;
        const bool all_same = (w00 && w10 && w01 && w11) || (!w00 && !w10 && !w01 && !w11);
        const bool water = lu(ipos + (ni - 1) / nri, jpos + (nj - 1) / nrj) == iswater;
        for (int k = 0; k < top; ++k) {
          real v;
          if (all_same) {
            v = (real(1.) - dx) * ((real(1.) - dy) * c(ci, cj, k) + dy * c(ci, cj + 1, k)) +
                dx * ((real(1.) - dy) * c(ci + 1, cj, k) + dy * c(ci + 1, cj + 1, k));
          } else {
            int n = 0;
            real sum = 0;
            for (auto [a, b, w] : {std::tuple{ci, cj, w00}, std::tuple{ci + 1, cj, w10}, std::tuple{ci, cj + 1, w01},
                                   std::tuple{ci + 1, cj + 1, w11}})
              if (w == water) {
                ++n;
                sum = sum + c(a, b, k);
              }
            v = sum / real(n);
          }
          cz[CZ.index(i, j, k)] = v;
        }
      }
    copy_to_dev(cs.zsnsoxy.data() - CZ.offset, cz.data(), cs.zsnsoxy.bytes());
  }

  // 4. adjust_tempqv on child t_2 and qv
  const int use_theta_m = child.st->P_QV >= 0 ? 1 : 0;
  if (child.st->P_QV >= 0) {
    nest::adjust_tempqv_fields(child.base->mub, save_mub, child.base->c3h, child.base->c4h, child.base->p_top,
                               child.st->t_2, child.st->p, child.st->q_2[child.st->P_QV], use_theta_m, nx, ny, nz);
  }

  // 5. If feedback != 0, med_nest_feedback(parent, child) runs BEFORE start_domain(child) and start_domain(parent)
  if (child_spec.feedback != 0) {
    med_nest_feedback(parent, child, child_spec);
  }

  // 6. start_domain(child) with press_adj = true; start_em's terrain part on the blended terrain (topo_wind)
  recompute_start_domain(child_spec.cfg, child, &ht_fine);
  phy_init_topo(child_spec.cfg, child);

  // 7. start_domain(parent) with press_adj = false
  {
    const tile::Use use_parent(parent.g);
    recompute_start_domain(parent_cfg, parent, nullptr);
  }
  dev_sync();
#endif
}

namespace {
// u, v, w, ph, t and the scalars of a domain, batched (one launch per direction for 8 fields; the same values as
// filling them one by one)
void fill_state_halos(dyn::State& st, const Grid& g) {
  std::vector<Field3*> fs{&st.u_2, &st.v_2, &st.w_2, &st.ph_2, &st.t_2};
  for (int s = 0; s < st.n_scalars(); ++s) fs.push_back(&st.q_2[s]);
  fill_halos(fs, g);
}
}  // namespace

void med_nest_force(Model& parent, Model& child, const NestDomainSpec& child_spec) {
  const Grid& pg = parent.g;
  const Grid& cg = child.g;
  const int ipos = child_spec.i_parent_start;
  const int jpos = child_spec.j_parent_start;
  const int nri = child_spec.parent_grid_ratio;
  const int nrj = child_spec.parent_grid_ratio;
  const double cdt = double(real(pg.dt));  // bdy_interp's REAL cdt (rdt = 1.D0 / cdt): the parent's dt as real

  // A decomposed run (nest/nest_whole.hpp): each domain's kernels run on its own patch (tile::Use). Of the boundary
  // slabs (whole edges on every worker) a worker computes the entries of the nest's points it holds (its patch and
  // halo: the boundary kernels read the entries of a point's neighbours), from the nest's own field, whose halo is
  // exchanged first, and from the box of the parent's field under those points (the 5 x 5 stencil included).
  const int cdom = cg.dom, cnx = cg.nx, cny = cg.ny;
  const std::function<tile::PatchBox(int)> pbox = [=](int t) {
    const tile::PatchBox c = tile::patch(cdom, t);
    const int h = Grid::halo;
    const int i0 = std::max(0, c.i0 - h), i1 = std::min(cnx + 1, c.i1 + h + 1);
    const int j0 = std::max(0, c.j0 - h), j1 = std::min(cny + 1, c.j1 + h + 1);
    return tile::PatchBox{(ipos - 1) + i0 / nri - 3, (ipos - 1) + (i1 + nri) / nri + 4, (jpos - 1) + j0 / nrj - 3,
                          (jpos - 1) + (j1 + nrj) / nrj + 4};
  };
  // 1. Couple parent in-place
  {
    const tile::Use use(pg);
    // mu_2's halo is left as the dycore's halo schedule had it (WRF's uncouple reads it at ids/jds); the points of
    // it that another worker owns are that worker's values, as in a run with one patch (the staggered couplings
    // average mu_2 across the patch's edge)
    nest::exchange_field(parent.st->mu_2);
    nest::couple_or_uncouple_state(pg, *parent.st, *parent.base, true);
    fill_state_halos(*parent.st, pg);
  }

  // 2. Couple child in-place
  {
    const tile::Use use(cg);
    nest::exchange_field(child.st->mu_2);
    nest::couple_or_uncouple_state(cg, *child.st, *child.base, true);
  }

  // 3. Interpolate parent -> child LateralBC slabs (bdy_interp1 / KBdySlabView3D / KBdySlabView2D)
  dyn::LateralBC& lbc = *child.bc;
  {
    const tile::Whole whole;
    auto force3 = [&](dyn::LateralBC::Var v, const Field3& pf, const Field3& cf) {
      nest::exchange_field(cf);
      const nest::WholeField<3> P(pf, pbox);
      nest::force_nest_bdy_field3(lbc, v, P, cf, cg.nx, cg.ny, ipos, jpos, nri, nrj, cdt);
    };
    force3(dyn::LateralBC::U, parent.st->u_2, child.st->u_2);
    force3(dyn::LateralBC::V, parent.st->v_2, child.st->v_2);
    force3(dyn::LateralBC::W, parent.st->w_2, child.st->w_2);
    force3(dyn::LateralBC::PH, parent.st->ph_2, child.st->ph_2);
    force3(dyn::LateralBC::T, parent.st->t_2, child.st->t_2);
    {
      const nest::WholeField<2> P(parent.st->mu_2, pbox);  // the nest's mu_2: exchanged before the coupling
      nest::force_nest_bdy_field2(lbc, dyn::LateralBC::MU, P, child.st->mu_2, cg.nx, cg.ny, ipos, jpos, nri, nrj, cdt);
    }
    // Registry: tke has no f (force) flag - the nest keeps flow-dependent boundaries for it (solve_em)
    for (const auto& [ps, cs] : nest_scalar_pairs(*parent.st, *child.st)) {
      nest::exchange_field(child.st->q_2[cs]);
      const nest::WholeField<3> P(parent.st->q_2[ps], pbox);
      nest::force_nest_bdy_scalar_field3(lbc, cs, P, child.st->q_2[cs], cg.nx, cg.ny, cg.nz, ipos, jpos, nri, nrj, cdt);
    }
  }
  lbc.dtbc = 0.0;

  // topo_shading: HT_SHAD_B* = the nest's HT_SHAD (bdy_interp1 stores nfld; the parent's value only enters the
  // tendency, which spec_bdyfield does not use); the nest's toposhad then keeps them at its boundary
  if (child.suite && child.suite->topo_) {
    const tile::Use use(cg);
    child.suite->topo_nested = true;
    child.suite->topo_shading_force();
  }

  // o3rad (Registry rdf=(p2c)): the child's whole field from the parent's, which only domain 1 computes
  if (parent.suite && child.suite && parent.suite->radiation() && child.suite->radiation()) {
    {
      const tile::Use use(pg);
      fill_halo(parent.suite->o3rad, pg);
    }
    const tile::Use use(cg);
    const nest::WholeField<3> p_o3(parent.suite->o3rad, pbox);
    auto c_o3 = nest::const_view3(p_o3);
    auto n_o3 = nest::mut_view3(child.suite->o3rad);
    parallel_for(Range3D{0, cg.nx, 0, cg.ny, 0, cg.nz},
                 nest::KSintView3D<decltype(c_o3), decltype(n_o3)>{c_o3, n_o3, ipos, jpos, nri, nrj, false, false});
    nest::exchange_field(child.suite->o3rad);
  }

  // 4. Uncouple child and parent in-place (preserving exact reciprocal-multiply roundoff)
  {
    const tile::Use use(cg);
    nest::couple_or_uncouple_state(cg, *child.st, *child.base, false);
  }
  {
    const tile::Use use(pg);
    nest::couple_or_uncouple_state(pg, *parent.st, *parent.base, false);
  }
  {
    const tile::Use use(cg);
    fill_state_halos(*child.st, cg);
  }
  const tile::Use use(pg);
  fill_state_halos(*parent.st, pg);
}

void med_nest_feedback(Model& parent, const Model& child, const NestDomainSpec& child_spec,
                       nest::FeedbackScratch* scratch) {
  const Grid& pg = parent.g;
  const Grid& cg = child.g;
  const int n_nx = cg.nx, n_ny = cg.ny, n_nz = cg.nz;
  const int ipos = child_spec.i_parent_start;
  const int jpos = child_spec.j_parent_start;
  const int nri = child_spec.parent_grid_ratio;
  const int nrj = child_spec.parent_grid_ratio;
  const int sm = child_spec.smooth_option;

  // a decomposed run: the parent's patch; of each nest field the box over that patch (nest/nest_whole.hpp): the
  // nest's points inside the parent's cells of the patch and two cells around it
  const tile::Use use(pg);
  const int pdom = pg.dom;
  const std::function<tile::PatchBox(int)> cbox = [=](int t) {
    const tile::PatchBox p = tile::patch(pdom, t);
    return tile::PatchBox{(p.i0 - (ipos - 1) - 2) * nri, (p.i1 - (ipos - 1) + 2) * nri, (p.j0 - (jpos - 1) - 2) * nrj,
                          (p.j1 - (jpos - 1) + 2) * nrj};
  };
  auto W3 = [&](const auto& f) { return nest::WholeField<3>(f, cbox); };
  auto W2 = [&](const auto& f) { return nest::WholeField<2>(f, cbox); };
  // Note: WRF med_feedback_domain operates directly on UNCOUPLED fields (no couple_or_uncouple_em call)
  nest::feedback_field3(pg, parent.st->u_2, W3(child.st->u_2), n_nx, n_ny, n_nz, ipos, jpos, nri, nrj, true, false, sm, 1, scratch);
  nest::feedback_field3(pg, parent.st->v_2, W3(child.st->v_2), n_nx, n_ny, n_nz, ipos, jpos, nri, nrj, false, true, sm, 1, scratch);
  nest::feedback_field3(pg, parent.st->w_2, W3(child.st->w_2), n_nx, n_ny, n_nz + 1, ipos, jpos, nri, nrj, false, false, sm, 1, scratch);
  nest::feedback_field3(pg, parent.st->ph_2, W3(child.st->ph_2), n_nx, n_ny, n_nz + 1, ipos, jpos, nri, nrj, false, false, sm, 1, scratch);
  nest::feedback_field3(pg, parent.st->t_2, W3(child.st->t_2), n_nx, n_ny, n_nz, ipos, jpos, nri, nrj, false, false, sm, 1, scratch);
  nest::feedback_field2(pg, parent.st->mu_2, W2(child.st->mu_2), n_nx, n_ny, ipos, jpos, nri, nrj, sm, 1, scratch);

  for (const auto& [ps, cs] : nest_scalar_pairs(*parent.st, *child.st))  // tke is not fed back (Registry: no u flag)
    nest::feedback_field3(pg, parent.st->q_2[ps], W3(child.st->q_2[cs]), n_nx, n_ny, n_nz, ipos, jpos, nri, nrj, false, false, sm, 1, scratch);

  // P3's TH_OLD / QV_OLD (Registry rusd: copy_fcn feedback, then smoothed like the state; WrfHistory::feedback_physics
  // leaves them to this function)
  if (parent.rk && child.rk && parent.rk->physics() && child.rk->physics() && parent.rk->physics()->p3() &&
      child.rk->physics()->p3()) {
    dyn::PhysicsCoupling& ppc = *parent.rk->physics();
    const dyn::PhysicsCoupling& cpc = *child.rk->physics();
    nest::feedback_field3(pg, ppc.th_old, W3(cpc.th_old), n_nx, n_ny, n_nz, ipos, jpos, nri, nrj, false, false, sm, 1, scratch);
    nest::feedback_field3(pg, ppc.qv_old, W3(cpc.qv_old), n_nx, n_ny, n_nz, ipos, jpos, nri, nrj, false, false, sm, 1, scratch);
  }

  // Base-state fields fed back in inc/nest_feedbackup_interp.inc; inc/nest_feedbackup_smooth.inc smooths them
  // and ht as well (map factors, f, e, sina, cosa are fed back without smoothing)
  nest::feedback_field3(pg, parent.base->phb, W3(child.base->phb), n_nx, n_ny, n_nz + 1, ipos, jpos, nri, nrj, false, false, sm, 1, scratch);
  nest::feedback_field2(pg, parent.base->mub, W2(child.base->mub), n_nx, n_ny, ipos, jpos, nri, nrj, sm, 1, scratch);
  nest::feedback_field3(pg, parent.base->alb, W3(child.base->alb), n_nx, n_ny, n_nz, ipos, jpos, nri, nrj, false, false, sm, 1, scratch);
  nest::feedback_field3(pg, parent.base->pb, W3(child.base->pb), n_nx, n_ny, n_nz, ipos, jpos, nri, nrj, false, false, sm, 1, scratch);
  nest::feedback_field2(pg, parent.base->ht, W2(child.base->ht), n_nx, n_ny, ipos, jpos, nri, nrj, sm, 1, scratch);

  if (parent.base->mapped && child.base->mapped) {
    nest::feedback_field2_fcnm(parent.base->msftx, W2(child.base->msftx), n_nx, n_ny, ipos, jpos, nri, nrj, false, false);
    nest::feedback_field2_fcnm(parent.base->msfty, W2(child.base->msfty), n_nx, n_ny, ipos, jpos, nri, nrj, false, false);
    nest::feedback_field2_fcnm(parent.base->msfux, W2(child.base->msfux), n_nx, n_ny, ipos, jpos, nri, nrj, true, false);
    nest::feedback_field2_fcnm(parent.base->msfuy, W2(child.base->msfuy), n_nx, n_ny, ipos, jpos, nri, nrj, true, false);
    nest::feedback_field2_fcnm(parent.base->msfvx, W2(child.base->msfvx), n_nx, n_ny, ipos, jpos, nri, nrj, false, true);
    nest::feedback_field2_fcnm(parent.base->msfvx_inv, W2(child.base->msfvx_inv), n_nx, n_ny, ipos, jpos, nri, nrj, false, true);
    nest::feedback_field2_fcnm(parent.base->msfvy, W2(child.base->msfvy), n_nx, n_ny, ipos, jpos, nri, nrj, false, true);
    nest::feedback_field2_fcnm(parent.base->f, W2(child.base->f), n_nx, n_ny, ipos, jpos, nri, nrj, false, false);
    nest::feedback_field2_fcnm(parent.base->e, W2(child.base->e), n_nx, n_ny, ipos, jpos, nri, nrj, false, false);
    nest::feedback_field2_fcnm(parent.base->sina, W2(child.base->sina), n_nx, n_ny, ipos, jpos, nri, nrj, false, false);
    nest::feedback_field2_fcnm(parent.base->cosa, W2(child.base->cosa), n_nx, n_ny, ipos, jpos, nri, nrj, false, false);
  }

  // update_after_feedback_em: only a DM halo exchange in WRF (no-op on one task): the parent's halos
  // keep their values (the dycore refreshes them on WRF's schedule)
}

int run_nested(const io::Config& root_cfg, const std::string& out_dir) {
  // A decomposed run: a domain's launches are clipped to the worker's patch of that domain (tile::Use); tiles run
  // the host code one at a time (tile::Serial), released for the time steps. First, before any other host code: the
  // tiles' threads enter here at once and share root_cfg and the process's host state.
  tile::Serial serial;
  // &stoch: the patterns of domain 1 interpolated to the nests (Registry p2c) are not ported
  if (wants_stoch(root_cfg))
    throw std::runtime_error("stochastic physics (&stoch) with nests is not supported");
  std::vector<NestDomainSpec> specs = parse_nest_specs(root_cfg);
  const int max_dom = static_cast<int>(specs.size());
  // use_adaptive_time_step with nests: each nest's step from its parent's (adaptation_domain = 1, adapt_timestep's
  // CEILING branch), proven on two domains with two-way feedback (suite cases ADN3, ADN3B, ADN3R). Not ported:
  // adaptation_domain > 1 (the parent's step from the nest's, adapt_step_using_child); not proven: more than two
  // domains, one-way nests, a decomposed run (tiles, MPI ranks)
  const bool adaptive = root_cfg.get_bool("time.adaptive", false);
  for (const NestDomainSpec& sp : specs)
    if (sp.cfg.get_bool("time.adaptive", false) != adaptive)
      throw std::runtime_error(sp.tag + ": time.adaptive differs from domain 1's (WRF's use_adaptive_time_step is one "
                               "value for every domain)");
  if (adaptive) {
    if (root_cfg.has("time.adaptation_domain") && root_cfg.get_int("time.adaptation_domain") != 1)
      throw std::runtime_error("time.adaptation_domain = " + root_cfg.get_string("time.adaptation_domain") +
                               " (the parent's step from the nest's, adapt_step_using_child) is not supported: "
                               "adaptation_domain = 1 only");
    if (max_dom > 2)
      throw std::runtime_error("time.adaptive (use_adaptive_time_step) with more than two domains is not supported "
                               "(proven on two domains)");
    for (const NestDomainSpec& sp : specs)
      if (sp.parent_id > 0 && sp.feedback == 0)
        throw std::runtime_error(sp.tag + ": time.adaptive (use_adaptive_time_step) with a one-way nest (feedback = 0) "
                                 "is not supported (proven with two-way feedback)");
    if (tile::tiled() || tile::options(root_cfg.get_string("run.tiles", "1")).on())
      throw std::runtime_error("time.adaptive (use_adaptive_time_step) with nests in a decomposed run (run.tiles, MPI "
                               "ranks) is not supported");
  }
  // a nest started from input stream 2 (fine_input_stream = 2) is proven with the P4 physics at a fixed time step on
  // two domains with two-way feedback (FIS3, FIS3R); with the adaptive time step, the Ferrier-Aligo microphysics or the
  // ocean mixed layer it is not (no case), nor are the branches of the stream-2 start that P4 does not reach: a third
  // domain (a nest from stream 2 or under one), a one-way nest (WRF's start_domain(parent) after the nest's start),
  // the MYJ / QNSE surface layers (u10e / v10e from the interpolated U10 / V10), land surface models other than Noah
  // (P4's), cumulus other than Kain-Fritsch (P4's), km_opt 2 / 3; microphysics with number concentrations are refused
  // when the nest is built (its scalar list). A resumed run reads its restart files instead (WRF reads no input then),
  // as with stream 0.
  for (const NestDomainSpec& sp : specs) {
    if (sp.fine_input_stream != 2 || !sp.cfg.get_string("run.restart_file", "").empty()) continue;
    std::string bad;
    const long sfclay = sp.cfg.get_int("phys.sf_sfclay_physics", 0), lsm = sp.cfg.get_int("phys.sf_surface_physics", 0);
    const long cu = sp.cfg.get_int("phys.cu_physics", 0), km = sp.cfg.get_int("dyn.km_opt", 1);
    if (adaptive) bad = "the adaptive time step (time.adaptive, use_adaptive_time_step)";
    else if (sp.cfg.get_int("phys.mp_physics", 0) == 5 || root_cfg.get_int("phys.mp_physics", 0) == 5)
      bad = "the Ferrier-Aligo microphysics (mp_physics = 5)";
    else if (sp.cfg.get_int("phys.sf_ocean_physics", 0) != 0 || root_cfg.get_int("phys.sf_ocean_physics", 0) != 0)
      bad = "the ocean mixed layer (sf_ocean_physics = 1)";
    else if (max_dom > 2) bad = "more than two domains (max_dom = " + std::to_string(max_dom) + ")";
    else if (sp.feedback == 0) bad = "a one-way nest (feedback = 0)";
    else if (sfclay == 2 || sfclay == 4) bad = "sf_sfclay_physics = " + std::to_string(sfclay) + " (MYJ / QNSE)";
    else if (lsm != 2) bad = "sf_surface_physics = " + std::to_string(lsm) + " (Noah, 2, only)";
    else if (cu != 1) bad = "cu_physics = " + std::to_string(cu) + " (Kain-Fritsch, 1, only)";
    else if (km == 2 || km == 3) bad = "km_opt = " + std::to_string(km);
    if (!bad.empty())
      throw std::runtime_error(sp.tag + ": fine_input_stream = 2 with " + bad + " is not supported (not proven on a "
                               "nest initialised from input stream 2)");
  }
  if (root_cfg.get_string("run.restart_file", "").empty()) {
    // input_wrf.F:1043-1058: an input without a valid HYPSOMETRIC_OPT sets hypsometric_opt = 1 in every domain's
    // configuration. Domain 1's is read before any nest starts; a nest's own would change it in the domains that are
    // already started: a hold (the reference that lifts it: QHN, tests/verify/refs/parent_input6_refs.txt)
    for (NestDomainSpec& sp : specs) {
      const std::string f = sp.cfg.get_string("real.dir", "") + "/" + sp.cfg.get_string("real.wrfinput", "wrfinput_" + sp.tag);
      if (!sp.cfg.has("real.dir") || (sp.dom_id != 1 && !sp.input_from_file) || input_has_hypsometric_opt(f)) continue;
      if (sp.dom_id == 1) {
        for (NestDomainSpec& o : specs) o.cfg.set("dyn.hypsometric_opt", "1");
      } else if (sp.cfg.get_int("dyn.hypsometric_opt", 2) != 1) {
        throw std::runtime_error(f + " has no valid HYPSOMETRIC_OPT attribute while wrfinput_d01 has one: wrf.exe then "
                                 "changes hypsometric_opt to 1 in the running domains, which is not supported (not "
                                 "compared with WRF). Make every wrfinput with the same real.exe, or set hypsometric_opt = 1");
      }
    }
  }
  // moving nests with prescribed moves (WRF built with -DMOVE_NESTS, cases/nest_move.hpp)
  nestmove::Moves moves = nestmove::parse_moves(root_cfg, max_dom);
  // a hold: domain 1 with input_from_file = .false. and moving nests (the reference: QMV, parent_input5_refs.txt)
  if (moves.any() && !root_cfg.get_bool("real.input_from_file", true))
    throw std::runtime_error("domain 1 with input_from_file = .false. (also WRF's default of a missing entry) and moving nests is "
                             "not supported (not compared with WRF): set input_from_file = .true. for domain 1");
  // a nest without an input file (input_from_file = .false.): a chain of up to three domains, one task, a fixed time
  // step, the P4 family's physics; the rest needs fields or an order of the start that write_parent_input does not give
  bool from_parent_run = false, ratios_not_3 = false;
  for (const NestDomainSpec& sp : specs) ratios_not_3 = ratios_not_3 || (sp.dom_id != 1 && sp.parent_grid_ratio != 3);
#if defined(CPPWRF_USE_GPU)
  constexpr bool gpu_build = true;
#else
  constexpr bool gpu_build = false;
#endif
  // domain 1 with input_from_file = .false.: three domains are compared with WSM6 only, tiles not at all
  if (!root_cfg.get_bool("real.input_from_file", true) &&
      ((max_dom > 2 && specs[0].cfg.get_int("phys.mp_physics", 0) != 6) || tile::tiled() ||
       tile::options(root_cfg.get_string("run.tiles", "1")).on())) {
    specs[0].cfg.set("real.parent_input_physics", "other");
    specs[0].cfg.mark_accessed("real.parent_input_physics");
  }
  for (NestDomainSpec& sp : specs) {
    if (sp.input_from_file) continue;
    from_parent_run = true;
    const io::Config& c = sp.cfg;
    auto on = [&](const char* k) { return c.get_int(k, 0) != 0 || specs[0].cfg.get_int(k, 0) != 0; };
    const long mp = c.get_int("phys.mp_physics", 0), sfclay = c.get_int("phys.sf_sfclay_physics", 0);
    // cumulus and PBL of the nest as well as domain 1's: the first of the two outside the list is named
    const long lsm = c.get_int("phys.sf_surface_physics", 0), cu1 = specs[0].cfg.get_int("phys.cu_physics", 0);
    const long pbl1 = specs[0].cfg.get_int("phys.bl_pbl_physics", 0);
    const long cu = cu1 != 0 && cu1 != 1 ? cu1 : c.get_int("phys.cu_physics", 0);
    const long pbl = pbl1 != 1 ? pbl1 : c.get_int("phys.bl_pbl_physics", 0);  // the nest's: YSU or none
    std::string bad;
    int siblings = 0;
    for (const NestDomainSpec& o : specs) siblings += o.parent_id == sp.parent_id;
    // holds, no WRF run compared: two nests of one parent (WRF interpolates the second from the parent the first has
    // changed; the reference: QSB, tests/verify/refs/parent_input5_refs.txt), more than three domains
    if (siblings > 1) bad = "another nest of the same parent";
    else if (max_dom > 3) bad = "more than three domains (max_dom = " + std::to_string(max_dom) + ")";
    else if (moves.any()) bad = "moving nests";
    else if (adaptive) bad = "the adaptive time step (time.adaptive, use_adaptive_time_step)";
    else if (tile::tiled() || tile::options(root_cfg.get_string("run.tiles", "1")).on())
      bad = "a decomposed run (run.tiles, MPI ranks)";
    else if (mp != 0 && mp != 1 && mp != 2 && mp != 3 && mp != 4 && mp != 6) bad = "mp_physics = " + std::to_string(mp);
    else if (sfclay != 1) bad = "sf_sfclay_physics = " + std::to_string(sfclay);
    else if (lsm != 2) bad = "sf_surface_physics = " + std::to_string(lsm) + " (Noah, 2, only)";
    else if (pbl1 != 1 || (pbl != 0 && pbl != 1))
      bad = "bl_pbl_physics = " + std::to_string(pbl) + " (YSU, 1, on domain 1; 1 or 0 on the nest)";
    else if (cu != 0 && cu != 1) bad = "cu_physics = " + std::to_string(cu) + " (Kain-Fritsch, 1, or none)";
    else if (c.get_int("dyn.km_opt", 1) == 2 || c.get_int("dyn.km_opt", 1) == 3) bad = "km_opt = 2 / 3";
    else if (c.get_bool("phys.usemonalb", false)) bad = "usemonalb = .true.";
    else if (!c.get_bool("phys.rdmaxalb", true)) bad = "rdmaxalb = .false.";
    for (const char* k : {"phys.sf_urban_physics", "phys.sf_lake_physics", "phys.sf_ocean_physics", "phys.sst_update",
                          "phys.sst_skin", "phys.fractional_seaice", "phys.tmn_update", "phys.topo_wind",
                          "phys.slope_rad", "phys.topo_shading", "phys.lightning_option", "dyn.gwd_opt",
                          "fdda.grid_fdda", "fdda.obs_nudge_opt", "fdda.grid_sfdda", "dfi.opt"})
      if (bad.empty() && on(k)) bad = k;
    if (!bad.empty())
      throw std::runtime_error(sp.tag + ": input_from_file = .false. (a nest without wrfinput_" + sp.tag + ") with " +
                               bad + " is not supported (not compared with WRF); make wrfinput_" + sp.tag +
                               " with real.exe and set input_from_file = .true. for it (a missing entry is .false.)");
    // accepted, not compared with WRF on such a nest: the tier row of data/option_tiers.txt
    const io::Config& c0 = specs[0].cfg;
    if (mp != 6 || c.get_int("phys.ra_lw_physics", 0) != 4 || c.get_int("phys.ra_sw_physics", 0) != 4 ||
        c.get_int("dyn.hypsometric_opt", 2) != 2 || (sp.feedback != 0 && sp.smooth_option != 2) ||
        c.get_int("diags.p_lev_diags", 0) != 0 || c.get_int("diags.z_lev_diags", 0) != 0 ||
        c0.get_int("diags.p_lev_diags", 0) != 0 || c0.get_int("diags.z_lev_diags", 0) != 0 ||
        !c.get_string("output.tslist", "").empty() || !c0.get_string("output.tslist", "").empty() ||
        // no cumulus scheme at all (compared: 1 / 1 and 1 / 0); three domains one-way or at other ratios than 3, 3; resumed
        // at another ratio than 3; any GPU build (its cases are registered, none has run)
        cu1 == 0 || (max_dom == 3 && (sp.feedback == 0 || ratios_not_3)) ||
        (sp.parent_grid_ratio != 3 && !root_cfg.get_string("run.restart_file", "").empty()) || gpu_build) {
      sp.cfg.set("real.parent_input_physics", "other");
      sp.cfg.mark_accessed("real.parent_input_physics");
    }
    for (const char* k : {"real.e_we", "real.e_sn"})
      if (!c.has(k))
        throw std::runtime_error(sp.tag + ": input_from_file = .false. needs [" + sp.tag + "] " + std::string(k).substr(5));
    // the file write_parent_input makes, as a path from real.dir (every reader of the nest's input opens real.dir / it)
    const std::filesystem::path f = std::filesystem::path(out_dir) / sp.tag / ("parent_input_" + sp.tag + ".nc");
    sp.cfg.set("real.wrfinput", std::filesystem::relative(f, sp.cfg.get_string("real.dir")).string());
  }
  for (NestDomainSpec& sp : specs) input_from_restart(sp.cfg, out_dir + "/" + sp.tag, sp.tag);
  // verification tiers (io/option_tiers.hpp) of every domain's options, before any domain is built
  if (root_cfg.has("cppwrf.allow_unverified")) root_cfg.mark_accessed("cppwrf.allow_unverified");
  for (const NestDomainSpec& sp : specs) io::check_option_tiers(sp.cfg, sp.tag + ": ");
  for (const NestDomainSpec& sp : specs) {
    // Lin, WDM5 / WDM6, the aerosol-aware Thompson, Noah-MP, P3, NSSL and RUC on nests: FP64 against WRF -r8 / -r8d8
    // (LINN3, D6N3, D5N3, TAN3, NMPN3, P3N3, NSN3, RUCN3), FP32 against WRF real*4 (the same cases' FP32 ones)
    // the lake model: proven with the same lake options on every domain (lakeini on the parent after the feedback),
    // FP64 against WRF -r8 (LKN3, LKN3R, LKN3M), FP32 against WRF real*4 (the same cases' FP32 ones, with Noah); the
    // lake on some domains only, other per-domain lake options and in FP32 the lake over another LSM are not proven
    {
      const io::Config& c0 = specs[0].cfg;
      const bool lake = sp.cfg.get_int("phys.sf_lake_physics", 0) != 0 || c0.get_int("phys.sf_lake_physics", 0) != 0;
      if (lake && std::is_same_v<real, float> && sp.cfg.get_int("phys.sf_surface_physics", 0) != 2)
        throw std::runtime_error(sp.tag + ": the lake model (sf_lake_physics = 1) with nests is supported in FP32 with "
                                 "the Noah LSM (sf_surface_physics = 2) only");
      if (lake && (sp.cfg.get_int("phys.sf_lake_physics", 0) != c0.get_int("phys.sf_lake_physics", 0) ||
                   sp.cfg.get_int("phys.use_lakedepth", 1) != c0.get_int("phys.use_lakedepth", 1) ||
                   sp.cfg.get_wrf_real("phys.lakedepth_default", 50.) != c0.get_wrf_real("phys.lakedepth_default", 50.) ||
                   sp.cfg.get_wrf_real("phys.lake_min_elev", 5.) != c0.get_wrf_real("phys.lake_min_elev", 5.)))
        throw std::runtime_error(sp.tag + ": the lake options (sf_lake_physics, use_lakedepth, lakedepth_default, "
                                 "lake_min_elev) with nests are supported the same on every domain only");
    }
    // the ocean mixed layer (sf_ocean_physics = 1) on nests: omlinit with oml_hml0 > 0 sets every field on the nest
    // and again on the parent after the initial feedback (phy_init), the run feeds TML, T0ML, HML, H0ML, HUML, HVML,
    // TMOML back (copy_fcnm); proven in FP64 against WRF -r8 with the option on every domain. oml_hml0 <= 0 (HML from
    // H0ML, which med_interp_domain gives the nest with interp_mask_field) is not ported on nests
    {
      const io::Config& c0 = specs[0].cfg;
      const long oc = sp.cfg.get_int("phys.sf_ocean_physics", 0), oc0 = c0.get_int("phys.sf_ocean_physics", 0);
      if (oc != 0 || oc0 != 0) {
        // the 3-D PWP ocean on nests (the OM_* fields interpolated to the nest, c2f_interp, and fed back): not ported
        if (oc == 2 || oc0 == 2)
          throw std::runtime_error(sp.tag + ": sf_ocean_physics = 2 (the 3-D PWP ocean) with nests is not supported");
        if (oc != oc0)
          throw std::runtime_error(sp.tag + ": sf_ocean_physics with nests is supported the same on every domain only");
        // the Ferrier-Aligo microphysics on nests is proven without the ocean mixed layer (FEN3, FEN3R) and the ocean
        // mixed layer on nests with the P4 physics (OMLN3): together they are not
        if (sp.cfg.get_int("phys.mp_physics", 0) == 5 || c0.get_int("phys.mp_physics", 0) == 5)
          throw std::runtime_error(sp.tag + ": sf_ocean_physics = 1 with nests and the Ferrier-Aligo microphysics "
                                   "(mp_physics = 5) is not supported (not proven)");
        if (sp.cfg.get_wrf_real("phys.oml_hml0", 50.) <= 0.)
          throw std::runtime_error(sp.tag + ": sf_ocean_physics = 1 with nests is supported with oml_hml0 > 0 only");
        if (std::is_same_v<real, float>)
          throw std::runtime_error(sp.tag + ": sf_ocean_physics = 1 with nests is supported in FP64 only (no real*4 "
                                   "reference)");
      }
    }
    // the single-layer UCM on nests: proven with the old URBPARM.TBL classes, FP64 against WRF -r8 and FP32 against
    // WRF real*4 (suite case UCN3); the LCZ classes are not (the nest's FRC_URB2D is the parent cell's, interp_fcnm,
    // which urban_var_init keeps where nonzero)
    if (sp.cfg.get_int("phys.sf_urban_physics", 0) != 0 && sp.cfg.get_int("phys.use_wudapt_lcz", 0) != 0)
      throw std::runtime_error(sp.tag + ": phys.sf_urban_physics with nests is supported without use_wudapt_lcz "
                               "only");
    // BEP and BEP+BEM on nests (the nest's BEP state, TSK_RURAL and the feedback) are not proven
    if (sp.cfg.get_int("phys.sf_urban_physics", 0) >= 2)
      throw std::runtime_error(sp.tag + ": phys.sf_urban_physics = 2 (BEP) or 3 (BEP+BEM) with nests is not "
                               "supported");
    // terrain options on nests: proven in FP64 with the same values on every domain (suite cases TWN3, TW2N3, SRN3,
    // TSN3: start_em's arrays on the nest's blended and the parent's fed-back terrain, toposhad's nested branches)
    {
      const io::Config& c0 = specs[0].cfg;
      bool any = false, same = true;
      for (const char* k : {"phys.topo_wind", "phys.slope_rad", "phys.topo_shading"}) {
        any = any || sp.cfg.get_int(k, 0) != 0 || c0.get_int(k, 0) != 0;
        same = same && sp.cfg.get_int(k, 0) == c0.get_int(k, 0);
      }
      same = same && sp.cfg.get_wrf_real("phys.shadlen", 25000.) == c0.get_wrf_real("phys.shadlen", 25000.);
      if (any && std::is_same_v<real, float>)
        throw std::runtime_error(sp.tag + ": phys.topo_wind / slope_rad / topo_shading with nests are supported in "
                                 "FP64 only (no real*4 reference)");
      if (any && !same)
        throw std::runtime_error(sp.tag + ": phys.topo_wind / slope_rad / topo_shading / shadlen with nests are "
                                 "supported the same on every domain only");
    }
  }
  // physics options WRF has once for the run (one Registry entry: model_config_rec%x(1) on every domain) and the
  // directory WRF reads its tables from once (the run directory: phys.table_dir, phys.rrtmg_tables): a domain's own
  // value ([d0N] phys_<key>, which tools/wrf2cppwrf.py never writes for them) that differs from domain 1's is no WRF
  // run. The configurations' entries (not marked read: a key no scheme of the domain reads stays an unread key)
  {
    static const char* const kRunWidePhys[] = {
        "aer_angexp_opt", "aer_aod550_opt", "aer_asy_opt", "aer_ssa_opt", "aer_type", "bl_mynn_cloudmix",
        "bl_mynn_edmf", "bl_mynn_edmf_mom", "bl_mynn_ess", "bl_mynn_mixlength", "cugd_avedx", "ghg_input", "icloud",
        "icloud_bl", "ifsnow", "isfflx", "kfeta_trigger", "mfshconv", "morr_rimed_ice", "omdt", "opt_btr", "opt_crs",
        "opt_frz", "opt_gla", "opt_inf", "opt_pedo", "opt_rsf", "opt_scf", "opt_sfc", "opt_snf", "opt_soil", "opt_stc",
        "opt_thcnd", "opt_tksno", "pxlsm_smois_init", "sf_mynn_sfcflux_water", "swrad_scat", "use_lakedepth",
        "use_mp_re", "ysu_topdown_pblmix", "table_dir", "rrtmg_tables"};
    // one spelling of a value: numbers by value (1, 1.0, 1d0), logicals by value (true, .true., T), words in lower case
    auto norm = [](std::string v) {
      v = trim(v);
      if (v.size() >= 2 && (v.front() == '\'' || v.front() == '"') && v.back() == v.front()) v = trim(v.substr(1, v.size() - 2));
      std::string l = to_lower(v);
      if (l == "true" || l == ".true." || l == "t" || l == ".t." || l == "yes") return std::string("logical:t");
      if (l == "false" || l == ".false." || l == "f" || l == ".f." || l == "no") return std::string("logical:f");
      std::string e = l;
      for (char& c : e)
        if (c == 'd') c = 'e';
      char* end = nullptr;
      const double d = std::strtod(e.c_str(), &end);
      if (!e.empty() && end == e.c_str() + e.size()) {
        std::ostringstream o;
        o.precision(17);
        o << d;
        return "number:" + o.str();
      }
      return "word:" + l;
    };
    const auto& e1 = specs[0].cfg.entries();
    for (const NestDomainSpec& sp : specs) {
      if (sp.dom_id == 1) continue;
      const auto& ed = sp.cfg.entries();
      for (const char* k : kRunWidePhys) {
        const std::string key = std::string("phys.") + k;
        const auto i1 = e1.find(key), id = ed.find(key);
        const bool h1 = i1 != e1.end(), hd = id != ed.end();
        if (!h1 && !hd) continue;
        if (h1 && hd && norm(i1->second) == norm(id->second)) continue;
        if (h1 && hd && (std::string(k) == "table_dir" || std::string(k) == "rrtmg_tables")) {  // the same directory
          std::error_code ec1, ec2;
          const auto c1 = std::filesystem::weakly_canonical(trim(i1->second), ec1);
          const auto cd = std::filesystem::weakly_canonical(trim(id->second), ec2);
          if (!ec1 && !ec2 && c1 == cd) continue;
        }
        throw std::runtime_error(sp.tag + ": " + key + " = " + (hd ? id->second : std::string("(unset)")) +
                                 " differs from d01's " + (h1 ? i1->second : std::string("(unset)")) + ": WRF has one " +
                                 k + " for the whole run; set it in [phys]");
      }
    }
  }
  // module_configure.F / module_check_a_mundo.F: every domain runs one mp_physics (WRF takes the innermost
  // domain's), sf_surface_physics, sf_sfclay_physics, ra_lw_physics and ra_sw_physics; a nest's cu_physics and
  // bl_pbl_physics are domain 1's or 0. The nest functions pair the
  // fields of the same packages on both domains (nest_scalar_pairs, WrfHistory::feedback_physics).
  for (const NestDomainSpec& sp : specs) {
    const io::Config& c1 = specs[0].cfg;
    // sf_urban_physics: check_a_mundo (module_check_a_mundo.F:1063-1077) resets every domain to the innermost's
    for (const char* k : {"phys.mp_physics", "phys.sf_surface_physics", "phys.sf_sfclay_physics", "phys.ra_lw_physics",
                          "phys.ra_sw_physics", "phys.sf_urban_physics"})
      if (sp.cfg.get_int(k, 0) != c1.get_int(k, 0))
        throw std::runtime_error(sp.tag + ": " + k + " = " + std::to_string(sp.cfg.get_int(k, 0)) + " differs from d01's " +
                                 std::to_string(c1.get_int(k, 0)) + " (WRF runs one value on every domain)");
    const long cu = sp.cfg.get_int("phys.cu_physics", 0);
    if (cu != 0 && cu != c1.get_int("phys.cu_physics", 0))
      throw std::runtime_error(sp.tag + ": phys.cu_physics must be d01's or 0 (check_a_mundo)");
    // bl_pbl_physics: d01's or 0 (check_a_mundo, module_check_a_mundo.F:897-910); a domain with 0 is an LES domain
    // under a PBL parent (WRF's test/em_real/namelist.input.pbl-les): its vertical mixing is diff_opt / km_opt's
    // (vertical_diffusion_2 with diff_opt 2), no PBL tendencies; no PBL field crosses the nest boundary (Registry:
    // RUBLTEN ... PBLH, TKE_PBL, EL_PBL have no nest flags), the packaged ones exist on the PBL domains only
    const long bl = sp.cfg.get_int("phys.bl_pbl_physics", 0), bl1 = c1.get_int("phys.bl_pbl_physics", 0);
    if (bl != bl1 && bl != 0)
      throw std::runtime_error(sp.tag + ": phys.bl_pbl_physics = " + std::to_string(bl) + " differs from d01's " +
                               std::to_string(bl1) + " (check_a_mundo: d01's or 0)");
    if (bl == 0 && (bl1 == 5 || bl1 == 16))  // module_check_a_mundo.F:407-431 (fatal)
      throw std::runtime_error(sp.tag + ": phys.bl_pbl_physics = 0 under d01's bl_pbl_physics = " + std::to_string(bl1) +
                               ": WRF stops (LES PBL on fine grid does not work with a CG PBL with packaged scalars)");
    // the surface layers that read TKE_PBL on a domain without PBL (Registry.EM_COMMON packages): MYJSFC's package
    // myjsfcscheme allocates TKE_PBL itself (no PBL scheme computes it on that domain: not proven), QNSESFC's
    // qnsesfcscheme allocates U10E / V10E only (module_surface_driver.F passes the unallocated TKE_PBL to QNSESFC)
    if (bl == 0 && bl1 != 0 && sp.cfg.get_int("phys.sf_sfclay_physics", 0) == 2)
      throw std::runtime_error(sp.tag + ": phys.bl_pbl_physics = 0 with sf_sfclay_physics = 2 (MYJSFC) is not supported "
                               "(MYJSFC reads TKE_PBL, which no PBL scheme computes on this domain: not proven)");
    if (bl == 0 && bl1 != 0 && sp.cfg.get_int("phys.sf_sfclay_physics", 0) == 4)
      throw std::runtime_error(sp.tag + ": phys.bl_pbl_physics = 0 with sf_sfclay_physics = 4 (QNSESFC) is not supported "
                               "(WRF's QNSESFC reads TKE_PBL, which WRF does not allocate without the QNSE PBL)");
    // icloud = 2 / 3 (cal_cldfra2 / cal_cldfra3) are proven on one domain only
    if (sp.cfg.get_int("phys.icloud", 1) >= 2)
      throw std::runtime_error(sp.tag + ": phys.icloud = 2 or 3 on nested domains is not supported");
    if (sp.cfg.get_int("phys.swint_opt", 0) != 0)
      throw std::runtime_error(sp.tag + ": phys.swint_opt on nested domains is not supported");
    // check_a_mundo (module_check_a_mundo.F:1390-1398): MSKF on any domain sets the single icloud to 1, also for a
    // nest without cumulus (real_physics forces it only where the domain itself runs cu_physics 11)
    if (c1.get_int("phys.cu_physics", 0) == 11 && sp.cfg.get_int("phys.icloud", 1) != 1)
      throw std::runtime_error(sp.tag + ": phys.icloud must be 1 with cu_physics = 11 (WRF sets icloud = 1 on every "
                               "domain)");
    // a parent with column physics for its cumulus scheme alone and a nest without (cu_physics = N, 0 and no surface
    // layer, LSM or PBL): WRF feeds the nest's state arrays RAINC, TSK, XLAND, ... back (every domain allocates
    // them); CPPWRF's nest without column physics does not carry them
    if (sp.parent_id > 0 && wants_column_physics(sp.cfg) != wants_column_physics(specs[sp.parent_id - 1].cfg))
      throw std::runtime_error(sp.tag + ": a nest without column physics under a parent with column physics (cu_physics "
                               "on the parent only, no surface layer, LSM or PBL) is not supported");
  }

  struct DomInstance {
    NestDomainSpec spec;
    Model model;
    std::unique_ptr<DomainRunner> runner;
    std::vector<int> children;  // 0-based indices into doms
    nest::FeedbackScratch fb_scratch;  // the feedback smoothers' temporaries on this domain (a parent) grid
    // CUDA graphs (StepScope keys) of med_nest_force into this nest and of this nest's feedback to its parent
    char force_graph = 0, feedback_graph = 0, feedback_physics_graph = 0;
    long step = 0;
    bool started = false;
  };

  std::vector<DomInstance> doms(max_dom);
  for (int i = 0; i < max_dom; ++i) {
    doms[i].spec = std::move(specs[i]);
    if (doms[i].spec.parent_id > 0) {
      doms[doms[i].spec.parent_id - 1].children.push_back(i);
    }
  }
  // moving nests: the nests a move names (time_for_move's innermost-nest branch with domain 1 as the parent; the
  // until loop over moving parents is not ported), a run without a decomposition; every field of every domain is
  // tracked from here on (nestmove::FieldRegistry)
  std::unique_ptr<nestmove::Install> move_install;
  std::vector<std::unique_ptr<nestmove::FieldRegistry>> move_regs;
  auto move_scope = [&](int i) {
    return std::make_unique<nestmove::Scope>(move_regs.empty() ? nullptr : move_regs[std::size_t(i)].get());
  };
  // moving nests with restart files run because of cppwrf.allow_unverified: every file of the run carries the mark
  bool moving_restart_unverified = false;
  if (moves.any()) {
    if (tile::tiled() || tile::options(root_cfg.get_string("run.tiles", "1")).on())
      throw std::runtime_error("moving nests (domains.num_moves > 0, domains.vortex_following) in a decomposed run "
                               "(run.tiles, MPI ranks) are not supported");
    // vortex following moves every nest (med_nest_move after each kid's feedback)
    std::vector<int> moving_ids;
    for (int k = 0; k < moves.num_moves; ++k) {
      const int id = moves.move_id[std::size_t(k)];
      if (id < 2 || id > max_dom || moves.move_interval[std::size_t(k)] >= 999999999) continue;
      moving_ids.push_back(id);
    }
    if (moves.vortex)
      for (int id = 2; id <= max_dom; ++id) moving_ids.push_back(id);
    for (const int id : moving_ids) {
      const DomInstance& d = doms[std::size_t(id - 1)];
      if (d.spec.parent_id != 1 || !d.children.empty())
        throw std::runtime_error(d.spec.tag + ": moving nests are supported for a nest of domain 1 without nests of its "
                                 "own (move_id)");
      if (doms[0].children.size() > 1)
        throw std::runtime_error("moving nests with sibling nests are not supported");
      // an LES moving nest (bl_pbl_physics 0 under a PBL parent): the moved strip's phy_init and the move with a
      // domain-dependent PBL are not proven
      if (d.spec.cfg.get_int("phys.bl_pbl_physics", 0) != doms[0].spec.cfg.get_int("phys.bl_pbl_physics", 0))
        throw std::runtime_error(d.spec.tag + ": a moving nest with bl_pbl_physics differing from domain 1's is not "
                                 "supported (not proven)");
    }
    // a resumed run: WRF dmpar's wrfrst holds the moved nest (I/J_PARENT_START read back by input_wrf.F:887-903 and
    // the moved arrays); CPPWRF's restart reading does not restore a moved nest's position and history fields
    if (!root_cfg.get_string("run.restart_file", "").empty())
      throw std::runtime_error("moving nests (domains.num_moves > 0, domains.vortex_following) in a resumed run "
                               "(run.restart_file) are not supported");
    // writing wrfrst with vortex following: WRF's restart stream holds the vortex state (Registry XI, XJ, VC_I, VC_J,
    // io "r") and the COMPUTE_VORTEX_CENTER_ALARM, which CPPWRF does not write
    if (moves.vortex) {
      // domain 1's interval (a [d01] / [d0N] restart_interval reaches the domains' configurations only; parse_nest_specs
      // has checked they are one value)
      const double ri = doms[0].spec.cfg.get_double(
          "restart.interval", doms[0].spec.cfg.get_double("output.restart_interval", 0.0));
      const double rt = root_cfg.get_double("run.run_time", 0.0);
      if (ri > 0.0 && (rt <= 0.0 || ri <= rt))
        throw std::runtime_error("vortex following (domains.vortex_following) with restart files (restart.interval = " +
                                 std::to_string(ri) + " s within the run) is not supported: WRF's wrfrst holds the "
                                 "vortex centre (XI, XJ, VC_I, VC_J), CPPWRF's does not");
    }
    // writing wrfrst with prescribed moves: wrfrst_d02 after med_nest_move as WRF's (the moved prognostic and history
    // fields), but not yet the restart-only fields of a moved nest (start_domain's RHO and the new strip's WW,
    // RUBLTEN / RVBLTEN; DEFOR11 / DEFOR22 / DIV at the top level) nor what a "preset moves"
    // build adds to the restart stream (XI, XJ, VC_I, VC_J = -1, COMPUTE_VORTEX_CENTER_ALARM as alarm 55)
    if (!moves.vortex) {
      // domain 1's interval (a [d01] / [d0N] restart_interval reaches the domains' configurations only; parse_nest_specs
      // has checked they are one value)
      const double ri = doms[0].spec.cfg.get_double(
          "restart.interval", doms[0].spec.cfg.get_double("output.restart_interval", 0.0));
      const double rt = root_cfg.get_double("run.run_time", 0.0);
      if (ri > 0.0 && (rt <= 0.0 || ri <= rt)) {
        if (!root_cfg.get_bool("cppwrf.allow_unverified", false))
          throw std::runtime_error("moving nests (domains.num_moves > 0) with restart files (restart.interval = " +
                                   std::to_string(ri) + " s within the run) are unverified: the moved nest's wrfrst "
                                   "files differ from WRF's in restart-only fields (RHO, WW, RUBLTEN, RVBLTEN, DEFOR, "
                                   "DIV, XI / XJ / VC_I / VC_J, alarm 55); set cppwrf.allow_unverified = true "
                                   "to write them");
        std::fprintf(stderr, "cppwrf: warning: moving nests with restart files: the moved nest's wrfrst files are "
                             "unverified (restart-only fields differ from WRF's), run because cppwrf.allow_unverified "
                             "is set\n");
        moving_restart_unverified = true;
      }
    }
    move_install = std::make_unique<nestmove::Install>();
    for (int i = 0; i < max_dom; ++i) move_regs.push_back(std::make_unique<nestmove::FieldRegistry>());
  }

  // 1. Build all domains; med_nest_initial of domain 1's children (WRF nests_to_open at the top of domain 1's
  // first step, before its t = 0 output). Deeper nests open at their parent's first step (open_children below).
  if (from_parent_run) {  // the parent's fields by name, for write_parent_input
    move_install = std::make_unique<nestmove::Install>();
    for (int i = 0; i < max_dom; ++i) move_regs.push_back(std::make_unique<nestmove::FieldRegistry>());
  }
  auto interpolate_input = [&](int i) {
    const NestDomainSpec& cs = doms[i].spec;
    // med_nest_initial without an input file: init_domain_constants and med_interp_domain from the started parent
    // (built above, or as it is when the nest opens); the nest's build is then its start_domain on those fields
    DomInstance& p = doms[cs.parent_id - 1];
    // module_integrate.F:318: a clock at its stop time opens no nest
    if (p.model.nsteps == 0)
      throw std::runtime_error(cs.tag + ": input_from_file = .false. in a run of zero time steps is not supported "
                               "(wrf.exe does not open the nest)");
    nestmove::Domain P;
    P.m = &p.model;
    P.reg = move_regs[std::size_t(cs.parent_id - 1)].get();
    P.cfg = &p.spec.cfg;
    P.id = cs.parent_id;
    nestmove::ParentInputSpec in;
    in.path = (std::filesystem::path(out_dir) / cs.tag / ("parent_input_" + cs.tag + ".nc")).string();
    in.nx = int(cs.cfg.get_int("real.e_we")) - 1;
    in.ny = int(cs.cfg.get_int("real.e_sn")) - 1;
    in.id = cs.dom_id;
    in.parent_id = cs.parent_id;
    in.i_parent_start = cs.i_parent_start;
    in.j_parent_start = cs.j_parent_start;
    in.ratio = cs.parent_grid_ratio;
    // grid%dx = dx(1) / REAL(the accumulated ratio) (check_a_mundo), not the parent's rounded dx / ratio
    int factor = cs.parent_grid_ratio;
    for (int q = cs.parent_id; q > 1; q = doms[q - 1].spec.parent_id) factor *= doms[q - 1].spec.parent_grid_ratio;
    in.dx = real(doms[0].model.g.dx) / real(factor);
    in.dy = real(doms[0].model.g.dy) / real(factor);
    in.dt = cs.cfg.get_double("time.dt");
    nestmove::Domain D1;
    D1.m = &doms[0].model;
    D1.cfg = &doms[0].spec.cfg;
    D1.id = 1;
    nestmove::write_parent_input(P, D1, in);
    std::fprintf(stderr, " *** Initializing nest domain # %d by horizontally interpolating parent domain # %d. ***\n",
                 cs.dom_id, cs.parent_id);
  };
  for (int i = 0; i < max_dom; ++i) {
    const auto scope = move_scope(i);
    // a resumed run reads the restart file (input_from_restart), as WRF
    if (!doms[i].spec.input_from_file && root_cfg.get_string("run.restart_file", "").empty()) interpolate_input(i);
    // the adaptive time step: a nest's start_em adapts its step from its parent's (built before it)
    const NestDomainSpec& sp = doms[i].spec;
    const AdaptNestScope adapt_scope(sp.parent_id > 0 ? doms[sp.parent_id - 1].model.adapt.get() : nullptr);
    doms[i].model = Model::build(sp.cfg);
  }
  for (int i = 0; i < max_dom && moves.any(); ++i)
    if (doms[i].model.adapt) throw std::runtime_error("moving nests with the adaptive time step are not supported");
  // the adaptive time step with a nest over a lateral boundary time (adapt_timestep's halved step and the step that
  // lands on the boundary time, the nest's CEILING of that parent step): no case reaches it (ADN3, ADN3B, ADN3R run
  // 3 min to 1 h with 6-hourly boundaries); a run as long as interval_seconds reaches one (AdaptTimeStep refuses
  // the shortened step itself in shorter or resumed runs)
  if (adaptive && max_dom > 1 && doms[0].model.run_time >= double(doms[0].model.adapt->options().interval_seconds))
    throw std::runtime_error("time.adaptive (use_adaptive_time_step) with nests over a lateral boundary time "
                             "(run.run_time >= interval_seconds = " +
                             std::to_string(doms[0].model.adapt->options().interval_seconds) +
                             " s) is not supported (not proven)");
  // module_convtrans_prep.F's SAVE stepave_count: one counter for every domain of the run (the first suite's)
  for (int i = 0, first = -1; i < max_dom; ++i)
    if (doms[i].model.suite) {
      if (first < 0) first = i;
      else doms[i].model.suite->share_convtrans_counter(*doms[first].model.suite);
    }
  for (int i = 1; i < max_dom; ++i) {
    const DomInstance& p = doms[doms[i].spec.parent_id - 1];
    // a nest whose wrfinput starts later (WRF: nests_to_open opens it at its start_* time) is not ported: every nest
    // opens at its parent's first step
    if (!p.model.start_date.empty() && !doms[i].model.start_date.empty() &&
        p.model.start_date.substr(0, 19) != doms[i].model.start_date.substr(0, 19))
      throw std::runtime_error(doms[i].spec.tag + ": wrfinput_" + doms[i].spec.tag + " starts at " +
                               doms[i].model.start_date + ", its parent at " + p.model.start_date +
                               ": a nest's delayed start (start_* per domain) is not ported");
    nest_scalar_pairs(*p.model.st, *doms[i].model.st);  // the same moist species and scalars (throws)
    // the nest's geometry (the translator checks it too; an INI may not): check_a_mundo's equal e_vert, start_em's
    // e_we - s_we and e_sn - s_sn divisible by parent_grid_ratio, and the nest inside its parent (the interpolation,
    // forcing and feedback index the parent's fields there)
    const Grid &pg = p.model.g, &cg = doms[i].model.g;
    const NestDomainSpec& cs = doms[i].spec;
    const int r = cs.parent_grid_ratio;
    if (cg.nz != pg.nz)
      throw std::runtime_error(cs.tag + ": e_vert must be the same for all domains (" + std::to_string(cg.nz + 1) +
                               ", parent " + std::to_string(pg.nz + 1) + ")");
    // as the translator: parent_grid_ratio >= 2 (the boundary interpolation of a ratio of 1 at the parent's edge
    // reads the parent's fields beyond their halo), and the nest from parent cell 3 to 2 cells inside the parent's
    // edge (SINT's stencil reaches 2 parent cells beyond the nest)
    if (r < 2 || cg.nx % r != 0 || cg.ny % r != 0)
      throw std::runtime_error(cs.tag + ": parent_grid_ratio (" + std::to_string(r) + ") must be >= 2 and divide "
                               "e_we - s_we (" + std::to_string(cg.nx) + ") and e_sn - s_sn (" +
                               std::to_string(cg.ny) + ")");
    if (cs.i_parent_start < 3 || cs.j_parent_start < 3 || cs.i_parent_start - 1 + cg.nx / r > pg.nx - 2 ||
        cs.j_parent_start - 1 + cg.ny / r > pg.ny - 2)
      throw std::runtime_error(cs.tag + ": the nest (i_parent_start " + std::to_string(cs.i_parent_start) +
                               ", j_parent_start " + std::to_string(cs.j_parent_start) + ", " + std::to_string(cg.nx) +
                               " x " + std::to_string(cg.ny) + " points, ratio " + std::to_string(r) +
                               ") does not lie 2 cells inside its parent (" + std::to_string(pg.nx) + " x " +
                               std::to_string(pg.ny) + "): i_parent_start, j_parent_start >= 3 and 2 parent cells "
                               "beyond its east and north edges are supported");
    // a nest a move names: the shift's width within the halo, the interpolation's window inside domain 1
    bool moving = moves.vortex;
    for (int k = 0; k < moves.num_moves; ++k)
      moving = moving || (moves.move_id[std::size_t(k)] == cs.dom_id && moves.move_interval[std::size_t(k)] < 999999999);
    if (moving && cs.fine_input_stream == 2)
      throw std::runtime_error(cs.tag + ": a moving nest with fine_input_stream = 2 is not supported");
    if (moving) {
      if (r > Grid::halo)
        throw std::runtime_error(cs.tag + ": a moving nest's parent_grid_ratio " + std::to_string(r) + " > " +
                                 std::to_string(Grid::halo) + " is not supported");
      nestmove::check_window(pg, cg, r, cs.i_parent_start, cs.j_parent_start, cs.tag);
      // start_domain's phy_init on the new points at every move: its options checked before the first step
      check_phy_init_moved(cs.cfg, doms[i].model, cs.tag);
      // branches of the move no case reaches (MNC, MNT: prescribed moves, the same cumulus on both domains, cudt 0,
      // no NLCD40 input, rdmaxalb .true.): refused
      const phys::driver::SuiteOptions& o = doms[i].model.suite->options();
      const long mp = cs.cfg.get_int("phys.mp_physics", 0);
      const long cu0 = doms[0].model.suite ? doms[0].model.suite->options().cu_physics : 0;
      const bool new_scheme = mp == 8 || o.cu_physics == 6 || o.cu_physics == 16 || o.bl_pbl_physics == 2 ||
                              o.sf_sfclay_physics == 2;
      std::string bad;
      if (moves.vortex && new_scheme)
        bad = "vortex following with Thompson (mp_physics 8), Tiedtke / New Tiedtke (cu_physics 6 / 16) or MYJ / Eta "
              "(bl_pbl_physics 2, sf_sfclay_physics 2)";
      else if (o.cu_physics != cu0)
        bad = "cu_physics = " + std::to_string(o.cu_physics) + " differing from domain 1's (" + std::to_string(cu0) +
              ")";
      else if ((o.cu_physics == 6 || o.cu_physics == 16) && o.cudt > 0)
        bad = "Tiedtke / New Tiedtke (cu_physics " + std::to_string(o.cu_physics) + ") and cudt > 0";
      else if (o.sf_surface_physics == 2 && o.mminlu == "NLCD40")
        bad = "Noah on NLCD40 land use (the moved strip's IVGTYP remapping)";
      else if (o.sf_surface_physics == 2 && !cs.cfg.get_bool("phys.rdmaxalb", true))
        bad = "Noah with rdmaxalb = .false. (the moved strip's SNOALB from the table)";
      if (!bad.empty())
        throw std::runtime_error(cs.tag + ": a moving nest with " + bad + " is not supported (not proven)");
    }
  }
  // A resumed run opens every nest before the restart files are read (they overwrite the initial state).
  const bool resumed = !root_cfg.get_string("run.restart_file", "").empty();
  // Ferrier-Aligo: fer_hires_init's CBFR (module_mp_fer_hires.F: a module variable from the DTPH of the domain
  // fer_hires_init last ran for; FER_HIRES does not recompute it) on every domain. med_nest_initial runs start_domain
  // on the nest and then, in a run that is not resumed, on the parent again (mediation_integrate.F:811, 852); a
  // resumed run's nest is initialised from its restart file, start_domain on the nest only (:905)
  auto fer_last_init = [&](int d) {
    for (DomInstance& x : doms)
      if (x.model.rk && x.model.rk->physics()) x.model.rk->physics()->set_fer_init_dt(doms[d].model.g.dt);
  };
  std::vector<bool> opened(max_dom, false);
  // domain d's terrain as a whole (on the writer), before med_nest_initial's feedback changes it: parent%ht_coarse
  // (share/mediation_integrate.F:789, mediation_feedback_domain.F:91); by nest
  std::vector<std::vector<double>> ht_before(static_cast<std::size_t>(max_dom));
  auto keep_terrain = [&](int d, int c_idx) {
    const Grid& g = doms[d].model.g;
    const tile::Use use(g);
    std::vector<real> h;
    const Layout L = tile::download_any(doms[d].model.base->ht, h);
    std::vector<double>& v = ht_before[std::size_t(c_idx)];
    v.clear();
    if (h.empty()) return;
    v.resize(std::size_t(g.nx) * std::size_t(g.ny));
    for (int j = 0; j < g.ny; ++j)
      for (int i = 0; i < g.nx; ++i) v[std::size_t(j) * std::size_t(g.nx) + std::size_t(i)] = double(h[L.index(i, j, 0)]);
  };
  for (int i = 0; i < max_dom; ++i)
    if (i == 0 || resumed)
      for (int c_idx : doms[i].children) {
        const auto scope = move_scope(c_idx);
        if (!resumed) keep_terrain(i, c_idx);
        med_nest_initial(doms[i].spec.cfg, doms[i].model, doms[c_idx].spec, doms[c_idx].model);
        fer_last_init(resumed ? c_idx : i);
        opened[c_idx] = true;
      }

  // the mark of moving-nest restart files run with cppwrf.allow_unverified (above): appended to the run's
  // CPPWRF_UNVERIFIED_OPTIONS entry after the domains' build (Model::build's gate sets the entry), before the runners'
  // WrfHistory objects read it, so every wrfout / wrfrst file of the run carries it
  if (moving_restart_unverified)
    io::set_combination_attribute(io::join_attributes(io::combination_attribute(), "moving_nest_restart:unverified"));

  // 2. Create DomainRunner per domain (out_dir/d01, out_dir/d02, ...)
  auto make_runner = [&](int i) {
    std::string dom_out = out_dir + "/" + doms[i].spec.tag;
    const tile::Use use(doms[i].model.g);
    const auto scope = move_scope(i);
    doms[i].runner = std::make_unique<DomainRunner>(doms[i].spec.cfg, doms[i].model, dom_out, doms[i].spec.tag);
    if (doms[i].spec.parent_id > 0) {
      doms[i].runner->set_defer_output(true);
      // med_restart_out: domain 1's restart alarm writes every domain's restart files, after the nests' feedback and
      // moves (advance_domain); this nest's step n ends at domain 1's step m when n * dt = m * dt1
      doms[i].runner->set_restart_by_parent([&doms, i](long n) {
        if (doms[i].model.adapt)  // the adaptive clocks: the nest's step n ends with domain 1's current step
          return doms[i].runner->step_end_time(n) == doms[0].model.sim_offset + doms[0].model.step_end &&
                 doms[0].runner->restart_files_due(doms[0].step);
        const double t = double(n) * doms[i].model.g.clock_dt(), dt1 = doms[0].model.g.clock_dt();
        const long m = std::lround(t / dt1);
        return std::abs(double(m) * dt1 - t) <= 1e-6 * doms[i].model.g.clock_dt() && doms[0].runner->restart_files_due(m);
      });
    }
    // moving nests: the history fields the model does not carry move with the nest (WrfHistory's move arrays)
    if (moves.any()) doms[i].runner->set_need_history(true);
  };
  for (int i = 0; i < max_dom; ++i) make_runner(i);

#ifdef CPPWRF_HAVE_NETCDF
  // med_nest_initial's feedback (feedback != 0) of the history fields the model does not carry; a nest's input
  // stream 2 (fine_input_stream = 2): the parent's history fields interpolated (WrfHistory::fine_input_stream2)
  for (int i = 0; i < max_dom; ++i)
    for (int c_idx : doms[i].children)
      if (doms[c_idx].spec.feedback != 0 || doms[c_idx].spec.fine_input_stream == 2 ||
          // the lake model: the second phy_init of a nest and its parent (below) changes landuse_init's fields the
          // history keeps (THC, LU_STATE) at lake points with ice, also without feedback
          (doms[c_idx].model.suite && doms[c_idx].model.suite->lake_)) {
        doms[i].runner->set_need_history(true);
        doms[c_idx].runner->set_need_history(true);
      }
  for (int i = 0; i < max_dom; ++i) {
    const tile::Use use(doms[i].model.g);
    const auto scope = move_scope(i);
    doms[i].runner->prepare_output();
    if (moves.any() && doms[i].runner->history()) doms[i].runner->history()->set_move_build(true);
  }
#endif
  // med_nest_initial: parent%ht_coarse = parent%ht; its feedback (feedback != 0) of the history fields the model
  // does not carry, then start_domain(parent) (start_em, topo_wind = 0): CTOPO = CTOPO2 = 1 again (the fed-back
  // average of ones is 1 + 1 ulp)
  auto initial_history_feedback = [&](int i, int c_idx) {
#ifdef CPPWRF_HAVE_NETCDF
    // input stream 2 of the nest (med_interp_domain, then input_auxinput2): before the feedback reads its fields
    if (doms[c_idx].spec.fine_input_stream == 2 && !resumed) {
      WrfHistory* ph = doms[i].runner->history();
      WrfHistory* ch = doms[c_idx].runner->history();
      if (!ph || !ch) throw std::logic_error("fine_input_stream = 2: the domains' history fields are needed");
      const NestDomainSpec& cs = doms[c_idx].spec;
      ch->fine_input_stream2(*ph, cs.i_parent_start, cs.j_parent_start, cs.parent_grid_ratio);
    }
    if (doms[i].runner->history()) doms[i].runner->history()->keep_ht_coarse(resumed ? nullptr : &ht_before[std::size_t(c_idx)]);
#endif
    const bool two_way = doms[c_idx].spec.feedback != 0;
#ifdef CPPWRF_HAVE_NETCDF
    if (two_way && doms[i].runner->history() && doms[c_idx].runner->history()) {
      const NestDomainSpec& cs = doms[c_idx].spec;
      doms[i].runner->history()->feedback_physics(*doms[c_idx].runner->history(), cs.i_parent_start,
                                                  cs.j_parent_start, cs.parent_grid_ratio);
      doms[i].runner->history()->feedback_from(*doms[c_idx].runner->history(), cs.i_parent_start,
                                               cs.j_parent_start, cs.parent_grid_ratio, !resumed);
    }
    // start_domain(nest), then start_domain(parent) (mediation_integrate.F:811, 852; both whatever feedback is:
    // med_nest_feedback tests it inside), each with itimestep = 0: phy_init again, on the nest's fields as its first
    // phy_init left them (med_initialdata_input's start_domain) and on the parent's fields after the feedback. The
    // second pass differs from the first where the first changed its own inputs (lakeini: XICE = 0, XLAND = 2 at a
    // lake point with XICE > 0.5, so landuse_init then sees open water and XICEM = 0). The nest first, as in WRF: the
    // feedback above carried the nest's first-pass values. (A resumed run reads the fields from its restart files.)
    if (!resumed) {
      for (int d : {c_idx, i}) {
        if (d == c_idx && !doms[c_idx].spec.input_from_file) continue;  // its build was its only start_domain
        const bool fed = d == i && two_way;
        {
          const tile::Use use(doms[d].model.g);
          phy_init_after_feedback(doms[d].spec.cfg, doms[d].model, fed);
          if (fed && doms[d].model.rk && doms[d].model.rk->physics()) doms[d].model.rk->physics()->fer_reset_fractions();
        }
        if (doms[d].runner->history()) doms[d].runner->history()->phy_init_after_feedback();
      }
    }
#endif
    if (!two_way) return;
    // (topo_wind /= 0: phy_init_after_feedback's phy_init_topo set them from the fed-back terrain)
    if (doms[i].model.suite && doms[i].model.suite->options().topo_wind == 0) {
      doms[i].model.suite->ctopo.fill_host([](int, int, int) { return 1.0; });
      doms[i].model.suite->ctopo2.fill_host([](int, int, int) { return 1.0; });
    }
#ifdef CPPWRF_HAVE_NETCDF
    // without column physics the history holds CTOPO / CTOPO2 (the feedback's values until start_domain)
    if (doms[i].runner->history()) doms[i].runner->history()->start_domain_ctopo();
#endif
  };
  for (int i = 0; i < max_dom; ++i)
    for (int c_idx : doms[i].children)
      if (opened[c_idx]) initial_history_feedback(i, c_idx);
  // nests_to_open(grid) at the top of grid's first step: after med_nest_force(parent, grid), before grid's t = 0
  // output and its first solve
  // The LSM tables are module data in WRF: every domain steps with those of the domain whose start_domain came last
  auto share_noah_tables = [&](int last) {
    if (!doms[last].model.suite) return;
    const std::string lu = doms[last].model.suite->options().mminlu;
    for (auto& d : doms)
      if (d.model.suite) d.model.suite->set_noah_tables(lu);
  };
  for (const auto& d : doms)
    if (d.model.suite && doms[0].model.suite) {
      const auto &a = doms[0].model.suite->options(), &b = d.model.suite->options();
      // a hold: compared for Noah only (reference QUR of tests/verify/refs/parent_input4_refs.txt)
      if (a.mminlu != b.mminlu && b.sf_surface_physics != 2 && b.sf_surface_physics != 0)
        throw std::runtime_error("the domains' land-use data sets (MMINLU) differ (" + a.mminlu + ", " + b.mminlu + "), which "
                                 "is supported with the Noah LSM (sf_surface_physics = 2) only (not compared with WRF)");
    }
  // a resumed run: the starts of idx's nests, at idx's first step, are the last ones
  std::vector<char> resumed_tables(doms.size(), 0);
  auto resume_tables = [&](int idx) {
    if (resumed_tables[std::size_t(idx)]) return;
    resumed_tables[std::size_t(idx)] = 1;
    if (!doms[idx].children.empty()) share_noah_tables(doms[idx].children.back());
  };
  auto open_children = [&](int idx) {
    for (int c_idx : doms[idx].children)
      if (!opened[c_idx]) {
        const auto scope = move_scope(c_idx);
        // a nest of a nest without an input file: med_interp_domain takes the parent as it is now, after the parent's
        // second start and its first med_nest_force (module_integrate.F:318-351), not as it was at the build above
        if (!doms[c_idx].spec.input_from_file) {
          DomInstance& c = doms[c_idx];
          c.runner.reset();
          interpolate_input(c_idx);
          c.model = Model::build(c.spec.cfg);
          if (c.model.suite && doms[0].model.suite) c.model.suite->share_convtrans_counter(*doms[0].model.suite);
          make_runner(c_idx);
#ifdef CPPWRF_HAVE_NETCDF
          const tile::Use use(c.model.g);
          if (c.spec.feedback != 0) c.runner->set_need_history(true);
          for (int k : c.children)
            if (doms[k].spec.feedback != 0) c.runner->set_need_history(true);
          c.runner->prepare_output();
#endif
        }
        keep_terrain(idx, c_idx);
        med_nest_initial(doms[idx].spec.cfg, doms[idx].model, doms[c_idx].spec, doms[c_idx].model);
        fer_last_init(idx);
        share_noah_tables(idx);  // the parent's second start
        initial_history_feedback(idx, c_idx);
#ifdef CPPWRF_HAVE_NETCDF
        for (int d : {c_idx, idx})
          if (doms[d].runner->history()) doms[d].runner->history()->restart_slopes();
#endif
        // idx's last start_domain is the one above, after its parent's first force: the state kept before that force
        // is not what its first step and its pld / zld read
        doms[idx].runner->keep_plz_start_state();
        if (doms[idx].model.suite) doms[idx].model.suite->keep_start_t1(*doms[idx].model.st, true);
        opened[c_idx] = true;
      }
  };

  // a domain's start in its patch; then every field's halo from the other workers (the start sets fields on the host)
  auto start = [&](int i) {
    const tile::Use use(doms[i].model.g);
    const auto scope = move_scope(i);
    const bool ok = doms[i].runner->start();
    tile::exchange_all();
    return ok;
  };
  // 3. Root domain (d01) writes its t=0 initial frame before its first step
  if (!start(0)) return 3;
  doms[0].started = true;
  doms[0].step = doms[0].runner->start_step;
  // a resumed run: the nests read their restart files before the first med_nest_force, which takes the
  // nest's boundary tendencies from its current state (no initial frames are written)
  if (doms[0].step > 0)
    for (int i = 1; i < max_dom; ++i) {
      if (!start(i)) return 3;
      doms[i].started = true;
      doms[i].step = doms[i].runner->start_step;
    }
  if (resumed) resume_tables(0);
  else share_noah_tables(0);  // domain 1's second start came after its nests' above

  auto feedback = [&](DomInstance& d, DomInstance& c) {
    if (c.spec.feedback == 0) return;
#ifdef CPPWRF_HAVE_NETCDF
    // med_feedback_domain: parent%ht_coarse = parent%ht before the feedback overwrites ht. A stationary nest's terrain
    // changes until the end of its parent's first step (a nest of the nest opens in the nest's first step and feeds
    // its terrain back into it), so the feedbacks of that step keep the terrain before them. Later ones feed back the
    // same terrain, so HT_COARSE after the feedback (WrfHistory::feedback_from) is that value; after a move the newly
    // covered points still hold the parent's own terrain here
    const bool keep_coarse = d.step - d.runner->start_step <= 1;
    if (d.runner->history() && (keep_coarse || d.runner->history()->move_build())) d.runner->history()->keep_ht_coarse();
#endif
    {
      StepScope graph(&c.feedback_graph);  // CUDA: as graphs, like a time step's launches
      med_nest_feedback(d.model, c.model, c.spec, &d.fb_scratch);
      graph.end();
    }
    // as after the solve and med_nest_force (advance_domain): with CUDA graphs one stream orders the work and every
    // read of device data waits for it; the run's last root step ends with the device's work
    if (!step_graphs_on() || doms[0].step == doms[0].model.nsteps) dev_sync();
#ifdef CPPWRF_HAVE_NETCDF
    if (d.runner->history() && c.runner->history()) {  // the physics state, then history-only fields (Registry u=)
      {
        StepScope graph(&c.feedback_physics_graph);
        d.runner->history()->feedback_physics(*c.runner->history(), c.spec.i_parent_start, c.spec.j_parent_start,
                                              c.spec.parent_grid_ratio);
        graph.end();
      }
      // run when the parent next reads them (an output)
      d.runner->history()->queue_feedback_from(*c.runner->history(), c.spec.i_parent_start, c.spec.j_parent_start,
                                               c.spec.parent_grid_ratio, keep_coarse);
    }
#endif
  };

  // Recursive WRF integrate (frame/module_integrate.F), one step of dom_idx:
  //   - solve dom_idx
  //   - med_nest_force(dom_idx, c) for every child c
  //   - for every child c: c's first step opens c's own children (nests_to_open) and writes c's t = 0 frame
  //     (after the first med_nest_force, as in WRF); parent_time_step_ratio steps of c
  //   - med_nest_feedback(dom_idx, c) for every child c. In the run's last step (domain 1 at its stop time) WRF
  //     skips this loop and each nest feeds back at the end of its own integrate (should_do_last_io), i.e. before
  //     its next sibling is integrated.
  //   - dom_idx.runner->after_step(step) (writes the parent's history frame after the feedback, as in WRF)
  // med_nest_move (frame/module_integrate.F:446-452): after the nest's feedback, when domain 1 is not at its stop
  // time; a move changes the nest's i_parent_start / j_parent_start of the forcing, the feedback and the output
  // attributes (WRF dmpar's nl_set_i/j_parent_start)
  auto nest_move = [&](DomInstance& d, DomInstance& c) {
    if (!moves.any()) return;
    nestmove::Domain P, N;
    const int pi = c.spec.parent_id - 1, ci = c.spec.dom_id - 1;
    P.m = &d.model;
    P.reg = move_regs[std::size_t(pi)].get();
    P.hist = d.runner->history();
    P.cfg = &d.spec.cfg;
    P.id = d.spec.dom_id;
    N.m = &c.model;
    N.reg = move_regs[std::size_t(ci)].get();
    N.hist = c.runner->history();
    N.cfg = &c.spec.cfg;
    N.id = c.spec.dom_id;
    N.i_parent_start = c.spec.i_parent_start;
    N.j_parent_start = c.spec.j_parent_start;
    N.ratio = c.spec.parent_grid_ratio;
    int dx = 0, dy = 0;
    // the nest's clock since the clock's start time (a resumed run: the restart time), at the end of its last step
    const long nsteps = c.step - c.runner->start_step;
    if (!nestmove::time_for_move(moves, P, N, c.model.dt_clock, nsteps, dx, dy)) return;
    const auto scope = move_scope(ci);
    nestmove::move_nest(P, N, dx, dy);
    // start_domain(nest) after the move: start_em sets dtbc = 0 for a nested domain (the next med_nest_force does too;
    // a restart file of this time has it)
    if (c.model.bc) c.model.bc->dtbc = 0;
    c.spec.i_parent_start = N.i_parent_start;
    c.spec.j_parent_start = N.j_parent_start;
  };

  std::function<bool(int)> advance_domain = [&](int idx) -> bool {
    DomInstance& d = doms[idx];
    const auto scope = move_scope(idx);
    const long n = ++d.step;
    {
      const tile::Use use(d.model.g);
      d.runner->before_step(n);
      serial.unlock();
      {
#ifdef CPPWRF_HAVE_NETCDF
        const wrf_io::NcReleased io;  // the time step makes no NetCDF call: the output writer thread may (output_queue)
#endif
        d.model.rk->step(*d.model.st, *d.model.tend, *d.model.base);
      }
      serial.lock();
      d.runner->after_solve(n);
    }
    // CUDA graphs: no wait per step (one stream; every read of device data waits), except in the run's last
    // root step (the stepping times end with the device's work)
    const bool wait = !step_graphs_on() || doms[0].step == doms[0].model.nsteps;
    if (wait) dev_sync();

    for (int c_idx : d.children) {
      // start_em's pld / zld of a nest that has not taken a step read its state before this force's couple /
      // uncouple round trip (its t = 0 frame is written after it)
      if (!doms[c_idx].started) {
        doms[c_idx].runner->keep_plz_start_state();
        if (doms[c_idx].model.suite) doms[c_idx].model.suite->keep_start_t1(*doms[c_idx].model.st);
      }
      {
        StepScope graph(&doms[c_idx].force_graph);  // CUDA: as graphs, like a time step's launches
        med_nest_force(d.model, doms[c_idx].model, doms[c_idx].spec);
        graph.end();
      }
      if (wait) dev_sync();
    }
    const bool stop_time = doms[0].step == doms[0].model.nsteps;
    for (int c_idx : d.children) {
      DomInstance& c = doms[c_idx];
      if (!c.started) {
        open_children(c_idx);
        if (!start(c_idx)) return false;
        c.started = true;
        c.step = c.runner->start_step;
      }
      if (resumed) resume_tables(c_idx);
      if (c.model.adapt) {
        // integrate: the nest steps until its clock reaches the parent's (stop_subtime, domain_clockisstopsubtime);
        // its steps divide the parent's step evenly (adapt_timestep)
        const wrf_time::Interval stop = d.model.sim_offset + d.model.step_end;
        while (c.model.sim_offset + c.model.now < stop)
          if (!advance_domain(c_idx)) return false;
      } else {
        const int ratio = c.spec.parent_time_step_ratio;
        for (int sub = 0; sub < ratio; ++sub) {
          if (!advance_domain(c_idx)) return false;
        }
      }
      if (stop_time) feedback(d, c);
      // integrate.F's should_do_last_io: domain 1 is at its stop time, so a nest of a nest runs med_nest_feedback and
      // med_last_solve_io at the end of every one of its parent's steps; at one that is not its last, the ringing
      // history / auxhist3 frame is written now, before the parent's next med_nest_force, and again by the next
      // med_before_solve_io (the deferred frame: med_last_solve_io leaves the ringer on)
      if (stop_time && c.step != c.model.nsteps) {
        const tile::Use use(c.model.g);
        const auto s = move_scope(c_idx);
        c.runner->last_solve_io(c.step);
      }
    }
    if (!stop_time)
      for (int c_idx : d.children) {
        feedback(d, doms[c_idx]);
        nest_move(d, doms[c_idx]);
      }

    {
      const tile::Use use(d.model.g);
      if (!d.runner->after_step(n)) return false;
    }
    // med_restart_out (domain 1's alarm, at the start of its next step): then every nest's files of this time
    if (idx == 0 && d.runner->restart_written_step() == n)
      for (int i = 1; i < max_dom; ++i)
        if (doms[i].started) {
          const tile::Use use(doms[i].model.g);
          const auto s = move_scope(i);
          doms[i].runner->write_restart_by_parent(d.runner->restart_written_ring());
        }
    return true;
  };

  // If run_time == 0 (0 steps), still start child runners after an initial force so t=0 snapshots exist
  if (doms[0].model.nsteps == doms[0].runner->start_step) {
    for (int i = 0; i < max_dom; ++i) {
      for (int c_idx : doms[i].children) {
        DomInstance& c = doms[c_idx];
        med_nest_force(doms[i].model, c.model, c.spec);
        dev_sync();
        if (!c.started) {
          open_children(c_idx);
          if (!start(c_idx)) return 3;
          c.started = true;
        }
      }
    }
  } else {
    // (the adaptive time step: domain 1's last step is known when its clock reaches the stop time, adapt_before_step)
    while (doms[0].step < doms[0].model.nsteps) {
      if (!advance_domain(0)) return 3;
    }
  }

  for (int i = 0; i < max_dom; ++i) {
    const tile::Use use(doms[i].model.g);
    if (doms[i].started) doms[i].runner->finish();
  }

  return 0;
}

}  // namespace cppwrf::cases
