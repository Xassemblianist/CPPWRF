// SPDX-License-Identifier: GPL-3.0-or-later
// Digital filter initialisation, WRF 4.8.0's wrf_dfi (main/module_wrf_top.F:2133-2222) with share/dfi.F and
// share/set_timekeeping.F. Per stage, as WRF's grid goes through it:
//   DDFI / TDFI, dfi_bck_init: time step -time_step, the physics, damp_opt, diff_6th_opt off, km_opt = 1, diff_opt = 0,
//     moist_adv_opt = moist_adv_dfi_opt; solve_em advects qv only (num_3d_m = P_QV, no scalars): a model of the
//     configuration with qv the only moist species; the boundary file is read at the stage's first step (record 1,
//     dtbc = 0) and closed, dtbc runs backwards with the time step; no phy_init (start_em.F:1027).
//   the stage's integration: dfi_accumulate of the state before every step and after the last (hcoeff(itimestep+1));
//   TDFI after the backward stage and every option after the forward stage: dfi_array_reset (the filtered state:
//     moist and scalars max(0, .), the surface fields of dfi_save_arrays restored: SNOW, SNOWH, SNOWC, CANWAT the
//     larger value, TSK / TSLB / SMOIS where SNOWC = 0);
//   dfi_fwd_init: the namelist's physics (DFL: km_opt / diff_opt = km_opt_dfi / diff_opt_dfi), the clock from the
//     start (DFL), bckstop (DDFI) or half the backward window after bckstop (TDFI) to fwdstop; DDFI / TDFI read no
//     boundary record in this stage (med_latbound_in returns): dtbc goes on from the backward stage's value;
//   dfi_fst_init: the forecast from the start (DFL: half the forward window later, the run that much shorter; the
//     boundary file is opened again there and dtbc, not reset off a boundary time, goes on from the forward stage's).
// Each stage's start_domain: start_em's state part (start_em_state) and, but for the backward stage, phy_init
// (phy_init_dfi) with the stage's simulation start (domain_setgmtetc of its clock: julday, gmt of the radiation).
// The physics state of the forward stage's end is the forecast's (the restart fields of the model: PhysicsSuite's
// carried fields, the microphysics' accumulations).
#include "cases/dfi.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#include "core/backend.hpp"
#include "core/constants.hpp"
#include "core/halo.hpp"
#include "core/libm.hpp"
#include "core/tiles.hpp"
#include "dyn/lateral_bc.hpp"
#include "dyn/physics_coupling.hpp"
#include "phys/driver/suite.hpp"
#ifdef CPPWRF_HAVE_NETCDF
#include "wrf_io/global_atts.hpp"
#endif

namespace cppwrf::cases {

namespace {

// ---------------------------------------------------------------------------------------------------------------
// "YYYY-MM-DD_HH:MM:SS"
struct Date {
  int y = 0, mo = 0, d = 0, h = 0, mi = 0, s = 0;
};
Date parse_date(const std::string& t) {
  Date r;
  if (std::sscanf(t.c_str(), "%d-%d-%d_%d:%d:%d", &r.y, &r.mo, &r.d, &r.h, &r.mi, &r.s) != 6)
    throw std::runtime_error("dfi: invalid date '" + t + "' (expected YYYY-MM-DD_HH:MM:SS)");
  return r;
}
bool leap(int y) { return (y % 4 == 0 && y % 100 != 0) || y % 400 == 0; }
int day_of_year(const Date& t) {
  static const int md[12] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
  int n = t.d;
  for (int m = 1; m < t.mo; ++m) n += md[m - 1] + (m == 2 && leap(t.y) ? 1 : 0);
  return n;
}
long long epoch_s(const Date& t) {
  long long days = 0;
  for (int y = 1970; y < t.y; ++y) days += leap(y) ? 366 : 365;
  for (int y = t.y; y < 1970; ++y) days -= leap(y) ? 366 : 365;
  days += day_of_year(t) - 1;
  return days * 86400 + t.h * 3600LL + t.mi * 60LL + t.s;
}
long seconds_from(const std::string& a, const std::string& b) {  // b - a
  return long(epoch_s(parse_date(b)) - epoch_s(parse_date(a)));
}
// domain_setgmtetc: julyr, julday and gmt = hr + real(mn) / 60. + real(sec) / 3600. + real(ms) / (1000 * 3600)
void set_stage_start(Model& m, const std::string& date) {
  if (!m.suite) return;
  const Date t = parse_date(date);
  const real gmt = real(t.h) + real(t.mi) / real(60) + real(t.s) / real(3600) + real(0) / real(1000 * 3600);
  m.suite->set_start_time(t.y, day_of_year(t), gmt);
}

io::Config derive(const io::Config& c, const std::vector<std::string>& ov) {
  std::vector<std::string> all;
  for (const auto& [k, v] : c.entries()) all.push_back(k + "=" + v);
  all.insert(all.end(), ov.begin(), ov.end());
  return io::Config::from_string("", all);
}

// ---------------------------------------------------------------------------------------------------------------
// dfi_accumulate / dfi_array_reset of the fields the forecast's start keeps: MU_2, U_2, V_2, W_2, WW, T_2, PHP, PH_2,
// moist and scalar (the others, PHB, PH0, P, AL, ALT, PB, are recomputed by the next start_domain or step; TKE_2:
// km_opt = 2 is refused); in WRF's REAL, whole arrays (the halo points too: the reset fills the halos again)
struct Accum {
  struct Item {
    const Field2* f2 = nullptr;
    const Field3* f3 = nullptr;
    const BaseField3* b3 = nullptr;
    std::vector<real> acc;
    Layout L;
  };
  std::vector<Item> items;
  real htot = 0;
  std::vector<real> tmp;
  void track(const Field3& f) {
    items.push_back({nullptr, &f, nullptr, std::vector<real>(f.layout().total, real(0)), f.layout()});
  }
  void track(const Field2& f) {
    items.push_back({&f, nullptr, nullptr, std::vector<real>(f.layout().total, real(0)), f.layout()});
  }
  void track(const BaseField3& f) {
    items.push_back({nullptr, nullptr, &f, std::vector<real>(f.layout().total, real(0)), f.layout()});
  }
  void add(real hn) {  // dfi_X = dfi_X + X * hn; hcoeff_tot = hcoeff_tot + hn
    for (Item& it : items) {
      if (it.f3) it.f3->download(tmp); else if (it.f2) it.f2->download(tmp); else it.b3->download(tmp);
      for (std::size_t n = 0; n < tmp.size(); ++n) it.acc[n] = it.acc[n] + tmp[n] * hn;
    }
    htot = htot + hn;
  }
  // X = dfi_X / hcoeff_tot (moist and scalars: max(0., .)), into the target's field of item i
  void reset(std::size_t i, Field3& dst, bool nonneg) const {
    std::vector<real> h(items[i].acc.size());
    for (std::size_t n = 0; n < h.size(); ++n) {
      const real x = items[i].acc[n] / htot;
      h[n] = nonneg ? c_max(real(0), x) : x;
    }
    copy_to_dev(dst.data() - dst.layout().offset, h.data(), dst.bytes());
  }
  void reset(std::size_t i, Field2& dst) const {
    std::vector<real> h(items[i].acc.size());
    for (std::size_t n = 0; n < h.size(); ++n) h[n] = items[i].acc[n] / htot;
    copy_to_dev(dst.data() - dst.layout().offset, h.data(), dst.bytes());
  }
};

// the fields of a stage: the dynamics of `dyn` and every moist / scalar species of `full` (`dyn`'s own where it has
// the species: the backward stage's model holds qv only, solve_em leaves the others as they are there)
const Field3& species(const Model& dyn, const Model& full, int n) {
  const dyn::State& d = *dyn.st;
  for (int q = 0; q < d.n_scalars(); ++q)
    if (d.q_names[q] == full.st->q_names[n]) return d.q_2[q];
  return full.st->q_2[n];
}
Accum make_accum(const Model& dyn, const Model& full) {
  const dyn::State& s = *dyn.st;
  Accum a;
  a.track(s.mu_2); a.track(s.u_2); a.track(s.v_2); a.track(s.w_2); a.track(s.ww); a.track(s.t_2); a.track(s.php);
  a.track(s.ph_2);
  for (int n = 0; n < full.st->n_scalars(); ++n) a.track(species(dyn, full, n));
  // accumulated only (the restart fields P_DFI, AL_DFI, ALT_DFI, PB_DFI, PHB_DFI): items 8 + n_scalars ...
  a.track(s.p); a.track(s.al); a.track(s.alt); a.track(dyn.base->pb); a.track(dyn.base->phb);
  return a;
}

// a host array in WRF's output order (k, j, i): i < nx, j < ny, nk levels (zero beyond the field's)
std::vector<double> wrf_order(const std::vector<real>& h, const Layout& L, int nx, int ny, int nk) {
  std::vector<double> o(std::size_t(nk) * ny * nx, 0.0);
  for (int k = 0; k < nk && k < std::max(1, L.nz); ++k)
    for (int j = 0; j < ny; ++j)
      for (int i = 0; i < nx; ++i) o[(std::size_t(k) * ny + j) * nx + i] = double(h[L.index(i, j, k)]);
  return o;
}

// dfi.F's RSLF (Thompson's liquid saturation mixing ratio; the external function dfi_save_arrays calls)
double dfi_rslf(double p, double t) {
  const double c0 = .611583699E03, c1 = .444606896E02, c2 = .143177157E01, c3 = .264224321E-1,
               c4 = .299291081E-3, c5 = .203154182E-5, c6 = .702620698E-8, c7 = .379534310E-11,
               c8 = -.321582393E-13;
  const double tx = t - 273.16, x = -80. > tx ? -80. : tx;
  const double esl = c0 + x * (c1 + x * (c2 + x * (c3 + x * (c4 + x * (c5 + x * (c6 + x * (c7 + x * c8)))))));
  return .622 * esl / (p - esl);
}

// dfi_save_arrays' DFI_RH of the backward stage's start (use_theta_m): min(1, max(0, qv / rslf(p + pb, T))), 1 where
// qc or qi > 1e-6; WRF's output order
std::vector<double> dfi_rh(const Model& m) {
  const dyn::State& s = *m.st;
  const int nx = m.g.nx, ny = m.g.ny, nz = m.g.nz;
  std::vector<real> t, p, pb, qv, qc, qi;
  s.t_2.download(t); s.p.download(p); m.base->pb.download(pb);
  auto q = [&](const char* name, std::vector<real>& h) {
    for (int n = 0; n < s.n_scalars(); ++n)
      if (s.q_names[std::size_t(n)] == name) { s.q_2[n].download(h); return; }
  };
  q("qv", qv); q("qc", qc); q("qi", qi);
  const Layout &L = s.t_2.layout(), &Lb = m.base->pb.layout();
  std::vector<double> rh(std::size_t(nz) * ny * nx);
  for (int k = 0; k < nz; ++k)
    for (int j = 0; j < ny; ++j)
      for (int i = 0; i < nx; ++i) {
        const std::size_t n = L.index(i, j, k);
        const double v = qv.empty() ? 0.0 : double(qv[n]);
        const double pres = double(p[n]) + double(pb[Lb.index(i, j, k)]);
        const double th = double(t[n]) + cst::t0;
        const double temp = (qv.empty() ? th : th / (1. + cst::rvovrd * v)) * libm::pow(pres / cst::p1000mb, cst::rcp);
        const double qs = dfi_rslf(pres, temp);
        const double x = v / qs;
        double r = 1. < (0. > x ? 0. : x) ? 1. : (0. > x ? 0. : x);
        if (((!qc.empty() && double(qc[n]) > 1.e-6) || (!qi.empty() && double(qi[n]) > 1.e-6)) && r < 1.) r = 1.;
        rh[(std::size_t(k) * ny + j) * nx + i] = r;
      }
  return rh;
}

// dfi_array_reset of the dynamics and the species into m (the model of make_accum's `full`), halos filled
void array_reset(const Accum& a, Model& m) {
  dyn::State& s = *m.st;
  a.reset(0, s.mu_2); a.reset(1, s.u_2, false); a.reset(2, s.v_2, false); a.reset(3, s.w_2, false);
  a.reset(4, s.ww, false); a.reset(5, s.t_2, false); a.reset(6, s.php, false); a.reset(7, s.ph_2, false);
  for (int n = 0; n < s.n_scalars(); ++n) {
    a.reset(std::size_t(8 + n), s.q_2[n], true);
    fill_halo(s.q_2[n], m.g);
    s.q_1[n].copy_from(s.q_2[n]);
  }
  fill_halos({&s.ww, &s.php}, m.g);
}

// dfi_save_arrays' surface fields (SNOW, SNOWH, SNOWC, CANWAT, TSK, TSLB, SMOIS; dfi_savehydmeteors = 0)
struct SurfaceSave {
  std::vector<real> snow, snowh, snowc, canwat, tsk, tslb, smois;
};
SurfaceSave save_surface(const Model& m) {
  SurfaceSave v;
  if (!m.suite) return v;
  const phys::driver::PhysicsSuite& su = *m.suite;
  su.snow.download(v.snow); su.snowh.download(v.snowh); su.snowc.download(v.snowc); su.canwat.download(v.canwat);
  su.tsk.download(v.tsk); su.tslb.download(v.tslb); su.smois.download(v.smois);
  return v;
}
// dfi_array_reset (dfi_savehydmeteors = 0): SNOW, SNOWH, SNOWC, CANWAT = MAX(current, saved); where SNOWC = 0 TSK,
// TSLB, SMOIS = saved; the patch's points
void restore_surface(Model& m, const SurfaceSave& v) {
  if (!m.suite) return;
  phys::driver::PhysicsSuite& su = *m.suite;
  std::vector<real> snow, snowh, snowc, canwat, tsk, tslb, smois;
  su.snow.download(snow); su.snowh.download(snowh); su.snowc.download(snowc); su.canwat.download(canwat);
  su.tsk.download(tsk); su.tslb.download(tslb); su.smois.download(smois);
  const Layout &L2 = su.snow.layout(), &Ls = su.tslb.layout();
  for (int j = 0; j < m.g.ny; ++j)
    for (int i = 0; i < m.g.nx; ++i) {
      const std::size_t p = L2.index(i, j, 0);
      snow[p] = c_max(snow[p], v.snow[p]);
      snowh[p] = c_max(snowh[p], v.snowh[p]);
      snowc[p] = c_max(snowc[p], v.snowc[p]);
      canwat[p] = c_max(canwat[p], v.canwat[p]);
      if (snowc[p] == real(0)) {
        tsk[p] = v.tsk[p];
        for (int k = 0; k < Ls.nz; ++k) {
          const std::size_t q = Ls.index(i, j, k);
          tslb[q] = v.tslb[q];
          smois[q] = v.smois[q];
        }
      }
    }
  auto up = [](Field2& f, const std::vector<real>& h) { copy_to_dev(f.data() - f.layout().offset, h.data(), f.bytes()); };
  up(su.snow, snow); up(su.snowh, snowh); up(su.snowc, snowc); up(su.canwat, canwat); up(su.tsk, tsk);
  copy_to_dev(su.tslb.data() - Ls.offset, tslb.data(), su.tslb.bytes());
  copy_to_dev(su.smois.data() - Ls.offset, smois.data(), su.smois.bytes());
}

// WRF's DFI restart fields (Registry dfi_*, the restart stream) as the forecast has them: the forward stage's
// accumulations (sums, not divided: dfi_clear_accumulation at fwd_init, dfi_accumulate returns in the forecast),
// dfi_save_arrays' surface fields of the backward stage's start and its DFI_RH; PH0_DFI, TKE_DFI, RAD_TTEN_DFI and the
// RUC fields zero (ph0 and tke_2 are zero without km_opt 2, tten_rad without radar data assimilation). Into
// mf.init_out under the files' names (WrfHistory writes them to wrfrst)
void restart_fields(const Accum& a, const Model& w, std::vector<double> rh, const SurfaceSave& save0, Model& mf) {
  const int nx = w.g.nx, ny = w.g.ny, nz = w.g.nz, ns = w.st->n_scalars();
  auto& o = mf.init_out;
  auto acc = [&](std::size_t i, int nk) { return wrf_order(a.items[i].acc, a.items[i].L, nx, ny, nk); };
  o["MU_DFI"] = acc(0, 1); o["U_DFI"] = acc(1, nz); o["V_DFI"] = acc(2, nz); o["W_DFI"] = acc(3, nz);
  o["WW_DFI"] = acc(4, nz + 1); o["TT_DFI"] = acc(5, nz); o["PHP_DFI"] = acc(6, nz + 1); o["PH_DFI"] = acc(7, nz);
  static const std::map<std::string, std::string> wn = {{"qv", "QVAPOR"}, {"qc", "QCLOUD"}, {"qr", "QRAIN"},
                                                        {"qi", "QICE"},   {"qs", "QSNOW"},  {"qg", "QGRAUP"}};
  for (int n = 0; n < ns; ++n) {
    auto it = wn.find(w.st->q_names[std::size_t(n)]);
    if (it != wn.end()) o["DFI_" + it->second] = acc(std::size_t(8 + n), nz);
  }
  const std::size_t e = std::size_t(8 + ns);
  o["P_DFI"] = acc(e, nz); o["AL_DFI"] = acc(e + 1, nz); o["ALT_DFI"] = acc(e + 2, nz); o["PB_DFI"] = acc(e + 3, nz);
  o["PHB_DFI"] = acc(e + 4, nz + 1);
  const std::size_t n3 = std::size_t(nz) * ny * nx, n2 = std::size_t(ny) * nx;
  o["PH0_DFI"] = std::vector<double>(n3 + n2, 0.0);
  o["TKE_DFI"] = std::vector<double>(n3, 0.0);
  o["RAD_TTEN_DFI"] = std::vector<double>(n3, 0.0);
  o["RH_DFI"] = std::move(rh);
  if (mf.suite) {
    const phys::driver::PhysicsSuite& su = *mf.suite;
    const Layout &L2 = su.snow.layout(), &Ls = su.tslb.layout();
    o["SNOW_DFI"] = wrf_order(save0.snow, L2, nx, ny, 1); o["SNOWH_DFI"] = wrf_order(save0.snowh, L2, nx, ny, 1);
    o["SNOWC_DFI"] = wrf_order(save0.snowc, L2, nx, ny, 1); o["CANWAT_DFI"] = wrf_order(save0.canwat, L2, nx, ny, 1);
    o["TSK_DFI"] = wrf_order(save0.tsk, L2, nx, ny, 1);
    o["TSLB_DFI"] = wrf_order(save0.tslb, Ls, nx, ny, Ls.nz); o["SMOIS_DFI"] = wrf_order(save0.smois, Ls, nx, ny, Ls.nz);
  }
}

// the physics state of the forward stage's end, into the forecast's model (both of the same configuration): the column
// physics' restart fields, the microphysics' accumulations and radii, and what the dynamics carries between steps
// that no start_domain sets (WW_M, H_DIABATIC; the time-t fields the next step copies anyway)
void copy_physics_state(Model& from, Model& to) {
  dyn::State &a = *from.st, &b = *to.st;
  for (auto [x, y] : {std::pair{&a.u_1, &b.u_1}, {&a.v_1, &b.v_1}, {&a.w_1, &b.w_1}, {&a.ww_m, &b.ww_m},
                      {&a.ru_m, &b.ru_m}, {&a.rv_m, &b.rv_m}})
    y->copy_from(*x);
  if (a.n_moist > 0) b.h_diabatic.copy_from(a.h_diabatic);
  if (from.rk && from.rk->physics() && to.rk && to.rk->physics()) {
    dyn::PhysicsCoupling &p = *from.rk->physics(), &q = *to.rk->physics();
    for (auto [x, y] : {std::pair{&p.rainnc, &q.rainnc}, {&p.rainncv, &q.rainncv}}) y->copy_from(*x);
    if (p.ice_precip())
      for (auto [x, y] : {std::pair{&p.snownc, &q.snownc}, {&p.snowncv, &q.snowncv}, {&p.graupelnc, &q.graupelnc},
                          {&p.graupelncv, &q.graupelncv}, {&p.sr, &q.sr}})
        y->copy_from(*x);
    for (auto [x, y] : {std::pair{&p.re_cloud, &q.re_cloud}, {&p.re_ice, &q.re_ice}, {&p.re_snow, &q.re_snow},
                        {&p.refl_10cm, &q.refl_10cm}})
      if (x->layout().total > 0 && y->layout().total == x->layout().total) y->copy_from(*x);
  }
  if (from.suite && to.suite) {
    phys::driver::PhysicsSuite &s = *from.suite, &t = *to.suite;
    auto a2 = s.carried2(), b2 = t.carried2();
    auto a3 = s.carried3(), b3 = t.carried3();
    auto ai = s.carried_int(true), bi = t.carried_int(true);
    if (a2.size() != b2.size() || a3.size() != b3.size() || ai.size() != bi.size())
      throw std::logic_error("dfi: the forward stage's and the forecast's column physics differ");
    for (std::size_t n = 0; n < a2.size(); ++n) b2[n].second->copy_from(*a2[n].second);
    for (std::size_t n = 0; n < a3.size(); ++n) b3[n].second->copy_from(*a3[n].second);
    for (std::size_t n = 0; n < ai.size(); ++n) {
      std::vector<int> h;
      ai[n].second->download(h);
      bi[n].second->upload(h);
    }
  }
  dev_sync();
}

// debugging: with CPPWRF_DFI_DUMP=DIR the state of every stage step as DIR/<tag>_<n>.bin (U, V, T, PH, MU, QV of the
// domain's points, doubles, WRF's x-fastest order)
void dump_state(const Model& m, const std::string& tag, long n) {
  const char* dir = std::getenv("CPPWRF_DFI_DUMP");
  if (!dir || !*dir) return;
  const dyn::State& s = *m.st;
  std::FILE* f = std::fopen((std::string(dir) + "/" + tag + "_" + std::to_string(n) + ".bin").c_str(), "wb");
  if (!f) throw std::runtime_error("CPPWRF_DFI_DUMP: cannot write in " + std::string(dir));
  auto put = [&](const auto& fld, int ni, int nj, int nk) {
    std::vector<real> h;
    fld.download(h);
    const Layout& L = fld.layout();
    for (int k = 0; k < nk; ++k)
      for (int j = 0; j < nj; ++j)
        for (int i = 0; i < ni; ++i) {
          const double v = double(h[L.index(i, j, k)]);
          std::fwrite(&v, sizeof v, 1, f);
        }
  };
  const int nx = m.g.nx, ny = m.g.ny, nz = m.g.nz;
  put(s.u_2, nx + 1, ny, nz); put(s.v_2, nx, ny + 1, nz); put(s.t_2, nx, ny, nz); put(s.ph_2, nx, ny, nz + 1);
  put(s.mu_2, nx, ny, 1); put(s.q_2[s.P_QV], nx, ny, nz);
  std::fclose(f);
}

// one stage: dfi_accumulate before every step (hcoeff(itimestep + 1)) and after the last
void run_stage(Model& m, long nsteps, Accum& acc, const std::vector<real>& h, const std::string& tag = "") {
  if (long(h.size()) < nsteps + 1) throw std::logic_error("dfi: fewer weights than accumulated states");
  for (long n = 1; n <= nsteps; ++n) {
    acc.add(h[std::size_t(n - 1)]);
    if (m.suite) m.suite->restart_flag = false;  // no restart alarm rings in a filtering stage
    if (m.rk->physics()) {  // solve_em's diag_flag (the history alarm) drives REFL_10CM only: do_radar_ref is refused
      m.rk->physics()->diagflag = false;
      m.rk->physics()->diag_full = false;
    }
    if (m.before_step) m.before_step(n);
    m.rk->step(*m.st, *m.tend, *m.base);
    dev_sync();
    dump_state(m, tag, n);
  }
  acc.add(h[std::size_t(nsteps)]);
}

struct Options {
  int opt = 0, nfilter = 7, cutoff = 3600, moist_adv_dfi_opt = 0, km_opt_dfi = 1, diff_opt_dfi = 0;
  std::string bckstop, fwdstop;
};
Options read_options(const io::Config& cfg) {
  Options o;
  o.opt = int(cfg.get_int("dfi.opt", 0));
  o.nfilter = int(cfg.get_int("dfi.nfilter", 7));
  o.cutoff = int(cfg.get_int("dfi.cutoff_seconds", 3600));
  o.moist_adv_dfi_opt = int(cfg.get_int("dfi.moist_adv_dfi_opt", 0));
  o.km_opt_dfi = int(cfg.get_int("dfi.km_opt_dfi", 1));
  o.diff_opt_dfi = int(cfg.get_int("dfi.diff_opt_dfi", 0));
  o.bckstop = cfg.get_string("dfi.bckstop", "");
  o.fwdstop = cfg.get_string("dfi.fwdstop", "");
  return o;
}

}  // namespace

int dfi_opt(const io::Config& cfg) {
  if (!cfg.get_string("run.restart_file", "").empty()) return 0;  // check_a_mundo: a restart runs no DFI
  const int opt = int(cfg.get_int("dfi.opt", 0));
  if (opt < 0 || opt > 3) throw std::runtime_error("dfi.opt must be 0 (none), 1 (DFL), 2 (DDFI) or 3 (TDFI)");
  return opt;
}

void check_dfi_config(const io::Config& cfg) {
  // RRTMG's options proven with a plain start only (ICL2, ICL3, SWI1, AER1): no WRF DFI reference; swint_opt's
  // between-step state and aer_opt's climatology time are not checked across the stages' re-dated radiation
  if (cfg.get_int("phys.swint_opt", 0) != 0)
    throw std::runtime_error("dfi.opt with swint_opt = 1 is not supported");
  if (cfg.get_int("phys.aer_opt", 0) != 0) throw std::runtime_error("dfi.opt with aer_opt /= 0 is not supported");
  if (cfg.get_int("phys.icloud", 1) >= 2) throw std::runtime_error("dfi.opt with icloud = 2 or 3 is not supported");
  // the schemes whose stage-start resets phy_init_dfi has (kf_eta_init; no myjpblinit, myjsfcinit, tiedtkeinit /
  // ntiedtkeinit, phy_init's U10E / V10E), and the options translate_dfi refuses with them (tools/wrf2cppwrf.py):
  // run_dfi's check_phy_init_moved, shared with the moving nests, accepts more
  for (const auto& [key, what] : {std::pair<const char*, const char*>{"phys.cu_physics", "cu_physics"},
                                  {"phys.bl_pbl_physics", "bl_pbl_physics"},
                                  {"phys.sf_sfclay_physics", "sf_sfclay_physics"}})
    if (const long v = cfg.get_int(key, 0); v != 0 && v != 1)
      throw std::runtime_error(std::string("dfi.opt is ported for ") + what + " 0 / 1 (phy_init_dfi), not " +
                               std::to_string(v));
  if (cfg.get_int("phys.sst_skin", 0) != 0) throw std::runtime_error("dfi.opt with sst_skin is not supported");
  if (cfg.get_bool("phys.cu_rad_feedback", false))
    throw std::runtime_error("dfi.opt with cu_rad_feedback is not supported");
  if (cfg.get_int("diags.p_lev_diags", 0) != 0 || cfg.get_int("diags.z_lev_diags", 0) != 0)
    throw std::runtime_error("dfi.opt with p_lev_diags / z_lev_diags (the level diagnostics) is not supported");
}

io::Config dfi_forecast_config(const io::Config& cfg) {
  const Options o = read_options(cfg);
  std::vector<std::string> ov;
  if (o.opt == 1) {
    ov.push_back("dyn.km_opt=" + std::to_string(o.km_opt_dfi));
    ov.push_back("dyn.diff_opt=" + std::to_string(o.diff_opt_dfi));
  }
  io::Config f = derive(cfg, ov);
  for (const char* k : {"dfi.opt", "dfi.nfilter", "dfi.cutoff_seconds", "dfi.moist_adv_dfi_opt", "dfi.km_opt_dfi",
                        "dfi.diff_opt_dfi", "dfi.bckstop", "dfi.fwdstop"})
    f.mark_accessed(k);
  return f;
}

void run_dfi(const io::Config& cfg, const io::Config& cfg_f, Model& mf) {
#ifndef CPPWRF_HAVE_NETCDF
  (void)cfg; (void)cfg_f; (void)mf;
  throw std::runtime_error("digital filter initialisation needs NetCDF");
#else
  const Options o = read_options(cfg);
  if (o.opt == 0) return;
  if (cfg.get_string("run.case") != "real") throw std::runtime_error("dfi.opt: real-data runs only");
  // DFL's forecast starts half the forward window late: WRF's start_domain dates gmt / julday from that time, the
  // boundary file's input_wrf then resets the simulation start to the start (XTIME, the radiation's xtime count from
  // it), the history keeps START_DATE and writes km_opt_dfi / diff_opt_dfi: not ported (the code below has the stage
  // logic, unverified)
  if (o.opt == 1)
    throw std::runtime_error("dfi.opt = 1 (DFL) is not supported (its forecast's clock and output starting half the "
                             "forward window late are not ported); use dfi.opt = 2 (DDFI) or 3 (TDFI)");
  if (tile::tiled() || tile::count() > 1)
    throw std::runtime_error("dfi.opt with run.tiles or run.ranks is not supported (one patch)");
  if (mf.adapt) throw std::runtime_error("dfi.opt with time.adaptive is not supported");
  if (!mf.rk || !mf.bc) throw std::runtime_error("dfi.opt needs a run of at least one step with wrfbdy boundaries");
  if (o.nfilter < 0 || o.nfilter > 7)
    throw std::runtime_error("dfi.nfilter = " + std::to_string(o.nfilter) + " is not supported (0-7)");
  if (o.cutoff <= 0) throw std::runtime_error("dfi.cutoff_seconds must be > 0");
  // the backward integration's advection: WRF's plain odd-order fluxes with sign(1,time_step) (ported); its positive-
  // definite, monotonic and WENO schemes turn on the time step's sign elsewhere too (not ported)
  if (o.moist_adv_dfi_opt != 0)
    throw std::runtime_error("dfi.moist_adv_dfi_opt other than 0 is not supported (the backward integration's "
                             "positive-definite / monotonic / WENO transport is not ported)");
  if (cfg.get_int("dyn.scalar_adv_opt", 1) >= 3 || cfg.get_int("dyn.momentum_adv_opt", 1) == 3)
    throw std::runtime_error("dfi.opt with WENO advection (scalar_adv_opt 3 / 4, momentum_adv_opt 3) is not supported");
  if (cfg.get_int("dyn.km_opt", 1) == 2 || (o.opt == 1 && o.km_opt_dfi == 2))
    throw std::runtime_error("dfi.opt with km_opt = 2 (the prognostic TKE) is not supported");
  // SMS-3DTKE: the stages carry no TKE scalar nor DiffusionDriver::restart_fields2 (GAMU, GAMV); no WRF DFI reference
  if (cfg.get_int("dyn.km_opt", 1) == 5 || (o.opt == 1 && o.km_opt_dfi == 5))
    throw std::runtime_error("dfi.opt with km_opt = 5 (SMS-3DTKE) is not supported");
  if (!cfg.get_string("tracers.names", "").empty())
    throw std::runtime_error("dfi.opt with passive tracers (tracers.names) is not supported");
  if (cfg.get_int("phys.do_radar_ref", 0) != 0 || cfg.get_int("phys.nwp_diagnostics", 0) != 0)
    throw std::runtime_error("dfi.opt with do_radar_ref / nwp_diagnostics is not supported (the history alarm's "
                             "diagnostics of the filtering stages are not ported)");
  {
    const long mp = cfg.get_int("phys.mp_physics", 0);
    if (mp != 0 && mp != 6)
      throw std::runtime_error("dfi.opt is ported for mp_physics 0 / 6 (phy_init_dfi), not " + std::to_string(mp));
  }
  if (mf.suite) check_phy_init_moved(cfg_f, mf, "digital filter initialisation");
  const double dt = mf.g.dt;
  if (!(dt > 0) || dt != std::floor(dt)) throw std::runtime_error("dfi.opt: time.dt must be whole seconds");
  const long idt = std::lround(dt);
  const std::string start = cfg_f.get_string("run.start_date", mf.start_date);
  if (start.size() < 19) throw std::runtime_error("dfi.opt: the start date is unknown");
  const long fwd_s = seconds_from(start, o.fwdstop);
  const long bck_s = o.opt == 1 ? 0 : seconds_from(o.bckstop, start);
  if (fwd_s <= 0 || fwd_s % idt != 0)
    throw std::runtime_error("dfi.fwdstop must be after the start by whole time steps");
  if (o.opt != 1 && (bck_s <= 0 || bck_s % idt != 0))
    throw std::runtime_error("dfi.bckstop must be before the start by whole time steps");
  // set_timekeeping: TDFI's forward stage starts at bckstop + (start - bckstop) / 2 (whole seconds), DFL's forecast
  // at start + (fwdstop - start) / 2
  const long fwd_start = o.opt == 3 ? -(bck_s - bck_s / 2) : o.opt == 2 ? -bck_s : 0;
  const long fst_shift = o.opt == 1 ? fwd_s / 2 : 0;
  if (fwd_start % idt != 0 || fst_shift % idt != 0)
    throw std::runtime_error("dfi.opt: half the window is not a whole number of time steps");
  std::printf("cppwrf: digital filter initialisation dfi_opt = %d (%s), filter %d, cutoff %d s\n", o.opt,
              o.opt == 1 ? "DFL" : o.opt == 2 ? "DDFI" : "TDFI", o.nfilter, o.cutoff);

  const SurfaceSave save0 = save_surface(mf);  // dfi_save_arrays (bck_init; DFL: fwd_init): the initial fields
  std::vector<double> rh0 = dfi_rh(mf);         // dfi_save_arrays' DFI_RH of the backward stage's start
  auto mw = std::make_unique<Model>(Model::build(derive(cfg_f, {"run.run_time=" + std::to_string(fwd_s - fwd_start)})));
  if (mw->nsteps != (fwd_s - fwd_start) / idt) throw std::logic_error("dfi: the forward stage's step count");
  real dtbc_carry = 0;

  if (o.opt != 1) {
    // ---- dfi_bck_init: an adiabatic, frictionless backward integration of qv and the dynamics
    std::vector<std::string> ov = {"run.run_time=" + std::to_string(bck_s), "time.dt=" + std::to_string(idt),
                                   "moist.species=qv", "dyn.damp_opt=0", "dyn.diff_6th_opt=0", "dyn.diff_opt=0",
                                   "dyn.km_opt=1", "dyn.moist_adv_opt=" + std::to_string(o.moist_adv_dfi_opt)};
    for (const char* k : {"mp_physics", "cu_physics", "ra_lw_physics", "ra_sw_physics", "sf_sfclay_physics",
                          "sf_surface_physics", "bl_pbl_physics", "sf_urban_physics", "sst_update",
                          "fractional_seaice"})
      ov.push_back(std::string("phys.") + k + "=0");
    auto mb = std::make_unique<Model>(Model::build(derive(cfg, ov)));
    if (mb->nsteps != bck_s / idt || mb->suite || mb->rk->physics())
      throw std::logic_error("dfi: the backward stage's model");
    Model& b = *mb;
    b.g.dt = -dt;  // nl_set_time_step(1, -time_step): solve_em's num_sound_steps of a negative dt is 4
    const long tss = cfg.get_int("time.time_step_sound", 0);
    b.n_sound = tss > 0 ? int(tss) : dyn::RK3::auto_sound_steps(-dt, b.g.dx, b.g.dy);
    b.rk->set_dt(-dt, b.n_sound);
    b.bc->set_dt(-dt);  // start_domain's lbc_fcx_gcx with the negative dt
    dyn::LateralBC* bbc = b.bc.get();
    b.before_step = [bbc](long n) {  // med_latbound_in at the stage's first step: record 1, this_bdy_time = now
      if (n == 1) bbc->dtbc = 0;
    };
    Accum acc = make_accum(b, *mw);
    dump_state(b, "bck", 0);
    run_stage(b, mb->nsteps, acc, dfi_weights(-bck_s, real(-dt), o.nfilter, o.cutoff), "bck");
    dtbc_carry = bbc->dtbc;
    if (o.opt == 3) {  // dfi_array_reset of the backward stage
      array_reset(acc, *mw);
      restore_surface(*mw, save0);
    } else {  // DDFI: the forward stage starts from the backward integration's end
      dyn::State &s = *b.st, &w = *mw->st;
      for (auto [x, y] : {std::pair{&s.u_2, &w.u_2}, {&s.v_2, &w.v_2}, {&s.w_2, &w.w_2}, {&s.t_2, &w.t_2},
                          {&s.ph_2, &w.ph_2}, {&s.ww, &w.ww}, {&s.php, &w.php}})
        y->copy_from(*x);
      w.mu_2.copy_from(s.mu_2);
      w.q_2[w.P_QV].copy_from(s.q_2[s.P_QV]);
      w.q_1[w.P_QV].copy_from(s.q_2[s.P_QV]);
    }
    // what no reset or start_domain sets: the last step's WW_M and time-t fields (the next step copies the latter)
    {
      dyn::State &s = *b.st, &w = *mw->st;
      for (auto [x, y] : {std::pair{&s.ww_m, &w.ww_m}, {&s.ru_m, &w.ru_m}, {&s.rv_m, &w.rv_m}}) y->copy_from(*x);
    }
    dev_sync();
  }

  // ---- dfi_fwd_init: the namelist's physics from the stage's start to fwdstop
  Model& w = *mw;
  const std::string fwd_date = wrf_io::add_seconds(start, fwd_start);
  set_stage_start(w, fwd_date);
  start_em_state(w);
  phy_init_dfi(cfg_f, w, day_of_year(parse_date(fwd_date)));
  if (o.opt != 1) {
    dyn::LateralBC* wbc = w.bc.get();
    w.before_step = [wbc, dtbc_carry](long n) {  // no boundary input in this stage: dtbc goes on
      if (n == 1) wbc->dtbc = dtbc_carry;
    };
  }
  {
    Accum acc = make_accum(w, w);
    dump_state(w, "fwd", 0);
    run_stage(w, w.nsteps, acc, dfi_weights(fwd_s - fwd_start, real(dt), o.nfilter, o.cutoff), "fwd");
    restart_fields(acc, w, std::move(rh0), save0, mf);
    // ---- dfi_array_reset and dfi_fst_init: the forecast from the filtered state
    copy_physics_state(w, mf);
    array_reset(acc, mf);
  }
  // moist_physics_finish_em's th_phy_m_t0 of the forward stage's last step, which no start_domain recomputes: the
  // forecast's first history frame has it as T (as WrfHistory's T of a step's end)
  {
    const dyn::State& s = *w.st;
    std::vector<real> ht, hq;
    s.t_2.download(ht);
    s.q_2[s.P_QV].download(hq);
    const Layout& L = s.t_2.layout();
    const int nx = w.g.nx, ny = w.g.ny, nz = w.g.nz;
    std::vector<double> t(std::size_t(nx) * ny * nz);
    for (int k = 0; k < nz; ++k)
      for (int j = 0; j < ny; ++j)
        for (int i = 0; i < nx; ++i) {
          double v;
          if constexpr (std::is_same_v<real, float>) {
            const float t0f = float(w.base->t0), tm = ht[L.index(i, j, k)] + t0f;
            v = double(tm / (1.f + (461.6f / 287.f) * hq[L.index(i, j, k)]) - t0f);
          } else {
            const double tm = double(ht[L.index(i, j, k)]) + w.base->t0;
            v = tm / (1.0 + cst::rvovrd * double(hq[L.index(i, j, k)])) - w.base->t0;
          }
          t[(std::size_t(k) * ny + j) * nx + i] = v;
        }
    mf.init_out["T_DFI"] = std::move(t);
  }
  const real dtbc_fwd = w.bc->dtbc;
  mw.reset();
  restore_surface(mf, save0);
  const std::string fst_date = wrf_io::add_seconds(start, fst_shift);
  if (fst_shift > 0 && cfg_f.has("run.start_date"))
    throw std::runtime_error("dfi.opt = 1 with run.start_date is not supported (the forecast starts later)");
  if (fst_shift > 0) {  // DFL: the forecast from half the forward window, its run that much shorter
    const long shift = fst_shift / idt;
    mf.start_date = fst_date;
    mf.run_time -= double(fst_shift);
    mf.nsteps -= shift;
    if (mf.nsteps < 1) throw std::runtime_error("dfi.opt = 1: the run ends before the forecast's start");
    // med_latbound_in at the forecast's start: the boundary file opened again (record 1), dtbc reset only at a
    // boundary time, so the forward stage's running sum goes on until the next record
    const std::function<void(long)> orig = mf.before_step;
    dyn::LateralBC* fbc = mf.bc.get();
    const double interval = mf.bdy_interval_s;
    mf.before_step = [orig, shift, fbc, dtbc_fwd, dt, interval](long n) {
      orig(n + shift);
      const double t0 = double(n + shift - 1) * dt;
      if (std::floor(t0 / interval + 1e-9) == 0.0) fbc->dtbc = dtbc_fwd + real(double(n - 1) * dt);
    };
  }
  set_stage_start(mf, fst_date);
  start_em_state(mf);
  phy_init_dfi(cfg_f, mf, day_of_year(parse_date(fst_date)));
  dump_state(mf, "fst", 0);
  dev_sync();
#endif
}

}  // namespace cppwrf::cases
