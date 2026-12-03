// SPDX-License-Identifier: GPL-3.0-or-later
// BEP+BEM column driver, C++ side: read_urban_table (sf_urban_physics = 3), bem_classes and bep_bem1d
// (src/phys/sf_urban) on the inputs of generate_inputs.py --bem, the state and the outputs in driver_bem.f90's order.
//   driver_bem_cpp INPUT OUTPUT      (URBPARM.TBL in the working directory)
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <stdexcept>
#include <vector>

#include "core/libm.hpp"
#include "phys/sf_urban/bep_bem.hpp"
#include "phys/sf_urban/urban_tables.hpp"

using namespace cppwrf;
using namespace cppwrf::phys;
namespace bb = cppwrf::phys::bepbem;

int main(int argc, char** argv) {
  if (argc < 3) return 2;
  std::ifstream in(argv[1], std::ios::binary);
  std::ofstream out(argv[2], std::ios::binary);
  auto rint = [&]() {
    std::int32_t v;
    in.read(reinterpret_cast<char*>(&v), 4);
    return int(v);
  };
  auto rr = [&]() {
    real v;
    in.read(reinterpret_cast<char*>(&v), sizeof(real));
    return v;
  };
  const int npts = rint(), nz = rint(), nstep = rint();
  const real dt = rr();
  urban::UrbanTables t;
  urban::UrbanTableOptions uo;
  bep::BepTable bt;
  urban::read_urban_table("URBPARM.TBL", 4, 3, t, uo, &bt);
  const std::vector<bb::BemClass> cls = bb::bem_classes(t, bt, 3);
  std::vector<int> utype(npts);
  std::vector<real> frc(npts), tsoil1(npts), xlat(npts), tlev0(npts), qlev0(npts), dg0(npts);
  for (int p = 0; p < npts; ++p) {
    utype[p] = rint();
    frc[p] = rr();
    tsoil1[p] = rr();
    xlat[p] = rr();
    tlev0[p] = rr();
    qlev0[p] = rr();
    dg0[p] = rr();
  }
  // the state arrays, Fortran order (point fastest): x(p, m) at p + npts * m
  auto arr = [npts](int m, real v) { return std::vector<real>(std::size_t(npts) * std::size_t(m), v); };
  std::vector<real> trb = arr(bb::kMapZrd, 0), tw1 = arr(bb::kMapZwd, 0), tw2 = arr(bb::kMapZwd, 0),
                    tgb = arr(bb::kMapGd, 0), tlev = arr(bb::kMapBd, 0), qlev = arr(bb::kMapBd, 0),
                    tw1lev = arr(bb::kMapWd, 0), tw2lev = arr(bb::kMapWd, 0), tglev = arr(bb::kMapGbd, 0),
                    tflev = arr(bb::kMapFbd, 0), sfwin1 = arr(bb::kMapWd, 0), sfwin2 = arr(bb::kMapWd, 0),
                    sfw1 = arr(bb::kMapZd, 0), sfw2 = arr(bb::kMapZd, 0), sfr = arr(bb::kMapZdf, 0),
                    sfg = arr(2, 0), t_pv = arr(bb::kMapZdf, 0), dgr = arr(bb::kMapZdf, 0), dg = arr(2, 0),
                    lfr = arr(bb::kMapZdf, 0), lfg = arr(2, 0);
  auto at = [npts](std::vector<real>& v, int p, int m) -> real& { return v[std::size_t(p) + std::size_t(npts) * m]; };
  for (int p = 0; p < npts; ++p) {
    const real v0 = utype[p] > 0 ? t.tblend[utype[p] - 1] : tsoil1[p];
    for (int m = 0; m < bb::kMapZrd; ++m) at(trb, p, m) = v0;
    for (int m = 0; m < bb::kMapZwd; ++m) {
      at(tw1, p, m) = v0;
      at(tw2, p, m) = v0;
    }
    for (int m = 0; m < bb::kMapGd; ++m) at(tgb, p, m) = tsoil1[p];
    for (int m = 0; m < bb::kMapZdf; ++m) {
      at(t_pv, p, m) = tsoil1[p];
      at(dgr, p, m) = dg0[p];
    }
    for (int m = 0; m < bb::kMapBd; ++m) {
      at(tlev, p, m) = tlev0[p];
      at(qlev, p, m) = qlev0[p];
    }
    for (int m = 0; m < bb::kMapWd; ++m) {
      at(tw1lev, p, m) = tsoil1[p];
      at(tw2lev, p, m) = tsoil1[p];
    }
    for (int m = 0; m < bb::kMapGbd; ++m) at(tglev, p, m) = tsoil1[p];
    for (int m = 0; m < bb::kMapFbd; ++m) at(tflev, p, m) = tsoil1[p];
    for (int m = 0; m < 2; ++m) at(dg, p, m) = dg0[p];
  }
  auto view = [npts](std::vector<real>& v) { return View3<real>{v.data(), 0, npts}; };
  bb::BemState st;
  st.trb = view(trb); st.tw1 = view(tw1); st.tw2 = view(tw2); st.tgb = view(tgb); st.tlev = view(tlev);
  st.qlev = view(qlev); st.tw1lev = view(tw1lev); st.tw2lev = view(tw2lev); st.tglev = view(tglev);
  st.tflev = view(tflev); st.sfwin1 = view(sfwin1); st.sfwin2 = view(sfwin2); st.sfw1 = view(sfw1);
  st.sfw2 = view(sfw2); st.sfr = view(sfr); st.sfg = view(sfg); st.t_pv = view(t_pv); st.lfr = view(lfr);
  st.lfg = view(lfg); st.dg = view(dg); st.dgr = view(dgr);
  const int nk = nz + 1;
  std::vector<real> a_u(std::size_t(npts) * nk, 0), a_v(a_u), a_t(a_u), a_e(a_u), b_u(a_u), b_v(a_u), b_t(a_u),
      b_e(a_u), b_q(a_u), dlg(a_u), dl_u(a_u), sf(a_u.size(), 1), vl(a_u.size(), 1);
  std::vector<real> rl_up(npts, 0), rs_abs(npts, 0), emiss(npts, 0), grdflx(npts, 0), sf_ac(npts, 0),
      lf_ac(npts, 0), cm_ac(npts, 0), sfvent(npts, 0), lfvent(npts, 0), ep_pv(npts, 0);
  std::vector<real> dz(nz), u(nz), v(nz), th(nz), rho(nz), pr(nz), qv(nz);
  for (int s = 0; s < nstep; ++s) {
    const real declin = rr();
    for (int p = 0; p < npts; ++p) {
      const real swdown = rr(), glw = rr(), cosz = rr(), omg = rr(), swddir = rr(), swddif = rr(), rainbl = rr();
      for (auto* a : {&dz, &u, &v, &th, &rho, &pr, &qv})
        for (int k = 0; k < nz; ++k) (*a)[k] = rr();
      if (!(frc[p] > real(0.))) continue;
      real z[bep::kMaxLev + 1];
      z[0] = real(0.);
      for (int k = 1; k <= nz; ++k) z[k] = z[k - 1] + dz[k - 1];
      st.i = p;
      bb::BemOut o;
      const int stop = bb::bep_bem1d(cls[utype[p] - 1], nz, z, dt, u.data(), v.data(), th.data(), rho.data(),
                                     pr.data(), qv.data(), libm::acos(cosz), declin, omg, swdown, glw, xlat[p], swddir,
                                     swddif, rainbl, frc[p], st, o);
      if (stop != 0) {
        std::fprintf(stderr, "bep_bem1d stops (code %d) at point %d step %d\n", stop, p, s + 1);
        return 1;
      }
      for (int k = 0; k < nz; ++k) {
        const std::size_t i = std::size_t(p) + std::size_t(npts) * k;
        a_u[i] = o.a_u[k]; a_v[i] = o.a_v[k]; a_t[i] = o.a_t[k]; a_e[i] = o.a_e[k];
        b_u[i] = o.b_u[k]; b_v[i] = o.b_v[k]; b_t[i] = o.b_t[k]; b_e[i] = o.b_e[k]; b_q[i] = o.b_q[k];
        dlg[i] = o.dlg[k]; dl_u[i] = o.dl_u[k]; sf[i] = o.sf[k]; vl[i] = o.vl[k];
      }
      sf[std::size_t(p) + std::size_t(npts) * nz] = o.sf[nz];
      rl_up[p] = o.rl_up; rs_abs[p] = o.rs_abs; emiss[p] = o.emiss; grdflx[p] = o.grdflx_urb;
      sf_ac[p] = o.sf_ac; lf_ac[p] = o.lf_ac; cm_ac[p] = o.cm_ac; sfvent[p] = o.sfvent; lfvent[p] = o.lfvent;
      ep_pv[p] = o.ep_pv;
    }
    auto put = [&](const std::vector<real>& a, std::size_t n) {
      out.write(reinterpret_cast<const char*>(a.data()), std::streamsize(n * sizeof(real)));
    };
    const std::size_t n1 = std::size_t(npts) * nz;
    for (auto* a : {&a_u, &a_v, &a_t, &a_e, &b_u, &b_v, &b_t, &b_e, &b_q, &dlg, &dl_u}) put(*a, n1);
    put(sf, n1 + npts);
    put(vl, n1);
    for (auto* a : {&rl_up, &rs_abs, &emiss, &grdflx, &sf_ac, &lf_ac, &cm_ac, &sfvent, &lfvent, &ep_pv})
      put(*a, std::size_t(npts));
    for (auto* a : {&trb, &tw1, &tw2, &tgb, &tlev, &qlev, &tw1lev, &tw2lev, &tglev, &tflev, &sfwin1, &sfwin2, &sfw1,
                    &sfw2, &sfr, &sfg, &t_pv, &dgr, &dg, &lfr, &lfg})
      put(*a, a->size());
  }
  return 0;
}
