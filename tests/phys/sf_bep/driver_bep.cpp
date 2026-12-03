// SPDX-License-Identifier: GPL-3.0-or-later
// BEP column driver, C++ side: read_urban_table (sf_urban_physics = 2), bep_classes and bep1d (src/phys/sf_urban) on
// the inputs of generate_inputs.py, the state and the outputs in driver_bep.f90's order.
//   driver_bep_cpp INPUT OUTPUT      (URBPARM.TBL in the working directory)
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <stdexcept>
#include <vector>

#include "phys/sf_urban/bep.hpp"
#include "phys/sf_urban/urban_tables.hpp"

using namespace cppwrf;
using namespace cppwrf::phys;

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
  urban::read_urban_table("URBPARM.TBL", 4, 2, t, uo, &bt);
  const std::vector<bep::BepClass> cls = bep::bep_classes(t, bt, 3);
  std::vector<int> utype(npts);
  std::vector<real> frc(npts), tsoil1(npts);
  for (int p = 0; p < npts; ++p) {
    utype[p] = rint();
    frc[p] = rr();
    tsoil1[p] = rr();
  }
  using bep::kMapGd;
  using bep::kMapZd;
  using bep::kMapZwd;
  std::vector<real> trb(std::size_t(npts) * kMapZwd), tw1(trb.size()), tw2(trb.size()),
      tgb(std::size_t(npts) * kMapGd), sfw1(std::size_t(npts) * kMapZd, 0), sfw2(sfw1.size(), 0),
      sfr(sfw1.size(), 0), sfg(std::size_t(npts) * 2, 0);
  // Fortran order (point fastest): x(p, m) at p + npts * m
  auto at = [npts](std::vector<real>& v, int p, int m) -> real& { return v[std::size_t(p) + std::size_t(npts) * m]; };
  for (int p = 0; p < npts; ++p) {
    for (int m = 0; m < kMapZwd; ++m) {
      const real v0 = utype[p] > 0 ? t.tblend[utype[p] - 1] : tsoil1[p];
      at(trb, p, m) = v0;
      at(tw1, p, m) = v0;
      at(tw2, p, m) = v0;
    }
    for (int m = 0; m < kMapGd; ++m) at(tgb, p, m) = tsoil1[p];
  }
  const int nk = nz + 1;
  std::vector<real> a_u(std::size_t(npts) * nk, 0), a_v(a_u), a_t(a_u), a_e(a_u), b_u(a_u), b_v(a_u), b_t(a_u),
      b_e(a_u), b_q(a_u), dlg(a_u), dl_u(a_u), sf(a_u.size(), 1), vl(a_u.size(), 1);
  std::vector<real> rl_up(npts, 0), rs_abs(npts, 0), emiss(npts, 0), grdflx(npts, 0);
  std::vector<real> dz(nz), u(nz), v(nz), th(nz), rho(nz), pr(nz);
  for (int s = 0; s < nstep; ++s) {
    const real declin = rr();
    for (int p = 0; p < npts; ++p) {
      const real swdown = rr(), glw = rr(), cosz = rr(), omg = rr();
      for (auto* arr : {&dz, &u, &v, &th, &rho, &pr})
        for (int k = 0; k < nz; ++k) (*arr)[k] = rr();
      if (!(frc[p] > real(0.))) continue;
      const bep::BepClass& c = cls[utype[p] - 1];
      bep::BepState st;
      for (int id = 0; id < bep::kNdm; ++id)
        for (int iz = 0; iz < bep::kNz; ++iz)
          for (int iw = 0; iw < bep::kNwr; ++iw) {
            st.tw[2 * id][iz][iw] = at(tw1, p, bep::ind_zwd(iz, iw, id));
            st.tw[2 * id + 1][iz][iw] = at(tw2, p, bep::ind_zwd(iz, iw, id));
            st.tr[id][iz][iw] = at(trb, p, bep::ind_zwd(iz, iw, id));
          }
      for (int id = 0; id < bep::kNdm; ++id) {
        for (int ig = 0; ig < bep::kNg; ++ig) st.tg[id][ig] = at(tgb, p, bep::ind_gd(ig, id));
        for (int iz = 0; iz < bep::kNz; ++iz) {
          st.sfw[2 * id][iz] = at(sfw1, p, bep::ind_zd(iz, id));
          st.sfw[2 * id + 1][iz] = at(sfw2, p, bep::ind_zd(iz, id));
          st.sfr[id][iz] = at(sfr, p, bep::ind_zd(iz, id));
        }
        st.sfg[id] = at(sfg, p, id);
      }
      real z[bep::kMaxLev + 1];
      z[0] = real(0.);
      for (int k = 1; k <= nz; ++k) z[k] = z[k - 1] + dz[k - 1];
      bep::BepOut o;
      if (bep::bep1d(c, nz, z, dt, u.data(), v.data(), th.data(), rho.data(), pr.data(), libm::acos(cosz), declin,
                     omg, swdown, glw, st, o) != 0) {
        std::fprintf(stderr, "BEP stop at point %d step %d\n", p, s);
        return 1;
      }
      for (int id = 0; id < bep::kNdm; ++id) {
        for (int iz = 0; iz < bep::kNz; ++iz) {
          at(sfw1, p, bep::ind_zd(iz, id)) = st.sfw[2 * id][iz];
          at(sfw2, p, bep::ind_zd(iz, id)) = st.sfw[2 * id + 1][iz];
          at(sfr, p, bep::ind_zd(iz, id)) = st.sfr[id][iz];
        }
        at(sfg, p, id) = st.sfg[id];
        for (int iz = 0; iz < bep::kNz; ++iz)
          for (int iw = 0; iw < bep::kNwr; ++iw) {
            at(tw1, p, bep::ind_zwd(iz, iw, id)) = st.tw[2 * id][iz][iw];
            at(tw2, p, bep::ind_zwd(iz, iw, id)) = st.tw[2 * id + 1][iz][iw];
          }
        for (int ig = 0; ig < bep::kNg; ++ig) at(tgb, p, bep::ind_gd(ig, id)) = st.tg[id][ig];
        for (int iz = 0; iz < bep::kNz; ++iz)
          for (int iw = 0; iw < bep::kNwr; ++iw) at(trb, p, bep::ind_zwd(iz, iw, id)) = st.tr[id][iz][iw];
      }
      for (int k = 0; k < nz; ++k) {
        at(sf, p, k) = o.sf[k];
        at(vl, p, k) = o.vl[k];
        at(a_u, p, k) = o.a_u[k];
        at(a_v, p, k) = o.a_v[k];
        at(a_t, p, k) = o.a_t[k];
        at(a_e, p, k) = o.a_e[k];
        at(b_u, p, k) = o.b_u[k];
        at(b_v, p, k) = o.b_v[k];
        at(b_t, p, k) = o.b_t[k];
        at(b_e, p, k) = o.b_e[k];
        at(b_q, p, k) = real(0.);
        at(dlg, p, k) = o.dlg[k];
        at(dl_u, p, k) = o.dl_u[k];
      }
      at(sf, p, nz) = o.sf[nz];
      rl_up[p] = o.rl_up;
      rs_abs[p] = o.rs_abs;
      emiss[p] = o.emiss;
      grdflx[p] = o.grdflx_urb;
    }
    auto w3 = [&](const std::vector<real>& a, int n) { out.write(reinterpret_cast<const char*>(a.data()), std::streamsize(std::size_t(npts) * n * sizeof(real))); };
    for (auto* a : {&a_u, &a_v, &a_t, &a_e, &b_u, &b_v, &b_t, &b_e, &b_q, &dlg, &dl_u}) w3(*a, nz);
    w3(sf, nz + 1);
    w3(vl, nz);
    for (auto* a : {&rl_up, &rs_abs, &emiss, &grdflx}) w3(*a, 1);
    w3(trb, kMapZwd);
    w3(tw1, kMapZwd);
    w3(tw2, kMapZwd);
    w3(tgb, kMapGd);
    w3(sfw1, kMapZd);
    w3(sfw2, kMapZd);
    w3(sfr, kMapZd);
    w3(sfg, 2);
  }
  return 0;
}
