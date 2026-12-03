// SPDX-License-Identifier: GPL-3.0-or-later
// driver_sms.cpp: CPPWRF's SMS-3DTKE kernels (src/dyn/diffusion/sms3dtke.hpp, km_kh.hpp's calculate_N2, tke_rhs.hpp)
// on the inputs of generate_inputs.py in DiffusionDriver's order (sms_prepare, tke_rhs, sms_vertical_implicit), the
// outputs as driver_sms.f90 writes them (float64). FP64 with -DCPPWRF_DOUBLE, else FP32.
#include <cstdio>
#include <cstdlib>
#include <vector>

#include "core/backend.hpp"
#include "dyn/diffusion/diffusion_params.hpp"
#include "dyn/diffusion/km_kh.hpp"
#include "dyn/diffusion/sms3dtke.hpp"
#include "dyn/diffusion/tke_rhs.hpp"

using namespace cppwrf;
namespace dif = cppwrf::dyn::diffusion;

namespace {
int nx, ny, nz, NI, NJ, NK;
FILE* fin;
FILE* fout;
// host copy + device (dev_alloc) copy: the CUDA build runs the kernels on the device
template <class T>
struct Arr {
  std::vector<T> v;
  T* dev = nullptr;
  explicit Arr(std::size_t n) : v(n, T(0)) {
    dev = static_cast<T*>(dev_alloc(n * sizeof(T)));
    up();
  }
  ~Arr() { dev_free(dev); }
  Arr(const Arr&) = delete;
  Arr& operator=(const Arr&) = delete;
  void up() { copy_to_dev(dev, v.data(), v.size() * sizeof(T)); }
  void down() { copy_to_host(v.data(), dev, v.size() * sizeof(T)); }
};
struct A3 : Arr<real> {  // Fortran (0:nx+2, 1:nz+1, 0:ny+2) as C++ (i - 1, j - 1, k - 1)
  A3() : Arr<real>(std::size_t(NI) * NJ * NK) {}
  real* p0() { return dev + 1 + NI; }
  View3<real> view() { return {p0(), NI, NI * NJ}; }
  View3<const real> cview() { return {p0(), NI, NI * NJ}; }
  real at(int i, int j, int k) const { return v[std::size_t(i + 1) + std::size_t(j + 1) * NI + std::size_t(k) * NI * NJ]; }
};
struct A2 : Arr<real> {
  A2() : Arr<real>(std::size_t(NI) * NJ) {}
  real* p0() { return dev + 1 + NI; }
  View2<real> view() { return {p0(), NI}; }
  View2<const real> cview() { return {p0(), NI}; }
  BView2<const real> bview() { return {p0(), 1, NI}; }
  real at(int i, int j) const { return v[std::size_t(i + 1) + std::size_t(j + 1) * NI]; }
};
struct A1 : Arr<real> {
  A1() : Arr<real>(std::size_t(NK)) {}
  View1<const real> cview() const { return {dev}; }
};
template <class A>
void rd(A& a) {
  std::vector<double> b(a.v.size());
  if (std::fread(b.data(), sizeof(double), b.size(), fin) != b.size()) std::exit(2);
  for (std::size_t n = 0; n < b.size(); ++n) a.v[n] = real(b[n]);
  a.up();
}
// Fortran file order (i fastest, then k, then j) into the C++ layout (i fastest, then j, then k)
void rd3(A3& a) {
  std::vector<double> b(a.v.size());
  if (std::fread(b.data(), sizeof(double), b.size(), fin) != b.size()) std::exit(2);
  std::size_t n = 0;
  for (int j = 0; j < NJ; ++j)
    for (int k = 0; k < NK; ++k)
      for (int i = 0; i < NI; ++i) a.v[std::size_t(i) + std::size_t(j) * NI + std::size_t(k) * NI * NJ] = real(b[n++]);
  a.up();
}
void wr(double x) { std::fwrite(&x, sizeof x, 1, fout); }
void w2(A2& a) {
  a.down();
  for (int j = 0; j < ny; ++j)
    for (int i = 0; i < nx; ++i) wr(double(a.at(i, j)));
}
void w3(A3& a, int ni, int nk, int nj) {
  a.down();
  for (int j = 0; j < nj; ++j)
    for (int k = 0; k < nk; ++k)
      for (int i = 0; i < ni; ++i) wr(double(a.at(i, j, k)));
}
}  // namespace

int main(int argc, char** argv) {
  if (argc < 3) return 2;
  fin = std::fopen(argv[1], "rb");
  fout = std::fopen(argv[2], "wb");
  if (!fin || !fout) return 2;
  int dims[3];
  double d2[2], dtd;
  if (std::fread(dims, sizeof(int), 3, fin) != 3 || std::fread(d2, sizeof(double), 2, fin) != 2 ||
      std::fread(&dtd, sizeof(double), 1, fin) != 1)
    return 2;
  nx = dims[0]; ny = dims[1]; nz = dims[2];
  NI = nx + 3; NJ = ny + 3; NK = nz + 1;
  const real dx = real(d2[0]), dy = real(d2[1]), dt = real(dtd);
  A1 dn, dnw, fnm, fnp, c1h, c2h, c1f, c2f, t_base, qv_base;
  for (A1* a : {&dn, &dnw, &fnm, &fnp, &c1h, &c2h, &c1f, &c2f, &t_base, &qv_base}) rd(*a);
  A2 mut, msftx, msfty, ust, ustm, hfx, qfx, br, wspd, rmol, pblh, u10, v10, gamu, gamv;
  for (A2* a : {&mut, &msftx, &msfty, &ust, &ustm, &hfx, &qfx, &br, &wspd, &rmol, &pblh, &u10, &v10, &gamu, &gamv}) {
    // Fortran (i, j) order: i fastest, as the C++ layout
    rd(*a);
  }
  A3 rdzw, rdz, th, tphy, pphy, p8w, t8w, rho, uphy, vphy, u2, v2, w2a, t2, qv, qc, qi, tke, zx, zy, d11, d22, d33,
      d12, d13, d23, div;
  for (A3* a : {&rdzw, &rdz, &th, &tphy, &pphy, &p8w, &t8w, &rho, &uphy, &vphy, &u2, &v2, &w2a, &t2, &qv, &qc, &qi,
                &tke, &zx, &zy, &d11, &d22, &d33, &d12, &d13, &d23, &div})
    rd3(*a);
  A3 ru_t, rv_t, rw_t, rt_t, tke_t, qv_t, qc_t, qi_t;
  for (A3* a : {&ru_t, &rv_t, &rw_t, &rt_t, &tke_t, &qv_t, &qc_t, &qi_t}) rd3(*a);
  std::fclose(fin);
  Arr<int> kpbl_a(std::size_t(NI) * NJ);
  kpbl_a.up();
  View2<int> kpbl{kpbl_a.dev + 1 + NI, NI};
  A3 nlflux, elmin, dlk, bn2, xkmh, xkmv, xkhh, xkhv, xkmv_meso, l_diss;

  dif::DiffusionParams p;
  p.diff_opt = 2; p.km_opt = 5; p.specified = true; p.isfflx = 1; p.c_k = real(0.15); p.c_s = real(0.25);
  p.prandtl = real(1.0) / real(3.0); p.tke_heat_flux = real(0); p.tke_drag_coefficient = real(0);
  p.mix_upper_bound = real(0.1); p.use_theta_m = 1;
  const Range2D r = dif::sms_mass_range(p, nx, ny);
  const int ni = r.i1 - r.i0;
  // nonlocal_flux
  column_for(r, dif::KSmsNonlocalFlux{rdzw.cview(), th.cview(), uphy.cview(), vphy.cview(), rho.cview(), qv.cview(),
                                      hfx.view(), br.cview(), ust.cview(), wspd.cview(), msftx.bview(), msfty.bview(),
                                      nlflux.view(), gamu.view(), gamv.view(), pblh.view(), kpbl, dx, dy,
                                      p.tke_heat_flux, p.isfflx, nz, true});
  w3(nlflux, nx, nz + 1, ny); w2(gamu); w2(gamv); w2(pblh);
  kpbl_a.down();
  for (int j = 0; j < ny; ++j)
    for (int i = 0; i < nx; ++i) wr(double(real(kpbl_a.v[std::size_t(i + 1) + std::size_t(j + 1) * NI])));
  column_for(r, dif::KSmsFreeAtmosLength{rdzw.cview(), tke.cview(), th.cview(), elmin.view(), nz});
  w3(elmin, nx, nz, ny);
  column_for(r, dif::KSmsMesoLengthScale{rdzw.cview(), rdz.cview(), tke.cview(), p8w.cview(), t8w.cview(), th.cview(),
                                         rho.cview(), qv.cview(), elmin.cview(), hfx.view(), rmol.cview(),
                                         pblh.cview(), dlk.view(), p.tke_heat_flux, p.isfflx, r.i0, ni, nz, true});
  w3(dlk, nx, nz, ny);
  dif::calculate_N2(p, th.cview(), tphy.cview(), pphy.cview(), p8w.cview(), t8w.cview(), rdz.cview(), rdzw.cview(),
                    qv.cview(), true, qc.cview(), true, qi.cview(), true, real(0), real(0), real(0), bn2.view(), nx, ny,
                    nz);
  column_for(r, dif::KSmsTkeKm{tke.cview(), p8w.cview(), t8w.cview(), th.cview(), rdz.cview(), rdzw.cview(),
                               d11.cview(), d22.cview(), d12.cview(), zx.cview(), zy.cview(), dlk.cview(), msftx.bview(),
                               msfty.bview(), pblh.cview(), xkmh.view(), xkmv.view(), xkhh.view(), xkhv.view(),
                               xkmv_meso.view(), dx, dy, p.c_k, p.c_s, p.prandtl, real(0), p.diff_opt, r.i0, ni, nz});
  for (A3* a : {&bn2, &xkmh, &xkmv, &xkhh, &xkhv, &xkmv_meso}) w3(*a, nx, nz, ny);
  dif::tke_rhs(p, dx, dy, dt, d11.cview(), d22.cview(), d33.cview(), d12.cview(), d13.cview(), d23.cview(), u2.cview(),
               v2.cview(), tke.cview(), bn2.cview(), th.cview(), rho.cview(), rdzw.cview(), xkmh.cview(), xkmv.cview(),
               xkhv.cview(), qv.cview(), true, mut.cview(), c1h.cview(), c2h.cview(), msftx.bview(), msfty.bview(),
               ustm.cview(), true, hfx.cview(), true, tke_t.view(), nx, ny, nz, nlflux.cview(), dlk.cview(),
               pblh.cview(), l_diss.view());
  w3(tke_t, nx, nz, ny); w3(l_diss, nx, nz, ny);
  // vertical_diffusion_implicit (DiffusionDriver::sms_vertical_implicit's ranges, specified boundaries)
  const Range2D ru{1, nx, 1, ny - 1}, rv{1, nx - 1, 1, ny};
  column_for(ru, dif::KSmsImplU{u2.cview(), v2.cview(), rho.cview(), xkmv.cview(), xkmv_meso.cview(), rdz.cview(),
                                mut.cview(), ustm.cview(), gamu.cview(), fnm.cview(), fnp.cview(), dnw.cview(),
                                c1h.cview(), c2h.cview(), ru_t.view(), dt, nz});
  column_for(rv, dif::KSmsImplV{u2.cview(), v2.cview(), rho.cview(), xkmv.cview(), xkmv_meso.cview(), rdz.cview(),
                                mut.cview(), ustm.cview(), gamv.cview(), fnm.cview(), fnp.cview(), dnw.cview(),
                                c1h.cview(), c2h.cview(), rv_t.view(), dt, nz});
  column_for(r, dif::KSmsImplW{w2a.cview(), rho.cview(), xkmh.cview(), rdzw.cview(), mut.cview(), dn.cview(),
                               c1f.cview(), c2f.cview(), rw_t.view(), dt, nz});
  column_for(r, dif::KSmsImplT{t2.cview(), th.cview(), rho.cview(), xkhv.cview(), rdz.cview(), nlflux.cview(),
                               qv.cview(), t_base.cview(), fnm.cview(), fnp.cview(), dnw.cview(), c1h.cview(),
                               c2h.cview(), mut.cview(), hfx.cview(), qfx.cview(), rt_t.view(), dt, nz, false, true});
  column_for(r, dif::KSmsImplTke{tke.cview(), rho.cview(), xkmv.cview(), rdz.cview(), l_diss.cview(), fnm.cview(),
                                 fnp.cview(), dnw.cview(), c1h.cview(), c2h.cview(), mut.cview(), tke_t.view(), dt,
                                 nz});
  A3* qs[3] = {&qv, &qc, &qi};
  A3* qts[3] = {&qv_t, &qc_t, &qi_t};
  for (int n = 0; n < 3; ++n)
    column_for(r, dif::KSmsImplS{qs[n]->cview(), rho.cview(), xkhv.cview(), rdz.cview(), qv_base.cview(), fnm.cview(),
                                 fnp.cview(), dnw.cview(), c1h.cview(), c2h.cview(), mut.cview(), qfx.cview(),
                                 qts[n]->view(), dt, nz, n == 0, n == 0});
  w3(ru_t, nx + 1, nz, ny); w3(rv_t, nx, nz, ny + 1); w3(rw_t, nx, nz + 1, ny); w3(rt_t, nx, nz, ny);
  w3(tke_t, nx, nz, ny); w3(qv_t, nx, nz, ny); w3(qc_t, nx, nz, ny); w3(qi_t, nx, nz, ny); w2(hfx);
  std::fclose(fout);
  return 0;
}
