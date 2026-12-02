// SPDX-License-Identifier: GPL-3.0-or-later
#include "phys/bl_ysu/ysu.hpp"
#include "core/limits.hpp"

#include <cstdlib>
#include <cstring>

namespace cppwrf::phys::ysu {

void run_ysu(
    View3<const real> ux,
    View3<const real> vx,
    View3<const real> tx,
    View3<const real> qvx,
    View3<const real> qcx,
    View3<const real> qix,
    View3<const real> p2d,
    View3<const real> p2di,
    View3<const real> pi2d,
    View3<const real> dz8w2d,
    View3<const real> rthraten,
    View2<const real> psfcpa,
    View2<const real> znt,
    View2<const real> ust,
    View2<const real> psim,
    View2<const real> psih,
    View2<const real> xland,
    View2<const real> hfx,
    View2<const real> qfx,
    View2<const real> wspd,
    View2<const real> br,
    View2<real> u10,
    View2<real> v10,
    View2<const real> uox,
    View2<const real> vox,
    View2<const real> ctopo,
    View2<const real> ctopo2,
    View3<real> utnp,
    View3<real> vtnp,
    View3<real> ttnp,
    View3<real> qvtnp,
    View3<real> qctnp,
    View3<real> qitnp,
    View3<real> exch_hx,
    View3<real> exch_mx,
    View2<real> hpbl,
    View2<int> kpbl1d,
    View2<real> wstar,
    View2<real> delta,
    View2<real> dusfc,
    View2<real> dvsfc,
    View2<real> dtsfc,
    View2<real> dqsfc,
    real dt,
    const Range2D& range,
    int nz,
    bool f_qc,
    bool f_qi,
    bool ysu_topdown_pblmix,
    bool have_surface_diag,
    real cp,
    real g,
    real rovcp,
    real rd,
    real rovg,
    real ep1,
    real ep2,
    real karman,
    real xlv,
    real rv,
    const YsuBep* bep) {
  check_limit("YSU", "nz", nz, kMaxLevels);

  YSUKernel kernel{
      ux, vx, tx, qvx, qcx, qix, p2d, p2di, pi2d, dz8w2d, rthraten,
      psfcpa, znt, ust, psim, psih, xland, hfx, qfx, wspd, br,
      u10, v10, uox, vox, ctopo, ctopo2,
      utnp, vtnp, ttnp, qvtnp, qctnp, qitnp, exch_hx, exch_mx,
      hpbl, kpbl1d, wstar, delta, dusfc, dvsfc, dtsfc, dqsfc,
      dt, nz, f_qc, f_qi, ysu_topdown_pblmix, have_surface_diag,
      cp, g, rovcp, rd, rovg, ep1, ep2, karman, xlv, rv};
  if (bep) {
    kernel.bep = true;
    kernel.a_u = bep->a_u; kernel.a_v = bep->a_v; kernel.a_t = bep->a_t; kernel.a_q = bep->a_q;
    kernel.b_u = bep->b_u; kernel.b_v = bep->b_v; kernel.b_t = bep->b_t; kernel.b_q = bep->b_q;
    kernel.sfk = bep->sf; kernel.vlk = bep->vl; kernel.frcurb = bep->frc;
  }

#if defined(CPPWRF_USE_GPU) && defined(CPPWRF_LOCAL_ROUNDING)
  // GPU builds with every operation rounded on its own (FP64, FP32 identity): compute_lean, the same values with
  // fewer column arrays (local memory); CPPWRF_YSU_LEAN=0 runs compute() (A/B of the two)
  static const bool lean = [] {
    const char* e = std::getenv("CPPWRF_YSU_LEAN");
    return !(e && std::strcmp(e, "0") == 0);
  }();
  if (lean && !bep) {  // compute_lean has no BEP terms
    if (nz <= 48) {
      column_for(range, YSULeanRunner<48>{kernel});
    } else {
      column_for(range, YSULeanRunner<kMaxLevels>{kernel});
    }
    return;
  }
#endif
  if (nz <= 48) {
    column_for(range, YSURunner<48>{kernel});
  } else {
    column_for(range, YSURunner<kMaxLevels>{kernel});
  }
}

}  // namespace cppwrf::phys::ysu
