// SPDX-License-Identifier: GPL-3.0-or-later
#include "phys/bl_ysu/ysu.hpp"

#include <cstdlib>

#include "core/limits.hpp"

namespace cppwrf::phys::ysu {

// The warp kernel only in the builds that round every operation on its own (CPPWRF_LOCAL_ROUNDING: CUDA FP64 and FP32
// identity, --fmad=false): there it gives the same values as YSURunner. The fast FP32 build (--fmad=true, where ptxas
// contracts a*b + c depending on the code around it) keeps YSURunner.
#if defined(CPPWRF_USE_CUDA) && defined(__CUDACC__) && defined(CPPWRF_LOCAL_ROUNDING)
#define CPPWRF_YSU_WARP_KERNEL 1
#endif
#if defined(CPPWRF_YSU_WARP_KERNEL)
namespace {
// One warp per column (WarpPar), W columns per block, the column arrays in static shared memory (the launch's dynamic
// shared memory carries the fatal-flag slot, core/backend.hpp). Columns are numbered i fastest within the range.
template <int ML, int W>
__global__ void __launch_bounds__(32 * W) k_ysu_warp(YSUKernel k, Range2D r) {
  __shared__ real sh[W][kYsuArrays * (ML + 1)];
  const int w = threadIdx.y, lane = threadIdx.x;
  const long ni = r.i1 - r.i0;
  const long col = long(blockIdx.x) * W + w;
  const int j = r.j0 + int(col / ni), i = r.i0 + int(col % ni);
  if (j >= r.j1) return;  // the whole warp
  CPPWRF_KFUNCTOR(YSUKernel, kl, k);  // nvcc 13.1: a local copy (core/backend.hpp)
  kl.compute<ML>(i, j, WarpPar{lane, sh[w]});
}
template <int ML, int W> void launch_warp(Range2D r, const YSUKernel& k) {
  tile::clip(r);
  if (r.i1 <= r.i0 || r.j1 <= r.j0) return;
  const long ncol = long(r.i1 - r.i0) * long(r.j1 - r.j0);
  static thread_local const bool reserved =
      (detail::reserve_local_memory(reinterpret_cast<const void*>(&k_ysu_warp<ML, W>), "YSU warp"), true);
  (void)reserved;
  const bool kt = ktime::on();
  if (kt) ktime::begin();
  k_ysu_warp<ML, W><<<unsigned((ncol + W - 1) / W), dim3(32, W, 1), detail::fatal_launch_smem(), gpu_launch_stream()>>>(k, r);
  gpu_check_launch("ysu warp");
  if (kt) ktime::end("YSU warp");
}
// CPPWRF_YSU_WARP=0: the one-thread-per-column kernel (YSURunner), as before (the same results)
bool ysu_warp_on() {
  static const bool on = [] {
    const char* e = std::getenv("CPPWRF_YSU_WARP");
    return !(e && *e == '0');
  }();
  return on;
}
}  // namespace
#endif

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
    real rv) {
  check_limit("YSU", "nz", nz, kMaxLevels);

  YSUKernel kernel{
      ux, vx, tx, qvx, qcx, qix, p2d, p2di, pi2d, dz8w2d, rthraten,
      psfcpa, znt, ust, psim, psih, xland, hfx, qfx, wspd, br,
      u10, v10, uox, vox, ctopo, ctopo2,
      utnp, vtnp, ttnp, qvtnp, qctnp, qitnp, exch_hx, exch_mx,
      hpbl, kpbl1d, wstar, delta, dusfc, dvsfc, dtsfc, dqsfc,
      dt, nz, f_qc, f_qi, ysu_topdown_pblmix, have_surface_diag,
      cp, g, rovcp, rd, rovg, ep1, ep2, karman, xlv, rv};

#if defined(CPPWRF_YSU_WARP_KERNEL)
  if (ysu_warp_on()) {
    if (nz <= 48) launch_warp<48, 2>(range, kernel);
    else launch_warp<kMaxLevels, 1>(range, kernel);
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
