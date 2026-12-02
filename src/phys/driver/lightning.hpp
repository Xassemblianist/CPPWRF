// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// lightning_option 1, 2, 3, 11: WRF 4.8.0 phys/module_lightning_driver.F (lightning_driver, countCells) with
// module_ltng_crmpr92.F (ltng_crmpr92w, ltng_crmpr92z), module_ltng_cpmpr92z.F (ltng_cpmpr92z), module_ltng_lpi.F
// (calclpi, calc_lpi) and module_ltng_iccg.F (iccg_user_prescribed, iccg_boccippio). diagnostics_driver calls the
// driver first, at the end of the step, on the patch (ips..ipe, jps..jpe, kps..kpe). C++ k = Fortran k - 1, i, j
// 0-based. REAL as `real`, in WRF's order of operations; x**4.5 and x**4.9 are pow (WRF's -r8 objects call the
// scalar pow, no libmvec lanes), x**2 is x * x.
// The patch loops of WRF include the staggered ends: the unused mass column i = ide, row j = jde and level k = kde.
// REFL_10CM is 0 there (no scheme writes it: countCells counts no cell there and no flash is put there) and so is
// the vertical velocity in that column and row (the solver, zero_grad_bdy and spec_bdy_final stop at ide - 1, jde -
// 1): the maximum of ltng_crmpr92w takes 0 among its values. Flash rates and counts of those points are in no file.
// The inputs: grid%t_phy and grid%z of phy_prep (step start), grid%z replaced over the microphysics box by
// moist_physics_prep_em's (as are solve_em's pi_phy and dz8w; th_phy after the microphysics), the new w_2 and moist
// species, REFL_10CM of the last history step (diag_flag), Grell-3D's KTOP_DEEP of the last cumulus call.
#include "core/backend.hpp"
#include "core/field.hpp"
#include "core/libm.hpp"

#include <cmath>

namespace cppwrf::phys::driver::ltng {

// the three-dimensional inputs, each with the microphysics box (moist_physics_prep_em) and phy_prep elsewhere
struct LtngIn {
  View3<const real> z_prep, z_mp, th_prep, th_mp, pi_prep, pi_mp, dz_prep, dz_mp;
  int mi0 = 0, mi1 = 0, mj0 = 0, mj1 = 0;  // the microphysics box (empty without microphysics)
  CPPWRF_HD bool in_mp(int i, int j) const { return i >= mi0 && i < mi1 && j >= mj0 && j < mj1; }
  CPPWRF_HD real z(int i, int j, int k) const { return in_mp(i, j) ? z_mp(i, j, k) : z_prep(i, j, k); }
  CPPWRF_HD real th(int i, int j, int k) const { return in_mp(i, j) ? th_mp(i, j, k) : th_prep(i, j, k); }
  CPPWRF_HD real pi(int i, int j, int k) const { return in_mp(i, j) ? pi_mp(i, j, k) : pi_prep(i, j, k); }
  CPPWRF_HD real dz(int i, int j, int k) const { return in_mp(i, j) ? dz_mp(i, j, k) : dz_prep(i, j, k); }
};

// the scratch buffer: cellcount(k) for k = 1 .. kde (C++ 0 .. nz), the maximum of w per level, then the CRM results
inline std::size_t work_size(int nz) { return std::size_t(2 * (nz + 1) + 4); }

// countCells (REFL_10CM > 20 dBZ, per level over the patch) and the maximum of w_2 per level (ltng_crmpr92w's maxval
// over the patch, 0 of the unused column among the values): one thread per level k = 0 .. nz (cellcount(kde) = 0)
struct KCountCells {
  View3<const real> refl, w;
  real* work;
  int nx, ny, nz;
  bool has_refl;
  CPPWRF_HD void operator()(int, int, int k) const {
    real c = real(0.);
    real wm = real(0.);
    for (int j = 0; j < ny; ++j)
      for (int i = 0; i < nx; ++i) {
        if (has_refl && k < nz && refl(i, j, k) > real(20.)) c = c + real(1);
        const real x = w(i, j, k);
        if (x > wm) wm = x;
      }
    work[k] = c;
    work[nz + 1 + k] = wm;
  }
};

// ltng_crmpr92w / ltng_crmpr92z up to ave_fr (one thread): work[2 (nz + 1)] = ave_fr, [+1] = k_maxcount (C++ k),
// [+2] = 1 when some level has a cell (else no flash anywhere)
struct KCrmTotal {
  View3<const real> refl, t;
  LtngIn in;
  BView2<const real> ht;
  View2<const real> xland;
  real* work;
  int nx, ny, nz, option;
  CPPWRF_HD void operator()(int, int, int) const {
    const real* cellcount = work;
    real* out = work + 2 * (nz + 1);
    out[0] = real(0.); out[1] = real(0.); out[2] = real(0.);
    real mx = cellcount[0];
    for (int k = 1; k <= nz; ++k)
      if (cellcount[k] > mx) mx = cellcount[k];
    if (mx == real(0.)) return;  // IF ( maxval(cellcount(kps:kpe)) .eq. 0 ) RETURN
    real total_fr;
    if (option == 1) {  // ltng_crmpr92w: wmax = maxval(w(ips:ipe,kps:kpe,jps:jpe))
      real wmax = work[nz + 1];
      for (int k = 1; k <= nz; ++k)
        if (work[nz + 1 + k] > wmax) wmax = work[nz + 1 + k];
      total_fr = real(5.7e-6) * libm::pow(wmax, real(4.5));
    } else {  // ltng_crmpr92z: the reflectivity cloud top at the highest level with a cell
      int k = nz;
      while (cellcount[k] == real(0.) && k > 0) k = k - 1;
      real zmax = real(0.);
      real mostlyland = real(0.);
      int count = 0;
      for (int i = 0; i < nx; ++i)
        for (int j = 0; j < ny; ++j)
          if (refl(i, j, k) > real(20.) && t(i, j, k) < real(273.15)) {
            const real zz = in.z(i, j, k) - ht(i, j);
            if (zz > zmax) zmax = in.z(i, j, k) - ht(i, j);
            count = count + 1;
            mostlyland = mostlyland + xland(i, j);
          }
      mostlyland = mostlyland / real(count);  // 0 / 0 = NaN without such a point: the marine equation
      zmax = zmax * real(1.e-3);
      if (mostlyland < real(1.5)) total_fr = real(3.44E-5) * libm::pow(zmax, real(4.9));
      else total_fr = real(6.57E-6) * libm::pow(zmax, real(4.9));
    }
    int k_maxcount = 0;
    real maxcount = cellcount[0];
    for (int k = 1; k <= nz; ++k)
      if (cellcount[k] > maxcount) {
        k_maxcount = k;
        maxcount = cellcount[k];
      }
    out[0] = total_fr / maxcount / real(60.);
    out[1] = real(k_maxcount);
    out[2] = real(1.);
  }
};

// the flash rate of a column (CRM: ave_fr where the reflectivity at k_maxcount exceeds 20 dBZ; CPM: from the cloud top
// KTOP_DEEP), its IC:CG partition, flashrate_factor and the accumulated counts
struct KFlash {
  View3<const real> refl, t;
  LtngIn in;
  BView2<const real> ht;
  View2<const real> xland, xlat, xlong;
  View2<const int> ktop_deep;
  const real* work;
  View2<real> ic_rate, cg_rate, ic_count, cg_count;
  int nz, option, iccg_method;
  real dx, dy, cldtop_adjustment, iccg_num, iccg_den, factor, ltng_dt;
  CPPWRF_HD void operator()(int i, int j) const {
    real total = real(0.);
    if (option == 1 || option == 2) {
      const real* out = work + 2 * (nz + 1);
      if (out[2] != real(0.)) {
        const int km = int(out[1]);
        if (refl(i, j, km) > real(20.)) total = out[0];
      }
    } else {  // 11: ltng_cpmpr92z
      const real dA = dx * dy / real(1E6);
      const int klnb = ktop_deep(i, j);  // Fortran level (0: no cloud top)
      if (klnb >= 1 && klnb <= nz && t(i, j, klnb - 1) < real(273.15)) {
        const real zkm = (in.z(i, j, klnb - 1) - ht(i, j)) / real(1E3) + cldtop_adjustment;
        if (zkm > real(0.)) {
          if (xland(i, j) < real(1.5)) total = real(3.44E-5) * libm::pow(zkm, real(4.9)) / real(60.);
          else total = real(6.57E-6) * libm::pow(zkm, real(4.9)) / real(60.);
        }
      }
      total = total * dA / real(1296.);
    }
    real ic = real(0.), cg = real(0.);
    if (iccg_method == 1) {  // iccg_user_prescribed
      if (iccg_den == real(0.)) {
        ic = total;
      } else if (iccg_num == real(0.)) {
        cg = total;
      } else {
        const real ratio = iccg_num / iccg_den;
        if (total != real(0.)) {
          cg = total * (real(1.) / (ratio + real(1.)));
          ic = total - cg;
        }
      }
    } else if (total > real(0.)) {  // iccg_boccippio (iccg_method 0 and 2)
      const real prescribed_ratio = iccg_num / iccg_den;
      const real lat = xlat(i, j), lon = xlong(i, j);
      if (lat < real(25.) || lat > real(55.) || lon < real(-120.) || lon > real(-70.)) {
        if (iccg_den != real(0.)) cg = total * (real(1.) / (prescribed_ratio + real(1.)));
      } else if (lon > real(-90.) || lon < real(-105.)) {
        cg = total * real(.4);
      } else {
        cg = total * real(.22);
      }
      ic = total - cg;
    }
    ic = ic * factor;
    cg = cg * factor;
    ic_rate(i, j) = ic;
    cg_rate(i, j) = cg;
    ic_count(i, j) = ic_count(i, j) + ic * ltng_dt;
    cg_count(i, j) = cg_count(i, j) + cg * ltng_dt;
  }
};

// calclpi / calc_lpi for a column: the lightning potential index from the vertical velocity and the ice / liquid
// water between 0 and -20 C (t_base = -0., t_top = -20.)
struct KLpi {
  View3<const real> w, qc, qr, qi, qs, qg;
  LtngIn in;
  View2<real> lpi;
  int nz;
  CPPWRF_HD real w1d(int i, int j, int m) const { return m < nz ? w(i, j, m) : real(0.); }  // w1d(0 .. kte-1)
  CPPWRF_HD void operator()(int i, int j) const {
    const real small_num = real(1.e-10);
    real z_full = real(0.);  // height(0)
    real ave_z = real(0.);
    real del_z_tot = real(0.);
    for (int k = 1; k <= nz; ++k) {  // calc_lpi: k = 1 .. nke-1 (nke = kde)
      const real bot = z_full;
      z_full = z_full + in.dz(i, j, k - 1);
      const real del_z = z_full - bot;
      const real w_ave = real(0.5) * (w1d(i, j, k) + w1d(i, j, k - 1));
      const real t3d = in.th(i, j, k - 1) * in.pi(i, j, k - 1) - real(273.16);
      if (t3d <= real(-0.) && t3d > real(-20.)) {
        const real ql = qc(i, j, k - 1) + qr(i, j, k - 1);
        const real qi3 = qi(i, j, k - 1), qs3 = qs(i, j, k - 1), qg3 = qg(i, j, k - 1);
        real den_i = qi3 + qg3;
        real den_s = qs3 + qg3;
        real num_s, num_i;
        if (qs3 <= small_num || qg3 <= small_num) {
          den_s = real(10000.);
          num_s = real(0.);
        } else {
          num_s = std::sqrt(qs3 * qg3);
        }
        if (qi3 <= small_num || qg3 <= small_num) {
          den_i = real(10000.);
          num_i = real(0.);
        } else {
          num_i = std::sqrt(qi3 * qg3);
        }
        const real q_isg = qg3 * (num_i / den_i + num_s / den_s);
        real num, den;
        if (ql <= small_num || q_isg == real(0.)) {
          num = real(0.);
          den = real(10000.);
        } else {
          num = std::sqrt(ql * q_isg);
          den = ql + q_isg;
        }
        del_z_tot = del_z_tot + del_z;
        if (num > real(0.)) ave_z = ave_z + del_z * (real(2.) * num / den) * (w_ave * w_ave);
      }
    }
    if (del_z_tot == real(0.)) del_z_tot = real(100000.);
    lpi(i, j) = ave_z / del_z_tot;
  }
};

}  // namespace cppwrf::phys::driver::ltng
