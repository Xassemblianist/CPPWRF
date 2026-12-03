// SPDX-License-Identifier: GPL-3.0-or-later
// PhysicsSuite::pbl_driver (WRF phys/module_pbl_driver.F)
#include "phys/driver/suite.hpp"

#include "phys/bl_acm/acm.hpp"
#include "phys/bl_boulac/boulac.hpp"
#include "core/column_work.hpp"
#include "phys/bl_gwdo/gwdo.hpp"
#include "phys/bl_gwdo/gwdo_gsl.hpp"
#include "phys/bl_myj/myjpbl.hpp"
#include "phys/bl_qnse/mfshconv.hpp"
#include "phys/bl_qnse/qnsepbl.hpp"
#include "phys/bl_mynn/mynnedmf.hpp"
#include "phys/bl_shinhong/shinhong.hpp"
#include "phys/bl_ysu/ysu.hpp"
#include "phys/driver/wrf_constants.hpp"
#include "phys/fogdes/fogdes.hpp"

#include "phys/driver/suite_internal.hpp"

namespace cppwrf::phys::driver {

using namespace suite_detail;

namespace {

// ---------------------------------------------------------------- pbl_driver
struct KPblPrep {
  C3 u_phy, v_phy, p8w;
  V3 u_phytmp, v_phytmp, rthblten, rublten, rvblten, rqcblten, rqvblten, rqiblten;
  V2 psfc;
  int nz;
  bool flag_qi;
  CPPWRF_HD void operator()(int i, int j) const {
    constexpr real u_frame = real(0.), v_frame = real(0.);
    for (int k = 0; k < nz; ++k) {
      v_phytmp(i, j, k) = v_phy(i, j, k) + v_frame;
      u_phytmp(i, j, k) = u_phy(i, j, k) + u_frame;
    }
    psfc(i, j) = p8w(i, j, 0);
    for (int k = 0; k < nz; ++k) {  // kts..min(kte+1,kde): the field has nz levels, level kde is never read
      rthblten(i, j, k) = real(0.);
      rublten(i, j, k) = real(0.);
      rvblten(i, j, k) = real(0.);
      rqcblten(i, j, k) = real(0.);
      rqvblten(i, j, k) = real(0.);
    }
    if (flag_qi)
      for (int k = 0; k < nz; ++k) rqiblten(i, j, k) = real(0.);
  }
};

// module_pbl_driver.F gwdo (gwd_opt = 1) after the PBL scheme: module_bl_gwdo.F -> bl_gwdo_run
struct KGwdo {
  int nz;
  real dt, dx_factor, cp, g, rd, ep1, pi;
  bool if_nonhyd;
  C3 u, v, t, qv, p, p8w, pi3d, z;
  V3 rublten, rvblten, dtaux3d, dtauy3d;
  C2 var, oc1, oa1, oa2, oa3, oa4, ol1, ol2, ol3, ol4, omax, dx;
  BView2<const real> sina, cosa;
  V2 dusfcg, dvsfcg;
  ColumnWork work{};  // the GPU's column arrays (column_for_work)
  static constexpr std::size_t kWorkBytes = bl_gwdo::kWorkBytes<real>;
  CPPWRF_HD void operator()(int i, int j) const {
    using T = real;  // the lists' element type
    using bl_gwdo::KM;
    CPPWRF_COLUMN_SLOTS(work, i, j)
    CPPWRF_COLUMN_STRUCT(bl_gwdo::GwdoColumn<real>, c, CPPWRF_GWDO_COLUMN)
    for (int k = 0; k <= nz; ++k) c.prsi[k + 1] = p8w(i, j, k);
    for (int k = 0; k < nz; ++k) {
      c.rublten[k + 1] = rublten(i, j, k);
      c.rvblten[k + 1] = rvblten(i, j, k);
      c.uproj[k + 1] = u(i, j, k);
      c.vproj[k + 1] = v(i, j, k);
      c.t1[k + 1] = t(i, j, k);
      c.q1[k + 1] = qv(i, j, k);
      c.prsl[k + 1] = p(i, j, k);
      c.prslk[k + 1] = pi3d(i, j, k);
      c.zl[k + 1] = z(i, j, k);
    }
    c.dxmeter = dx(i, j); c.var = var(i, j); c.oc1 = oc1(i, j); c.sina = sina(i, j); c.cosa = cosa(i, j);
    c.oa2d1 = oa1(i, j); c.oa2d2 = oa2(i, j); c.oa2d3 = oa3(i, j); c.oa2d4 = oa4(i, j);
    c.ol2d1 = ol1(i, j); c.ol2d2 = ol2(i, j); c.ol2d3 = ol3(i, j); c.ol2d4 = ol4(i, j);
    c.omax = omax(i, j);
    bl_gwdo::bl_gwdo_run<real>(c, nz, dx_factor, if_nonhyd, g, cp, rd, ep1, pi, dt, cppwrf_cw_);
    for (int k = 0; k < nz; ++k) {
      rublten(i, j, k) = c.rublten[k + 1];
      rvblten(i, j, k) = c.rvblten[k + 1];
      dtaux3d(i, j, k) = c.dtaux3d[k + 1];
      dtauy3d(i, j, k) = c.dtauy3d[k + 1];
    }
    dusfcg(i, j) = c.dusfcg;
    dvsfcg(i, j) = c.dvsfcg;
  }
};

// module_pbl_driver.F gwdo_gsl (gwd_opt = 3) after the PBL scheme: module_bl_gwdo_gsl.F gwdo_gsl / gwdo2d with
// U3D=u_phy, V3D=v_phy, T3D=t_phy, QV3D=qv_curr, P3D=p_phy, P3DI=p8w, PI3D=pi_phy, Z=z, DZ=dz8w, PBLH=pblh, BR=br,
// XLAND=xland, KPBL2D=kpbl (the PBL scheme's of this call), DT=dtbl, DX=dx (the domain's), the large-scale statistics
// (VAR2D=var2dls ...) and the small-scale ones (VAR2Dss=var2dss ...), spp_pbl = 0
struct KGwdoGsl {
  int nz, kpblmax;
  bool diags;
  real dt, dx, cp, g, rd, ep1, pi;
  C3 u, v, t, qv, p, p8w, pi3d, z, dz;
  V3 rublten, rvblten;
  V3 dtaux3d_ls, dtauy3d_ls, dtaux3d_bl, dtauy3d_bl, dtaux3d_ss, dtauy3d_ss, dtaux3d_fd, dtauy3d_fd;
  C2 var, oc1, oa1, oa2, oa3, oa4, ol1, ol2, ol3, ol4, varss, oa1ss, oa2ss, oa3ss, oa4ss, ol1ss, ol2ss, ol3ss, ol4ss;
  C2 xland, br, pblh;
  View2<const int> kpbl;
  BView2<const real> sina, cosa;
  V2 dusfcg_ls, dvsfcg_ls, dusfcg_bl, dvsfcg_bl, dusfcg_ss, dvsfcg_ss, dusfcg_fd, dvsfcg_fd;
  ColumnWork work{};  // the GPU's column arrays (column_for_work)
  static constexpr std::size_t kWorkBytes = bl_gwdo_gsl::kWorkBytes<real>;
  CPPWRF_HD void operator()(int i, int j) const {
    using T = real;  // the lists' element type
    using bl_gwdo_gsl::KM;
    CPPWRF_COLUMN_SLOTS(work, i, j)
    CPPWRF_COLUMN_STRUCT(bl_gwdo_gsl::GslColumn<real>, c, CPPWRF_GSL_COLUMN)
    for (int k = 0; k <= nz; ++k) c.prsi[k + 1] = p8w(i, j, k);
    for (int k = 0; k < nz; ++k) {
      c.rublten[k + 1] = rublten(i, j, k);
      c.rvblten[k + 1] = rvblten(i, j, k);
      c.uproj[k + 1] = u(i, j, k);
      c.vproj[k + 1] = v(i, j, k);
      c.t1[k + 1] = t(i, j, k);
      c.q1[k + 1] = qv(i, j, k);
      c.prsl[k + 1] = p(i, j, k);
      c.prslk[k + 1] = pi3d(i, j, k);
      c.zl[k + 1] = z(i, j, k);
      c.dz2[k + 1] = dz(i, j, k);
    }
    c.var = var(i, j); c.oc1 = oc1(i, j);
    c.oa2d1 = oa1(i, j); c.oa2d2 = oa2(i, j); c.oa2d3 = oa3(i, j); c.oa2d4 = oa4(i, j);
    c.ol2d1 = ol1(i, j); c.ol2d2 = ol2(i, j); c.ol2d3 = ol3(i, j); c.ol2d4 = ol4(i, j);
    c.varss = varss(i, j);
    c.oa2d1ss = oa1ss(i, j); c.oa2d2ss = oa2ss(i, j); c.oa2d3ss = oa3ss(i, j); c.oa2d4ss = oa4ss(i, j);
    c.ol2d1ss = ol1ss(i, j); c.ol2d2ss = ol2ss(i, j); c.ol2d3ss = ol3ss(i, j); c.ol2d4ss = ol4ss(i, j);
    c.sina = sina(i, j); c.cosa = cosa(i, j); c.xland = xland(i, j); c.br = br(i, j); c.hpbl = pblh(i, j);
    c.kpbl = kpbl(i, j);
    bl_gwdo_gsl::gwdo_gsl_run<real>(c, nz, kpblmax, dx, dt, g, cp, rd, ep1, pi, diags, cppwrf_cw_);
    for (int k = 0; k < nz; ++k) {
      rublten(i, j, k) = c.rublten[k + 1];
      rvblten(i, j, k) = c.rvblten[k + 1];
    }
    if (diags) {
      for (int k = 0; k < nz; ++k) {
        dtaux3d_ls(i, j, k) = c.dtaux3d_ls[k + 1]; dtauy3d_ls(i, j, k) = c.dtauy3d_ls[k + 1];
        dtaux3d_bl(i, j, k) = c.dtaux3d_bl[k + 1]; dtauy3d_bl(i, j, k) = c.dtauy3d_bl[k + 1];
        dtaux3d_ss(i, j, k) = c.dtaux3d_ss[k + 1]; dtauy3d_ss(i, j, k) = c.dtauy3d_ss[k + 1];
        dtaux3d_fd(i, j, k) = c.dtaux3d_fd[k + 1]; dtauy3d_fd(i, j, k) = c.dtauy3d_fd[k + 1];
      }
      dusfcg_ls(i, j) = c.dusfcg_ls; dvsfcg_ls(i, j) = c.dvsfcg_ls;
      dusfcg_bl(i, j) = c.dusfcg_bl; dvsfcg_bl(i, j) = c.dvsfcg_bl;
      dusfcg_ss(i, j) = c.dusfcg_ss; dvsfcg_ss(i, j) = c.dvsfcg_ss;
      dusfcg_fd(i, j) = c.dusfcg_fd; dvsfcg_fd(i, j) = c.dvsfcg_fd;
    }
  }
};

// module_pbl_driver.F SHINHONGSCHEME: module_bl_shinhong.F shinhong -> bl_shinhong_run with U3D=u_phytmp,
// V3D=v_phytmp, T3D=t_phy, QV3D / QC3D / QI3D = qv_curr / qc_curr / qi_curr (zero without qc / qi), P3D=p_phy
// (grid%p_hyd), P3DI=p8w (grid%p_hyd_w), PI3D=pi_phy, DZ8W=dz8w, PSFC=psfc, PSIM=fm, PSIH=fhh, CORF=f, DX=dx2d,
// UOCE / VOCE, CTOPO / CTOPO2, RTHRATEN, DT=dtbl. The input TKE is the column's TKE_PBL, as in WRF with the fix of
// wrf-model/WRF pull request 2376 (v4.8.1: tke_hv(i,k) = tke(i,k,j); el_hv, bl_shinhong_run's el_pbl, is set to 0
// there before it is read). Stock WRF 4.8.0 passes its uninitialised local tke_hv instead, so its TKE_PBL / EL_PBL
// depend on the tiling and the heap's contents
struct KShinHong {
  int nz;
  bl_shinhong::ShinHongParams<real> prm;
  C3 u, v, t, qv, qc, qi, p, p8w, pi3d, dz8w, rthraten;
  C2 psfc, znt, ust, psim, psih, xland, hfx, qfx, wspd, br, dx, uoce, voce, ctopo, ctopo2;
  BView2<const real> corf;  // the Coriolis parameter f (base state)
  V2 u10, v10, pblh, wstar, delta;
  View2<int> kpbl;
  V3 rublten, rvblten, rthblten, rqvblten, rqcblten, rqiblten, exch_h, exch_m, tke, el;
  ColumnWork work{};  // the GPU's column arrays (column_for_work)
  static constexpr std::size_t kWorkBytes = bl_shinhong::kWorkBytes<real>;
  CPPWRF_HD void operator()(int i, int j) const {
    using T = real;  // the lists' element type
    using bl_shinhong::KM;
    CPPWRF_COLUMN_SLOTS(work, i, j)
    CPPWRF_COLUMN_STRUCT(bl_shinhong::ShinHongColumn<real>, c, CPPWRF_SHINHONG_COLUMN)
    for (int k = 0; k <= nz; ++k) c.p2di[k + 1] = p8w(i, j, k);
    for (int k = 0; k < nz; ++k) {
      c.ux[k + 1] = u(i, j, k);
      c.vx[k + 1] = v(i, j, k);
      c.tx[k + 1] = t(i, j, k);
      c.qvx[k + 1] = qv(i, j, k);
      c.qcx[k + 1] = qc(i, j, k);
      c.qix[k + 1] = qi(i, j, k);
      c.p2d[k + 1] = p(i, j, k);
      c.pi2d[k + 1] = pi3d(i, j, k);
      c.dz8w2d[k + 1] = dz8w(i, j, k);
      c.rthraten[k + 1] = rthraten(i, j, k);
      c.tke[k + 1] = tke(i, j, k);
    }
    c.psfcpa = psfc(i, j); c.znt = znt(i, j); c.ust = ust(i, j); c.psim = psim(i, j); c.psih = psih(i, j);
    c.xland = xland(i, j); c.hfx = hfx(i, j); c.qfx = qfx(i, j); c.wspd = wspd(i, j); c.br = br(i, j);
    c.corf = corf(i, j); c.dxmeter = dx(i, j); c.uox = uoce(i, j); c.vox = voce(i, j); c.ctopo = ctopo(i, j);
    c.ctopo2 = ctopo2(i, j); c.u10 = u10(i, j); c.v10 = v10(i, j);
    bl_shinhong::shinhong_run<real>(c, nz, prm, cppwrf_cw_);
    for (int k = 0; k < nz; ++k) {
      rublten(i, j, k) = c.utnp[k + 1];
      rvblten(i, j, k) = c.vtnp[k + 1];
      rthblten(i, j, k) = c.ttnp[k + 1];
      rqvblten(i, j, k) = c.qvtnp[k + 1];
      rqcblten(i, j, k) = c.qctnp[k + 1];
      rqiblten(i, j, k) = c.qitnp[k + 1];
      exch_h(i, j, k) = c.exch_hx[k + 1];
      exch_m(i, j, k) = c.exch_mx[k + 1];
      tke(i, j, k) = c.tke[k + 1];
      el(i, j, k) = c.el_pbl[k + 1];
    }
    u10(i, j) = c.u10; v10(i, j) = c.v10; pblh(i, j) = c.hpbl; kpbl(i, j) = c.kpbl; wstar(i, j) = c.wstar;
    delta(i, j) = c.delta;
  }
};

// module_bl_mynnedmf_driver.F90 mynnedmf_driver for one column (j = row): the surface-flux limits,
// mynnedmf_pre_run, mynnedmf and mynnedmf_post_run (flag_qc = flag_qi = flag_qs = .true.); the model levels
// k = 0 .. nz-1 are the scheme's k = 1 .. kte
struct KMynnPbl {
  int nz, initflag;
  mynnedmf::Options op;
  int tke_budget = 0, bl_mynn_output = 0;
  V3 edmf_a, edmf_w, edmf_thl, edmf_qt, edmf_ent, edmf_qc;  // bl_mynn_output > 0
  V3 qshear, qbuoy, qdiss, qwt, dqke;                        // tke_budget = 1
  real delt, dx;
  C3 dz8w, u, v, w, th, t, p, pi, rho, qv, qc, qi, qs;
  C2 xland, tsk, psfc, ust, hfx, qfx, wspd, uoce, voce;
  V3 qke, el, sh3d, sm3d, exch_h, exch_m, tsq, qsq, cov, qc_bl, qi_bl, cldfra_bl;
  V3 rublten, rvblten, rthblten, rqvblten, rqcblten, rqiblten;
  V2 pblh, maxwidth, maxmf, ztop_plume, excess_h, excess_q;
  View2<int> kpbl;
  V3 qke_adv_1, qke_adv_2;  // the scalar qke_adv (State q_1 / q_2), when present
  bool has_qke_adv = false;
  ColumnWork work{};  // the GPU's work buffer of mynnedmf's parts (mynnedmf::Column, Work, Slots)
  // mynnedmf_driver before mynnedmf at level k (1 .. kte): the column and mynnedmf_pre_run (qv1 .. qs1 are the moist
  // fields themselves: the PBL scheme does not change them)
  template <int K>
  CPPWRF_HD void pre_level(int i, int j, int k, mynnedmf::Column<K>& c) const {
    using namespace mynnedmf;
    const int kk = k - 1;
    c.dz[k] = dz8w(i, j, kk); c.u[k] = u(i, j, kk); c.v[k] = v(i, j, kk); c.w[k] = w(i, j, kk);
    c.th[k] = th(i, j, kk); c.tk[k] = t(i, j, kk); c.pres[k] = p(i, j, kk); c.ex[k] = pi(i, j, kk);
    c.rho[k] = rho(i, j, kk);
    if (initflag == 0) {  // .or. restart
      c.qc_bl[k] = qc_bl(i, j, kk); c.qi_bl[k] = qi_bl(i, j, kk); c.cldfra_bl[k] = cldfra_bl(i, j, kk);
      c.qke[k] = qke(i, j, kk); c.qsq[k] = qsq(i, j, kk); c.tsq[k] = tsq(i, j, kk); c.cov[k] = cov(i, j, kk);
      c.sh[k] = sh3d(i, j, kk); c.sm[k] = sm3d(i, j, kk); c.kh[k] = exch_h(i, j, kk); c.km[k] = exch_m(i, j, kk);
      c.el[k] = el(i, j, kk);
      // bl_mynn_tkeadvect: the advected scalar qke_adv (grid%scalar), else qke
      c.qke_adv[k] = op.tkeadvect ? qke_adv_2(i, j, kk) : qke(i, j, kk);
    }
    // mynnedmf_pre_run
    const real qv1 = qv(i, j, kk), qc1 = qc(i, j, kk), qi1 = qi(i, j, kk), qs1 = qs(i, j, kk);
    c.sqv[k] = qv1 / (one + qv1);
    c.sqc[k] = qc1 / (one + qv1);
    c.sqi[k] = qi1 / (one + qv1);
    c.sqs[k] = qs1 / (one + qv1);
  }
  // the column's values: the surface-flux limits (hfx1, qfx1), pblh, kpbl
  CPPWRF_HD void pre_column(int i, int j, real& pblh1, int& kpbl1, real& hfx1, real& qfx1) const {
    hfx1 = hfx(i, j);
    if (hfx1 > real(1200.)) hfx1 = real(1200.);
    if (hfx1 < real(-600.)) hfx1 = real(-600.);
    qfx1 = qfx(i, j);
    if (qfx1 > real(9e-4)) qfx1 = real(9e-4);
    if (qfx1 < real(-3e-4)) qfx1 = real(-3e-4);
    pblh1 = pblh(i, j);
    kpbl1 = kpbl(i, j);
  }
  // mynnedmf_post_run and the outputs at level k (1 .. kte)
  template <int K>
  CPPWRF_HD void post_level(int i, int j, int k, mynnedmf::Column<K>& c) const {
    using namespace mynnedmf;
    const int kk = k - 1;
    {  // mynnedmf_post_run
      const real qv1 = qv(i, j, kk), qc1 = qc(i, j, kk), qi1 = qi(i, j, kk);
      const real sq = qv1 / (one + qv1);
      const real sqv = sq + c.dqv[k] * delt;
      const real rq = sqv / (one - sqv);
      c.dqv[k] = (rq - qv1) / delt;
      real sqx = qc1 / (one + qv1);
      real sqn = sqx + c.dqc[k] * delt;
      c.dqc[k] = (sqn * (one + sqv) - qc1) / delt;
      sqx = qi1 / (one + qv1);
      sqn = sqx + c.dqi[k] * delt;
      c.dqi[k] = (sqn * (one + sqv) - qi1) / delt;
    }
    qke(i, j, kk) = c.qke[k]; el(i, j, kk) = c.el[k]; sh3d(i, j, kk) = c.sh[k]; sm3d(i, j, kk) = c.sm[k];
    exch_h(i, j, kk) = c.kh[k]; exch_m(i, j, kk) = c.km[k]; tsq(i, j, kk) = c.tsq[k]; qsq(i, j, kk) = c.qsq[k];
    cov(i, j, kk) = c.cov[k];
    rublten(i, j, kk) = c.du[k]; rvblten(i, j, kk) = c.dv[k]; rthblten(i, j, kk) = c.dth[k];
    rqvblten(i, j, kk) = c.dqv[k]; rqcblten(i, j, kk) = c.dqc[k]; rqiblten(i, j, kk) = c.dqi[k];
    qc_bl(i, j, kk) = c.qc_bl[k] / (one - c.sqv[k]);
    qi_bl(i, j, kk) = c.qi_bl[k] / (one - c.sqv[k]);
    cldfra_bl(i, j, kk) = c.cldfra_bl[k];
    if (tke_budget == 1) {
      dqke(i, j, kk) = c.dqke[k]; qwt(i, j, kk) = c.qwt[k]; qshear(i, j, kk) = c.qshear[k];
      qbuoy(i, j, kk) = c.qbuoy[k]; qdiss(i, j, kk) = c.qdiss[k];
    }
    if (bl_mynn_output > 0) {
      edmf_a(i, j, kk) = c.edmf_a[k]; edmf_w(i, j, kk) = c.edmf_w[k]; edmf_qt(i, j, kk) = c.edmf_qt[k];
      edmf_thl(i, j, kk) = c.edmf_thl[k]; edmf_ent(i, j, kk) = c.edmf_ent[k]; edmf_qc(i, j, kk) = c.edmf_qc[k];
    }
    // qke_adv(i,k,j) = qke_adv1(k) into grid%scalar; rk_update_scalar (rk_step 1) then copies it to the old level
    if (has_qke_adv) qke_adv_2(i, j, kk) = qke_adv_1(i, j, kk) = c.qke_adv[k];
  }
  template <int K>
  CPPWRF_HD void post_column(int i, int j, const mynnedmf::Column<K>& c) const {
    kpbl(i, j) = c.kpbl;
    pblh(i, j) = c.pblh;
    if (op.edmf > 0) {
      maxwidth(i, j) = c.maxwidth; maxmf(i, j) = c.maxmf; ztop_plume(i, j) = c.ztop_plume;
      excess_h(i, j) = c.excess_h; excess_q(i, j) = c.excess_q;
    }
  }
#if !defined(CPPWRF_USE_GPU)
  // the CPU: the column's parts in order (the GPU runs them as the kernels KMynnStage / KMynnLevel below)
  template <int K>
  void column(int i, int j) const {
    using namespace mynnedmf;
    auto c = std::make_unique<Column<K>>();
    auto w = std::make_unique<Work<K>>();
    Scalars sc{};
    real hfx1, qfx1;
    c->kte = nz;
    for (int k = 1; k <= nz; ++k) pre_level<K>(i, j, k, *c);
    pre_column(i, j, c->pblh, c->kpbl, hfx1, qfx1);
    mynnedmf_parts<K>(*c, *w, sc, op, tke_budget, initflag, delt, dx, xland(i, j), tsk(i, j), psfc(i, j), ust(i, j),
                      hfx1, qfx1, wspd(i, j), uoce(i, j), voce(i, j));
    for (int k = 1; k <= nz; ++k) post_level<K>(i, j, k, *c);
    post_column<K>(i, j, *c);
  }
#endif
};

#if defined(CPPWRF_USE_GPU)
// mynnedmf's column parts on the GPU (one thread per column of a column_work_chunks chunk; the work buffer holds the
// column's arrays and scalars from one kernel to the next): S = 0 the driver's column values + stage_a, 1 stage_b,
// 2 stage_b2, 3 stage_c, 4 stage_d + the driver's column outputs
template <int K, int S>
struct KMynnStage {
  KMynnPbl k;
  CPPWRF_HD void operator()([[maybe_unused]] int i, [[maybe_unused]] int j) const {
#if defined(CPPWRF_DEVICE_CODE)
    using namespace mynnedmf;
    CPPWRF_COLUMN_SLOTS(k.work, i, j)
    Slots<K> sl = take_slots<K>(cppwrf_cw_, k.nz);
    Scalars sc{};
    if constexpr (S == 0) {
      real hfx1, qfx1;
      k.pre_column(i, j, sl.c.pblh, sl.c.kpbl, hfx1, qfx1);
      mynnedmf_stage_a<K>(sl.c, sl.w, sc, k.op, k.tke_budget, k.initflag, k.dx, k.xland(i, j), k.ust(i, j), hfx1, qfx1,
                          k.tsk(i, j));
    } else {
      scalars_load<K>(sl, sc);
      if constexpr (S == 1)
        mynnedmf_stage_b<K>(sl.c, sl.w, sc, k.op, k.tke_budget, k.delt, k.dx, k.xland(i, j), k.ust(i, j));
      if constexpr (S == 2)
        mynnedmf_stage_b2<K>(sl.c, sl.w, sc, k.op, k.tke_budget, k.delt, k.dx, k.xland(i, j), k.ust(i, j));
      if constexpr (S == 3) mynnedmf_stage_c<K>(sl.c, sl.w, sc, k.op, k.tke_budget, k.dx, k.xland(i, j));
      if constexpr (S == 4) {
        mynnedmf_stage_d<K>(sl.c, sl.w, sc, k.op, k.tke_budget, k.delt, k.ust(i, j), k.psfc(i, j), k.wspd(i, j),
                            k.uoce(i, j), k.voce(i, j));
        k.template post_column<K>(i, j, sl.c);
      }
    }
    if constexpr (S < 4) scalars_store<K>(sl, sc);
#endif
  }
};

// mynnedmf's level parts on the GPU (one thread per (column, level) of a chunk; MYNN level k = kk + 1)
enum MynnLevelPart { kLoad, kCond, kMfSum, kQcTot, kL2, kBoulac, kTurb, kStore };
template <int K, int L>
struct KMynnLevel {
  KMynnPbl k;
  Range2D chunk;  // column_for's columns of the chunk and its thread blocks (the work buffer's places)
  int bx, by;
  CPPWRF_HD void operator()([[maybe_unused]] int i, [[maybe_unused]] int j, [[maybe_unused]] int kk) const {
#if defined(CPPWRF_DEVICE_CODE)
    using namespace mynnedmf;
    const int lev = kk + 1;
    if constexpr (L == kCond || L == kMfSum || L == kBoulac) {  // k = 1 .. kte-1
      if (lev > k.nz - 1) return;
    } else if constexpr (L == kL2 || L == kTurb) {  // k = 2 .. kte
      if (lev < 2) return;
    }
    ColumnSlots cw(k.work, i, j, chunk, bx, by);
    Slots<K> sl = take_slots<K>(cw, k.nz);
    Scalars sc{};
    if constexpr (L == kCond || L == kMfSum || L == kTurb) scalars_load<K>(sl, sc);
    if constexpr (L == kQcTot || L == kL2) scalars_load_pblh<K>(sl);
    if constexpr (L == kLoad) {
      k.template pre_level<K>(i, j, lev, sl.c);
      mynnedmf_level_pre<K>(lev, sl.c, sl.w, k.op);
    }
    if constexpr (L == kCond) mynnedmf_level_cond<K>(lev, sl.c, sl.w, sc, k.op, k.xland(i, j));
    if constexpr (L == kMfSum) mynnedmf_level_mfsum<K>(lev, sl.c, sl.w, sc, k.op);
    if constexpr (L == kQcTot) mynnedmf_level_qctot<K>(lev, sl.c, sl.w, k.op);
    if constexpr (L == kL2) mynnedmf_level_l2<K>(lev, sl.c, sl.w, k.op, k.xland(i, j));
    if constexpr (L == kBoulac) mynnedmf_level_boulac<K>(lev, sl.c, sl.w);
    if constexpr (L == kTurb) mynnedmf_level_turb<K>(lev, sl.c, sl.w, sc, k.op, k.tke_budget, k.dx, k.xland(i, j));
    if constexpr (L == kStore) k.template post_level<K>(i, j, lev, sl.c);
#endif
  }
};

// mynnedmf_driver on the GPU: the parts of each chunk of columns that fits the work buffer
template <int K>
void run_mynn_gpu(const Range2D& cols, const KMynnPbl& kp) {
  column_work_chunks(cols, mynnedmf::kWorkBytes<K>, [&](const Range2D& c, const ColumnWork& wk) {
    KMynnPbl k = kp;
    k.work = wk;
    const ColumnBlock cb = column_block();
    const Range3D lv{c.i0, c.i1, c.j0, c.j1, 0, k.nz};
    parallel_for(lv, KMynnLevel<K, kLoad>{k, c, cb.x, cb.y});
    column_for(c, KMynnStage<K, 0>{k});
    parallel_for(lv, KMynnLevel<K, kCond>{k, c, cb.x, cb.y});
    column_for(c, KMynnStage<K, 1>{k});
    if (k.op.edmf > 0) parallel_for(lv, KMynnLevel<K, kMfSum>{k, c, cb.x, cb.y});
    column_for(c, KMynnStage<K, 2>{k});
    parallel_for(lv, KMynnLevel<K, kQcTot>{k, c, cb.x, cb.y});
    parallel_for(lv, KMynnLevel<K, kL2>{k, c, cb.x, cb.y});
    column_for(c, KMynnStage<K, 3>{k});
    if (k.op.mixlength == 1) parallel_for(lv, KMynnLevel<K, kBoulac>{k, c, cb.x, cb.y});
    parallel_for(lv, KMynnLevel<K, kTurb>{k, c, cb.x, cb.y});
    column_for(c, KMynnStage<K, 4>{k});
    parallel_for(lv, KMynnLevel<K, kStore>{k, c, cb.x, cb.y});
  });
}
#else
template <int K>
struct KMynnPblRunner {
  KMynnPbl k;
  void operator()(int i, int j) const { k.template column<K>(i, j); }
};
#endif


// module_pbl_driver.F bl_fogdes (grav_settling >= 1) after the PBL scheme and the gravity wave drag:
// the settling of qc_curr with the deposition velocity VDFG of the surface driver, added to RQCBLTEN
struct KBlFogdes {
  C3 qc, dz8w;
  C2 vdfg;
  V3 rqcblten;
  int grav_settling, nz;
  CPPWRF_HD void operator()(int i, int j) const {
    auto q = [&](int k) { return qc(i, j, k); };
    auto dz = [&](int k) { return dz8w(i, j, k); };
    auto dqc = [&](int k) -> real& { return rqcblten(i, j, k); };
    fogdes::bl_fogdes(grav_settling, vdfg(i, j), nz, q, dz, dqc);
  }
};
}  // namespace

// module_pbl_driver.F pbl_driver for YSUSCHEME / MYJPBLSCHEME / QNSEPBLSCHEME / MYNNPBLSCHEME / ACMPBLSCHEME /
// BOULACSCHEME / SHINHONGSCHEME
namespace suite_detail {
std::size_t gwdo_work_bytes() { return KGwdo::kWorkBytes; }
std::size_t gwdo_gsl_work_bytes() { return KGwdoGsl::kWorkBytes; }
std::size_t shinhong_work_bytes() { return KShinHong::kWorkBytes; }
}  // namespace suite_detail

void PhysicsSuite::pbl_driver(dyn::State& s, const dyn::BaseState& b) {
  if (o_.bl_pbl_physics == 0) return;  // module_pbl_driver: no PBL scheme (surface fluxes reach diff_opt 2)
  const Range2D cols = g_.columns();
  // module_pbl_driver.F:910-975: the adaptive time step's first call sets bldtacttime, which moves bldt minutes on
  // after each run by the activation time
  const real curr_secs = wrf_time::real_time<real>(elapsed);
  if (adapt_step_flag && bldtacttime == real(0.)) bldtacttime = curr_secs + real(o_.bldt) * real(60.);
  bool run_param = itimestep == 1 || o_.bldt == 0 || stepbl == 1;
  if (!run_param && !adapt_step_flag) run_param = itimestep % stepbl == 0;
  if (!run_param && adapt_step_flag && curr_secs >= bldtacttime) {
    run_param = true;
    bldtacttime = curr_secs + real(o_.bldt) * real(60);
  }
  if (!run_param) return;
  const real dt = real(g_.dt);
  const real dtbl = o_.bldt == 0 ? dt : (adapt_step_flag ? real(o_.bldt) * real(60) : dt * real(stepbl));
  const bool flag_qc = s.P_QC >= 0, flag_qi = s.P_QI >= 0;
  column_for(cols, KPblPrep{prep.u_phy.cview(), prep.v_phy.cview(), prep.p_hyd_w.cview(), u_phytmp.view(),
                            v_phytmp.view(), pt.rthblten.view(), pt.rublten.view(), pt.rvblten.view(),
                            pt.rqcblten.view(), pt.rqvblten.view(), pt.rqiblten.view(), psfc.view(), g_.nz,
                            flag_qi || o_.bl_pbl_physics == 2});
  if (o_.bl_pbl_physics == 1) {
    using namespace wrfc;
    ysu::YsuBep ysu_bep{};  // flag_bep (sf_urban_physics = 2, 3): BEP's source terms of this step's lsm
    if (bep_) {
      const BepFields& bf = *bep_;
      ysu_bep = {bf.a_u_bep.cview(), bf.a_v_bep.cview(), bf.a_t_bep.cview(), bf.a_q_bep.cview(), bf.b_u_bep.cview(),
                 bf.b_v_bep.cview(), bf.b_t_bep.cview(), bf.b_q_bep.cview(), bf.sf_bep.cview(), bf.vl_bep.cview(),
                 urb_->frc_urb2d.cview()};
    }
    // YSU: U3D=u_phytmp, T3D=t_phy, P3D=p_phy (grid%p_hyd), P3DI=p8w (grid%p_hyd_w), PI3D=pi_phy,
    // PSIM=fm, PSIH=fhh, DT=dtbl
    ysu::run_ysu(u_phytmp.cview(), v_phytmp.cview(), prep.t_phy.cview(), s.q_2[s.P_QV].cview(),
                 flag_qc ? s.q_2[s.P_QC].cview() : zero3_.cview(), flag_qi ? s.q_2[s.P_QI].cview() : zero3_.cview(),
                 prep.p_hyd.cview(), prep.p_hyd_w.cview(), prep.pi_phy.cview(), prep.dz8w.cview(),
                 pt.rthraten.cview(), psfc.cview(), znt.cview(), ust.cview(), fm.cview(), fh.cview(), xland.cview(),
                 hfx.cview(), qfx.cview(), wspd.cview(), br.cview(), u10.view(), v10.view(), uoce.cview(),
                 voce.cview(), ctopo.cview(), ctopo2.cview(), pt.rublten.view(), pt.rvblten.view(),
                 pt.rthblten.view(), pt.rqvblten.view(), pt.rqcblten.view(), pt.rqiblten.view(), exch_h.view(),
                 exch_m.view(), pblh.view(), kpbl.view(), wstar.view(), delta.view(), hol.view(), hol.view(),
                 hol.view(), hol.view(), dtbl, cols, g_.nz, flag_qc, flag_qi, o_.ysu_topdown_pblmix == 1,
                 /*have_surface_diag=*/false, cp, g, rcp, r_d, rovg, ep_1, ep_2, karman,
                 xlv, r_v, bep_ ? &ysu_bep : nullptr);
  } else if (o_.bl_pbl_physics == 2) {
    // MYJPBL (module_pbl_driver.F:1447-1466: DT=dt, STEPBL=stepbl, PMID=p_phy, PINT=p8w, QCI=qi_curr always PRESENT)
    const C2 ht_v = b.ht.uniform() ? slice0(zero3_) : C2{b.ht.data(), int(b.ht.layout().sj)};
    myjpbl::run_myjpbl(
        ht_v, prep.dz8w.cview(), prep.p_hyd.cview(), prep.p_hyd_w.cview(), prep.th_phy.cview(), prep.t_phy.cview(),
        prep.pi_phy.cview(), s.q_2[s.P_QV].cview(), flag_qc ? s.q_2[s.P_QC].cview() : zero3_.cview(),
        flag_qi ? s.q_2[s.P_QI].cview() : zero3_.cview(), prep.u_phy.cview(), prep.v_phy.cview(), prep.rho.cview(),
        tsk.cview(), chklowq.cview(), thz0.cview(), qz0.cview(), uz0.cview(), vz0.cview(), lowlyr.cview(),
        xland.cview(), xice.cview(), snow.cview(), ust.cview(), znt.cview(), akhs.cview(), akms.cview(), lh.cview(),
        qsfc.view(), thz0.view(), qz0.view(), ct.view(), tke_pbl.view(), exch_h.view(), el_pbl.view(), pblh.view(),
        kpbl.view(), mixht.view(), pt.rublten.view(), pt.rvblten.view(), pt.rthblten.view(), pt.rqvblten.view(),
        pt.rqcblten.view(), pt.rqiblten.view(), cols, dt, stepbl, g_.nz, /*has_qi=*/true);
  } else if (o_.bl_pbl_physics == 4) {
    // QNSEPBLSCHEME (module_pbl_driver.F:1549-1592). mfshconv = 1: MFSHCONVPBL first (DT=dt, STEPBL=stepbl,
    // DZ=dz8w, RHO=rho, PMID=p_phy, TH=th_phy, EXNER=pi_phy, QV=qv_curr, HFX, QFX, TKE=tke_pbl, RC_MF; HT, PINT, QC,
    // U and V are not read): it assigns RTHBLTEN / RQVBLTEN (and 0 to RUBLTEN, RVBLTEN, RQCBLTEN: the zeros here);
    // its WTHV / PLM_BL89 (u_phytmp / v_phytmp) are not read by QNSEPBL and are not computed. The tile of its
    // vectorised exner (the libmvec lanes) is the domain's mass points (WRF's references: one patch, one tile).
    if (o_.mfshconv == 1) {
      mfshconv::MFSHCONVKernel km{};
      km.dz = prep.dz8w.cview(); km.rho = prep.rho.cview(); km.pmid = prep.p_hyd.cview(); km.th = prep.th_phy.cview();
      km.exner = prep.pi_phy.cview(); km.qv = s.q_2[s.P_QV].cview(); km.tke = tke_pbl.cview();
      km.hfx = hfx.cview(); km.qfx = qfx.cview(); km.rc_mf = rc_mf.view();
      km.rthblten = pt.rthblten.view(); km.rqvblten = pt.rqvblten.view();
      km.dt = dt; km.stepbl = stepbl; km.nz = g_.nz;
      km.tile_i0 = 0; km.tile_j0 = 0; km.tile_nx = g_.nx; km.tile_n = g_.nx * g_.ny;
      mfshconv::run_mfshconv(km, cols);
    }
    // QNSEPBL: DT=dt, STEPBL=stepbl, PMID=p_phy, PINT=p8w, T=t_phy, EXNER=pi_phy, CWM=qc_curr (zero without qc),
    // U/V=u_phy/v_phy, CORF=f, ELFLX=lh, HFX=hfx; WTHV_MF and LM_BL89 are not read. The tendencies are added to
    // RxBLTEN (zeroed, or the EDKF's).
    const C2 ht_v = b.ht.uniform() ? slice0(zero3_) : C2{b.ht.data(), int(b.ht.layout().sj)};
    qnsepbl::QNSEPBLKernel k{};
    k.ht = ht_v; k.dz = prep.dz8w.cview(); k.pmid = prep.p_hyd.cview(); k.pint = prep.p_hyd_w.cview();
    k.th = prep.th_phy.cview(); k.t = prep.t_phy.cview(); k.exner = prep.pi_phy.cview();
    k.qv = s.q_2[s.P_QV].cview(); k.cwm = flag_qc ? s.q_2[s.P_QC].cview() : zero3_.cview();
    k.u = prep.u_phy.cview(); k.v = prep.v_phy.cview();
    k.tsk = tsk.cview(); k.chklowq = chklowq.cview(); k.corf = b.f.view(); k.xland = xland.cview();
    k.sice = xice.cview(); k.snow = snow.cview(); k.elflx = lh.cview(); k.hfx = hfx.cview(); k.lowlyr = lowlyr.cview();
    k.qsfc = qsfc.view(); k.qz0 = qz0.view(); k.thz0 = thz0.view(); k.uz0 = uz0.view(); k.vz0 = vz0.view();
    k.ustar = ust.view(); k.znt = znt.view(); k.ct = ct.view(); k.akhs = akhs.view(); k.akms = akms.view();
    k.pblh = pblh.view(); k.kpbl = kpbl.view();
    k.tke = tke_pbl.view(); k.exch_h = exch_h.view(); k.exch_m = exch_m.view(); k.el_myj = el_pbl.view();
    k.rublten = pt.rublten.view(); k.rvblten = pt.rvblten.view(); k.rthblten = pt.rthblten.view();
    k.rqvblten = pt.rqvblten.view(); k.rqcblten = pt.rqcblten.view();
    k.dt = dt; k.stepbl = stepbl; k.nz = g_.nz;
    qnsepbl::run_qnsepbl(k, cols);
  } else if (o_.bl_pbl_physics == 5) {
    // MYNNPBLSCHEME (module_pbl_driver.F: initflag = 1 at itimestep 1, delt = dtbl, dz = dz8w, dxc = dx,
    // u = u_phy, v = v_phy, w = w_2, p = p_phy, exner = pi_phy, T3D = t_phy, ts = tsk, ps = psfc)
    if (!flag_qc || !flag_qi || s.P_QS < 0)
      throw std::runtime_error("bl_pbl_physics=5: the microphysics must carry qc, qi and qs");
    KMynnPbl k{};
    k.nz = g_.nz; k.initflag = itimestep == 1 ? 1 : 0; k.delt = dtbl; k.dx = real(g_.dx);
    k.op = o_.mynn; k.tke_budget = o_.tke_budget; k.bl_mynn_output = o_.bl_mynn_output;
    if (o_.tke_budget == 1) {
      k.qshear = qshear.view(); k.qbuoy = qbuoy.view(); k.qdiss = qdiss.view(); k.qwt = qwt.view();
      k.dqke = dqke.view();
    }
    if (o_.bl_mynn_output > 0) {
      k.edmf_a = edmf_a.view(); k.edmf_w = edmf_w.view(); k.edmf_thl = edmf_thl.view(); k.edmf_qt = edmf_qt.view();
      k.edmf_ent = edmf_ent.view(); k.edmf_qc = edmf_qc.view();
    }
    k.dz8w = prep.dz8w.cview(); k.u = prep.u_phy.cview(); k.v = prep.v_phy.cview(); k.w = s.w_2.cview();
    k.th = prep.th_phy.cview(); k.t = prep.t_phy.cview(); k.p = prep.p_hyd.cview(); k.pi = prep.pi_phy.cview();
    k.rho = prep.rho.cview(); k.qv = s.q_2[s.P_QV].cview(); k.qc = s.q_2[s.P_QC].cview();
    k.qi = s.q_2[s.P_QI].cview(); k.qs = s.q_2[s.P_QS].cview();
    k.xland = xland.cview(); k.tsk = tsk.cview(); k.psfc = psfc.cview(); k.ust = ust.cview(); k.hfx = hfx.cview();
    k.qfx = qfx.cview(); k.wspd = wspd.cview(); k.uoce = uoce.cview(); k.voce = voce.cview();
    k.qke = qke.view(); k.el = el_pbl.view(); k.sh3d = sh3d.view(); k.sm3d = sm3d.view(); k.exch_h = exch_h.view();
    k.exch_m = exch_m.view(); k.tsq = tsq.view(); k.qsq = qsq.view(); k.cov = cov.view(); k.qc_bl = qc_bl.view();
    k.qi_bl = qi_bl.view(); k.cldfra_bl = cldfra_bl.view();
    k.rublten = pt.rublten.view(); k.rvblten = pt.rvblten.view(); k.rthblten = pt.rthblten.view();
    k.rqvblten = pt.rqvblten.view(); k.rqcblten = pt.rqcblten.view(); k.rqiblten = pt.rqiblten.view();
    k.pblh = pblh.view(); k.maxwidth = maxwidth.view(); k.maxmf = maxmf.view(); k.ztop_plume = ztop_plume.view();
    k.excess_h = excess_h.view(); k.excess_q = excess_q.view(); k.kpbl = kpbl.view();
    k.has_qke_adv = s.P_QKE_ADV >= 0;
    if (o_.mynn.tkeadvect && !k.has_qke_adv)
      throw std::runtime_error("bl_mynn_tkeadvect: the scalar qke_adv is missing");
    if (k.has_qke_adv) { k.qke_adv_1 = s.q_1[s.P_QKE_ADV].view(); k.qke_adv_2 = s.q_2[s.P_QKE_ADV].view(); }
#if defined(CPPWRF_USE_GPU)
    if (g_.nz <= 48)  // the work arrays sized to the column
      run_mynn_gpu<48>(cols, k);
    else
      run_mynn_gpu<mynnedmf::kMaxLevels>(cols, k);
#else
    if (g_.nz <= 48)
      column_for(cols, KMynnPblRunner<48>{k});
    else
      column_for(cols, KMynnPblRunner<mynnedmf::kMaxLevels>{k});
#endif
    // qke_adv is diffused and advected in this step (WRF: the scalar halo exchange after the PBL)
    if (k.has_qke_adv) tile::exchange(s.q_1[s.P_QKE_ADV], s.q_2[s.P_QKE_ADV]);
  } else if (o_.bl_pbl_physics == 7) {
    // ACMPBLSCHEME (module_pbl_driver.F:1619-1645: XTIME=itimestep, DTPBL=dtbl, U3D=u_phytmp, V3D=v_phytmp,
    // TH3D=th_phy, T3D=t_phy, QV3D / QC3D / QI3D = qv_curr / qc_curr / qi_curr, RR3D=rho, EP1=ep_1, G=g, RD=r_d,
    // CPD=cp; PP3D, PSFC, TSK, GZ1OZ0, PSIM and MUT are passed but not read). WRF stops without qc_curr ('Lack
    // arguments to call ACM2 pbl') and reads an absent qi_curr without ice.
    using namespace wrfc;
    if (!flag_qc || !flag_qi)
      throw std::runtime_error("bl_pbl_physics=7 (ACM2): the microphysics must carry qc and qi (WRF passes qc_curr "
                               "and qi_curr to ACMPBL)");
    acm::AcmKernel ka{};
    ka.us = u_phytmp.cview(); ka.vs = v_phytmp.cview(); ka.theta = prep.th_phy.cview(); ka.tt = prep.t_phy.cview();
    ka.qvs = s.q_2[s.P_QV].cview(); ka.qcs = s.q_2[s.P_QC].cview(); ka.qis = s.q_2[s.P_QI].cview();
    ka.dzf = prep.dz8w.cview(); ka.densx = prep.rho.cview();
    ka.ust = ust.cview(); ka.hfx = hfx.cview(); ka.qfx = qfx.cview(); ka.wspd = wspd.cview();
    ka.pbl = pblh.view(); ka.regime = regime.view(); ka.rmol = rmol.view(); ka.klpbl = kpbl.view();
    ka.exch_h = exch_h.view(); ka.exch_m = exch_m.view();
    ka.utnp = pt.rublten.view(); ka.vtnp = pt.rvblten.view(); ka.ttnp = pt.rthblten.view();
    ka.qvtnp = pt.rqvblten.view(); ka.qctnp = pt.rqcblten.view(); ka.qitnp = pt.rqiblten.view();
    ka.dtpbl = dtbl; ka.ep1 = ep_1; ka.g = g; ka.rd = r_d; ka.cpd = cp;
    ka.xtime = int(itimestep); ka.nz = g_.nz; ka.nx = g_.nx;
    if (g_.nz <= 48)
      column_for(cols, acm::AcmRunner<48>{ka});
    else
      column_for(cols, acm::AcmRunner<acm::kMaxLevels>{ka});
    fatal_check();
  } else if (o_.bl_pbl_physics == 8) {
    // BOULACSCHEME (module_pbl_driver.F:1949-1970): DT=dt (the model step, also with bldt > 0), U_PHY=u_phytmp,
    // V_PHY=v_phytmp, TH_PHY=th_phy, RHO=rho, QV_CURR / QC_CURR (moist(P_QC): zero without qc), USTAR=ust,
    // TKE=tke_pbl, DLK=el_pbl, WU..WQ=wu_tur..wq_tur, idiff = 0; flag_bep (sf_urban_physics = 2, 3): BEP's source
    // terms of this step's lsm (grid% a_*_bep, b_*_bep, dlg_bep (INOUT), dl_u_bep, sf_bep, vl_bep, FRC_URB2D)
    using namespace wrfc;
    boulac::BoulacKernel kb{};
    kb.u_phy = u_phytmp.cview(); kb.v_phy = v_phytmp.cview(); kb.th_phy = prep.th_phy.cview();
    kb.rho = prep.rho.cview(); kb.qv = s.q_2[s.P_QV].cview();
    kb.qc = flag_qc ? s.q_2[s.P_QC].cview() : zero3_.cview(); kb.dz8w = prep.dz8w.cview();
    kb.ust = ust.cview(); kb.hfx = hfx.cview(); kb.qfx = qfx.cview(); kb.pblh = pblh.view();
    kb.tke = tke_pbl.view(); kb.dlk = el_pbl.view(); kb.wu = wu_tur.view(); kb.wv = wv_tur.view();
    kb.wt = wt_tur.view(); kb.wq = wq_tur.view(); kb.exch_h = exch_h.view(); kb.exch_m = exch_m.view();
    kb.rublten = pt.rublten.view(); kb.rvblten = pt.rvblten.view(); kb.rthblten = pt.rthblten.view();
    kb.rqvblten = pt.rqvblten.view(); kb.rqcblten = pt.rqcblten.view();
    kb.dt = dt; kb.cp = cp; kb.g = g; kb.nz = g_.nz;
    if (bep_) {
      BepFields& bf = *bep_;
      kb.bep = true;
      kb.a_u_bep = bf.a_u_bep.cview(); kb.a_v_bep = bf.a_v_bep.cview(); kb.a_t_bep = bf.a_t_bep.cview();
      kb.a_q_bep = bf.a_q_bep.cview(); kb.a_e_bep = bf.a_e_bep.cview(); kb.b_u_bep = bf.b_u_bep.cview();
      kb.b_v_bep = bf.b_v_bep.cview(); kb.b_t_bep = bf.b_t_bep.cview(); kb.b_q_bep = bf.b_q_bep.cview();
      kb.b_e_bep = bf.b_e_bep.cview(); kb.dl_u_bep = bf.dl_u_bep.cview(); kb.sf_bep = bf.sf_bep.cview();
      kb.vl_bep = bf.vl_bep.cview(); kb.dlg_bep = bf.dlg_bep.view(); kb.frc_urb = urb_->frc_urb2d.cview();
    }
    if (g_.nz <= 48)
      column_for(cols, boulac::BoulacRunner<48>{kb});
    else
      column_for(cols, boulac::BoulacRunner<boulac::kMaxLevels>{kb});
  } else if (o_.bl_pbl_physics == 11) {
    // SHINHONGSCHEME (module_pbl_driver.F:1317-1385; module_bl_shinhong.F shinhong): the tendencies, EXCH_H / EXCH_M,
    // PBLH, KPBL, WSTAR, DELTA, U10 / V10 do not depend on the input TKE; TKE_PBL and EL_PBL do (KShinHong)
    using namespace wrfc;
    KShinHong k{};
    k.nz = g_.nz;
    k.prm.dt = dtbl; k.prm.cp = cp; k.prm.g = g; k.prm.rovcp = rcp; k.prm.rd = r_d; k.prm.ep1 = ep_1;
    k.prm.ep2 = ep_2; k.prm.karman = karman; k.prm.xlv = xlv; k.prm.rv = r_v;
    k.prm.f_qc = flag_qc; k.prm.f_qi = flag_qi; k.prm.nonlocal_flux = o_.shinhong_nonlocal_flux;
    k.prm.scu_mixing = o_.shinhong_scu_mixing; k.prm.dissipative_heating = o_.shinhong_ke_dissipation;
    k.u = u_phytmp.cview(); k.v = v_phytmp.cview(); k.t = prep.t_phy.cview(); k.qv = s.q_2[s.P_QV].cview();
    k.qc = flag_qc ? s.q_2[s.P_QC].cview() : zero3_.cview(); k.qi = flag_qi ? s.q_2[s.P_QI].cview() : zero3_.cview();
    k.p = prep.p_hyd.cview(); k.p8w = prep.p_hyd_w.cview(); k.pi3d = prep.pi_phy.cview(); k.dz8w = prep.dz8w.cview();
    k.rthraten = pt.rthraten.cview();
    k.psfc = psfc.cview(); k.znt = znt.cview(); k.ust = ust.cview(); k.psim = fm.cview(); k.psih = fh.cview();
    k.xland = xland.cview(); k.hfx = hfx.cview(); k.qfx = qfx.cview(); k.wspd = wspd.cview(); k.br = br.cview();
    k.corf = b.f.view(); k.dx = dx2d.cview(); k.uoce = uoce.cview(); k.voce = voce.cview(); k.ctopo = ctopo.cview();
    k.ctopo2 = ctopo2.cview();
    k.u10 = u10.view(); k.v10 = v10.view(); k.pblh = pblh.view(); k.wstar = wstar.view(); k.delta = delta.view();
    k.kpbl = kpbl.view();
    k.rublten = pt.rublten.view(); k.rvblten = pt.rvblten.view(); k.rthblten = pt.rthblten.view();
    k.rqvblten = pt.rqvblten.view(); k.rqcblten = pt.rqcblten.view(); k.rqiblten = pt.rqiblten.view();
    k.exch_h = exch_h.view(); k.exch_m = exch_m.view(); k.tke = tke_pbl.view(); k.el = el_pbl.view();
    column_for_work(cols, k);
  }
  if (o_.gwd_opt == 1) {
    using namespace wrfc;
    KGwdo k{};
    k.nz = g_.nz; k.dt = dtbl; k.dx_factor = real(o_.gwd_dx_factor); k.if_nonhyd = o_.gwd_if_nonhyd;
    k.cp = cp; k.g = g; k.rd = r_d; k.ep1 = ep_1; k.pi = real(3.141592653);
    k.u = prep.u_phy.cview(); k.v = prep.v_phy.cview(); k.t = prep.t_phy.cview(); k.qv = s.q_2[s.P_QV].cview();
    k.p = prep.p_hyd.cview(); k.p8w = prep.p_hyd_w.cview(); k.pi3d = prep.pi_phy.cview(); k.z = prep.z.cview();
    k.rublten = pt.rublten.view(); k.rvblten = pt.rvblten.view();
    k.dtaux3d = dtaux3d.view(); k.dtauy3d = dtauy3d.view();
    k.var = var2d.cview(); k.oc1 = oc12d.cview(); k.oa1 = oa1.cview(); k.oa2 = oa2.cview(); k.oa3 = oa3.cview();
    k.oa4 = oa4.cview(); k.ol1 = ol1.cview(); k.ol2 = ol2.cview(); k.ol3 = ol3.cview(); k.ol4 = ol4.cview();
    k.omax = elvmax.cview(); k.dx = dx2d.cview(); k.sina = b.sina.view(); k.cosa = b.cosa.view();
    k.dusfcg = dusfcg.view(); k.dvsfcg = dvsfcg.view();
    column_for_work(cols, k);
  }
  if (o_.gwd_opt == 3) {
    using namespace wrfc;
    KGwdoGsl k{};
    k.nz = g_.nz; k.dt = dtbl; k.dx = real(g_.dx); k.diags = o_.gwd_diags == 1;
    k.kpblmax = 0;  // gwdo_gsl: the last level with znu > 0.6, plus 1
    for (int kk = 1; kk <= g_.nz; ++kk)
      if (real(b.znu[kk - 1]) > real(0.6)) k.kpblmax = kk + 1;
    k.cp = cp; k.g = g; k.rd = r_d; k.ep1 = ep_1; k.pi = real(3.141592653);
    k.u = prep.u_phy.cview(); k.v = prep.v_phy.cview(); k.t = prep.t_phy.cview(); k.qv = s.q_2[s.P_QV].cview();
    k.p = prep.p_hyd.cview(); k.p8w = prep.p_hyd_w.cview(); k.pi3d = prep.pi_phy.cview(); k.z = prep.z.cview();
    k.dz = prep.dz8w.cview();
    k.rublten = pt.rublten.view(); k.rvblten = pt.rvblten.view();
    if (k.diags) {
      k.dtaux3d_ls = dtaux3d_ls.view(); k.dtauy3d_ls = dtauy3d_ls.view(); k.dtaux3d_bl = dtaux3d_bl.view();
      k.dtauy3d_bl = dtauy3d_bl.view(); k.dtaux3d_ss = dtaux3d_ss.view(); k.dtauy3d_ss = dtauy3d_ss.view();
      k.dtaux3d_fd = dtaux3d_fd.view(); k.dtauy3d_fd = dtauy3d_fd.view();
      k.dusfcg_ls = dusfcg_ls.view(); k.dvsfcg_ls = dvsfcg_ls.view(); k.dusfcg_bl = dusfcg_bl.view();
      k.dvsfcg_bl = dvsfcg_bl.view(); k.dusfcg_ss = dusfcg_ss.view(); k.dvsfcg_ss = dvsfcg_ss.view();
      k.dusfcg_fd = dusfcg_fd.view(); k.dvsfcg_fd = dvsfcg_fd.view();
    }
    k.var = var2dls.cview(); k.oc1 = oc12dls.cview(); k.oa1 = oa1ls.cview(); k.oa2 = oa2ls.cview();
    k.oa3 = oa3ls.cview(); k.oa4 = oa4ls.cview(); k.ol1 = ol1ls.cview(); k.ol2 = ol2ls.cview(); k.ol3 = ol3ls.cview();
    k.ol4 = ol4ls.cview(); k.varss = var2dss.cview(); k.oa1ss = oa1ss.cview(); k.oa2ss = oa2ss.cview();
    k.oa3ss = oa3ss.cview(); k.oa4ss = oa4ss.cview(); k.ol1ss = ol1ss.cview(); k.ol2ss = ol2ss.cview();
    k.ol3ss = ol3ss.cview(); k.ol4ss = ol4ss.cview();
    k.xland = xland.cview(); k.br = br.cview(); k.pblh = pblh.cview(); k.kpbl = kpbl.cview();
    k.sina = b.sina.view(); k.cosa = b.cosa.view();
    column_for_work(cols, k);
  }
  if (o_.grav_settling >= 1) {
    if (!flag_qc) throw std::runtime_error("grav_settling: the microphysics must carry qc (qc_curr)");
    column_for(cols, KBlFogdes{s.q_2[s.P_QC].cview(), prep.dz8w.cview(), vdfg.cview(), pt.rqcblten.view(),
                               o_.grav_settling, g_.nz});
  }
}

}  // namespace cppwrf::phys::driver
