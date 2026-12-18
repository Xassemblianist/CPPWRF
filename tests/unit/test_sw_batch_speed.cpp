// SPDX-License-Identifier: GPL-3.0-or-later
// RrtmgSwBatch (src/phys/ra_rrtmg_sw/rrtmg_sw_batch.cpp; GPU builds: the device kernels, CPU builds: the same stages
// under OpenMP) with its optional g-point / level forms (SwBatchForms speed = kSwSfcDir, kSwReuse, both: the model's
// CPPWRF_SW_SFCDIR / CPPWRF_SW_REUSE) against the default forms of the same build, every output byte for byte:
// rthraten, rthratenc, gsw, the 8 TOA / surface fluxes, the cloud forcing and the 7 surface diagnostics (swvisdir,
// swvisdif, swnirdir, swnirdif, swddir, swddif, swddirc), the output arrays prefilled with NaN (a column the batch
// skips keeps it in both). Each form with KSwGpoint and KSwGpointGather, and on GPU builds all launch pad values
// (0, 10, 16, 24, 32 KB: parallel_for_pad for F = 0 and sw_launch_pad16 padded-16 / unpadded fallback for optional
// forms). Persistent RrtmgScratch is poisoned with NaN / non-zero garbage before every run so single- and multi-chunk
// launches never depend on freshly zeroed buffers; multi-step reuse on one RrtmgSwBatch instance (flipping day/cloudy
// <-> night/clear columns) and RrtmgLwBatch -> RrtmgSwBatch shared scratch reuse are checked too.
// Regimes: multi-chunk (d44, >= 2 chunks) with both mcica_par = 0 and mcica_par = 1 (model default), cldovrlp 0..5
// (with idcor = 1 for cldovrlp 4), tile slice [37, 2093), re_cloud / re_ice / re_snow (inflag 3..5, iceflag 4 / 5
// including P3 snow-from-ice and snow optics), o3input = 2, split3 (WSM3 with qr, no qi / qs), absent qc / qi / qs
// (nullptr), icloud = 0, aerosols (aer_opt 1 ecaer, 2 / 3 aerp: kSwSfcDir only), nl = 45..48 (all four remainders mod
// SW_GATHER_CH = 4), nl = 49 (exact kSwSpeedMaxLayers + 1 boundary: flags = 0), and nl = 60 (flags = 0).
// A device-side stage check verifies the batch's own taumol_sw outputs hit both kSwReuse fast/fallback clear-layer
// branches, cloudy all_fast (clear_from_zdbt) and non-all_fast subcolumns, and cloudy layers.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include "core/backend.hpp"
#include "core/data_dir.hpp"
#include "core/precision.hpp"
#include "phys/ra_rrtmg_common/batch_memory.hpp"
#include "phys/ra_rrtmg_lw/rrtmg_lw.hpp"
#include "phys/ra_rrtmg_lw/rrtmg_lw_batch.hpp"
#include "phys/ra_rrtmg_lw/rrtmg_lw_tables.hpp"
#include "phys/ra_rrtmg_sw/rrtmg_sw.hpp"
#include "phys/ra_rrtmg_sw/rrtmg_sw_batch.hpp"
#include "phys/ra_rrtmg_sw/rrtmg_sw_tables.hpp"

using namespace cppwrf;
using namespace cppwrf::phys;

static int fails = 0;

namespace {

// a device (GPU builds) or host copy of a host vector
struct Dev {
  rb* p = nullptr;
  std::size_t n = 0;
  explicit Dev(const std::vector<rb>& h) : n(h.size()) {
    p = static_cast<rb*>(dev_alloc(n * sizeof(rb)));
    copy_to_dev(p, h.data(), n * sizeof(rb));
  }
  ~Dev() { dev_free(p); }
  Dev(const Dev&) = delete;
  Dev& operator=(const Dev&) = delete;
  std::vector<rb> host() const {
    std::vector<rb> h(n);
    copy_to_host(h.data(), p, n * sizeof(rb));
    return h;
  }
};

struct Domain {
  int ncol, nz;
  std::vector<rb> coszen, albedo, tsk, emiss, xland, xice, snow, xlat;
  std::vector<rb> dz8w, p8w, t8w, p3d, pi3d, t3d, qv, cldfra, o3, qc, qr, qi, qs;
  std::vector<rb> re_cloud, re_ice, re_snow;
  std::vector<rb> ecaer, aerp;
  int day = 0, night = 0, cloudy = 0;
};

// column i: kind = i % 11 (cloud regime), coszen from a fixed list (night, 0, grazing, high)
Domain make_domain(int ncol, int nz, unsigned seed) {
  Domain d;
  d.ncol = ncol;
  d.nz = nz;
  std::mt19937 gen(seed);
  std::uniform_real_distribution<double> U(0.0, 1.0);
  const std::size_t n2 = ncol, n3 = std::size_t(nz) * ncol, n3w = std::size_t(nz + 1) * ncol;
  for (auto* v : {&d.coszen, &d.albedo, &d.tsk, &d.emiss, &d.xland, &d.xice, &d.snow, &d.xlat}) v->assign(n2, rb(0));
  for (auto* v : {&d.dz8w, &d.p3d, &d.pi3d, &d.t3d, &d.qv, &d.cldfra, &d.o3, &d.qc, &d.qr, &d.qi, &d.qs,
                  &d.re_cloud, &d.re_ice, &d.re_snow})
    v->assign(n3, rb(0));
  d.p8w.assign(n3w, rb(0));
  d.t8w.assign(n3w, rb(0));
  d.ecaer.assign(std::size_t(6) * nz * ncol, rb(0));     // [(ia * nz + k) * ncol + col]
  d.aerp.assign(std::size_t(3) * 14 * nz * ncol, rb(0));  // [((q * 14 + ib) * nz + k) * ncol + col]
  const double mus[] = {-0.3, 0.0, 1e-4, 0.003, 0.02, 0.11, 0.31, 0.55, 0.83, 0.97, 1.0};
  const double ptop = 5000.0;
  for (int i = 0; i < ncol; ++i) {
    const int kind = i % 11;
    const double mu = mus[(i * 7 + i / 11) % 11];
    d.coszen[i] = rb(mu);
    (mu > 0 ? d.day : d.night)++;
    d.albedo[i] = rb(i % 13 == 0 ? 0.0 : i % 13 == 1 ? 1.0 : 0.05 + 0.8 * U(gen));
    d.xland[i] = rb(i % 3 == 0 ? 2.0 : 1.0);
    d.xice[i] = rb(i % 17 == 0 ? 1.0 : 0.0);
    d.snow[i] = rb(i % 5 == 0 ? 40.0 * U(gen) : 0.0);
    d.xlat[i] = rb(-60.0 + 120.0 * U(gen));
    const double ps = 98000.0 + 4000.0 * U(gen), ts = 270.0 + 35.0 * U(gen);
    d.tsk[i] = rb(ts);
    d.emiss[i] = rb(0.92 + 0.07 * U(gen));
    const double moist = kind == 3 ? 1e-6 : 0.004 + 0.016 * U(gen);
    auto pw = [&](int k) { const double s = 1.0 - double(k) / nz; return ptop + (ps - ptop) * std::pow(s, 1.3); };
    auto tp = [&](double p) { return std::max(205.0, ts * std::pow(p / ps, 0.19)); };
    for (int k = 0; k <= nz; ++k) {
      d.p8w[std::size_t(k) * ncol + i] = rb(pw(k));
      d.t8w[std::size_t(k) * ncol + i] = rb(tp(pw(k)));
    }
    bool any_cloud = false;
    for (int k = 0; k < nz; ++k) {
      const std::size_t x = std::size_t(k) * ncol + i;
      const double pb = pw(k), pt = pw(k + 1), p = 0.5 * (pb + pt), t = tp(p);
      d.p3d[x] = rb(p);
      d.t3d[x] = rb(t + 0.5 * (U(gen) - 0.5));
      d.pi3d[x] = rb(std::pow(p / 100000.0, 287.0 / 1004.5));
      d.dz8w[x] = rb(287.0 * t / 9.81 * std::log(pb / pt));
      d.qv[x] = rb(moist * std::pow(p / ps, 3.0) + 2e-6);
      d.o3[x] = rb(1e-8 + 8e-6 * std::exp(-std::pow((p - 1000.0) / 4000.0, 2)));
      // clouds: kind 0 / 3 clear, 1 low deck, 2 high (ice), 4 several decks with fractions, 5 overcast every layer,
      // 6 snow, 7 thin, 8 thick deep convection, 9 / 10 random fractions
      double cf = 0.0;
      switch (kind) {
        case 1: cf = (k >= 2 && k < 8) ? 1.0 : 0.0; break;
        case 2: cf = (k >= nz - 14 && k < nz - 9) ? 1.0 : 0.0; break;
        case 4: cf = ((k >= 3 && k < 7) || (k >= 18 && k < 22) || (k >= nz - 12 && k < nz - 9)) ? 0.3 + 0.7 * U(gen) : 0.0; break;
        case 5: cf = 1.0; break;
        case 6: cf = (k >= 4 && k < 20) ? 1.0 : 0.0; break;
        case 7: cf = (k == 10) ? 1.0 : 0.0; break;
        case 8: cf = (k < nz - 6) ? 1.0 : 0.0; break;
        case 9: case 10: cf = U(gen) < 0.4 ? U(gen) : 0.0; break;
        default: break;
      }
      d.cldfra[x] = rb(cf);
      if (cf > 0) {
        any_cloud = true;
        const double w = kind == 7 ? 1e-7 : kind == 8 ? 2e-3 : 1e-5 + 8e-4 * U(gen);
        if (t > 258.0) d.qc[x] = rb(w);
        if (t < 268.0) d.qi[x] = rb(0.2 * w);
        if (kind == 6 || kind == 8) d.qs[x] = rb(0.5 * w);
        d.qr[x] = rb(kind == 6 || kind == 8 ? 0.4 * w : 0.1 * w);
      }
      // effective radii in meters (include values below the 2.5 / 5 um fallback thresholds too)
      d.re_cloud[x] = rb((i % 7 == 0 ? 1.5 : 5.0 + 20.0 * U(gen)) * 1e-6);
      d.re_ice[x] = rb((i % 9 == 0 ? 3.0 : 12.0 + 95.0 * U(gen)) * 1e-6);
      d.re_snow[x] = rb((15.0 + 120.0 * U(gen)) * 1e-6);
      for (int ia = 0; ia < 6; ++ia) d.ecaer[(std::size_t(ia) * nz + k) * ncol + i] = rb(k < 12 ? 0.02 * U(gen) : 0.0);
      for (int ib = 0; ib < 14; ++ib) {
        d.aerp[((std::size_t(0) * 14 + ib) * nz + k) * ncol + i] = rb(k < 12 ? 0.05 * U(gen) : 0.0);
        d.aerp[((std::size_t(1) * 14 + ib) * nz + k) * ncol + i] = rb(0.8 + 0.2 * U(gen));
        d.aerp[((std::size_t(2) * 14 + ib) * nz + k) * ncol + i] = rb(0.5 + 0.3 * U(gen));
      }
    }
    d.cloudy += any_cloud;
  }
  return d;
}

// Second step on the same batch: flip daylight <-> night and cloudy <-> clear to expose stale scratch data.
Domain flip_day_cloud(const Domain& src) {
  Domain d = src;
  d.day = d.night = d.cloudy = 0;
  for (int i = 0; i < d.ncol; ++i) {
    const bool was_day = d.coszen[i] > rb(0);
    d.coszen[i] = was_day ? rb(-0.2) : rb(0.65);
    (d.coszen[i] > rb(0) ? d.day : d.night)++;
    bool any_cld = false;
    for (int k = 0; k < d.nz; ++k) {
      const std::size_t x = std::size_t(k) * d.ncol + i;
      if (was_day) {
        d.cldfra[x] = rb(0);
        d.qc[x] = d.qi[x] = d.qs[x] = rb(0);
      } else if (k >= 5 && k < 15) {
        d.cldfra[x] = rb(0.75);
        d.qc[x] = rb(2e-4);
        d.qi[x] = rb(5e-5);
        any_cld = true;
      }
    }
    d.cloudy += any_cld;
  }
  return d;
}

// re_mode: 0 none, 1 re_cloud (inflag 3), 2 re_ice (inflag/iceflag 4), 3 re_cloud+re_ice (P3 iceflag 5),
// 4 re_cloud+re_ice+re_snow (snow optics iceflag 5)
struct Setup {
  int icld = 2, idcor = 0, mcica_par = 1, aer_opt = 0, col_begin = 0, col_end = -1;
  int icloud = 1, o3input = 0, re_mode = 0;
  bool split3 = false, null_hydro = false;
};

struct DevDomain {
  Dev cz, alb, tsk, emiss, xl, xi, sn, la, dz, p8, t8, p3, pi, t3, qv, cf, o3, qc, qr, qi, qs;
  Dev rec, rei, res, ec, ap;
  explicit DevDomain(const Domain& dm)
      : cz(dm.coszen), alb(dm.albedo), tsk(dm.tsk), emiss(dm.emiss), xl(dm.xland), xi(dm.xice), sn(dm.snow),
        la(dm.xlat), dz(dm.dz8w), p8(dm.p8w), t8(dm.t8w), p3(dm.p3d), pi(dm.pi3d), t3(dm.t3d), qv(dm.qv),
        cf(dm.cldfra), o3(dm.o3), qc(dm.qc), qr(dm.qr), qi(dm.qi), qs(dm.qs), rec(dm.re_cloud), rei(dm.re_ice),
        res(dm.re_snow), ec(dm.ecaer), ap(dm.aerp) {}
};

SwBatchInput make_sw_input(const DevDomain& dd, int nc, const Setup& s) {
  SwBatchInput in{};
  in.ncol = nc;
  in.col_begin = s.col_begin;
  in.col_end = s.col_end;
  in.coszen = dd.cz.p; in.albedo = dd.alb.p; in.xland = dd.xl.p; in.xice = dd.xi.p; in.snow = dd.sn.p; in.xlat = dd.la.p;
  in.dz8w = dd.dz.p; in.p8w = dd.p8.p; in.t8w = dd.t8.p; in.p3d = dd.p3.p; in.pi3d = dd.pi.p; in.t3d = dd.t3.p;
  in.qv = dd.qv.p; in.cldfra = dd.cf.p; in.o3 = dd.o3.p;
  if (s.null_hydro) {
    in.qc = in.qi = in.qs = nullptr;
  } else if (s.split3) {
    in.qc = dd.qc.p;
    in.qi = in.qs = nullptr;
    in.qr = dd.qr.p;
    in.split3 = true;
  } else {
    in.qc = dd.qc.p;
    in.qi = dd.qi.p;
    in.qs = dd.qs.p;
  }
  in.re_cloud = (s.re_mode == 1 || s.re_mode == 3 || s.re_mode == 4) ? dd.rec.p : nullptr;
  in.re_ice = (s.re_mode == 2 || s.re_mode == 3 || s.re_mode == 4) ? dd.rei.p : nullptr;
  in.re_snow = (s.re_mode == 4) ? dd.res.p : nullptr;
  in.ecaer = s.aer_opt == 1 ? dd.ec.p : nullptr;
  in.aerp = s.aer_opt >= 2 ? dd.ap.p : nullptr;
  return in;
}

RrtmgSwCallConfig make_sw_call(int nz, const Setup& s) {
  RrtmgSwConfig cfg;
  cfg.icloud = s.icloud;
  cfg.cldovrlp = s.icld;
  cfg.idcor = s.idcor;
  cfg.o3input = s.o3input;
  cfg.julian = rb(172.0);
  cfg.co2 = rb(379e-6);
  cfg.n2o = rb(319e-9);
  cfg.ch4 = rb(1774e-9);
  RrtmgSwCallConfig c = rrtmg_sw_call_config(nz, cfg);
  c.mcica_par = s.mcica_par;
  return c;
}

// Poison the shared RrtmgScratch buffers with NaN / non-zero values before each run so stale scratch reads surface.
struct ScratchPoisoner {
  std::size_t nd, ni;
  RrtmgScratch hold;
  std::vector<rb> dpat;
  std::vector<int> ipat;
  ScratchPoisoner(std::size_t nd_, std::size_t ni_) : nd(nd_), ni(ni_), hold(nd_, ni_), dpat(nd_), ipat(ni_) {
    const rb nan = std::numeric_limits<rb>::quiet_NaN();
    for (std::size_t i = 0; i < nd; ++i)
      dpat[i] = (i % 3 == 0) ? nan : (i % 3 == 1 ? rb(1.2345e5) : rb(-9.8765e4));
    for (std::size_t i = 0; i < ni; ++i) ipat[i] = (i % 2 == 0) ? -999 : 777;
  }
  void poison() const {
    copy_to_dev(hold.d(), dpat.data(), nd * sizeof(rb));
    copy_to_dev(hold.i(), ipat.data(), ni * sizeof(int));
  }
};

std::vector<rb> collect_out(const Dev& o_thr, const Dev& o_thrc, const Dev& o_gsw, const Dev& o_diag, const Dev& o_cf,
                            const Dev& o_sfc) {
  std::vector<rb> out;
  for (const Dev* o : {&o_thr, &o_thrc, &o_gsw, &o_diag, &o_cf, &o_sfc}) {
    const std::vector<rb> h = o->host();
    out.insert(out.end(), h.begin(), h.end());
  }
  return out;
}

// one batch run on poisoned shared scratch: the bytes of every output (rthraten, rthratenc, gsw, diag, cf, sfc)
std::vector<rb> run_batch(const Domain& dm, const DevDomain& dd, const Setup& s, SwBatchForms f,
                          const RrtmgSwTables& tables, const ScratchPoisoner& poison, int* flags, int* chunk) {
  const int nc = dm.ncol, nz = dm.nz;
  const rb nan = std::numeric_limits<rb>::quiet_NaN();
  Dev o_thr(std::vector<rb>(std::size_t(nz) * nc, nan)), o_thrc(std::vector<rb>(std::size_t(nz) * nc, nan)),
      o_gsw(std::vector<rb>(nc, nan)), o_diag(std::vector<rb>(std::size_t(8) * nc, nan)),
      o_cf(std::vector<rb>(nc, nan)), o_sfc(std::vector<rb>(std::size_t(7) * nc, nan));
  const SwBatchInput in = make_sw_input(dd, nc, s);
  const RrtmgSwCallConfig c = make_sw_call(nz, s);
  RrtmgSwBatch b(tables, c.nlayers, nc, s.aer_opt != 0, f);
  *flags = b.flags();
  *chunk = b.chunk_columns();
  poison.poison();
  b.run(c, in, SwBatchOutput{o_thr.p, o_gsw.p, o_diag.p, o_thrc.p, o_cf.p, o_sfc.p});
  return collect_out(o_thr, o_thrc, o_gsw, o_diag, o_cf, o_sfc);
}

// the first differing output: array name and column
std::string where(const std::vector<rb>& a, const std::vector<rb>& b, int nc, int nz) {
  if (a.size() != b.size()) return "size";
  const char* names[6] = {"rthraten", "rthratenc", "gsw", "diag", "swcf", "sfc (swvisdir .. swddirc)"};
  const std::size_t len[6] = {std::size_t(nz) * nc, std::size_t(nz) * nc, std::size_t(nc), std::size_t(8) * nc,
                              std::size_t(nc), std::size_t(7) * nc};
  std::size_t off = 0;
  for (int q = 0; q < 6; ++q) {
    for (std::size_t i = 0; i < len[q]; ++i)
      if (std::memcmp(&a[off + i], &b[off + i], sizeof(rb)) != 0)
        return std::string(names[q]) + " column " + std::to_string(i % nc) + " (index " + std::to_string(i) + ")";
    off += len[q];
  }
  return "none";
}

// Verify quantitatively that the batch's own prep + McICA + setcoef + solfr + taumol stages hit all kSwReuse
// branches on the physical Domain (fast clear, fallback clear, cloudy all_fast / clear_from_zdbt, cloudy non-all_fast,
// and cloudy layers). Runs on the device in GPU builds, OpenMP on CPU builds.
struct KCountPrep {
  SwLayout lay;
  rb* d;
  int* ip;
  int n;
  RrtmgSwCallConfig c;
  SwBatchInput in;
  const RrtmgSwTables* t;
  const RrtmgLwConsts* k;
  CPPWRF_HD void operator()(int a, int) const {
    const int col = a, nc = in.ncol;
    SwColumnIn x{};
    x.coszen = in.coszen[col]; x.albedo = in.albedo[col]; x.xland = in.xland[col]; x.xice = in.xice[col];
    x.snow = in.snow[col]; x.xlat = in.xlat[col]; x.dz8w = col_view(in.dz8w, col, nc);
    x.p8w = col_view(in.p8w, col, nc); x.t8w = col_view(in.t8w, col, nc); x.p3d = col_view(in.p3d, col, nc);
    x.pi3d = col_view(in.pi3d, col, nc); x.t3d = col_view(in.t3d, col, nc); x.qv3d = col_view(in.qv, col, nc);
    x.cldfra3d = col_view(in.cldfra, col, nc); x.o33d = col_view(in.o3, col, nc);
    x.has_qc = in.qc != nullptr; x.has_qi = in.qi != nullptr; x.has_qs = in.qs != nullptr;
    x.qc3d = x.has_qc ? col_view(in.qc, col, nc) : SD{nullptr, 0};
    x.qi3d = x.has_qi ? col_view(in.qi, col, nc) : SD{nullptr, 0};
    x.qs3d = x.has_qs ? col_view(in.qs, col, nc) : SD{nullptr, 0};
    x.split3 = false;
    x.qr3d = SD{nullptr, 0};
    x.re_cloud = x.re_ice = x.re_snow = x.ecaer = x.aerp = SD{nullptr, 0};
    rrtmg_sw_prep(c, x, lay.views_t<false>(d, ip, col, n), *t, *k, false);
  }
};
struct KCountMcica {
  SwLayout lay; rb* d; int* ip; int n; RrtmgSwCallConfig c; McicaJumps jumps;
  CPPWRF_HD void operator()(int a, int b, int cc) const {
#if defined(CPPWRF_USE_GPU)
    rrtmg_sw_mcica_stage(c, cc, lay.views_t<false>(d, ip, a, n), jumps);
    (void)b;
#else
    rrtmg_sw_mcica_stage(c, b, lay.views_t<false>(d, ip, cc, n), jumps);
    (void)a;
#endif
  }
};
struct KCountSetcoef {
  SwLayout lay; rb* d; int* ip; int n; const RrtmgSwTables* t;
  CPPWRF_HD void operator()(int a, int b, int cc) const {
#if defined(CPPWRF_USE_GPU)
    rrtmg_sw_setcoef_stage(cc, lay.views_t<false>(d, ip, a, n), *t);
    (void)b;
#else
    rrtmg_sw_setcoef_stage(b, lay.views_t<false>(d, ip, cc, n), *t);
    (void)a;
#endif
  }
};
struct KCountSolfr {
  SwLayout lay; rb* d; int* ip; int n; int nl; const RrtmgSwTables* t;
  CPPWRF_HD void operator()(int a, int) const { rrtmg_sw_solfr_stage(nl, lay.views_t<false>(d, ip, a, n), *t); }
};
struct KCountLayer {
  SwLayout lay; rb* d; int* ip; int n; int nl; const RrtmgSwTables* t;
  CPPWRF_HD void operator()(int a, int b, int cc) const {
#if defined(CPPWRF_USE_GPU)
    rrtmg_sw_layer(nl, cc, lay.views_t<false>(d, ip, a, n), *t);
    (void)b;
#else
    rrtmg_sw_layer(nl, b, lay.views_t<false>(d, ip, cc, n), *t);
    (void)a;
#endif
  }
};

void check_batch_reuse_branches(const Domain& dm, const DevDomain& dd, const Setup& s, const RrtmgSwTables& tables) {
  const int nc = std::min(dm.ncol, 512);  // enough columns to cover every kind x coszen pair
  const RrtmgSwCallConfig c = make_sw_call(dm.nz, s);
  const SwLayout lay(c.nlayers, false, false);
  const std::size_t nd = lay.nd * std::size_t(nc), ni = lay.ni * std::size_t(nc);
  rb* dev_d = static_cast<rb*>(dev_alloc(nd * sizeof(rb)));
  int* dev_i = static_cast<int*>(dev_alloc(ni * sizeof(int)));
  RrtmgSwTables* dt = static_cast<RrtmgSwTables*>(rrtmg_shared_dev_copy(&tables, sizeof(RrtmgSwTables)));
  RrtmgLwConsts* dk = static_cast<RrtmgLwConsts*>(rrtmg_shared_dev_copy(&rrtmg_lw_consts(), sizeof(RrtmgLwConsts)));
  const SwBatchInput in = make_sw_input(dd, dm.ncol, s);
  const tile::Whole whole;
  auto rng = [&](int nx) {
#if defined(CPPWRF_USE_GPU)
    return Range3D{0, nc, 0, 1, 0, nx};
#else
    return Range3D{0, 1, 0, nx, 0, nc};
#endif
  };
  column_for(Range2D{0, nc, 0, 1}, KCountPrep{lay, dev_d, dev_i, nc, c, in, dt, dk});
  if (c.mcica_par) {
    const McicaJumps jumps = mcica_jumps(mcica_draws(c.icld, c.nlayers));
    parallel_for(rng(112), KCountMcica{lay, dev_d, dev_i, nc, c, jumps});
  }
  parallel_for(rng(c.nlayers), KCountSetcoef{lay, dev_d, dev_i, nc, dt});
  column_for(Range2D{0, nc, 0, 1}, KCountSolfr{lay, dev_d, dev_i, nc, c.nlayers, dt});
  parallel_for(rng(c.nlayers), KCountLayer{lay, dev_d, dev_i, nc, c.nlayers, dt});

  std::vector<rb> hd(nd);
  std::vector<int> hi(ni);
  copy_to_host(hd.data(), dev_d, nd * sizeof(rb));
  copy_to_host(hi.data(), dev_i, ni * sizeof(int));
  dev_free(dev_d);
  dev_free(dev_i);
  rrtmg_shared_dev_release(dt);
  rrtmg_shared_dev_release(dk);

  long fast_clear = 0, fallback_clear = 0, cloudy_all_fast = 0, cloudy_not_all_fast = 0, cloudy_layers = 0;
  for (int col = 0; col < nc; ++col) {
    const SwViews v = lay.views_t<false>(hd.data(), hi.data(), col, nc);
    if (v.iscal[0] == 0) continue;
    const rb mu0 = v.dscal[0];
    const bool mu_ok = mu0 > rb(0.0) && sw_finite(mu0);
    const bool has_cld = v.iscal[5] != 0;
    for (int iw = 0; iw < 112; ++iw) {
      bool all_fast = true, any_cld = false;
      for (int l = 0; l < c.nlayers; ++l) {
        const rb tr = v.taur[l][iw], tg = v.taug[l][iw];
        const rb tc = tr + tg + rb(0.0);
        const bool fast = mu_ok && tr >= rb(0.0) && tg >= rb(0.0) && tc > rb(0.0) && tc / mu0 <= rb(500.0);
        (fast ? fast_clear : fallback_clear)++;
        all_fast = all_fast && fast;
        if (has_cld && v.cldfmc[l][iw] == rb(1.0)) {
          any_cld = true;
          ++cloudy_layers;
        }
      }
      if (any_cld) (all_fast ? cloudy_all_fast : cloudy_not_all_fast)++;
    }
  }
  std::printf("%s batch kSwReuse branches (%d cols, nz %d): fast_clear %ld, fallback_clear %ld, "
              "cloudy_all_fast %ld, cloudy_not_all_fast %ld, cloudy_layers %ld\n",
              backend_name(), nc, dm.nz, fast_clear, fallback_clear, cloudy_all_fast, cloudy_not_all_fast,
              cloudy_layers);
  if (!fast_clear || !fallback_clear || !cloudy_all_fast || !cloudy_not_all_fast || !cloudy_layers) {
    std::printf("FAIL: a kSwReuse branch was not hit by the batch domain\n");
    ++fails;
  }
}

}  // namespace

int main() {
  // a small device budget: the domain takes several column chunks (rrtmg_chunk_columns: at least 2048 a chunk)
  setenv("CPPWRF_DEVICE_MEMORY_MIB", "64", 0);
  auto tables = std::make_unique<RrtmgSwTables>();
  const std::string path =
      data_dir() + (sizeof(rb) == 4 ? "/rrtmg/rrtmg_sw_tables_r4.bin" : "/rrtmg/rrtmg_sw_tables.bin");
  if (!load_rrtmg_sw_tables(path, *tables)) {
    std::printf("FAIL: cannot read %s\n", path.c_str());
    return 1;
  }
  auto lw_tables = std::make_unique<RrtmgLwTables>();
  const std::string lw_path =
      data_dir() + (sizeof(rb) == 4 ? "/rrtmg/rrtmg_lw_tables_r4.bin" : "/rrtmg/rrtmg_lw_tables.bin");
  if (!load_rrtmg_lw_tables(lw_path, *lw_tables)) {
    std::printf("FAIL: cannot read %s\n", lw_path.c_str());
    return 1;
  }
  const bool lr =
#if defined(CPPWRF_LOCAL_ROUNDING)
      true;
#else
      false;
#endif
#if defined(CPPWRF_USE_GPU)
  const int pads_std[2] = {0, 16};
  const int npad_std = 2;
  const int pads_all[5] = {0, 10, 16, 24, 32};
  const int npad_all = 5;
#else
  const int pads_std[1] = {0};  // no launch pad on the CPU
  const int npad_std = 1;
  const int pads_all[1] = {0};
  const int npad_all = 1;
#endif

  // Hold a persistent RrtmgScratch large enough for 2048 cols of nz=44 (and all smaller single-chunk runs),
  // poisoned with NaN / non-zero garbage before every run so no run relies on zero-initialized buffers.
  const SwLayout hold_lay(45, false, false);
  const ScratchPoisoner poison(hold_lay.nd * std::size_t(2048), hold_lay.ni * std::size_t(2048));

  int runs = 0;
  auto compare_pads = [&](const char* what, const Domain& dm, const DevDomain& dd, const Setup& s, int want_flags,
                          const int* pads, int npad, bool check_f0_pads) {
    int fl = 0, ch0 = 0;
    const std::vector<rb> ref = run_batch(dm, dd, s, SwBatchForms{0, 0, 0}, *tables, poison, &fl, &ch0);
    if (fl != 0) {
      std::printf("FAIL %s: default forms' flags %d\n", what, fl);
      ++fails;
    }
    int nchunks = 0;
    const int ce = s.col_end < 0 ? dm.ncol : s.col_end;
    if (check_f0_pads) {
      for (int g : {0, 1})
        for (int pi = 0; pi < npad; ++pi) {
          if (g == 0 && pads[pi] == 0) continue;
          int flags = 0, chunk = 0;
          const std::vector<rb> got = run_batch(dm, dd, s, SwBatchForms{0, g, pads[pi]}, *tables, poison, &flags, &chunk);
          ++runs;
          if (flags != 0 || std::memcmp(got.data(), ref.data(), ref.size() * sizeof(rb)) != 0 ||
              got.size() != ref.size()) {
            std::printf("FAIL %s F=0 gather %d pad %d: flags %d, %s differs\n", what, g, pads[pi], flags,
                        where(ref, got, dm.ncol, dm.nz).c_str());
            ++fails;
          }
          nchunks = std::max(nchunks, (ce - s.col_begin + chunk - 1) / chunk);
        }
    }
    for (int speed : {kSwSfcDir, kSwReuse, kSwSfcDir | kSwReuse})
      for (int g : {0, 1})
        for (int pi = 0; pi < npad; ++pi) {
          int flags = 0, chunk = 0;
          const std::vector<rb> got =
              run_batch(dm, dd, s, SwBatchForms{speed, g, pads[pi]}, *tables, poison, &flags, &chunk);
          ++runs;
          const int want = want_flags & speed;
          if (flags != want) {
            std::printf("FAIL %s speed %d: flags %d, expected %d\n", what, speed, flags, want);
            ++fails;
          }
          if (std::memcmp(got.data(), ref.data(), ref.size() * sizeof(rb)) != 0 || got.size() != ref.size()) {
            std::printf("FAIL %s speed %d gather %d pad %d: %s differs\n", what, speed, g, pads[pi],
                        where(ref, got, dm.ncol, dm.nz).c_str());
            ++fails;
          }
          nchunks = std::max(nchunks, (ce - s.col_begin + chunk - 1) / chunk);
        }
    std::printf("%-58s columns %d (day %d, night %d, cloudy %d), chunks up to %d: OK%s\n", what, dm.ncol, dm.day,
                dm.night, dm.cloudy, nchunks, fails ? " (failures above)" : "");
    return nchunks;
  };
  auto compare = [&](const char* what, const Domain& dm, const DevDomain& dd, const Setup& s, int want_flags) {
    return compare_pads(what, dm, dd, s, want_flags, pads_std, npad_std, false);
  };

  const int both = kSwSfcDir | (lr ? kSwReuse : 0);

  // 1. Multi-chunk nz=44 (nl=45, nl%4==1): mcica_par=1 (model default) and mcica_par=0, cldovrlp 2/4/5, tile slice
  const Domain d44 = make_domain(2 * 2048 + 301, 44, 1);
  const DevDomain dd44(d44);
  check_batch_reuse_branches(d44, dd44, Setup{2, 0, 1, 0}, *tables);
  if (compare("nz 44, cldovrlp 2, mcica_par 1 (multi-chunk)", d44, dd44, Setup{2, 0, 1, 0}, both) < 2) {
    std::printf("FAIL: mcica_par=1 domain was not split into several chunks\n");
    ++fails;
  }
  if (compare("nz 44, cldovrlp 2, mcica_par 0 (multi-chunk)", d44, dd44, Setup{2, 0, 0, 0}, both) < 2) {
    std::printf("FAIL: mcica_par=0 domain was not split into several chunks\n");
    ++fails;
  }
  compare("nz 44, cldovrlp 4, idcor 1, mcica_par 1 (multi-chunk)", d44, dd44, Setup{4, 1, 1, 0}, both);
  compare("nz 44, cldovrlp 5, mcica_par 1 (multi-chunk)", d44, dd44, Setup{5, 0, 1, 0}, both);
  compare("nz 44, cldovrlp 2, mcica_par 1, cols [37, 2093)", d44, dd44, Setup{2, 0, 1, 0, 37, 2093}, both);

  // 2. All launch pad values (0, 10, 16, 24, 32 KB on GPU) for F=0 and optional forms (sw_launch_pad16 fallback)
  const Domain d47 = make_domain(611, 47, 2);
  const DevDomain dd47(d47);
  compare_pads("nz 47 (nl 48), all pad_kb (0/10/16/24/32), cldovrlp 2", d47, dd47, Setup{2, 0, 1, 0}, both, pads_all,
               npad_all, true);

  // 3. Overlap regimes (0, 1, 3, 4+idcor, 5) and icloud=0 on poisoned scratch
  compare("nz 47, cldovrlp 4, idcor 1, mcica_par 1", d47, dd47, Setup{4, 1, 1, 0}, both);
  compare("nz 47, cldovrlp 5, mcica_par 1", d47, dd47, Setup{5, 0, 1, 0}, both);
  compare("nz 47, cldovrlp 1 (random), mcica_par 1", d47, dd47, Setup{1, 0, 1, 0}, both);
  compare("nz 47, cldovrlp 3 (max), mcica_par 1", d47, dd47, Setup{3, 0, 1, 0}, both);
  compare("nz 47, cldovrlp 0 (clear), mcica_par 1", d47, dd47, Setup{0, 0, 1, 0}, both);
  {
    Setup s;
    s.icloud = 0;
    compare("nz 47, icloud 0", d47, dd47, s, both);
  }

  // 4. Optics & microphysics regimes: re_cloud/re_ice/re_snow (inflag 3..5, iceflag 4/5), o3input=2, split3, null hydro
  {
    Setup s;
    s.o3input = 2;
    s.re_mode = 4;  // re_cloud + re_ice + re_snow -> inflag=5, iceflag=5 (snow optics)
    compare("nz 47, re_cloud+re_ice+re_snow (iceflag 5), o3input 2", d47, dd47, s, both);
  }
  {
    Setup s;
    s.re_mode = 3;  // re_cloud + re_ice without re_snow (P3: ice into snow, iceflag=5)
    compare("nz 47, re_cloud+re_ice (P3 iceflag 5)", d47, dd47, s, both);
  }
  {
    Setup s;
    s.re_mode = 2;  // re_ice alone -> inflag=4, iceflag=4
    compare("nz 47, re_ice (iceflag 4)", d47, dd47, s, both);
  }
  {
    Setup s;
    s.re_mode = 1;  // re_cloud alone -> inflag=3
    compare("nz 47, re_cloud (inflag 3)", d47, dd47, s, both);
  }
  {
    Setup s;
    s.split3 = true;  // WSM3: qr!=nullptr, qi=qs=nullptr
    compare("nz 47, split3 (WSM3)", d47, dd47, s, both);
  }
  {
    Setup s;
    s.null_hydro = true;  // qc=qi=qs=nullptr
    compare("nz 47, absent qc/qi/qs (nullptr)", d47, dd47, s, both);
  }

  // 5. Remaining layer-count remainders mod 4 (nl=46 %4==2, nl=47 %4==3) and >48 boundaries (nl=49, nl=60)
  const Domain d45 = make_domain(257, 45, 4);
  const DevDomain dd45(d45);
  compare("nz 45 (nl 46, nl%4==2)", d45, dd45, Setup{2, 0, 1, 0}, both);
  const Domain d46 = make_domain(257, 46, 5);
  const DevDomain dd46(d46);
  compare("nz 46 (nl 47, nl%4==3)", d46, dd46, Setup{2, 0, 1, 0}, both);
  const Domain d48 = make_domain(233, 48, 6);  // nl = 49 = kSwSpeedMaxLayers + 1 (exact boundary -> flags = 0)
  const DevDomain dd48(d48);
  compare("nz 48 (nl 49: exact kSwSpeedMaxLayers+1 boundary)", d48, dd48, Setup{2, 0, 1, 0}, 0);
  const Domain d59 = make_domain(233, 59, 3);  // nl = 60 -> flags = 0
  const DevDomain dd59(d59);
  compare("nz 59 (nl 60)", d59, dd59, Setup{2, 0, 1, 0}, 0);

  // 6. Aerosols: kSwSfcDir only (kSwReuse forced off by rrtmg_sw_speed_flags)
  compare("nz 44 [0, 700), aer_opt 1 (ecaer)", d44, dd44, Setup{2, 0, 1, 1, 0, 700}, kSwSfcDir);
  compare("nz 47, aer_opt 2 (aerp)", d47, dd47, Setup{2, 0, 1, 2}, kSwSfcDir);

  // 7. Multi-step reuse on ONE RrtmgSwBatch instance (step 1 day/cloudy -> step 2 flipped night/clear <-> day/cloudy)
  {
    const Domain d47_flip = flip_day_cloud(d47);
    const DevDomain dd47_flip(d47_flip);
    const Setup s{4, 1, 1, 0};
    const RrtmgSwCallConfig c = make_sw_call(d47.nz, s);
    const SwBatchInput in1 = make_sw_input(dd47, d47.ncol, s), in2 = make_sw_input(dd47_flip, d47.ncol, s);
    auto run_two_steps = [&](SwBatchForms f) {
      const rb nan = std::numeric_limits<rb>::quiet_NaN();
      const int nc = d47.ncol, nz = d47.nz;
      RrtmgSwBatch b(*tables, c.nlayers, nc, false, f);
      poison.poison();
      Dev o1_thr(std::vector<rb>(std::size_t(nz) * nc, nan)), o1_thrc(std::vector<rb>(std::size_t(nz) * nc, nan)),
          o1_gsw(std::vector<rb>(nc, nan)), o1_diag(std::vector<rb>(std::size_t(8) * nc, nan)),
          o1_cf(std::vector<rb>(nc, nan)), o1_sfc(std::vector<rb>(std::size_t(7) * nc, nan));
      b.run(c, in1, SwBatchOutput{o1_thr.p, o1_gsw.p, o1_diag.p, o1_thrc.p, o1_cf.p, o1_sfc.p});
      // Step 2 immediately on the SAME RrtmgSwBatch without clearing scratch
      Dev o2_thr(std::vector<rb>(std::size_t(nz) * nc, nan)), o2_thrc(std::vector<rb>(std::size_t(nz) * nc, nan)),
          o2_gsw(std::vector<rb>(nc, nan)), o2_diag(std::vector<rb>(std::size_t(8) * nc, nan)),
          o2_cf(std::vector<rb>(nc, nan)), o2_sfc(std::vector<rb>(std::size_t(7) * nc, nan));
      b.run(c, in2, SwBatchOutput{o2_thr.p, o2_gsw.p, o2_diag.p, o2_thrc.p, o2_cf.p, o2_sfc.p});
      std::vector<rb> out = collect_out(o1_thr, o1_thrc, o1_gsw, o1_diag, o1_cf, o1_sfc);
      const std::vector<rb> out2 = collect_out(o2_thr, o2_thrc, o2_gsw, o2_diag, o2_cf, o2_sfc);
      out.insert(out.end(), out2.begin(), out2.end());
      return out;
    };
    const std::vector<rb> ref = run_two_steps(SwBatchForms{0, 0, 0});
    for (int speed : {kSwSfcDir, kSwReuse, kSwSfcDir | kSwReuse})
      for (int g : {0, 1}) {
        const std::vector<rb> got = run_two_steps(SwBatchForms{speed, g, 0});
        ++runs;
        if (std::memcmp(got.data(), ref.data(), ref.size() * sizeof(rb)) != 0) {
          std::printf("FAIL multi-step reuse speed %d gather %d differs\n", speed, g);
          ++fails;
        }
      }
    std::printf("%-58s 2 steps (day/cloudy <-> night/clear): OK%s\n", "nz 47, multi-step reuse on one RrtmgSwBatch",
                fails ? " (failures above)" : "");
  }

  // 8. LW -> SW shared RrtmgScratch reuse (RrtmgLwBatch::run immediately followed by RrtmgSwBatch::run)
  {
    const Setup s{2, 0, 1, 0};
    const int nc = d47.ncol, nz = d47.nz;
    const RrtmgSwCallConfig c_sw = make_sw_call(nz, s);
    RrtmgLwConfig lw_cfg;
    lw_cfg.cldovrlp = s.icld;
    lw_cfg.julian = rb(172.0);
    lw_cfg.co2 = rb(379e-6);
    lw_cfg.n2o = rb(319e-9);
    lw_cfg.ch4 = rb(1774e-9);
    lw_cfg.cfc11 = rb(251e-12);
    lw_cfg.cfc12 = rb(538e-12);
    RrtmgLwCallConfig c_lw = rrtmg_lw_call_config(nz, lw_cfg, false, false, false);
    c_lw.mcica_par = 1;
    LwBatchInput lw_in{};
    lw_in.ncol = nc;
    lw_in.tsk = dd47.tsk.p; lw_in.emiss = dd47.emiss.p; lw_in.xland = dd47.xl.p; lw_in.xice = dd47.xi.p;
    lw_in.snow = dd47.sn.p; lw_in.xlat = dd47.la.p; lw_in.dz8w = dd47.dz.p; lw_in.p8w = dd47.p8.p;
    lw_in.t8w = dd47.t8.p; lw_in.p3d = dd47.p3.p; lw_in.pi3d = dd47.pi.p; lw_in.t3d = dd47.t3.p;
    lw_in.qv = dd47.qv.p; lw_in.cldfra = dd47.cf.p; lw_in.o3 = dd47.o3.p;
    lw_in.qc = dd47.qc.p; lw_in.qi = dd47.qi.p; lw_in.qs = dd47.qs.p;
    const SwBatchInput sw_in = make_sw_input(dd47, nc, s);
    const rb nan = std::numeric_limits<rb>::quiet_NaN();
    RrtmgLwBatch lw(*lw_tables, c_lw.nlayers, nc);
    Dev lw_thr(std::vector<rb>(std::size_t(nz) * nc, rb(0))), lw_glw(std::vector<rb>(nc, rb(0))),
        lw_olr(std::vector<rb>(nc, rb(0)));
    auto run_lw_then_sw = [&](SwBatchForms f) {
      RrtmgSwBatch sw(*tables, c_sw.nlayers, nc, false, f);
      poison.poison();
      lw.run(c_lw, lw_in, LwBatchOutput{lw_thr.p, lw_glw.p, lw_olr.p});
      Dev o_thr(std::vector<rb>(std::size_t(nz) * nc, nan)), o_thrc(std::vector<rb>(std::size_t(nz) * nc, nan)),
          o_gsw(std::vector<rb>(nc, nan)), o_diag(std::vector<rb>(std::size_t(8) * nc, nan)),
          o_cf(std::vector<rb>(nc, nan)), o_sfc(std::vector<rb>(std::size_t(7) * nc, nan));
      sw.run(c_sw, sw_in, SwBatchOutput{o_thr.p, o_gsw.p, o_diag.p, o_thrc.p, o_cf.p, o_sfc.p});
      return collect_out(o_thr, o_thrc, o_gsw, o_diag, o_cf, o_sfc);
    };
    const std::vector<rb> ref = run_lw_then_sw(SwBatchForms{0, 0, 0});
    for (int speed : {kSwSfcDir, kSwReuse, kSwSfcDir | kSwReuse})
      for (int g : {0, 1}) {
        const std::vector<rb> got = run_lw_then_sw(SwBatchForms{speed, g, 0});
        ++runs;
        if (std::memcmp(got.data(), ref.data(), ref.size() * sizeof(rb)) != 0) {
          std::printf("FAIL LW->SW scratch reuse speed %d gather %d: %s differs\n", speed, g,
                      where(ref, got, nc, nz).c_str());
          ++fails;
        }
      }
    std::printf("%-58s shared RrtmgScratch: OK%s\n", "nz 47, RrtmgLwBatch -> RrtmgSwBatch",
                fails ? " (failures above)" : "");
  }

  std::printf("%s: %d form runs compared\n", backend_name(), runs);
  std::printf("test_sw_batch_speed (%s): %s\n", precision_name, fails ? "FAILED" : "OK");
  return fails ? 1 : 0;
}
