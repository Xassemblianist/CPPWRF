// SPDX-License-Identifier: GPL-3.0-or-later
// RrtmgSwBatch (src/phys/ra_rrtmg_sw/rrtmg_sw_batch.cpp; GPU builds: the device kernels, CPU builds: the same stages
// under OpenMP) with its optional g-point / level forms (SwBatchForms speed = kSwSfcDir, kSwReuse, both: the model's
// CPPWRF_SW_SFCDIR / CPPWRF_SW_REUSE) against the default forms of the same build, every output byte for byte:
// rthraten, rthratenc, gsw, the 8 TOA / surface fluxes, the cloud forcing and the 7 surface diagnostics (swvisdir,
// swvisdif, swnirdir, swnirdif, swddir, swddif, swddirc), the output arrays prefilled with NaN (a column the batch
// skips keeps it in both). Each form with the g-point kernel KSwGpoint and KSwGpointGather, the launch pad 0 and
// 16 KB (GPU builds). Generated domain: daylight columns from the zenith to a grazing sun (coszen 1e-4), night and
// coszen = 0 columns among them (mixed chunks), clear and cloudy columns (cldfra 0, fractional, 1; liquid, ice and
// snow), dry and moist, albedo 0 to 1; 44 and 47 model levels (45 and 48 layers: the <48> stages); more columns than
// one chunk (rrtmg_chunk_columns: at least 2048; the device budget set small), and a tile's column range
// (col_begin / col_end). McICA maximum-random (cldovrlp 2) and exponential / exponential-random overlap (4 / 5: the
// layout's mcalpha after the smaller ccdd / cfdd) with the parallel McICA stage. Aerosols (aer_opt 1 ecaer, 2 / 3
// aerp): kSwReuse not taken (flags), kSwSfcDir with them. 59 model levels (60 layers): no optional form taken
// (rrtmg_sw_speed_flags), the default outputs. The kSwReuse forms' direct callers with aerosols (S3): on the host the
// form without kSwReuse (checked in test_sw_speed).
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
  std::vector<rb> coszen, albedo, xland, xice, snow, xlat, dz8w, p8w, t8w, p3d, pi3d, t3d, qv, cldfra, o3, qc, qi, qs;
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
  for (auto* v : {&d.coszen, &d.albedo, &d.xland, &d.xice, &d.snow, &d.xlat}) v->assign(n2, rb(0));
  for (auto* v : {&d.dz8w, &d.p3d, &d.pi3d, &d.t3d, &d.qv, &d.cldfra, &d.o3, &d.qc, &d.qi, &d.qs}) v->assign(n3, rb(0));
  d.p8w.assign(n3w, rb(0));
  d.t8w.assign(n3w, rb(0));
  d.ecaer.assign(std::size_t(6) * nz * ncol, rb(0));  // [(ia * nz + k) * ncol + col]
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
      }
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

struct Setup {
  int icld = 2, idcor = 0, mcica_par = 0, aer_opt = 0, col_begin = 0, col_end = -1;
};

// one batch run: the bytes of every output (rthraten, rthratenc, gsw, diag, cf, sfc)
std::vector<rb> run_batch(const Domain& dm, const Setup& s, SwBatchForms f, const RrtmgSwTables& tables, int* flags,
                          int* chunk) {
  const int nc = dm.ncol, nz = dm.nz;
  Dev cz(dm.coszen), alb(dm.albedo), xl(dm.xland), xi(dm.xice), sn(dm.snow), la(dm.xlat), dz(dm.dz8w), p8(dm.p8w),
      t8(dm.t8w), p3(dm.p3d), pi(dm.pi3d), t3(dm.t3d), qv(dm.qv), cf(dm.cldfra), o3(dm.o3), qc(dm.qc), qi(dm.qi),
      qs(dm.qs), ec(dm.ecaer), ap(dm.aerp);
  const rb nan = std::numeric_limits<rb>::quiet_NaN();
  Dev o_thr(std::vector<rb>(std::size_t(nz) * nc, nan)), o_thrc(std::vector<rb>(std::size_t(nz) * nc, nan)),
      o_gsw(std::vector<rb>(nc, nan)), o_diag(std::vector<rb>(std::size_t(8) * nc, nan)),
      o_cf(std::vector<rb>(nc, nan)), o_sfc(std::vector<rb>(std::size_t(7) * nc, nan));
  SwBatchInput in{};
  in.ncol = nc;
  in.col_begin = s.col_begin;
  in.col_end = s.col_end;
  in.coszen = cz.p; in.albedo = alb.p; in.xland = xl.p; in.xice = xi.p; in.snow = sn.p; in.xlat = la.p;
  in.dz8w = dz.p; in.p8w = p8.p; in.t8w = t8.p; in.p3d = p3.p; in.pi3d = pi.p; in.t3d = t3.p; in.qv = qv.p;
  in.cldfra = cf.p; in.o3 = o3.p; in.qc = qc.p; in.qi = qi.p; in.qs = qs.p;
  in.re_cloud = in.re_ice = in.re_snow = nullptr;
  in.ecaer = s.aer_opt == 1 ? ec.p : nullptr;
  in.aerp = s.aer_opt >= 2 ? ap.p : nullptr;
  RrtmgSwConfig cfg;
  cfg.cldovrlp = s.icld;
  cfg.idcor = s.idcor;
  cfg.julian = rb(172.0);
  cfg.co2 = rb(379e-6);
  cfg.n2o = rb(319e-9);
  cfg.ch4 = rb(1774e-9);
  RrtmgSwCallConfig c = rrtmg_sw_call_config(nz, cfg);
  c.mcica_par = s.mcica_par;
  RrtmgSwBatch b(tables, c.nlayers, nc, s.aer_opt != 0, f);
  *flags = b.flags();
  *chunk = b.chunk_columns();
  b.run(c, in, SwBatchOutput{o_thr.p, o_gsw.p, o_diag.p, o_thrc.p, o_cf.p, o_sfc.p});
  std::vector<rb> out;
  for (const Dev* o : {&o_thr, &o_thrc, &o_gsw, &o_diag, &o_cf, &o_sfc}) {
    const std::vector<rb> h = o->host();
    out.insert(out.end(), h.begin(), h.end());
  }
  return out;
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

}  // namespace

int main() {
  // a small device budget: the domain takes several column chunks (rrtmg_chunk_columns: at least 2048 a chunk)
  setenv("CPPWRF_DEVICE_MEMORY_MIB", "64", 0);
  auto tables = std::make_unique<RrtmgSwTables>();
  const std::string path = data_dir() + (sizeof(rb) == 4 ? "/rrtmg/rrtmg_sw_tables_r4.bin" : "/rrtmg/rrtmg_sw_tables.bin");
  if (!load_rrtmg_sw_tables(path, *tables)) {
    std::printf("FAIL: cannot read %s\n", path.c_str());
    return 1;
  }
  const bool lr =
#if defined(CPPWRF_LOCAL_ROUNDING)
      true;
#else
      false;
#endif
#if defined(CPPWRF_USE_GPU)
  const int pads[2] = {0, 16};
  const int npad = 2;
#else
  const int pads[1] = {0};  // no launch pad on the CPU
  const int npad = 1;
#endif
  int runs = 0;
  auto compare = [&](const char* what, const Domain& dm, const Setup& s, int want_flags) {
    int fl = 0, ch0 = 0;
    const std::vector<rb> ref = run_batch(dm, s, SwBatchForms{0, 0, 0}, *tables, &fl, &ch0);
    if (fl != 0) {
      std::printf("FAIL %s: default forms' flags %d\n", what, fl);
      ++fails;
    }
    int nchunks = 0;
    for (int speed : {kSwSfcDir, kSwReuse, kSwSfcDir | kSwReuse})
      for (int g : {0, 1})
        for (int pi = 0; pi < npad; ++pi) {
          int flags = 0, chunk = 0;
          const std::vector<rb> got = run_batch(dm, s, SwBatchForms{speed, g, pads[pi]}, *tables, &flags, &chunk);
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
          const int ce = s.col_end < 0 ? dm.ncol : s.col_end;
          nchunks = std::max(nchunks, (ce - s.col_begin + chunk - 1) / chunk);
        }
    std::printf("%-58s columns %d (day %d, night %d, cloudy %d), chunks up to %d: OK so far %s\n", what, dm.ncol,
                dm.day, dm.night, dm.cloudy, nchunks, fails ? "(failures above)" : "");
    return nchunks;
  };
  const int both = kSwSfcDir | (lr ? kSwReuse : 0);
  // 44 model levels (45 layers), several chunks, maximum-random; then a tile's columns
  const Domain d44 = make_domain(2 * 2048 + 301, 44, 1);
  if (compare("nz 44, cldovrlp 2", d44, Setup{}, both) < 2) {
    std::printf("FAIL: the domain was not split into several chunks\n");
    ++fails;
  }
  compare("nz 44, cldovrlp 2, columns [37, 2093)", d44, Setup{2, 0, 0, 0, 37, 2093}, both);
  // 47 model levels (48 layers, the <48> stages' limit), exponential / exponential-random overlap, parallel McICA
  const Domain d47 = make_domain(611, 47, 2);
  compare("nz 47, cldovrlp 4, idcor 1, mcica_par", d47, Setup{4, 1, 1, 0}, both);
  compare("nz 47, cldovrlp 5, mcica_par", d47, Setup{5, 0, 1, 0}, both);
  compare("nz 47, cldovrlp 1 (random)", d47, Setup{1, 0, 0, 0}, both);
  // aerosols: kSwSfcDir only
  compare("nz 44 [0, 700), aer_opt 1 (ecaer)", d44, Setup{2, 0, 0, 1, 0, 700}, kSwSfcDir);
  compare("nz 47, aer_opt 2 (aerp)", d47, Setup{2, 0, 0, 2}, kSwSfcDir);
  // above 48 layers: the default forms
  const Domain d59 = make_domain(233, 59, 3);
  compare("nz 59 (60 layers)", d59, Setup{}, 0);
  std::printf("%s: %d form runs compared\n", backend_name(), runs);
  std::printf("test_sw_batch_speed (%s): %s\n", precision_name, fails ? "FAILED" : "OK");
  return fails ? 1 : 0;
}
