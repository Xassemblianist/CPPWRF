// SPDX-License-Identifier: GPL-3.0-or-later
// Kain-Fritsch: the sweep forms (KFKernel::compute<MaxLevels, Opt>, CPPWRF_KF_SWEEP = 1, 3, 7) give every output
// bit for bit as the plain form (CPPWRF_KF_SWEEP=0), on soundings of the regimes of tests/phys/cu_kf/generate_inputs.py
// (deep convection, capped, shallow, dry, strong shear, moderate, active relaxation; a moist boundary layer under dry air) with random perturbations, for
// 44 levels (the 48-level arrays) and 60 (the 128-level arrays), triggers 1 and 3, ice / Kessler / no hydrometeor
// species, the adaptive time step's W0AVG factors and three grid spacings. Runs on the device in a GPU build, on the
// host otherwise. Builds without the sweep forms (the fast CUDA FP32 build, HIP): skipped.
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <exception>
#include <random>
#include <string>
#include <vector>

#include "core/backend.hpp"
#include "core/field.hpp"
#include "phys/cu_kf/kf.hpp"
#include "phys/cu_kf/kf_tables.hpp"

using namespace cppwrf;
namespace kf = cppwrf::phys::cu_kf;

namespace {

constexpr int kNx = 64, kNy = 40;

struct Config {
  int nz;
  double dx;
  int trigger;
  int species;  // 0: ice (qi, qs, qr), 1: Kessler (warm rain, qr), 2: none
  bool adapt;
};

struct Inputs {
  std::vector<real> u, v, w, th, t, qv, dz8w, pcps, rho, pi, w0avg;  // 3D (w: nz + 1 levels)
  std::vector<real> nca;
};

Inputs make_inputs(int nz, unsigned seed) {
  const int nc = kNx * kNy;
  std::mt19937_64 rng(seed);
  auto U = [&](double a, double b) { return std::uniform_real_distribution<double>(a, b)(rng); };
  const double r_d = 287.0, cp = 1004.5, g = 9.81, p00 = 100000.0;
  Inputs in;
  for (auto* a : {&in.u, &in.v, &in.th, &in.t, &in.qv, &in.dz8w, &in.pcps, &in.rho, &in.pi, &in.w0avg})
    a->assign(std::size_t(nc) * nz, 0);
  in.w.assign(std::size_t(nc) * (nz + 1), 0);
  in.nca.assign(nc, real(-100.0));
  std::vector<double> dzp(nz), zh(nz);
  {
    double zf = 0;
    for (int k = 0; k < nz; ++k) {
      const double kk = nz > 1 ? double(k) / double(nz - 1) : 0.0;
      dzp[k] = (50.0 + 450.0 * std::pow(kk, 1.5)) * 50.0 / double(nz);
      zh[k] = zf + 0.5 * dzp[k];
      zf += dzp[k];
    }
  }
  for (int c = 0; c < nc; ++c) {
    auto at = [&](std::vector<real>& a, int k) -> real& { return a[std::size_t(k) * nc + c]; };
    const int regime = int(rng() % 9);
    double tsfc, lapse, rh_sfc, ushear, wmag, dry = 1.0;
    bool capped = false, shallow = false, dry_aloft = false;
    switch (regime) {
      case 0: tsfc = U(298, 308); lapse = U(6.5e-3, 7.8e-3); rh_sfc = U(0.75, 0.92); ushear = U(10, 25); wmag = U(0.1, 0.6); break;
      case 1: tsfc = U(290, 300); lapse = 6.0e-3; rh_sfc = U(0.5, 0.7); ushear = U(5, 15); wmag = U(-0.05, 0.05); capped = true; break;
      case 2: tsfc = U(292, 302); lapse = 5.5e-3; rh_sfc = U(0.70, 0.85); ushear = U(5, 15); wmag = U(0.05, 0.25); shallow = true; break;
      case 3: tsfc = U(285, 310); lapse = 8.5e-3; rh_sfc = U(0.05, 0.2); ushear = U(5, 20); wmag = U(-0.1, 0.1); dry = 0.15; break;
      case 4: tsfc = U(296, 304); lapse = 7.0e-3; rh_sfc = U(0.72, 0.88); ushear = U(30, 55); wmag = U(0.15, 0.5); break;
      case 5: tsfc = U(295, 305); lapse = U(6.0e-3, 7.5e-3); rh_sfc = U(0.65, 0.85); ushear = U(10, 25); wmag = U(0.05, 0.4); dry = 0.9; break;
      case 6: tsfc = U(300, 306); lapse = U(7.0e-3, 8.0e-3); rh_sfc = U(0.85, 0.97); ushear = U(0, 8); wmag = U(0.3, 1.5); break;
      case 7: tsfc = U(300, 308); lapse = U(7.5e-3, 9.0e-3); rh_sfc = U(0.9, 0.98); ushear = U(0, 10); wmag = U(0.5, 2.0); dry_aloft = true; break;
      default: tsfc = U(296, 304); lapse = 6.5e-3; rh_sfc = 0.8; ushear = 15; wmag = 0.2; in.nca[c] = real(U(300, 1800)); break;
    }
    std::vector<double> tc(nz), pc(nz);
    double pf = U(99000.0, 102000.0);
    for (int k = 0; k < nz; ++k) {
      const double z = zh[k];
      double tk;
      if (capped && z > 1500.0 && z < 3000.0) tk = tsfc - lapse * 1500.0 + 4.0 * (z - 1500.0) / 1500.0;
      else if (shallow && z > 3500.0) tk = tsfc - lapse * 3500.0 - 3.5e-3 * (z - 3500.0);
      else tk = tsfc - lapse * z;
      if (tk < 195.0) tk = 195.0 + 1.0e-3 * (z - 12000.0);
      tk += U(-0.3, 0.3);
      tc[k] = tk;
      const double dz = dzp[k] * (1.0 + 0.02 * U(-1, 1));
      at(in.dz8w, k) = real(dz);
      const double pt = pf * std::exp(-g * dz / (r_d * tk));
      pc[k] = 0.5 * (pf + pt);
      pf = pt;
    }
    for (int k = 0; k < nz; ++k) {
      const double z = zh[k];
      const double es = 611.2 * std::exp(17.67 * (tc[k] - 273.15) / (tc[k] - 29.65));
      const double qs = 0.622 * es / (pc[k] - es);
      double rh = (shallow && z > 3000.0) ? 0.15 : (dry_aloft && z > U(800.0, 2500.0)) ? U(0.0, 0.02) : rh_sfc * std::exp(-z / 3500.0) * dry;
      rh = std::fmin(std::fmax(rh * U(0.95, 1.05), 0.01), 0.98);
      const double q = std::fmin(std::fmax(rh * qs, 1.0e-6), 0.99 * qs);
      at(in.t, k) = real(tc[k]);
      at(in.pcps, k) = real(pc[k]);
      at(in.qv, k) = real(q);
      at(in.rho, k) = real(pc[k] / (r_d * tc[k] * (1.0 + 0.608 * q)));
      const double pik = std::pow(pc[k] / p00, r_d / cp);
      at(in.pi, k) = real(pik);
      at(in.th, k) = real(tc[k] / pik);
      at(in.u, k) = real(ushear * z / zh[nz - 1] + U(-1, 1));
      at(in.v, k) = real(U(-5, 5));
    }
    for (int k = 0; k <= nz; ++k)
      in.w[std::size_t(k) * nc + c] = real(wmag * std::sin(3.141592653589793 * double(k) / double(nz)) + U(-0.02, 0.02));
    for (int k = 0; k < nz; ++k)
      at(in.w0avg, k) = real(0.5 * (double(in.w[std::size_t(k) * nc + c]) + double(in.w[std::size_t(k + 1) * nc + c])));
  }
  return in;
}

struct Dev {
  Buffer b;
  std::size_t n;
  explicit Dev(const std::vector<real>& h) : b(h.size()), n(h.size()) { copy_to_dev(b.get(), h.data(), n * sizeof(real)); }
  explicit Dev(std::size_t m) : b(m), n(m) {
    std::vector<real> fill(m);
    std::uint64_t pat = 0x7ff4dead0badf00dULL;  // a NaN payload: elements a column leaves alone stay this
    for (auto& x : fill) std::memcpy(&x, &pat, sizeof(real));
    copy_to_dev(b.get(), fill.data(), m * sizeof(real));
  }
  std::vector<unsigned char> bytes() const {
    std::vector<unsigned char> h(n * sizeof(real));
    copy_to_host(h.data(), b.get(), h.size());
    return h;
  }
};

struct Result {
  std::vector<std::vector<unsigned char>> out;
  std::string error;
};

// one run of KF (form opt) on fresh outputs; the bytes of every output
Result run(const Config& cf, const Inputs& in, const kf::KFTables<real>* tables, int opt) {
  const int nc = kNx * kNy, nz = cf.nz;
  const std::size_t n3 = std::size_t(nc) * nz;
  const int sj = kNx, sk = nc;
  Dev u(in.u), v(in.v), w(in.w), th(in.th), t(in.t), qv(in.qv), dz8w(in.dz8w), pcps(in.pcps), rho(in.rho), pi(in.pi);
  Dev w0avg(in.w0avg), nca(in.nca);
  Dev raincv(nc), pratec(nc), cutop(nc), cubot(nc), shall(nc);
  Dev rth(n3), rqv(n3), rqc(n3), rqr(n3), rqi(n3), rqs(n3), cfd(n3), cfs(n3), qck(n3), qik(n3);
  auto c3 = [&](const Dev& d) { return View3<const real>{d.b.get(), sj, sk}; };
  auto w3 = [&](const Dev& d) { return View3<real>{d.b.get(), sj, sk}; };
  auto w2 = [&](const Dev& d) { return View2<real>{d.b.get(), sj}; };
  kf::KFKernel<real> K{};
  K.shall = w2(shall);
  K.nx = kNx;
  K.ny = kNy;
  K.nz = nz;
  K.dt = real(cf.dx / 1000.0 * 5.0);
  K.dx = real(cf.dx);
  K.cudt = real(5.0);
  K.stepcu = 5;
  K.adapt_step_flag = cf.adapt;
  K.ktau = 1;
  K.trigger = cf.trigger;
  K.warm_rain = cf.species == 1;
  K.flag_qi = cf.species == 0;
  K.flag_qs = cf.species == 0;
  K.flag_qr = cf.species != 2;
  K.xlv0 = real(3.15e6);
  K.xlv1 = real(2370.0);
  K.xls0 = real(2.905e6);
  K.xls1 = real(259.532);
  K.cp = real(1004.5);
  K.r = real(287.0);
  K.g = real(9.81);
  K.ep1 = real(461.6 / 287.0 - 1.0);
  K.ep2 = real(287.0 / 461.6);
  K.svp1 = real(0.6112);
  K.svp2 = real(17.67);
  K.svp3 = real(29.65);
  K.svpt0 = real(273.15);
  K.tables = tables;
  K.u = c3(u);
  K.v = c3(v);
  K.w = View3<const real>{w.b.get(), sj, sk};
  K.th = c3(th);
  K.t = c3(t);
  K.qv = c3(qv);
  K.dz8w = c3(dz8w);
  K.pcps = c3(pcps);
  K.rho = c3(rho);
  K.pi = c3(pi);
  K.w0avg = w3(w0avg);
  K.raincv = w2(raincv);
  K.pratec = w2(pratec);
  K.nca = w2(nca);
  K.cutop = w2(cutop);
  K.cubot = w2(cubot);
  K.rthcuten = w3(rth);
  K.rqvcuten = w3(rqv);
  K.rqccuten = w3(rqc);
  K.rqrcuten = w3(rqr);
  K.rqicuten = w3(rqi);
  K.rqscuten = w3(rqs);
  K.cldfra_dp_kf = w3(cfd);
  K.cldfra_sh_kf = w3(cfs);
  K.qc_kf = w3(qck);
  K.qi_kf = w3(qik);
  const Range2D r{0, kNx, 0, kNy};
  Result res;
  kf::set_kf_sweep(opt);
  try {
    kf::kf_reserve<real>(r, nz);
    kf::run_kf<real>(K, r);
    dev_sync();
  } catch (const std::exception& e) {
    res.error = e.what();
  }
  res.out = {w0avg.bytes(), raincv.bytes(), pratec.bytes(), nca.bytes(), cutop.bytes(), cubot.bytes(), shall.bytes(),
             rth.bytes(), rqv.bytes(), rqc.bytes(), rqr.bytes(), rqi.bytes(), rqs.bytes(), cfd.bytes(), cfs.bytes(),
             qck.bytes(), qik.bytes()};
  return res;
}

real at(const std::vector<unsigned char>& b, int c) {
  real x;
  std::memcpy(&x, b.data() + std::size_t(c) * sizeof(real), sizeof(real));
  return x;
}

}  // namespace

int main() {
#if !defined(CPPWRF_KF_SWEEP_FORMS)
  // CMakeLists.txt registers this test only in the builds with the sweep forms (not the fast CUDA FP32 build, not
  // HIP): built without them here, its registration and kf.hpp disagree, which is a failure, not a pass
  std::printf("FAIL: built without CPPWRF_KF_SWEEP_FORMS, but CMakeLists.txt registers test_kf_sweep only where kf.hpp "
              "defines it\n");
  return 1;
#else
  static const char* names[] = {"w0avg", "raincv", "pratec", "nca", "cutop", "cubot", "shall", "rthcuten", "rqvcuten",
                                "rqccuten", "rqrcuten", "rqicuten", "rqscuten", "cldfra_dp", "cldfra_sh", "qc_kf", "qi_kf"};
  const Config cfgs[] = {{44, 10000.0, 1, 0, false}, {44, 25000.0, 3, 1, false}, {44, 4000.0, 1, 2, false},
                         {44, 15000.0, 1, 0, true},  {60, 12000.0, 1, 0, false}, {60, 30000.0, 3, 0, true}};
  kf::KFTables<real> h_tables;
  kf::init_kf_tables(h_tables);
  void* d_tables = dev_alloc(sizeof(h_tables));
  copy_to_dev(d_tables, &h_tables, sizeof(h_tables));
  const auto* tables = static_cast<const kf::KFTables<real>*>(d_tables);
  int bad = 0, n = 0;
  for (const Config& cf : cfgs) {
    const Inputs in = make_inputs(cf.nz, 4321u + unsigned(n));
    const Result base = run(cf, in, tables, 0);
    for (int opt : {1, 3, 7}) {
      const Result b = run(cf, in, tables, opt);
      if (b.error != base.error) {
        std::printf("FAIL nz %d dx %.0f opt %d: error '%s' vs plain '%s'\n", cf.nz, cf.dx, opt, b.error.c_str(),
                    base.error.c_str());
        ++bad;
      }
      for (std::size_t f = 0; f < base.out.size(); ++f) {
        if (base.out[f] != b.out[f]) {
          std::size_t e = 0;
          while (e < base.out[f].size() && base.out[f][e] == b.out[f][e]) ++e;
          std::printf("FAIL nz %d dx %.0f trigger %d species %d adapt %d opt %d: %s differs (first byte %zu)\n",
                      cf.nz, cf.dx, cf.trigger, cf.species, int(cf.adapt), opt, names[f], e);
          ++bad;
        }
      }
    }
    // the inputs are not degenerate: deep and shallow columns, raining columns, the spread of the cloud tops
    int deep = 0, shal = 0, rain = 0, top = 0;
    for (int c = 0; c < kNx * kNy; ++c) {
      const real ct = at(base.out[4], c), sh = at(base.out[6], c), rc = at(base.out[1], c);
      if (ct > real(1)) { deep += sh == real(0); shal += sh == real(1); }
      rain += rc != real(0) && rc == rc;
      if (ct == ct && ct > real(top)) top = int(ct);
    }
    std::printf("nz %d dx %.0f trigger %d species %d adapt %d: %d deep, %d shallow, %d raining columns, cloud top up "
                "to level %d%s%s\n", cf.nz, cf.dx, cf.trigger, cf.species, int(cf.adapt), deep, shal, rain, top,
                base.error.empty() ? "" : ", fatal: ", base.error.c_str());
    if (deep == 0 || shal == 0) {
      std::printf("FAIL: degenerate inputs (no deep or no shallow column)\n");
      ++bad;
    }
    ++n;
  }
  dev_free(d_tables);
  kf::set_kf_sweep(kf::kKfSweepAll);
  std::printf("%s: %d configurations x %d columns x 3 forms, %d differences\n", bad ? "FAIL" : "PASS", n, kNx * kNy,
              bad);
  return bad ? 1 : 0;
#endif
}
