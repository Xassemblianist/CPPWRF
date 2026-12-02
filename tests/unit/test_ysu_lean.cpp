// SPDX-License-Identifier: GPL-3.0-or-later
// YSU: YSUKernel::compute_lean (the GPU builds' column, fewer local arrays) gives every output bit for bit as
// YSUKernel::compute (the CPU build's column and the GPU builds' CPPWRF_YSU_LEAN=0), on columns of the regimes of
// tests/phys/bl_ysu/generate_inputs.py (convective, stable, marine with clouds at the PBL top, neutral, edge cases),
// for 44 levels (the 48-level arrays) and 60 (the 128-level arrays), with and without the top-down mixing, the
// hydrometeors, the surface diagnostics and ocean currents. Runs on the device in a GPU build, on the host otherwise.
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <random>
#include <vector>

#include "core/backend.hpp"
#include "core/field.hpp"
#include "phys/bl_ysu/ysu.hpp"

using namespace cppwrf;
namespace ysu = cppwrf::phys::ysu;
namespace cst = cppwrf::phys::cst;

namespace {

struct Config {
  int nz;
  bool topdown, fq, sdiag, currents;
};

constexpr int kNx = 80, kNy = 50;

struct Inputs {
  std::vector<real> u, v, t, qv, qc, qi, p, pi, pii, dz, rth;  // 3D (pi: nz + 1 levels)
  std::vector<real> psfc, znt, ust, psim, psih, xland, hfx, qfx, wspd, br, u10, v10, uoce, voce, ctopo, ctopo2;
};

Inputs make_inputs(int nz, bool currents, unsigned seed) {
  const int nc = kNx * kNy;
  std::mt19937_64 rng(seed);
  auto U = [&](double a, double b) { return std::uniform_real_distribution<double>(a, b)(rng); };
  const double g = 9.81, rd = 287.0, rovcp = rd / (3.5 * rd), ep2 = rd / 461.6;
  Inputs in;
  for (auto* a : {&in.u, &in.v, &in.t, &in.qv, &in.qc, &in.qi, &in.p, &in.pii, &in.dz, &in.rth}) a->assign(std::size_t(nc) * nz, 0);
  in.pi.assign(std::size_t(nc) * (nz + 1), 0);
  for (auto* a : {&in.psfc, &in.znt, &in.ust, &in.psim, &in.psih, &in.xland, &in.hfx, &in.qfx, &in.wspd, &in.br,
                  &in.u10, &in.v10, &in.uoce, &in.voce, &in.ctopo, &in.ctopo2})
    a->assign(nc, 0);
  for (int c = 0; c < nc; ++c) {
    auto at = [&](std::vector<real>& a, int k) -> real& { return a[std::size_t(k) * nc + c]; };
    const double psfc = U(96000.0, 102000.0);
    in.psfc[c] = real(psfc);
    std::vector<double> zi(nz + 1, 0.0), pi(nz + 1, psfc);
    double dz = U(20.0, 35.0);
    for (int k = 0; k < nz; ++k) {
      zi[k + 1] = zi[k] + dz;
      at(in.dz, k) = real(dz);
      dz = std::fmin(dz * U(1.05, 1.10), 600.0);
    }
    const double z1 = 0.5 * double(at(in.dz, 0));
    const int regime = c % 5;
    double tsfc, gamma, znt, lnz;
    if (regime == 0) {  // daytime convective
      in.xland[c] = 1; tsfc = U(295, 310); gamma = U(0.0055, 0.0075); in.hfx[c] = real(U(80, 450));
      in.qfx[c] = real(U(2e-5, 2.5e-4)); znt = U(0.02, 0.4); in.ust[c] = real(U(0.15, 0.8)); in.br[c] = real(U(-5, -0.05));
      lnz = std::log((z1 + znt) / znt);
      in.psim[c] = real(std::fmax(lnz - U(0.5, 3), 0.5)); in.psih[c] = real(std::fmax(lnz - U(1, 4), 0.5));
    } else if (regime == 1) {  // stable nocturnal
      in.xland[c] = 1; tsfc = U(265, 285); gamma = U(0.004, 0.0065); in.hfx[c] = real(U(-40, -2));
      in.qfx[c] = real(U(0, 3e-5)); znt = U(0.01, 0.3); in.ust[c] = real(U(0.05, 0.35)); in.br[c] = real(U(0.05, 5));
      lnz = std::log((z1 + znt) / znt);
      in.psim[c] = real(lnz + U(0.5, 4)); in.psih[c] = real(lnz + U(0.5, 5));
    } else if (regime == 2) {  // marine
      in.xland[c] = 2; tsfc = U(280, 302); gamma = 0.0065; in.hfx[c] = real(U(-10, 120));
      in.qfx[c] = real(U(1e-5, 2e-4)); znt = U(1e-4, 2e-3); in.ust[c] = real(U(0.1, 0.9)); in.br[c] = real(U(-1, 0.5));
      lnz = std::log((z1 + znt) / znt);
      in.psim[c] = real(std::fmax(lnz + U(-1, 2), 0.5)); in.psih[c] = real(std::fmax(lnz + U(-1, 2), 0.5));
    } else if (regime == 3) {  // neutral, strong winds
      in.xland[c] = U(0, 1) > 0.5 ? 1 : 2; tsfc = U(280, 298); gamma = 0.0065; in.hfx[c] = real(U(-5, 25));
      in.qfx[c] = real(U(0, 4e-5)); znt = U(0.005, 0.2); in.ust[c] = real(U(0.6, 2.2)); in.br[c] = real(U(-0.02, 0.02));
      lnz = std::log((z1 + znt) / znt);
      in.psim[c] = real(std::fmax(lnz, 0.5)); in.psih[c] = real(std::fmax(lnz, 0.5));
    } else {  // edge cases
      in.xland[c] = U(0, 1) > 0.5 ? 1 : 2; tsfc = U(240, 315); gamma = U(0.003, 0.009); in.hfx[c] = real(U(-60, 500));
      in.qfx[c] = real(U(0, 3e-4)); znt = U(1e-4, 0.5); in.ust[c] = real(U(0.01, 2.5)); in.br[c] = real(U(-20, 20));
      lnz = std::log((z1 + znt) / znt);
      in.psim[c] = real(std::fmax(lnz + U(-2, 3), 0.5)); in.psih[c] = real(std::fmax(lnz + U(-2, 3), 0.5));
    }
    in.znt[c] = real(znt);
    const double utop = U(10, 40), vtop = U(-20, 20);
    // a cloud layer across the PBL top in half of the columns (the entrainment's cloud branch)
    const double cb = U(300, 2000), ct = cb + U(200, 1500);
    const bool cloudy = U(0, 1) > 0.5;
    for (int k = 0; k < nz; ++k) {
      const double zm = 0.5 * (zi[k] + zi[k + 1]);
      pi[k + 1] = psfc * std::exp(-g * zi[k + 1] / (rd * (tsfc - 0.5 * gamma * zi[k + 1])));
      const double p = 0.5 * (pi[k] + pi[k + 1]);
      at(in.p, k) = real(p);
      at(in.pii, k) = real(std::pow(p / 100000.0, rovcp));
      const double t = (regime == 1 && zm < 400.0) ? tsfc + zm / 400.0 * U(3, 8) : tsfc - gamma * zm;
      at(in.t, k) = real(t);
      const double sh = std::pow(zm / 10000.0, 0.4);
      at(in.u, k) = real(utop * sh + U(-0.5, 0.5));
      at(in.v, k) = real(vtop * sh + U(-0.5, 0.5));
      const double es = 611.2 * std::exp(17.67 * (t - 273.15) / (t - 29.65)), qvs = ep2 * es / (p - es);
      at(in.qv, k) = real(std::fmax(U(0.1, 0.95) * qvs, 1e-6));
      at(in.qc, k) = real((cloudy && zm > cb && zm < ct) || (zm > 800 && zm < 2500 && U(0, 1) > 0.6) ? U(0.05e-3, 1.2e-3) : 0.0);
      at(in.qi, k) = real(t < 265.0 && U(0, 1) > 0.7 ? U(0.01e-3, 0.5e-3) : 0.0);
      at(in.rth, k) = real(U(-2.5e-5, -0.5e-5));
    }
    for (int k = 0; k <= nz; ++k) in.pi[std::size_t(k) * nc + c] = real(pi[k]);
    in.wspd[c] = real(std::sqrt(double(at(in.u, 0)) * double(at(in.u, 0)) + double(at(in.v, 0)) * double(at(in.v, 0))));
    in.u10[c] = real(0.75 * double(at(in.u, 0)));
    in.v10[c] = real(0.75 * double(at(in.v, 0)));
    in.uoce[c] = real(currents ? U(-1.5, 1.5) : 0.0);
    in.voce[c] = real(currents ? U(-1.5, 1.5) : 0.0);
    in.ctopo[c] = real(regime == 4 ? U(0.5, 1.0) : 1.0);
    in.ctopo2[c] = real(regime == 4 ? U(0.5, 1.0) : 1.0);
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

// one run of a column kernel (lean or not) on fresh outputs; the bytes of every output
std::vector<std::vector<unsigned char>> run(const Config& cf, const Inputs& in, bool lean) {
  const int nc = kNx * kNy, nz = cf.nz;
  const std::size_t n3 = std::size_t(nc) * nz;
  const int sj = kNx, sk = nc;
  Dev u(in.u), v(in.v), t(in.t), qv(in.qv), qc(in.qc), qi(in.qi), p(in.p), pi(in.pi), pii(in.pii), dz(in.dz), rth(in.rth);
  Dev psfc(in.psfc), znt(in.znt), ust(in.ust), psim(in.psim), psih(in.psih), xland(in.xland), hfx(in.hfx), qfx(in.qfx),
      wspd(in.wspd), br(in.br), u10(in.u10), v10(in.v10), uoce(in.uoce), voce(in.voce), ctopo(in.ctopo), ctopo2(in.ctopo2);
  Dev ut(n3), vt(n3), tt(n3), qvt(n3), qct(n3), qit(n3), exh(n3), exm(n3);
  Dev hpbl(nc), kpbl(nc), wstar(nc), delta(nc), dus(nc), dvs(nc), dts(nc), dqs(nc);
  auto c3 = [&](const Dev& d) { return View3<const real>{d.b.get(), sj, sk}; };
  auto w3 = [&](const Dev& d) { return View3<real>{d.b.get(), sj, sk}; };
  auto c2 = [&](const Dev& d) { return View2<const real>{d.b.get(), sj}; };
  auto w2 = [&](const Dev& d) { return View2<real>{d.b.get(), sj}; };
  const real cp = real(cst::cp), g = real(cst::g);
  ysu::YSUKernel K{c3(u), c3(v), c3(t), c3(qv), c3(qc), c3(qi), c3(p), c3(pi), c3(pii), c3(dz), c3(rth),
                   c2(psfc), c2(znt), c2(ust), c2(psim), c2(psih), c2(xland), c2(hfx), c2(qfx), c2(wspd), c2(br),
                   w2(u10), w2(v10), cf.currents ? c2(uoce) : View2<const real>{}, cf.currents ? c2(voce) : View2<const real>{},
                   c2(ctopo), c2(ctopo2),
                   w3(ut), w3(vt), w3(tt), w3(qvt), w3(qct), w3(qit), w3(exh), w3(exm),
                   w2(hpbl), View2<int>{reinterpret_cast<int*>(kpbl.b.get()), sj}, w2(wstar), w2(delta),
                   w2(dus), w2(dvs), w2(dts), w2(dqs),
                   real(60.0), nz, cf.fq, cf.fq, cf.topdown, cf.sdiag,
                   cp, g, real(cst::rcp), real(cst::r_d), real(cst::r_d / cst::g), real(cst::ep_1), real(cst::ep_2),
                   real(cst::karman), real(cst::xlv), real(cst::r_v)};
  const Range2D r{0, kNx, 0, kNy};
  if (nz <= 48) {
    if (lean) column_for(r, ysu::YSULeanRunner<48>{K}); else column_for(r, ysu::YSURunner<48>{K});
  } else {
    if (lean) column_for(r, ysu::YSULeanRunner<ysu::kMaxLevels>{K}); else column_for(r, ysu::YSURunner<ysu::kMaxLevels>{K});
  }
  dev_sync();
  return {ut.bytes(), vt.bytes(), tt.bytes(), qvt.bytes(), qct.bytes(), qit.bytes(), exh.bytes(), exm.bytes(),
          hpbl.bytes(), kpbl.bytes(), wstar.bytes(), delta.bytes(), dus.bytes(), dvs.bytes(), dts.bytes(),
          dqs.bytes(), u10.bytes(), v10.bytes()};
}

}  // namespace

int main() {
#if defined(CPPWRF_USE_GPU) && !defined(CPPWRF_LOCAL_ROUNDING)
  // the fast FP32 GPU build contracts FMAs per kernel and runs YSURunner only (no lean path in the model)
  std::printf("skipped: the fast FP32 GPU build does not use the lean YSU kernel\n");
  return 0;
#endif
  static const char* names[] = {"utnp", "vtnp", "ttnp", "qvtnp", "qctnp", "qitnp", "exch_h", "exch_m", "hpbl",
                                "kpbl", "wstar", "delta", "dusfc", "dvsfc", "dtsfc", "dqsfc", "u10", "v10"};
  const Config cfgs[] = {{44, true, true, false, false}, {44, true, true, true, true}, {44, false, true, true, false},
                         {44, true, false, false, true}, {60, true, true, true, false}, {60, false, false, false, true}};
  int bad = 0, n = 0;
  for (const Config& cf : cfgs) {
    const Inputs in = make_inputs(cf.nz, cf.currents, 1234u + unsigned(n));
    const auto a = run(cf, in, false), b = run(cf, in, true);
    for (std::size_t f = 0; f < a.size(); ++f) {
      if (a[f] != b[f]) {
        std::size_t e = 0;
        while (e < a[f].size() && a[f][e] == b[f][e]) ++e;
        std::printf("FAIL nz %d topdown %d fq %d sdiag %d currents %d: %s differs (first byte %zu)\n", cf.nz,
                    int(cf.topdown), int(cf.fq), int(cf.sdiag), int(cf.currents), names[f], e);
        ++bad;
      }
    }
    // the inputs are not degenerate: columns with an entrainment layer (delta > 0) and the spread of kpbl
    int ent = 0, kmax = 0;
    for (int c = 0; c < kNx * kNy; ++c) {
      real d;
      int kp;
      std::memcpy(&d, b[11].data() + c * sizeof(real), sizeof(real));
      std::memcpy(&kp, b[9].data() + c * sizeof(int), sizeof(int));
      ent += d > real(0);
      kmax = kp > kmax ? kp : kmax;
    }
    std::printf("nz %d topdown %d fq %d sdiag %d currents %d: %d columns with entrainment, kpbl up to %d\n", cf.nz,
                int(cf.topdown), int(cf.fq), int(cf.sdiag), int(cf.currents), ent, kmax);
    ++n;
  }
  std::printf("%s: %d configurations x %d columns, %d outputs differ\n", bad ? "FAIL" : "PASS", n, kNx * kNy, bad);
  return bad ? 1 : 0;
}
