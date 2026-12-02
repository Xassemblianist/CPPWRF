// SPDX-License-Identifier: GPL-3.0-or-later
// WSM6 in column stages: the lean sedimentation stages (wsm6_stages_impl<..., true>, the GPU builds' default: dry
// columns skip the sedimentation routines, the ice stage loads no dead arrays, the overwritten 2nd order wi is not
// computed) give every output bit for bit as the stages before (<..., false>), on dry, rain-only, ice-only, snow /
// graupel and fully mixed columns, one and several microphysics loops, 44 and 60 levels. Runs on the device in a GPU
// build, on the host otherwise; the builds without the column stages (CPPWRF_SPLIT_PATHS) skip it.
#include <cstdio>

#include "core/backend.hpp"
#if !defined(CPPWRF_SPLIT_PATHS)
int main() {
  std::printf("skipped: this build runs WSM6 as one kernel (no column stages)\n");
  return 0;
}
#else
#include <cmath>
#include <cstdint>
#include <cstring>
#include <random>
#include <vector>

#include "core/field.hpp"
#include "phys/mp_wsm6/wsm6.hpp"
#include "phys/phys_constants.hpp"

using namespace cppwrf;
namespace w6 = cppwrf::phys::wsm6;
namespace pc = cppwrf::phys::cst;

namespace {

constexpr int kNx = 64, kNy = 40;

struct Dev {
  Buffer b;
  std::size_t n;
  explicit Dev(const std::vector<real>& h) : b(h.size()), n(h.size()) { copy_to_dev(b.get(), h.data(), n * sizeof(real)); }
  std::vector<unsigned char> bytes() const {
    std::vector<unsigned char> h(n * sizeof(real));
    copy_to_host(h.data(), b.get(), h.size());
    return h;
  }
};

w6::Wsm6Params<real> params() {
  w6::Wsm6Params<real> p{};
  p.g = real(pc::g); p.cpd = real(pc::cp); p.cpv = real(4.0 * pc::r_v); p.rd = real(pc::r_d);
  p.rv = real(pc::r_v); p.t0c = real(pc::svpt0); p.ep1 = real(pc::ep_1); p.ep2 = real(pc::ep_2);
  p.qmin = real(1e-15); p.xls = real(pc::xls); p.xlv0 = real(pc::xlv); p.xlf0 = real(pc::xlf);
  p.cliq = real(pc::cliq); p.cice = real(pc::cice); p.psat = real(610.78);
  p.init(real(pc::rhoair0), real(pc::rhowater), real(pc::rhosnow), real(pc::cliq), real(4.0 * pc::r_v), 0);
  return p;
}

template <bool Lean>
std::vector<std::vector<unsigned char>> run(int nz, real dt, unsigned seed) {
  const int nc = kNx * kNy;
  const std::size_t n3 = std::size_t(nc) * nz;
  std::mt19937_64 rng(seed);
  auto U = [&](double a, double b) { return std::uniform_real_distribution<double>(a, b)(rng); };
  std::vector<real> th(n3), q(n3), qc(n3), qr(n3), qi(n3), qs(n3), qg(n3), den(n3), pii(n3), p(n3), dz(n3);
  std::vector<real> z2(nc, 0);
  for (int c = 0; c < nc; ++c) {
    const int kind = c % 6;  // 0 dry, 1 rain only, 2 ice only, 3 snow + graupel, 4 / 5 everything
    const double tsfc = U(275, 305), ptop = 5000.0;
    double z = 0;
    for (int k = 0; k < nz; ++k) {
      const std::size_t e = std::size_t(k) * nc + c;
      const double d = 40.0 + 20000.0 / nz * double(k) / nz * 2.0 + U(0, 10);
      const double zm = z + 0.5 * d;
      z += d;
      const double t = std::fmax(tsfc - 0.0065 * zm, 205.0);
      const double pr = std::fmax(100000.0 * std::exp(-zm / 7800.0), ptop);
      const double pi_ = std::pow(pr / 1.0e5, double(pc::r_d / pc::cp));
      const double es = 611.2 * std::exp(17.67 * (t - 273.15) / (t - 29.65));
      const double qsat = 0.622 * es / (pr - es);
      dz[e] = real(d);
      p[e] = real(pr);
      pii[e] = real(pi_);
      th[e] = real(t / pi_);
      den[e] = real(pr / (287.04 * t));
      q[e] = real(qsat * U(0.3, 1.08));
      const bool cl = zm > 1000 && zm < 11000 && U(0, 1) > 0.25;
      const bool cold = t < 268.0;
      qc[e] = real((kind >= 4 || kind == 1) && cl && !cold ? U(0, 1.5e-3) : 0.0);
      qr[e] = real((kind == 1 || kind >= 4) && cl ? U(0, 2e-3) : 0.0);
      qi[e] = real((kind == 2 || kind >= 4) && cl && cold ? U(0, 5e-4) : 0.0);
      qs[e] = real((kind == 3 || kind >= 4) && cl && t < 275.0 ? U(0, 1e-3) : 0.0);
      qg[e] = real((kind == 3 || kind == 5) && cl ? U(0, 2e-3) : 0.0);
    }
  }
  Dev dth(th), dq(q), dqc(qc), dqr(qr), dqi(qi), dqs(qs), dqg(qg), dden(den), dpii(pii), dp(p), ddz(dz);
  std::vector<real> two(nc, real(1.25));
  Dev rain(two), rainncv(z2), snow(two), snowncv(z2), graupel(two), graupelncv(z2), sr(z2);
  const int sj = kNx, sk = nc;
  auto w3 = [&](Dev& d) { return View3<real>{d.b.get(), sj, sk}; };
  auto c3 = [&](Dev& d) { return View3<const real>{d.b.get(), sj, sk}; };
  auto w2 = [&](Dev& d) { return View2<real>{d.b.get(), sj}; };
  const Range2D r{0, kNx, 0, kNy};
  const w6::Wsm6Params<real> prm = params();
  Buffer work(w6::Wsm6Work<real>::size(r, nz));
  auto go = [&](auto ml) {
    w6::wsm6_stages_impl<real, decltype(ml)::value, Lean>(
        prm, dt, nz, r, work.get(), w3(dth), w3(dq), w3(dqc), w3(dqr), w3(dqi), w3(dqs), w3(dqg), c3(dden), c3(dpii),
        c3(dp), c3(ddz), w2(rain), w2(rainncv), w2(snow), w2(snowncv), w2(graupel), w2(graupelncv), w2(sr));
  };
  if (nz <= 48) go(std::integral_constant<int, 48>{});
  else go(std::integral_constant<int, w6::kMaxLevels>{});
  dev_sync();
  return {dth.bytes(), dq.bytes(), dqc.bytes(), dqr.bytes(), dqi.bytes(), dqs.bytes(), dqg.bytes(), rain.bytes(),
          rainncv.bytes(), snow.bytes(), snowncv.bytes(), graupel.bytes(), graupelncv.bytes(), sr.bytes()};
}

}  // namespace

int main() {
  static const char* names[] = {"th", "q", "qc", "qr", "qi", "qs", "qg", "rain", "rainncv", "snow", "snowncv",
                                "graupel", "graupelncv", "sr"};
  struct Cf { int nz; double dt; };
  const Cf cfgs[] = {{44, 60.0}, {44, 300.0}, {60, 90.0}, {60, 400.0}};
  int bad = 0, n = 0;
  for (const Cf& cf : cfgs) {
    const auto a = run<false>(cf.nz, real(cf.dt), 77u + unsigned(n)), b = run<true>(cf.nz, real(cf.dt), 77u + unsigned(n));
    for (std::size_t f = 0; f < a.size(); ++f)
      if (a[f] != b[f]) {
        std::printf("FAIL nz %d dt %g: %s differs\n", cf.nz, cf.dt, names[f]);
        ++bad;
      }
    // not degenerate: columns with surface rain, snow and graupel this call
    int nr = 0, ns = 0, ng = 0;
    for (int c = 0; c < kNx * kNy; ++c) {
      real x;
      std::memcpy(&x, b[8].data() + c * sizeof(real), sizeof(real)); nr += x > real(0);
      std::memcpy(&x, b[10].data() + c * sizeof(real), sizeof(real)); ns += x > real(0);
      std::memcpy(&x, b[12].data() + c * sizeof(real), sizeof(real)); ng += x > real(0);
    }
    std::printf("nz %d dt %g: %d / %d / %d columns with surface rain / snow / graupel\n", cf.nz, cf.dt, nr, ns, ng);
    ++n;
  }
  std::printf("%s: %d configurations x %d columns, %d outputs differ\n", bad ? "FAIL" : "PASS", n, kNx * kNy, bad);
  return bad ? 1 : 0;
}
#endif
