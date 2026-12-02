// SPDX-License-Identifier: GPL-3.0-or-later
// The digital filter's weights: WRF 4.8.0 share/dfi.F optfil_driver and dfcoef with the windows of dfi_nfilter 0-7
// (UNIFORM, LANCZOS, HAMMING, BLACKMAN, KAISER with BESSI0, POTTER2, DOLPHWIN, and DOLPH, the default 7), in WRF's
// REAL arithmetic (real*8 / real*4 as the build; BESSI0's REAL(8) coefficients; PI = 4*ATAN(1.) or 4*ATAN(1.D0)).
// RHOFIL (8, DOUBLE PRECISION: quad in WRF's -r8 build) is not ported. tests/unit/test_dfi_weights.cpp checks them
// against the Fortran.
#include <cmath>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <vector>

#include "cases/dfi.hpp"
#include "core/libm.hpp"

namespace cppwrf::cases {

namespace {

// a default-kind REAL literal of WRF's source: double in the real*8 build, parsed as a float in the real*4 one
#define DFI_RL(x) (std::is_same_v<real, float> ? real(x##f) : real(x))

// ---------------------------------------------------------------------------------------------------------------
// the windows of dfcoef's sinc filters (share/dfi.F:1151-1377), ww(0 .. nsteps)
std::vector<real> uniform_win(int n) { return std::vector<real>(std::size_t(n) + 1, real(1)); }

std::vector<real> lanczos_win(int n) {
  std::vector<real> ww(std::size_t(n) + 1);
  const real pi = real(4) * libm::atan(real(1));
  for (int k = 0; k <= n; ++k) {
    // W**POWER with POWER = 1: W
    ww[k] = k == 0 ? real(1) : libm::sin(real(k) * pi / real(n + 1)) / (real(k) * pi / real(n + 1));
  }
  return ww;
}

std::vector<real> hamming_win(int n) {
  std::vector<real> ww(std::size_t(n) + 1);
  const real alpha = DFI_RL(0.54), pi = real(4) * libm::atan(real(1));
  for (int k = 0; k <= n; ++k) ww[k] = k == 0 ? real(1) : alpha + (real(1) - alpha) * libm::cos(real(k) * pi / real(n));
  return ww;
}

std::vector<real> blackman_win(int n) {
  std::vector<real> ww(std::size_t(n) + 1);
  const real pi = real(4) * libm::atan(real(1));
  for (int k = 0; k <= n; ++k)
    ww[k] = k == 0 ? real(1)
                   : DFI_RL(0.42) + DFI_RL(0.50) * libm::cos(real(k) * pi / real(n)) +
                         DFI_RL(0.08) * libm::cos(real(2 * k) * pi / real(n));
  return ww;
}

// BESSI0: REAL(8) coefficients and Y, the REAL argument and result
real bessi0(real x) {
  constexpr double p1 = 1.0, p2 = 3.5156230, p3 = 3.0899424, p4 = 1.2067492, p5 = 0.2659732, p6 = 0.360768e-1,
                   p7 = 0.45813e-2;
  constexpr double q1 = 0.39894228, q2 = 0.1328592e-1, q3 = 0.225319e-2, q4 = -0.157565e-2, q5 = 0.916281e-2,
                   q6 = -0.2057706e-1, q7 = 0.2635537e-1, q8 = -0.1647633e-1, q9 = 0.392377e-2;
  if (std::fabs(x) < DFI_RL(3.75)) {
    const real t = x / DFI_RL(3.75);
    const double y = double(t * t);
    return real(p1 + y * (p2 + y * (p3 + y * (p4 + y * (p5 + y * (p6 + y * p7))))));
  }
  const real ax = std::fabs(x);
  const double y = double(DFI_RL(3.75) / ax);
  return real(double(libm::exp(ax) / std::sqrt(ax)) *
              (q1 + y * (q2 + y * (q3 + y * (q4 + y * (q5 + y * (q6 + y * (q7 + y * (q8 + y * q9)))))))));
}

std::vector<real> kaiser_win(int n) {
  std::vector<real> ww(std::size_t(n) + 1);
  const real alpha = real(1), xi0a = bessi0(alpha);
  for (int k = 0; k <= n; ++k) {
    const real xn = real(k), r = xn / real(n);
    const real as = alpha * std::sqrt(real(1) - r * r);
    ww[k] = bessi0(as) / xi0a;
  }
  return ww;
}

std::vector<real> potter2_win(int n) {
  std::vector<real> ww(std::size_t(n) + 1);
  const real d[4] = {DFI_RL(0.35577019), DFI_RL(0.2436983), DFI_RL(0.07211497), DFI_RL(0.00630165)};
  const real pi = real(4) * libm::atan(real(1));
  real ck = real(1);
  for (int k = 0; k <= n; ++k) {
    if (k == n) ck = DFI_RL(0.5);
    real arg = pi * real(k) / real(n);
    arg = arg / real(2);
    real sum = d[0];
    for (int ip = 1; ip <= 3; ++ip) sum = sum + real(2) * d[ip] * libm::cos(arg * real(ip));
    ww[k] = ck * sum;
  }
  return ww;
}

// CHEBY: t(0 .. n) of x by the recurrence t_n = 2 x t_{n-1} - t_{n-2}
void cheby(std::vector<real>& t, int n, real x) {
  t[0] = real(1);
  t[1] = x;
  for (int nn = 2; nn <= n; ++nn) t[nn] = real(2) * x * t[nn - 1] - t[nn - 2];
}

// PI = 4 * ATAN(1.D0): the double (the real*8 build: quad, rounded to real*8), as REAL
real pi_d() { return real(3.141592653589793); }

std::vector<real> dolphwin_win(int m) {
  const real pi = pi_d(), thetas = real(2) * pi / real(m);
  const int n = 2 * m + 1, nm1 = n - 1;
  const real x0 = real(1) / libm::cos(thetas / real(2));
  const real s = std::sqrt(x0 * x0 - real(1));
  const real term1 = libm::pow(x0 + s, real(n - 1)), term2 = libm::pow(x0 - s, real(n - 1));
  const real rr = DFI_RL(0.5) * (term1 + term2);
  std::vector<real> t(std::size_t(nm1) + 1), w(std::size_t(m) + 1);
  for (int nt = 0; nt <= m; ++nt) {
    real sum = rr;
    for (int i = 1; i <= m; ++i) {
      const real arg = x0 * libm::cos(real(i) * pi / real(n));
      cheby(t, nm1, arg);
      const real t1 = t[nm1], t2 = libm::cos(real(2 * nt) * pi * real(i) / real(n));
      sum = sum + real(2) * t1 * t2;
    }
    w[nt] = sum / real(n);
  }
  return w;
}

// DOLPH(deltat, taus, m, window): window(0 .. m) = W2(0 .. m), W2(m - nt) = W(nt)
std::vector<real> dolph(real deltat, real taus, int m) {
  const real pi = pi_d();
  const int n = 2 * m + 1, nm1 = n - 1;
  const real thetas = real(2) * pi * std::fabs(deltat / taus);
  const real x0 = real(1) / libm::cos(thetas / real(2));
  const real s = std::sqrt(x0 * x0 - real(1));
  const real term1 = libm::pow(x0 + s, real(n - 1)), term2 = libm::pow(x0 - s, real(n - 1));
  const real rr = DFI_RL(0.5) * (term1 + term2), r = real(1) / rr;
  std::vector<real> t(std::size_t(nm1) + 1), w(std::size_t(m) + 1), window(std::size_t(m) + 1);
  for (int nt = 0; nt <= m; ++nt) {
    real sum = real(1);
    for (int i = 1; i <= m; ++i) {
      const real arg = x0 * libm::cos(real(i) * pi / real(n));
      cheby(t, nm1, arg);
      const real t1 = t[nm1], t2 = libm::cos(real(2 * nt) * pi * real(i) / real(n));
      sum = sum + r * real(2) * t1 * t2;
    }
    w[nt] = sum / real(n);
  }
  for (int nt = 0; nt <= m; ++nt) window[nt] = w[m - nt];
  return window;
}

// DFCOEF(nsteps, dt, tauc, nfilt, h): h(1 .. nsteps + 1)
std::vector<real> dfcoef(int nsteps, real dt, real tauc, int nfilt) {
  std::vector<real> h(std::size_t(nsteps) + 1, real(0));
  if (nfilt == 7) return dolph(dt, tauc, nsteps);
  if (nfilt < 0 || nfilt > 6) throw std::runtime_error("dfi.nfilter = " + std::to_string(nfilt) + " is not supported");
  const real pi = real(4) * libm::atan(real(1)), deltat = std::fabs(dt);
  std::vector<real> hh = nfilt == 0   ? uniform_win(nsteps)
                         : nfilt == 1 ? lanczos_win(nsteps)
                         : nfilt == 2 ? hamming_win(nsteps)
                         : nfilt == 3 ? blackman_win(nsteps)
                         : nfilt == 4 ? kaiser_win(nsteps)
                         : nfilt == 5 ? potter2_win(nsteps)
                                      : dolphwin_win(nsteps);
  const real omegac = real(2) * pi / tauc;
  for (int k = 0; k <= nsteps; ++k) {
    const real window = hh[k];
    const real x = k == 0 ? omegac * deltat / pi : libm::sin(real(k) * omegac * deltat) / (real(k) * pi);
    hh[k] = x * window;
  }
  real sumhh = hh[0];  // NORMLZ
  for (int k = 1; k <= nsteps; ++k) sumhh = sumhh + real(2) * hh[k];
  for (int k = 0; k <= nsteps; ++k) hh[k] = hh[k] / sumhh;
  for (int k = 0; k <= nsteps; ++k) h[k] = hh[nsteps - k];
  return h;
}

}  // namespace

std::vector<real> dfi_weights(long window_s, real dt, int nfilter, int cutoff_seconds) {
  // optfil_driver: timestep = abs(dt), nstep2 = ceiling((1.0 + real(rundfi) / timestep) / 2.0), dfcoef(nstep2 - 1),
  // the second half by symmetry
  const real timestep = std::fabs(dt);
  const long rundfi = window_s < 0 ? -window_s : window_s;
  const real npts = real(1) + real(rundfi) / timestep;
  const int nstep2 = int(std::ceil(npts / real(2)));
  const real tauc = real(cutoff_seconds);
  std::vector<real> hc(std::size_t(2 * nstep2), real(0));
  const std::vector<real> h = dfcoef(nstep2 - 1, dt, tauc, nfilter);
  for (int i = 0; i < nstep2; ++i) hc[i] = h[i];
  if (int(npts) % 2 != 0) {
    for (int i = 1; i <= nstep2 - 1; ++i) hc[std::size_t(2 * nstep2 - i - 1)] = hc[std::size_t(i - 1)];
    hc.resize(std::size_t(2 * nstep2 - 1));
  } else {
    for (int i = 1; i <= nstep2; ++i) hc[std::size_t(2 * nstep2 - i)] = hc[std::size_t(i - 1)];
  }
  return hc;
}

}  // namespace cppwrf::cases
