// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// The 3-D PWP ocean of WRF v4.8.0, sf_ocean_physics = 2 (phys/module_sf_3dpwp.F, the University of Miami 3DPWP of
// Price et al. 1994 / Lee and Chen 2013): DPWP (lines 10-567) with its column mixing PWP (570-739) and absorb, mldep,
// si, mix1, rot, rimix, stir, sg0, sgt (743-979), on the host for one patch that is the whole domain (WRF's serial
// build: one tile, its = ids, ite = ide - 1, jts = jds, jte = jde - 1). Statement by statement in WRF's order and
// parenthesisation; comments give the lines of module_sf_3dpwp.F. Arrays use Fortran's 1-based indices.
//
// Precision: REAL (the build's `real`); a literal is a default REAL (real(c)). Math: the scalar libm (exp in absorb,
// sin / cos of the Coriolis angle: gfortran's object calls exp, sin and sincos, no libmvec); x**2 = x*x, x**4 =
// (x*x)*(x*x); SIGN(1., x) = copysign; NINT(+-1.) = +-1.
//
// Patch dependence kept as WRF computes it: the radiation boundary loops (lines 450-505) use the map factor of the
// row or column index the previous loop left behind for their first point (msfv(its, j_end + 1) at k = 1 and
// msfv(its, jte + 1) after it in the south loop, msfv(its, jts) in the north loop, msfu(ite + 1, jts) in the west loop,
// msfu(its, jts) in the east loop), so msfu / msfv need their staggered extents (nx + 1 by ny, nx by ny + 1).
// WRF's TRR / SRR / AALPHA / BBETA are set only where OM_TMP(i,1,j) > 0 at the call and are uninitialised elsewhere
// (and read there by PWP): dpwp refuses such a point (Domain::check_positive).
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <string>
#include <vector>

#include "core/backend.hpp"
#include "core/libm.hpp"

namespace cppwrf::phys::pwp3d {

// sg0 (lines 960-966): the density (sigma) of sea water at 0 C from its salinity
template <class R>
inline R sg0(R s) {
  return ((R(6.76786136e-6) * s - R(4.8249614e-4)) * s + R(0.814876577)) * s - R(0.0934458632);
}

// sgt (lines 967-976): sigma-t of temperature tt (K) and salinity s; sg returns sg0(s)
template <class R>
inline R sgt(R tt, R s, R& sg) {
  const R t = tt - R(273.0);
  sg = sg0(s);
  return ((((-R(1.43803061e-7) * t - R(1.98248399e-3)) * t - R(0.545939111)) * t + R(4.53168426)) * t) /
             (t + R(67.26)) +
         ((((R(1.667e-8) * t - R(8.164e-7)) * t + R(1.803e-5)) * t) * sg +
          ((-R(1.0843e-6) * t + R(9.8185e-5)) * t - R(4.7867e-3)) * t + R(1.0)) *
             sg;
}

// One ocean column, Fortran indices 1..nl (element 0 unused)
template <class R>
using Col = std::vector<R>;

// mix1 (lines 817-841): b(1..mml) = their depth-weighted mean
template <class R>
inline void mix1(Col<R>& b, int mml, const Col<R>& depth, int nl) {
  Col<R> dz(std::size_t(nl) + 1);
  for (int k = 1; k <= nl; ++k) dz[k] = k == 1 ? depth[k] : depth[k] - depth[k - 1];
  R bs = R(0.), zs = R(0.);
  for (int k = 1; k <= mml; ++k) {
    bs = bs + b[k] * dz[k];
    zs = zs + dz[k];
  }
  bs = bs / zs;
  for (int k = 1; k <= mml; ++k) b[k] = bs;
}

// mldep (lines 777-791): the first level whose density differs from the next one's by more than 1e-5 (nl if none)
template <class R>
inline int mldep(const Col<R>& dens, int nl) {
  const R deps = R(1.e-5);
  int k = 1;
  for (; k <= nl - 1; ++k) {
    const R dd = std::abs(dens[k + 1] - dens[k]);
    if (dd > deps) break;
  }
  return k;
}

// si (lines 793-815): mixes the density down to each level lighter than the one above, up to the first heavier one
template <class R>
inline int si(Col<R>& dens, const Col<R>& depth, int nl) {
  int mml = 1;
  for (int k = 2; k <= nl; ++k) {
    if (dens[k] > dens[k - 1]) break;
    if (dens[k] < dens[k - 1]) {
      mml = k;
      mix1(dens, mml, depth, nl);
    }
  }
  return mml;
}

// rot (lines 843-853)
template <class R>
inline void rot(R& u, R& v, R sa, R ca) {
  const R u0 = u, v0 = v;
  u = u0 * ca + v0 * sa;
  v = v0 * ca - u0 * sa;
}

// stir (lines 936-959); b is an INTEGER (2. / (...) truncated)
template <class R>
inline void stir(R rs, Col<R>& a, int ks, const Col<R>& depth, int nl) {
  const R rnew = R(0.3);
  const R ff = R(1.) - rs / rnew;
  Col<R> dz(std::size_t(nl) + 1);
  for (int k = 1; k <= nl; ++k) dz[k] = k == 1 ? depth[1] : depth[k] - depth[k - 1];
  const R da = (a[ks + 1] - a[ks]) * ff / R(2.);
  const int b = int(R(2.) / (R(1.) + dz[ks] / dz[ks + 1]));
  a[ks + 1] = a[ks + 1] - da * R(b) * dz[ks] / dz[ks + 1];
  a[ks] = a[ks] + da * R(b);
}

// rimix (lines 855-911): stirs the level pair of the smallest bulk Richardson number while it is below rg
template <class R>
inline void rimix(R rg, Col<R>& dens, const Col<R>& depth, Col<R>& u, Col<R>& v, Col<R>& s, Col<R>& t, int nl) {
  const R ro = R(1000.), rc = rg, g = R(9.8);
  Col<R> r(std::size_t(nl) + 1, R(0.));
  int k1 = 1, k2 = nl - 1;
  for (;;) {
    for (int k = k1; k <= k2; ++k) {
      R dd = dens[k + 1] - dens[k];
      if (dd < R(1.e-3)) dd = R(1.e-3);
      R dv = (u[k + 1] - u[k]) * (u[k + 1] - u[k]) + (v[k + 1] - v[k]) * (v[k + 1] - v[k]);
      if (dv < R(1.e-6)) dv = R(1.e-6);
      R dz;
      if (k == 1)
        dz = (depth[1] + depth[2] - depth[1]) / R(2.);
      else
        dz = (depth[k] - depth[k - 1] + depth[k + 1] - depth[k]) / R(2.);
      r[k] = g * dz * dd / (dv * ro);
    }
    R rs = r[1];
    int ks = 1;
    for (int k = 2; k <= nl - 1; ++k)
      if (r[k] < rs) {
        rs = r[k];
        ks = k;
      }
    if (rs >= rc) return;
    stir(rs, t, ks, depth, nl);
    stir(rs, s, ks, depth, nl);
    stir(rs, dens, ks, depth, nl);
    stir(rs, u, ks, depth, nl);
    stir(rs, v, ks, depth, nl);
    k1 = ks - 2;
    if (k1 < 1) k1 = 1;
    k2 = ks + 2;
    if (k2 > nl - 1) k2 = nl - 1;
  }
}

// absorb (lines 743-775): the fraction of the downward radiation absorbed in each level (two exponential bands)
template <class R>
inline void absorb(R beta1, R beta2, Col<R>& absrb, const Col<R>& depth, R gsw, R glw, int nl) {
  using cppwrf::libm::exp;
  const R rs1 = gsw / (gsw + glw);
  const R rs2 = R(1.0) - rs1;
  for (int k = 1; k <= nl; ++k) absrb[k] = R(0.);
  for (int k = 1; k <= nl; ++k) {
    const R z1 = k == 1 ? R(0) : depth[k - 1];
    const R z2 = depth[k];
    const R z1b1 = z1 / beta1, z2b1 = z2 / beta1, z1b2 = z1 / beta2, z2b2 = z2 / beta2;
    if (z2b1 < R(70)) absrb[k] = absrb[k] + rs1 * (exp(-z1b1) - exp(-z2b1));
    if (z2b2 < R(70)) absrb[k] = absrb[k] + rs2 * (exp(-z1b2) - exp(-z2b2));
  }
}

// PWP (lines 570-739): the column's surface fluxes, static instability mixing, inertial rotation, wind stress in the
// mixed layer, bulk and gradient Richardson number mixing. t, s, u, v: the column (in and out), dens: out; om_ml: the
// mixed layer depth (out); trr1, srr1: the column's reference temperature and salinity at level 1
template <class R>
inline void pwp(Col<R>& t, Col<R>& s, Col<R>& dens, const Col<R>& depth, Col<R>& u, Col<R>& v, R& om_ml, R om_lat,
                R hfx, R qfx, R lh, R gsw, R glw, R ust, R uair, R vair, R stbolt, R trr1, R srr1, R omdt, int nl) {
  using cppwrf::libm::cos;
  using cppwrf::libm::sin;
  const R dt = omdt * R(60.0);
  const R d2r = R(2) * R(3.14159) / R(360.);
  const R g = R(9.8), ro = R(1.024e3), rhoair = R(1), cpw = R(4183.3);
  const R f = R(2) * R(7.29e-5) * sin(om_lat * d2r);
  const R beta1 = R(.6), beta2 = R(20.0), rb = R(0.65), rg = R(0.25);
  const R tr = trr1, sr = srr1;
  R sg;
  const R dr = sgt(tr, sr, sg);
  const R alpha = sgt(tr + R(0.5), sr, sg) - sgt(tr - R(0.5), sr, sg);
  const R beta = sgt(tr, sr + R(0.5), sg) - sgt(tr, sr - R(0.5), sg);
  // udrag = 9999 >= 100: ucon = 0, the current drag (lines 712-717) is off
  Col<R> absrb(std::size_t(nl) + 1);
  absorb(beta1, beta2, absrb, depth, gsw, glw, nl);
  const R t14 = t[1] * t[1];
  R ql = -(lh + hfx + stbolt * (t14 * t14));
  const R qi = glw + gsw;
  ql = ql + absrb[1] * qi;
  t[1] = t[1] + dt * ql / (depth[1] * ro * cpw);
  s[1] = s[1] + s[1] * qfx * dt / ro / depth[1];
  for (int k = 2; k <= nl; ++k) {
    const R dz = depth[k] - depth[k - 1];
    t[k] = t[k] + dt * qi * absrb[k] / (dz * ro * cpw);
  }
  for (int k = 1; k <= nl; ++k) dens[k] = (dr + R(1000.0)) + alpha * (t[k] - tr) + beta * (s[k] - sr);
  int ml = mldep(dens, nl);
  ml = si(dens, depth, nl);
  if (ml > 1) {
    mix1(t, ml, depth, nl);
    mix1(s, ml, depth, nl);
    mix1(u, ml, depth, nl);
    mix1(v, ml, depth, nl);
    mix1(dens, ml, depth, nl);
  }
  const R ang = f * dt / R(2.);
  const R sa = sin(ang), ca = cos(ang);
  for (int k = 1; k <= nl; ++k) rot(u[k], v[k], sa, ca);
  ml = mldep(dens, nl);
  om_ml = ml == 1 ? depth[ml] : depth[ml] + (depth[ml] - depth[ml - 1]) / R(2.);
  const R dml = om_ml;
  const R wspd = c_max(std::sqrt(uair * uair + vair * vair), R(0.1));
  const R tauxair = ust * ust * uair / wspd;
  const R taux = rhoair / ro * tauxair;
  const R tauyair = ust * ust * vair / wspd;
  const R tauy = rhoair / ro * tauyair;
  const R du = taux * dt / dml;
  const R dv = tauy * dt / dml;
  for (int k = 1; k <= ml; ++k) {
    u[k] = u[k] + du;
    v[k] = v[k] + dv;
  }
  // bulk Richardson number mixing below the mixed layer (rb = 0.65 > 1e-5)
  const R rvc = rb;
  for (int k = ml; k <= nl - 1; ++k) {
    const R dz = k == 1 ? depth[k] : depth[k] + (depth[k] - depth[k - 1]) / R(2.);
    const R delr = (dens[k + 1] - dens[k]) / ro;
    const R duv = (u[k + 1] - u[k]) * (u[k + 1] - u[k]) + (v[k + 1] - v[k]) * (v[k + 1] - v[k]) + R(1.e-8);
    const R rv = g * delr * dz / duv;
    if (rv > rvc) break;
    const int mml = k + 1;
    mix1(t, mml, depth, nl);
    mix1(s, mml, depth, nl);
    mix1(u, mml, depth, nl);
    mix1(v, mml, depth, nl);
    mix1(dens, mml, depth, nl);
  }
  // gradient Richardson number mixing (rg = 0.25 > 1e-4)
  rimix(rg, dens, depth, u, v, s, t, nl);
  for (int k = 1; k <= nl; ++k) rot(u[k], v[k], sa, ca);
  ml = mldep(dens, nl);
  om_ml = ml == 1 ? depth[ml] : depth[ml] + (depth[ml] - depth[ml - 1]) / R(2.);
}

// The ocean state of one domain (WRF's ims:ime, okms:okme, jms:jme arrays at the domain's mass points), dense:
// a 3-D field at (i, k, j) is [((j - 1) * nl + (k - 1)) * nx + (i - 1)], a 2-D one at (i, j) [(j - 1) * nx + (i - 1)]
template <class R>
struct Domain {
  int nx = 0, ny = 0, nl = 0;
  std::vector<R> tmp, s, u, v, depth, tini, sini;  // OM_TMP, OM_S, OM_U, OM_V, OM_DEPTH, OM_TINI, OM_SINI
  std::vector<R> ml, lat;                          // OM_ML, OM_LAT
  std::vector<R> msfu;  // MAPFAC_U at (i, j), i = 1..nx + 1: [(j - 1) * (nx + 1) + (i - 1)]
  std::vector<R> msfv;  // MAPFAC_V at (i, j), j = 1..ny + 1: [(j - 1) * nx + (i - 1)]
  std::size_t at(int i, int k, int j) const {
    return (std::size_t(j - 1) * std::size_t(nl) + std::size_t(k - 1)) * std::size_t(nx) + std::size_t(i - 1);
  }
  std::size_t at2(int i, int j) const { return std::size_t(j - 1) * std::size_t(nx) + std::size_t(i - 1); }
  R mu(int i, int j) const { return msfu[std::size_t(j - 1) * std::size_t(nx + 1) + std::size_t(i - 1)]; }
  R mv(int i, int j) const { return msfv[std::size_t(j - 1) * std::size_t(nx) + std::size_t(i - 1)]; }
  // the first point with OM_TMP(i,1,j) <= 0 (WRF reads uninitialised memory there), or an empty string
  std::string check_positive() const {
    for (int j = 1; j <= ny; ++j)
      for (int i = 1; i <= nx; ++i)
        if (!(tmp[at(i, 1, j)] > R(0.0)))
          return "OM_TMP(" + std::to_string(i) + ",1," + std::to_string(j) + ") = " +
                 std::to_string(double(tmp[at(i, 1, j)]));
    return {};
  }
};

// The surface fields of the call at the mass points, [(j - 1) * nx + (i - 1)]; uair / vair: U_PHY / V_PHY at kts
template <class R>
struct Forcing {
  const R *hfx, *qfx, *gsw, *glw, *ust, *uair, *vair, *lh, *xland;
};

// DPWP (lines 10-567): two passes (ii = 1: t = t0 + 2 dt * tendency; ii = 2: t = t0 + dt / 2 * the accumulated
// tendency) of upwind horizontal and centred vertical advection, the pressure gradient of the density anomaly,
// radiation boundaries and PWP's column mixing; TSK = OM_TMP(i,1,j) where XLAND >= 1.5 after each pass.
// rdx, rdy: grid%rdx / rdy; stbolt; omdt: the ocean time step (min). nx, ny >= 3.
template <class R>
void dpwp(Domain<R>& d, const Forcing<R>& fc, R* tsk, R rdx, R rdy, R stbolt, R omdt) {
  const int nx = d.nx, ny = d.ny, nl = d.nl;
  if (nx < 3 || ny < 3 || nl < 2) throw std::runtime_error("DPWP: the domain needs at least 3 x 3 points, 2 levels");
  const std::string bad = d.check_positive();
  if (!bad.empty())
    throw std::runtime_error("sf_ocean_physics = 2: " + bad +
                             " is not > 0 (WRF's DPWP leaves the point's reference profile uninitialised)");
  const int ids = 1, ide = nx + 1, jds = 1, jde = ny + 1;
  const int its = 1, ite = nx, jts = 1, jte = ny;
  const int i_start = std::max(its, ids + 1), i_end = std::min(ite, ide - 2);
  const int j_start = std::max(jts, jds + 1), j_end = std::min(jte, jde - 2);
  const std::size_t n3 = std::size_t(nx) * std::size_t(nl) * std::size_t(ny);
  // noasym = nonlcl = nodeep = nopg = idia = 0: pscale = hascale = vascale = 1
  const R pscale = R(1.0), hascale = R(1.0), vascale = R(1.0);
  const R g = R(9.8), cp = R(1.5);
  std::vector<R> trr(n3), srr(n3), aalpha(n3), bbeta(n3);
  for (int i = i_start - 1; i <= i_end + 1; ++i)  // lines 166-178 (F, unused by DPWP, left out)
    for (int j = j_start - 1; j <= j_end + 1; ++j)
      if (d.tmp[d.at(i, 1, j)] > R(0.0))
        for (int k = 1; k <= nl; ++k) {
          const std::size_t p = d.at(i, k, j);
          R sg;
          trr[p] = d.tini[p];
          srr[p] = d.sini[p];
          aalpha[p] = sgt(trr[p] + R(0.5), srr[p], sg) - sgt(trr[p] - R(0.5), srr[p], sg);
          bbeta[p] = sgt(trr[p], srr[p] + R(0.5), sg) - sgt(trr[p], srr[p] - R(0.5), sg);
        }
  const R dt = omdt * R(60.0);
  R dti = R(2.) * dt;
  std::vector<R> tt(n3), st(n3), ut(n3), vt(n3), t9(n3), s9(n3), u9(n3), v9(n3), t0(n3), s0(n3), u0(n3), v0(n3);
  std::vector<R> om_w(n3), pp(n3);
  Col<R> tb4(std::size_t(nl) + 1), sb4(tb4), ub4(tb4), vb4(tb4), tb5(tb4), sb5(tb4), ub5(tb4), vb5(tb4), dens(tb4);
  Col<R> dcol(tb4);
  auto& T = d.tmp;
  auto& S = d.s;
  auto& U = d.u;
  auto& V = d.v;
  const auto& Z = d.depth;
  for (int ii = 1; ii <= 2; ++ii) {
    if (ii == 1) {  // lines 194-216
      for (int i = i_start - 1; i <= i_end + 1; ++i)
        for (int j = j_start - 1; j <= j_end + 1; ++j)
          for (int k = 1; k <= nl; ++k) {
            const std::size_t p = d.at(i, k, j);
            tt[p] = R(0.0); ut[p] = R(0.0); vt[p] = R(0.0); st[p] = R(0.0);
            t9[p] = T[p]; u9[p] = U[p]; v9[p] = V[p]; s9[p] = S[p];
            t0[p] = T[p]; u0[p] = U[p]; v0[p] = V[p]; s0[p] = S[p];
            om_w[p] = R(0.0); pp[p] = R(0.0);
          }
    } else {  // lines 220-236
      dti = dt / R(2.);
      for (int i = i_start - 1; i <= i_end + 1; ++i)
        for (int j = j_start - 1; j <= j_end + 1; ++j)
          for (int k = 1; k <= nl; ++k) {
            const std::size_t p = d.at(i, k, j);
            t0[p] = t9[p]; u0[p] = u9[p]; v0[p] = v9[p]; s0[p] = s9[p];
            om_w[p] = R(0.0); pp[p] = R(0.0);
          }
    }
    // the vertical velocity from the divergence (lines 239-268)
    for (int j = j_start; j <= j_end; ++j)
      for (int i = i_start; i <= i_end; ++i) {
        const int jp = j + 1, jm = j - 1, ip = i + 1, im = i - 1;
        if (T[d.at(ip, 1, j)] <= R(0) || T[d.at(im, 1, j)] <= R(0) || T[d.at(i, 1, jp)] <= R(0) ||
            T[d.at(i, 1, jm)] <= R(0)) {
          for (int k = 1; k <= nl; ++k) om_w[d.at(i, k, j)] = R(0.0);
        } else {
          for (int k = 1; k <= nl; ++k) {
            const R mrdx = rdx * d.mu(i, j), mrdy = rdy * d.mv(i, j);
            const R dz = k == 1 ? Z[d.at(i, k, j)] : Z[d.at(i, k, j)] - Z[d.at(i, k - 1, j)];
            const R divu = dz * (U[d.at(ip, k, j)] - U[d.at(im, k, j)]) * mrdx / R(2.0);
            const R divv = dz * (V[d.at(i, k, jp)] - V[d.at(i, k, jm)]) * mrdy / R(2.0);
            om_w[d.at(i, k, j)] = divu + divv;
          }
          for (int k = 2; k <= nl; ++k) om_w[d.at(i, k, j)] = om_w[d.at(i, k, j)] + om_w[d.at(i, k - 1, j)];
        }
      }
    for (int k = 1; k <= nl; ++k) {  // lines 269-305: the boundary rows / columns copy their neighbours
      auto W = [&](int i, int j) -> R& { return om_w[d.at(i, k, j)]; };
      if (jts == jds)
        for (int i = its; i <= ite; ++i) W(i, jts) = W(i, jts + 1);
      if (jte == jde - 1)
        for (int i = its; i <= ite; ++i) W(i, jte) = W(i, jte - 1);
      if (its == ids)
        for (int j = jts; j <= jte; ++j) W(its, j) = W(its + 1, j);
      if (ite == ide - 1)
        for (int j = jts; j <= jte; ++j) W(ite, j) = W(ite - 1, j);
      if (its == ids && jts == jds) W(its, jts) = W(its + 1, jts + 1);
      if (its == ids && jte == jde - 1) W(its, jte) = W(its + 1, jte - 1);
      if (ite == ide - 1 && jte == jde - 1) W(ite, jte) = W(ite - 1, jte - 1);
      if (ite == ide - 1 && jts == jds) W(ite, jts) = W(ite - 1, jts + 1);
    }
    // the pressure perturbation, integrated upward from the bottom level (lines 307-330)
    for (int i = i_start - 1; i <= i_end + 1; ++i)
      for (int j = j_start - 1; j <= j_end + 1; ++j) {
        for (int k = 1; k <= nl; ++k)
          dcol[k] = k == 1 ? Z[d.at(i, k, j)] : Z[d.at(i, k, j)] - Z[d.at(i, k - 1, j)];
        if (T[d.at(i, 1, j)] > R(0)) {
          std::size_t p = d.at(i, nl, j);
          pp[p] = -(g * dcol[nl] * (aalpha[p] * (T[p] - trr[p]) + bbeta[p] * (S[p] - srr[p])));
          for (int k = 1; k <= nl - 1; ++k) {
            const int kk = nl - k;
            p = d.at(i, kk, j);
            pp[p] = -(g * dcol[kk] * (aalpha[p] * (T[p] - trr[p]) + bbeta[p] * (S[p] - srr[p]))) +
                    pp[d.at(i, kk + 1, j)];
          }
        }
      }
    // advection and pressure gradient tendencies (lines 331-420)
    for (int j = j_start; j <= j_end; ++j) {
      const int jp = j + 1, jm = j - 1;
      for (int i = i_start; i <= i_end; ++i) {
        const int ip = i + 1, im = i - 1;
        for (int k = 1; k <= nl; ++k) {
          const R mrdx = rdx * d.mu(i, j), mrdy = rdy * d.mv(i, j);
          const std::size_t p = d.at(i, k, j);
          // upwind horizontal advection (IUPW = 1)
          const R vs = std::copysign(R(1.), V[p]);
          const int kvs = -1 * (vs > R(0) ? 1 : -1);
          const R us = std::copysign(R(1.), U[p]);
          const int kus = -1 * (us > R(0) ? 1 : -1);
          const std::size_t py = d.at(i, k, j + kvs), px = d.at(i + kus, k, j);
          const R dtdy = vs * (T[p] - T[py]) * mrdy, dtdx = us * (T[p] - T[px]) * mrdx;
          const R dsdy = vs * (S[p] - S[py]) * mrdy, dsdx = us * (S[p] - S[px]) * mrdx;
          const R dudy = vs * (U[p] - U[py]) * mrdy, dudx = us * (U[p] - U[px]) * mrdx;
          const R dvdy = vs * (V[p] - V[py]) * mrdy, dvdx = us * (V[p] - V[px]) * mrdx;
          const R tha = -(V[p] * dtdy + U[p] * dtdx);
          const R sha = -(V[p] * dsdy + U[p] * dsdx);
          const R uha = -(V[p] * dudy + U[p] * dudx);
          const R vha = -(V[p] * dvdy + U[p] * dvdx);
          R tva = R(0.), sva = R(0.), uva = R(0.), vva = R(0.);
          if (k != 1) {  // centred vertical advection; none at the surface level
            const R wavg = R(0.5) * (om_w[d.at(i, k - 1, j)] + om_w[p]);
            const int km = k - 1, kp = k == nl ? k : k + 1;
            const std::size_t qm = d.at(i, km, j), qp = d.at(i, kp, j);
            const R dzz = Z[qm] - Z[qp];
            const R dtdz = (T[qm] - T[qp]) / dzz, dsdz = (S[qm] - S[qp]) / dzz;
            const R dudz = (U[qm] - U[qp]) / dzz, dvdz = (V[qm] - V[qp]) / dzz;
            tva = wavg * dtdz;
            sva = wavg * dsdz;
            uva = wavg * dudz;
            vva = wavg * dvdz;
          }
          const R pgx = (pp[d.at(ip, k, j)] - pp[d.at(im, k, j)]) * mrdx / R(2.0);
          const R pgy = (pp[d.at(i, k, jp)] - pp[d.at(i, k, jm)]) * mrdy / R(2.0);
          if ((i == its && its == ids) || (i == ite && ite == ide - 1) || (j == jts && jts == jds) ||
              (j == jte && jte == jde - 1)) {
            // the patch's boundary points: no tendency (never reached with i_start..i_end, j_start..j_end)
          } else {
            tt[p] = tt[p] + tha * hascale + tva * vascale;
            st[p] = st[p] + sha * hascale + sva * vascale;
            ut[p] = ut[p] + uha * hascale + uva * vascale - pgx * pscale / R(1023.0);
            vt[p] = vt[p] + vha * hascale + vva * vascale - pgy * pscale / R(1023.0);
          }
        }
      }
    }
    // radiation boundary conditions (lines 423-506). The map factor of each loop's first point comes from the index
    // the loop before left behind: loop 410 leaves j = j_end + 1 (k = 1), loop 797 leaves j = jte + 1 (k > 1),
    // loop 794 j = jts, loop 795 i = ite + 1, loop 796 i = its
    for (int k = 1; k <= nl; ++k) {
      auto rbc = [&](int i, int j, int i2, int j2, R crbc) {
        const std::size_t p = d.at(i, k, j), q = d.at(i2, k, j2);
        tt[p] = tt[p] + crbc * (T[p] - T[q]);
        st[p] = st[p] + crbc * (S[p] - S[q]);
        ut[p] = ut[p] + crbc * (U[p] - U[q]);
        vt[p] = vt[p] + crbc * (V[p] - V[q]);
      };
      int jcur = k == 1 ? j_end + 1 : jte + 1;
      if (jts == jds) {
        const int ja = 1;
        for (int i = its; i <= ite; ++i) {
          const R crbc = -(cp * rdy * d.mv(i, jcur));
          jcur = jts;
          rbc(i, jcur, i, jcur + ja, crbc);
        }
      }
      const int ja = -1;
      if (jte == jde - 1)
        for (int i = its; i <= ite; ++i) {
          const R crbc = -(cp * rdy * d.mv(i, jcur));
          jcur = jte;
          rbc(i, jcur, i, jcur + ja, crbc);
        }
      int icur = ite + 1;  // loop 795 (or 794) leaves i = ite + 1
      if (its == ids)
        for (int j = jts; j <= jte; ++j) {
          const int ia = 1;
          const R crbc = -(cp * (rdx * d.mu(icur, j)));
          icur = its;
          rbc(icur, j, icur + ia, j, crbc);
        }
      if (ite == ide - 1)
        for (int j = jts; j <= jte; ++j) {
          const int ia = -1;
          const R crbc = -(cp * (rdx * d.mu(icur, j)));
          icur = ite;
          rbc(icur, j, icur + ia, j, crbc);
        }
      if (its == ids && jts == jds) tt[d.at(its, k, jts)] = tt[d.at(its + 1, k, jts + 1)];
      if (its == ids && jte == jde - 1) tt[d.at(its, k, jte)] = tt[d.at(its + 1, k, jte - 1)];
      if (ite == ide - 1 && jte == jde - 1) tt[d.at(ite, k, jte)] = tt[d.at(ite - 1, k, jte - 1)];
      if (ite == ide - 1 && jts == jds) tt[d.at(ite, k, jts)] = tt[d.at(ite - 1, k, jts + 1)];
    }
    // the column mixing (PWP) at every point, its tendency added (lines 511-549)
    for (int i = its; i <= ite; ++i)
      for (int j = jts; j <= jte; ++j) {
        const std::vector<R>& tsrc = ii == 1 ? T : t0;
        const std::vector<R>& ssrc = ii == 1 ? S : s0;
        const std::vector<R>& usrc = ii == 1 ? U : u0;
        const std::vector<R>& vsrc = ii == 1 ? V : v0;
        for (int k = 1; k <= nl; ++k) {
          const std::size_t p = d.at(i, k, j);
          tb5[k] = tsrc[p]; sb5[k] = ssrc[p]; ub5[k] = usrc[p]; vb5[k] = vsrc[p];
          tb4[k] = tb5[k]; sb4[k] = sb5[k]; ub4[k] = ub5[k]; vb4[k] = vb5[k];
          dcol[k] = Z[p];
        }
        const std::size_t q = d.at2(i, j), p1 = d.at(i, 1, j);
        pwp(tb4, sb4, dens, dcol, ub4, vb4, d.ml[q], d.lat[q], fc.hfx[q], fc.qfx[q], fc.lh[q], fc.gsw[q], fc.glw[q],
            fc.ust[q], fc.uair[q], fc.vair[q], stbolt, trr[p1], srr[p1], omdt, nl);
        for (int k = 1; k <= nl; ++k) {
          const std::size_t p = d.at(i, k, j);
          tt[p] = tt[p] + (tb4[k] - tb5[k]) / dt;
          st[p] = st[p] + (sb4[k] - sb5[k]) / dt;
          ut[p] = ut[p] + (ub4[k] - ub5[k]) / dt;
          vt[p] = vt[p] + (vb4[k] - vb5[k]) / dt;
        }
      }
    for (int i = its; i <= ite; ++i)  // lines 550-557
      for (int j = jts; j <= jte; ++j)
        for (int k = 1; k <= nl; ++k) {
          const std::size_t p = d.at(i, k, j);
          T[p] = t0[p] + dti * tt[p];
          S[p] = s0[p] + dti * st[p];
          U[p] = u0[p] + dti * ut[p];
          V[p] = v0[p] + dti * vt[p];
        }
    for (int i = its; i <= ite; ++i)  // lines 559-566
      for (int j = jts; j <= jte; ++j)
        if (fc.xland[d.at2(i, j)] >= R(1.5)) tsk[d.at2(i, j)] = T[d.at(i, 1, j)];
  }
}

}  // namespace cppwrf::phys::pwp3d
