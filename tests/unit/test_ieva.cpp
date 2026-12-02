// SPDX-License-Identifier: GPL-3.0-or-later
// IEVA (src/dyn/ieva.hpp: WW_SPLIT, CALC_MUT_NEW, advect_{u,v,s,ph,w}_implicit of WRF 4.8.0's dyn_em/module_ieva_em.F)
// bit for bit against WRF's own objects: a driver linked with module_ieva_em.o and module_big_step_utilities_em.o
// (calc_mu_uv_1) of WRF 4.8.0's real*4 and -r8 builds (gfortran 14.2, WRF's flags -O2 -ftree-vectorize
// -funroll-loops; the -r8 -double-8 build's objects give the same results) ran rk_tendency's IEVA sequence and
// rk_scalar_tend's (WW_SPLIT of ww_m with u_1, v_1, muts, then advect_s_implicit with mut = mut_new = muts) on a
// specified 7 x 6 x 10 domain with deterministic inputs (exact in both precisions: small integers times powers of
// two; columns fully implicit (cw_max <= 0), mixed and explicit). Each row of kHash: the FNV-1a hash of the bits of
// one output (little endian), the points in j, k, i order. ru_tend / rv_tend on the domain's boundary faces are 0 in
// WRF (zero_tend) when advect_w_implicit reads them: here they hold other values, which KImpW must not read.
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

#include "core/precision.hpp"
#include "dyn/ieva.hpp"

using namespace cppwrf;
using namespace cppwrf::dyn;

namespace {
constexpr int NX = 7, NY = 6, NZ = 10, HALO = 3;
constexpr int SJ = NX + 1 + 2 * HALO, SK = SJ * (NY + 1 + 2 * HALO);

#if defined(CPPWRF_DOUBLE)
const unsigned long long kHash[] = {
    0xa6fba3530deefbc9ULL, 0x87cd0b187978c362ULL, 0x236222e4e96fdd56ULL, 0x4a38130668ad0b52ULL,
    0x723752d430679b04ULL, 0x282f69461828bd36ULL, 0x12488a708ae7fd0bULL, 0x08a484ac141e54ceULL,
    0x6b58f4a78d071481ULL, 0x7029524a91ec396aULL, 0x7f03dbc29e3003dfULL};
#else
const unsigned long long kHash[] = {
    0x61de0624185efe01ULL, 0xc7c67af114e52faeULL, 0x63d099883d5c378bULL, 0x7729b5ec870d96ebULL,
    0xcf03aa273d023edeULL, 0x9ccbd3be78e91567ULL, 0x990fedf50f2fe908ULL, 0xb8e2d88993c34167ULL,
    0xad8ddad081d6271dULL, 0x6ec69a1297f17b08ULL, 0xfabdc8bfda60197aULL};
#endif
const char* const kName[] = {"wwE", "wwI", "mut_new", "ru_tend", "rv_tend", "t_tend", "ph_tend", "rw_tend",
                             "wwE (rk_scalar_tend)", "wwI (rk_scalar_tend)", "q_tend"};

// the driver's ival(f, i, j, k, m) at Fortran indices
int ival(int f, int i, int j, int k, int m) {
  long long h = ((long long)f * 7919 + (long long)(i + 10) * 104729 + (long long)(j + 10) * 1299709 +
                 (long long)(k + 10) * 15485863) % 2147483647LL;
  h = h * 48271 % 2147483647LL;
  h = h * 48271 % 2147483647LL;
  return int(h % m);
}

struct A3 {  // a 3-D field with a halo of 3 in i and j (C++ indices; Fortran = C++ + 1)
  std::vector<real> d = std::vector<real>(std::size_t(SK) * (NZ + 2), real(0));
  real* p() { return d.data() + HALO + HALO * SJ; }
  View3<real> v() { return {p(), SJ, SK}; }
  View3<const real> c() { return {p(), SJ, SK}; }
  real& at(int i, int j, int k) { return p()[i + j * SJ + k * SK]; }
  template <class F> void fill(F f) {
    for (int k = 0; k <= NZ; ++k)
      for (int j = -HALO; j <= NY + HALO - 1; ++j)
        for (int i = -HALO; i <= NX + HALO - 1; ++i) at(i, j, k) = f(i + 1, j + 1, k + 1);
  }
};
struct A2 {
  std::vector<real> d = std::vector<real>(std::size_t(SK), real(0));
  real* p() { return d.data() + HALO + HALO * SJ; }
  View2<real> v() { return {p(), SJ}; }
  View2<const real> c() { return {p(), SJ}; }
  BView2<const real> b() { return {p(), 1, SJ}; }
  real& at(int i, int j) { return p()[i + j * SJ]; }
  template <class F> void fill(F f) {
    for (int j = -HALO; j <= NY + HALO - 1; ++j)
      for (int i = -HALO; i <= NX + HALO - 1; ++i) at(i, j) = f(i + 1, j + 1);
  }
};

struct Hash {
  unsigned long long h = 0xcbf29ce484222325ULL;
  void add(real x) {
    unsigned char b[sizeof(real)];
    std::memcpy(b, &x, sizeof(real));
    for (unsigned char c : b) { h ^= c; h *= 0x100000001b3ULL; }
  }
};
unsigned long long hash3(A3& a, int i0, int i1, int j0, int j1, int k0, int k1) {  // inclusive C++ ranges
  Hash h;
  for (int j = j0; j <= j1; ++j)
    for (int k = k0; k <= k1; ++k)
      for (int i = i0; i <= i1; ++i) h.add(a.at(i, j, k));
  return h.h;
}
}  // namespace

int main() {
  auto p2 = [](int e) { return real(1) / real(1u << e); };  // 2**(-e), exact
  // vertical coefficients (index C++ k = Fortran k - 1)
  std::vector<real> rdnw(NZ + 2), rdn(NZ + 2), c1h(NZ + 2), c2h(NZ + 2), c1f(NZ + 2), c2f(NZ + 2), zero(NZ + 2);
  for (int k = 0; k <= NZ; ++k) {
    const int kf = k + 1;
    rdnw[k] = -real(16 + ival(1, 0, 0, kf, 64));
    rdn[k] = -real(16 + ival(2, 0, 0, kf, 64));
    c1h[k] = real(ival(3, 0, 0, kf, 257)) * p2(8);
    c1f[k] = real(ival(4, 0, 0, kf, 257)) * p2(8);
    c2h[k] = real(ival(5, 0, 0, kf, 1001)) * real(4.0);
    c2f[k] = real(ival(6, 0, 0, kf, 1001)) * real(4.0);
  }
  VCoef c{{zero.data()}, {rdnw.data()}, {zero.data()}, {rdn.data()}, {zero.data()}, {zero.data()},
          {c1h.data()}, {c2h.data()}, {c1f.data()}, {c2f.data()}, real(1.5), real(-0.625), real(0.125), 0, 0};
  const real rdx = real(1.0) / real(15000.0), rdy = rdx, dt = real(180.);
  A2 mut, muts, mub, mu1, muu, muv, msftx, msfty, msfux, msfuy, msfvx, msfvy, msfvx_inv, ht, mut_new;
  mut.fill([](int i, int j) { return real(80000 + ival(10, i, j, 0, 20001)); });
  muts.fill([](int i, int j) { return real(80000 + ival(11, i, j, 0, 20001)); });
  mub.fill([](int i, int j) { return real(80000 + ival(12, i, j, 0, 10001)); });
  mu1.fill([](int i, int j) { return real(ival(13, i, j, 0, 2001) - 1000) * real(0.5); });
  muu.fill([](int i, int j) { return real(80000 + ival(14, i, j, 0, 20001)); });
  muv.fill([](int i, int j) { return real(80000 + ival(15, i, j, 0, 20001)); });
  auto msf = [&](int f, int e) { return [=](int i, int j) { return real(1.0) + real(ival(f, i, j, 0, 129)) * p2(e); }; };
  msftx.fill(msf(16, 10)); msfty.fill(msf(17, 10)); msfux.fill(msf(18, 10)); msfuy.fill(msf(19, 10));
  msfvx.fill(msf(20, 10)); msfvy.fill(msf(21, 10)); msfvx_inv.fill(msf(22, 11));
  ht.fill([](int i, int j) { return real(ival(23, i, j, 0, 3001)) * real(0.5); });
  A3 u, v, ww, u1, v1, wwm, ru_tend, rv_tend, t_tend, ph_tend, rw_tend, q_tend, t1, ph, ph1, phb, w1, q1;
  A3 wwE, wwI, wwE2, wwI2;
  auto sym = [&](int f, int m, int e) {
    return [=](int i, int j, int k) { return real(ival(f, i, j, k, m) - (m - 1) / 2) * p2(e); };
  };
  u.fill([&](int i, int j, int k) {
    const real x = real(ival(30, i, j, k, 4001) - 2000) * p2(6);
    return ival(32, i, j, k, 7) == 0 ? x * real(64.) : x;
  });
  v.fill(sym(31, 4001, 6)); ww.fill(sym(33, 6001, 7)); u1.fill(sym(34, 4001, 6)); v1.fill(sym(35, 4001, 6));
  wwm.fill(sym(36, 6001, 7)); ru_tend.fill(sym(37, 20001, 10)); rv_tend.fill(sym(38, 20001, 10));
  t_tend.fill(sym(39, 20001, 10)); ph_tend.fill(sym(40, 20001, 4)); rw_tend.fill(sym(41, 20001, 10));
  q_tend.fill(sym(42, 20001, 20));
  t1.fill([](int i, int j, int k) { return real(ival(44, i, j, k, 4001)) * real(1) / real(32); });
  ph.fill(sym(45, 20001, 3)); ph1.fill(sym(46, 20001, 3));
  phb.fill([](int i, int j, int k) { return real(ival(47, i, j, k, 100001)) * real(2.0); });
  w1.fill(sym(49, 4001, 9));
  q1.fill([&](int i, int j, int k) { return real(ival(51, i, j, k, 20001)) * p2(20); });
  // WRF's zero_tend leaves 0 on the boundary faces; here junk the kernel must not read
  for (int k = 0; k < NZ; ++k)
    for (int j = 0; j < NY; ++j) { ru_tend.at(0, j, k) = real(1.0e6); ru_tend.at(NX, j, k) = real(-1.0e6); }
  for (int k = 0; k < NZ; ++k)
    for (int i = 0; i < NX; ++i) { rv_tend.at(i, 0, k) = real(2.0e6); rv_tend.at(i, NY, k) = real(-2.0e6); }

  const ieva::Consts q = ieva::Consts::make();
  // rk_tendency
  const ieva::KWWSplit split{u.c(), v.c(), ww.c(), mut.c(), c, q, wwE.v(), wwI.v(), rdx, rdy, dt, NZ};
  for (int k = 0; k <= NZ; ++k)
    for (int j = 0; j < NY; ++j)
      for (int i = 0; i < NX; ++i) split(i, j, k);
  const ieva::KMutNew mn{u.c(), v.c(), mu1.c(), muu.c(), muv.c(), mub.b(), msftx.b(), msfuy.b(), msfvx_inv.b(), c,
                         mut_new.v(), rdx, rdy, dt, NZ};
  for (int j = 0; j < NY; ++j)
    for (int i = 0; i < NX; ++i) mn(i, j);
  const ieva::KImpU iu{ru_tend.v(), u1.c(), wwI.c(), mu1.c(), mut_new.c(), mub.b(), msfuy.b(), c, dt, NZ};
  for (int j = 0; j < NY; ++j)
    for (int i = 1; i < NX; ++i) iu(i, j);
  const ieva::KImpV iv{rv_tend.v(), v1.c(), wwI.c(), mu1.c(), mut_new.c(), mub.b(), msfvy.b(), msfvx.b(), c, dt, NZ};
  for (int j = 1; j < NY; ++j)
    for (int i = 0; i < NX; ++i) iv(i, j);
  const ieva::KImpT it{ieva::ImpS{t1.c(), wwI.c(), c, dt, NZ}, t_tend.v(), mu1.c(), mut_new.c(), mub.b()};
  const ieva::KImpPh ip{ph_tend.v(), ph1.c(), wwI.c(), BView3<const real>{phb.p(), 1, SJ, SK}, mut.c(), msfty.b(), c,
                        dt, NZ};
  const ieva::KImpW iw{rw_tend.v(), w1.c(), wwI.c(), ru_tend.c(), rv_tend.c(), ph.c(), ph1.c(), ph_tend.c(),
                       mu1.c(), mut.c(), mut_new.c(), mub.b(), msftx.b(), msfty.b(), ht.b(), c, real(1.5),
                       real(-0.625), real(0.125), rdx, rdy, dt, NZ, 0, NX, 0, NY};
  for (int j = 0; j < NY; ++j)
    for (int i = 0; i < NX; ++i) it(i, j);
  for (int j = 0; j < NY; ++j)
    for (int i = 0; i < NX; ++i) ip(i, j);
  for (int j = 0; j < NY; ++j)
    for (int i = 0; i < NX; ++i) iw(i, j);
  // rk_scalar_tend
  const ieva::KWWSplit split2{u1.c(), v1.c(), wwm.c(), muts.c(), c, q, wwE2.v(), wwI2.v(), rdx, rdy, dt, NZ};
  for (int k = 0; k <= NZ; ++k)
    for (int j = 0; j < NY; ++j)
      for (int i = 0; i < NX; ++i) split2(i, j, k);
  const ieva::ImpS is{q1.c(), wwI2.c(), c, dt, NZ};
  for (int j = 0; j < NY; ++j)
    for (int i = 0; i < NX; ++i)
      is.solve(i, j, mub.at(i, j) + mu1.at(i, j), muts.at(i, j), [&](int k) { return q_tend.at(i, j, k); },
               [&](int k, real x) { q_tend.at(i, j, k) = x; });

  Hash hm;
  for (int j = 0; j < NY; ++j)
    for (int i = 0; i < NX; ++i) hm.add(mut_new.at(i, j));
  const unsigned long long got[] = {
      hash3(wwE, 0, NX - 1, 0, NY - 1, 0, NZ),      hash3(wwI, 0, NX - 1, 0, NY - 1, 0, NZ),
      hm.h,                                         hash3(ru_tend, 1, NX - 1, 0, NY - 1, 0, NZ - 1),
      hash3(rv_tend, 0, NX - 1, 1, NY - 1, 0, NZ - 1), hash3(t_tend, 0, NX - 1, 0, NY - 1, 0, NZ - 1),
      hash3(ph_tend, 0, NX - 1, 0, NY - 1, 1, NZ - 1), hash3(rw_tend, 0, NX - 1, 0, NY - 1, 1, NZ - 1),
      hash3(wwE2, 0, NX - 1, 0, NY - 1, 0, NZ),     hash3(wwI2, 0, NX - 1, 0, NY - 1, 0, NZ),
      hash3(q_tend, 0, NX - 1, 0, NY - 1, 0, NZ - 1)};
  int fails = 0;
  for (std::size_t n = 0; n < sizeof(got) / sizeof(got[0]); ++n) {
    const bool ok = got[n] == kHash[n];
    if (!ok) ++fails;
    std::printf("%-22s %016llx %s\n", kName[n], got[n], ok ? "ok" : "DIFFERS from WRF");
  }
  std::printf("%s\n", fails ? "FAIL" : "PASS");
  return fails ? 1 : 0;
}
