// SPDX-License-Identifier: GPL-3.0-or-later
// RRTMG SW reftra_sw (src/phys/ra_rrtmg_sw/rrtmg_sw_reftra.hpp) with NaN and infinite inputs: the operand that each
// min(.., 500._rb) returns on a NaN is WRF's (gfortran 14.2 -O2 minss / minsd return their source operand on a NaN;
// tools/data/varmaxc_*.json.gz, WRF 4.8.0 r4 / r8 / r8d8 alike):
//   non-conservative branch  ze1 = min(zrk * zto1, 500), ze2 = min(zto1 / prmuz, 500): `minss x, 500`, the constant
//                            wins, so a NaN optical depth (NaN zto1, prmuz, zg or zw; zg >= 2 gives a NaN zrk) takes
//                            the table value at 500 and WRF returns. With the variable first (std::min(x, 500)) the
//                            port took the NaN, the table index became INT_MIN and the read went out of bounds.
//   conservative branch      ze1 = min(zto1 / prmuz, 500): `minss 500, x`, the variable wins (a NaN index in WRF
//                            too, undefined behaviour in C++: not run here).
// Checked: reftra_sw_index's two indices are in the table, and equal the index of 500 where the constant wins (an
// unclamped operand's own index is checked only through reftra_sw_tab against reftra_sw_elem below); reftra_sw_elem's outputs for a NaN zto1 against those for zto1 = +inf (zto1 enters the
// non-conservative branch only through the two clamps), and reftra_sw_tab with the table values at reftra_sw_index's
// indices against reftra_sw_elem, bit for bit; the same on physical inputs (indices in the table). GPU builds also
// compute the indices on the device, against the host.
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
#include <memory>
#include <vector>

#include "core/backend.hpp"
#include "phys/ra_rrtmg_sw/rrtmg_sw_reftra.hpp"
#include "phys/ra_rrtmg_sw/rrtmg_sw_tables.hpp"

using namespace cppwrf;
using namespace cppwrf::phys;

namespace {

int fails = 0;

bool same_bits(rb a, rb b) { return std::memcmp(&a, &b, sizeof(rb)) == 0; }

rb from_bits(std::uint64_t d, std::uint32_t f) {
  rb v;
  if constexpr (sizeof(rb) == 8) {
    std::memcpy(&v, &d, 8);
  } else {
    std::memcpy(&v, &f, 4);
  }
  return v;
}

struct In {
  rb zg, prmuz, zto1, zw;
};
struct Idx {
  int it1, it2;
};

struct IndexKernel {
  const In* in;
  Idx* out;
  CPPWRF_HD void operator()(int i, int) const {
    reftra_sw_index(in[i].zg, in[i].prmuz, in[i].zto1, in[i].zw, out[i].it1, out[i].it2);
  }
};

constexpr int kTbl = 10001;
bool in_table(int it) { return it >= 0 && it < kTbl; }

void check(bool ok, const char* what, int c) {
  if (!ok) {
    ++fails;
    std::printf("FAIL case %d: %s\n", c, what);
  }
}

}  // namespace

int main() {
  const rb qnan = std::numeric_limits<rb>::quiet_NaN();
  const rb inf = std::numeric_limits<rb>::infinity();
  const rb nnan = from_bits(0xfff8000000000000ull, 0xffc00000u);   // -qNaN
  const rb pnan = from_bits(0x7ff8000000012345ull, 0x7fc12345u);   // qNaN with a payload
  const rb snan = from_bits(0x7ff0000000000123ull, 0x7f800123u);   // sNaN with a payload
  const int i500 = reftra_sw_tblidx(rb(500.0));

  // a synthetic exp_tbl (only the indices matter here): distinct finite values
  auto tables = std::make_unique<RrtmgSwTables>();
  std::memset(tables.get(), 0, sizeof(RrtmgSwTables));
  for (int i = 0; i < kTbl; ++i) tables->exp_tbl[i] = rb(std::exp(-double(i) / 1000.0));

  // expected indices: -2 = the index of 500 (the constant wins the NaN, or the operand is >= 500); -1 = only in the
  // table (the operand's own index: reftra_sw_tab, with the table values there, must equal reftra_sw_elem)
  struct Case {
    In in;
    int want1, want2;
    bool elem_vs_inf;  // reftra_sw_elem(zto1) == reftra_sw_elem(+inf), bit for bit
  };
  // zg = 0.3, zw = 0.5: non-conservative (zwo = 0.55; zg = zw = 0.5 would give zwo = 1, conservative)
  const rb g3 = rb(0.3), half = rb(0.5), one = rb(1.0);
  std::vector<Case> cases = {
      {{g3, half, qnan, half}, -2, -2, true},    // NaN optical depth: both clamps take 500
      {{g3, half, nnan, half}, -2, -2, true},    // -NaN
      {{g3, half, pnan, half}, -2, -2, true},    // NaN with a payload
      {{g3, half, snan, half}, -2, -2, true},    // signaling NaN
      {{g3, qnan, one, half}, -1, -2, false},    // NaN cosine of the zenith angle: ze2 takes 500
      {{rb(2.5), half, one, half}, -2, -1, false}, // asymmetry >= 2: sqrt of a negative, NaN zrk: ze1 takes 500
      {{qnan, half, one, half}, -2, -1, false},    // NaN asymmetry (non-conservative: zwo is NaN): NaN zrk
      {{g3, half, one, qnan}, -2, -1, false},    // NaN single-scattering albedo (zwo = 0): NaN zrk
      {{qnan, qnan, qnan, qnan}, -2, -2, false},   // all NaN
      {{g3, half, inf, half}, -2, -2, true},     // +inf: 500 in either order
      {{g3, rb(0.0), one, half}, -1, -2, false}, // prmuz = 0: zto1 / prmuz = +inf
      {{g3, half, rb(1.0e30), half}, -2, -2, true},
  };
  // physical inputs, both branches (zw = 1, zg = 0: conservative), the polynomial and table ranges and the clamp
  const rb zgs[] = {rb(0.0), rb(0.3), rb(0.85)};
  const rb mus[] = {rb(0.02), rb(0.4), rb(1.0)};
  const rb taus[] = {rb(1.0e-4), rb(0.03), rb(0.7), rb(25.0), rb(600.0)};
  const rb ws[] = {rb(0.2), rb(0.9), rb(0.999), rb(1.0)};
  for (rb g : zgs)
    for (rb m : mus)
      for (rb t : taus)
        for (rb w : ws) cases.push_back({{g, m, t, w}, -1, -1, false});
  const int n = int(cases.size());

  std::vector<Idx> host(n);
  for (int c = 0; c < n; ++c) {
    const In& x = cases[c].in;
    reftra_sw_index(x.zg, x.prmuz, x.zto1, x.zw, host[c].it1, host[c].it2);
    const Idx h = host[c];
    const bool cons = reftra_sw_conservative(x.zg, x.zw);
    char msg[160];
    std::snprintf(msg, sizeof msg, "it1 = %d it2 = %d (index of 500: %d, want %d / %d)", h.it1, h.it2, i500,
                  cases[c].want1, cases[c].want2);
    check(in_table(h.it1) && in_table(h.it2), msg, c);
    if (cases[c].want1 == -2) check(h.it1 == i500, msg, c);
    if (cases[c].want2 == -2) check(h.it2 == i500, msg, c);
    if (c < 12) check(!cons, "a NaN / inf case must take the non-conservative branch", c);
    if (!in_table(h.it1) || !in_table(h.it2)) continue;  // reftra_sw_elem would read out of the table

    rb e[4], t[4];
    reftra_sw_elem(true, x.zg, x.prmuz, x.zto1, x.zw, e[0], e[1], e[2], e[3], *tables);
    reftra_sw_tab(x.zg, x.prmuz, x.zto1, x.zw, tables->exp_tbl[h.it1], tables->exp_tbl[h.it2], t[0], t[1], t[2],
                  t[3]);
    for (int k = 0; k < 4; ++k) check(same_bits(e[k], t[k]), "reftra_sw_tab differs from reftra_sw_elem", c);
    if (cases[c].elem_vs_inf) {
      rb r[4];
      reftra_sw_elem(true, x.zg, x.prmuz, inf, x.zw, r[0], r[1], r[2], r[3], *tables);
      for (int k = 0; k < 4; ++k) {
        check(same_bits(e[k], r[k]), "reftra_sw_elem differs from its zto1 = +inf result", c);
        check(std::isfinite(e[k]), "non-finite output where zto1 enters only through the clamps", c);
      }
    }
  }

#if defined(CPPWRF_USE_GPU)
  std::vector<In> in(n);
  for (int c = 0; c < n; ++c) in[c] = cases[c].in;
  std::vector<Idx> dev(n);
  In* din = static_cast<In*>(dev_alloc(n * sizeof(In)));
  Idx* dout = static_cast<Idx*>(dev_alloc(n * sizeof(Idx)));
  copy_to_dev(din, in.data(), n * sizeof(In));
  column_for(Range2D{0, n, 0, 1}, IndexKernel{din, dout});
  copy_to_host(dev.data(), dout, n * sizeof(Idx));
  dev_free(din);
  dev_free(dout);
  for (int c = 0; c < n; ++c)
    if (dev[c].it1 != host[c].it1 || dev[c].it2 != host[c].it2) {
      ++fails;
      std::printf("FAIL case %d: device it1 = %d it2 = %d, host %d %d\n", c, dev[c].it1, dev[c].it2, host[c].it1,
                  host[c].it2);
    }
  std::printf("%s: reftra_sw indices on the device against the host\n", backend_name());
#endif
  std::printf("test_reftra_nan: %d cases (%zu-byte real), index of 500 = %d\n", n, sizeof(rb), i500);
  std::printf(fails ? "FAIL (%d)\n" : "PASS\n", fails);
  return fails ? 1 : 0;
}
