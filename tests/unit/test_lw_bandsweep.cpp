// SPDX-License-Identifier: GPL-3.0-or-later
// rrtmg_lw_bandsweep (rtrnmc per (column, band) with the levels outer, the GPU batch's CPPWRF_LW_BANDSWEEP=1 form)
// and rrtmg_lw_bandsweep2 (the same with the band's g-points in registers, chunked loads; CPPWRF_LW_BANDSWEEP=2)
// against rrtmg_lw_band (the g-point loop of the CPU column driver; the GPU batch's KLwGpoint + KLwLevel give its
// sums): bu / bd / bcu / bcd of every band and level compared byte for byte, on generated columns with 44, 57 and 60
// layers, every band; clear columns (both the clear form and the cloudy form a mixed warp takes), cloudy columns with
// several deck patterns, cldfmc 0 / 1, taucmc from tiny to large, taut negative (the clamp), small and large, so that
// the three cloudy regimes (odtot < 0.06, odepth <= 0.06, the table) and both clear-layer regimes are taken (counted
// and required below). Every band's g-point count (2 .. 16, chunk remainders 0, 2, 4, 6) is taken; a second table set
// with one band's ngb moved to another band takes rrtmg_lw_bandsweep2's serial fallback for that band.
#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>
#include <random>
#include <vector>

#include "phys/ra_rrtmg_lw/rrtmg_lw_stages.hpp"

using namespace cppwrf;
using namespace cppwrf::phys;

static int fails = 0;

namespace {

void fill_tables(RrtmgLwTables& t) {
  const double bpade = 1.0 / 0.278;
  for (int i = 0; i <= 10000; ++i) {
    const double x = i / 10000.0;
    const double tau = i < 10000 ? bpade * x / (1.0 - x) : 1.0e10;
    t.tau_tbl[i] = rb(tau);
    t.exp_tbl[i] = rb(std::exp(-tau));
    t.tfn_tbl[i] = rb(i < 10000 && tau > 1e-6 ? 1.0 / tau - std::exp(-tau) / (1.0 - std::exp(-tau)) : 0.5);
  }
  const int ng[16] = {10, 12, 16, 14, 16, 8, 12, 8, 12, 6, 8, 8, 4, 2, 2, 2};
  int s = 0;
  for (int b = 0; b < 16; ++b) {
    for (int q = 0; q < ng[b]; ++q) t.ngb[s + q] = b + 1;
    s += ng[b];
    t.ngs[b] = s;
  }
}

struct Hits { long cl_small = 0, cl_tab = 0, cd_tot = 0, cd_dep = 0, cd_tab = 0, cf1 = 0; };

// deck: 0 clear, 1 top, 2 middle, 3 bottom, 4 several decks, 5 every layer
void make_column(std::mt19937& gen, int nl, int deck, const LwViews& v, Hits& h) {
  std::uniform_real_distribution<double> U(0.0, 1.0);
  for (int b = 0; b < 16; ++b) {
    v.secdiff[b] = rb(1.5 + 0.3 * U(gen));
    v.semiss[b] = rb(0.9 + 0.1 * U(gen));
    v.plankbnd[b] = rb(0.05 + U(gen));
  }
  for (int l = 0; l < nl; ++l)
    for (int b = 0; b < 16; ++b) v.planklay[l][b] = rb(0.05 + U(gen));
  for (int l = 0; l <= nl; ++l)
    for (int b = 0; b < 16; ++b) v.planklev[l][b] = rb(0.05 + U(gen));
  auto in_deck = [&](int l) {
    switch (deck) {
      case 1: return l >= nl - 6 && l < nl - 1;
      case 2: return l >= nl / 2 - 3 && l < nl / 2 + 3;
      case 3: return l < 5;
      case 4: return (l >= 2 && l < 6) || (l >= 20 && l < 24) || (l >= nl - 10 && l < nl - 7);
      case 5: return true;
      default: return false;
    }
  };
  for (int l = 0; l < nl; ++l) {
    for (int g = 0; g < 140; ++g) {
      v.fracs[l][g] = rb(U(gen));
      const double r = U(gen);
      double tau;
      if (r < 0.08) tau = -0.02 * U(gen);              // negative: the clamp to 0
      else if (r < 0.4) tau = 0.03 * U(gen);           // odepth <= 0.06
      else tau = 0.04 + std::pow(10.0, 3.0 * U(gen) - 1.0);  // the table
      v.taug[l][g] = rb(tau);
      const bool cld = in_deck(l) && U(gen) < 0.7;
      v.cldfmc[g][l] = rb(cld ? 1.0 : 0.0);
      v.taucmc[g][l] = rb(cld ? std::pow(10.0, 8.0 * U(gen) - 7.0) : 0.0);  // 1e-7 .. 10
    }
  }
  int top = 0;
  for (int l = 0; l < nl; ++l) {
    int c = 0;
    for (int g = 0; g < 140; ++g)
      if (v.cldfmc[g][l] == rb(1.0)) c = 1;
    v.icldlyr[l] = c;
    if (c) top = l + 1;
  }
  v.iscal[4] = top;
  // regime counts (the branches of rrtmg_lw_gpoint / lw_layer_terms)
  for (int l = 0; l < nl; ++l)
    for (int g = 0; g < 140; ++g) {
      const rb sd = v.secdiff[0];  // the counts only (the bands' secdiff differ a little)
      rb od = sd * v.taug[l][g];
      if (od < rb(0.0)) od = rb(0.0);
      if (top > 0 && v.icldlyr[l] == 1) {
        rb odc = rb(0.0);
        if (v.cldfmc[g][l] == rb(1.0)) { odc = sd * v.taucmc[g][l]; ++h.cf1; }
        if (od + odc < rb(0.06)) ++h.cd_tot;
        else if (od <= rb(0.06)) ++h.cd_dep;
        else ++h.cd_tab;
      } else {
        if (od <= rb(0.06)) ++h.cl_small;
        else ++h.cl_tab;
      }
    }
}

std::vector<char> sums(const LwViews& v, int nl) {
  std::vector<char> c;
  for (const SD2* a : {&v.bu, &v.bd, &v.bcu, &v.bcd})
    for (int b = 0; b < 16; ++b)
      for (int l = 0; l <= nl; ++l) {
        const rb x = (*a)[b][l];
        const char* p = reinterpret_cast<const char*>(&x);
        c.insert(c.end(), p, p + sizeof(rb));
      }
  return c;
}

void clear_sums(const LwViews& v, int nl, rb fill) {
  for (const SD2* a : {&v.bu, &v.bd, &v.bcu, &v.bcd})
    for (int b = 0; b < 16; ++b)
      for (int l = 0; l <= nl; ++l) (*a)[b][l] = fill;
}

}  // namespace

int main() {
  auto tables = std::make_unique<RrtmgLwTables>();
  fill_tables(*tables);
  // the layout RrtmgLwBatch requires for the band-sweep forms (rrtmg_lw_standard_bands), and a moved g-point breaks it
  if (!rrtmg_lw_standard_bands(*tables)) {
    std::printf("FAIL: RRTMG's g-point layout not recognised\n");
    ++fails;
  }
  {
    auto moved = std::make_unique<RrtmgLwTables>(*tables);
    moved->ngb[tables->ngs[1]] = 6;
    auto shifted = std::make_unique<RrtmgLwTables>(*tables);
    shifted->ngs[3] += 1;
    if (rrtmg_lw_standard_bands(*moved) || rrtmg_lw_standard_bands(*shifted)) {
      std::printf("FAIL: a table with another g-point layout passes rrtmg_lw_standard_bands\n");
      ++fails;
    }
  }
  std::mt19937 gen(20261204);
  Hits h;
  int columns = 0, nonzero = 0;
  for (int pass = 0; pass < 2; ++pass)  // pass 1: the g-points of band 2 (0-based) with ngb 6 (secdiff of band 5)
  for (int nl : {44, 57, 60}) {
    if (pass == 1) {
      for (int g = tables->ngs[1]; g < tables->ngs[2]; ++g) tables->ngb[g] = 6;
      if (nl != 57) continue;
    }
    LwLayout lay(nl, true);
    std::vector<rb> d(lay.nd, rb(0.0));
    std::vector<int> ip(lay.ni, 0);
    const LwViews v = lay.views(d.data(), ip.data(), 0, 1);
    for (int deck = 0; deck <= 5; ++deck)
      for (int rep = 0; rep < 4; ++rep) {
        make_column(gen, nl, deck, v, h);
        for (int form = 0; form < 2; ++form) {  // 0: the column's own form, 1: the cloudy form (a mixed warp)
          const bool clear_col = form == 0 && v.iscal[4] == 0;
          if (form == 1 && v.iscal[4] != 0) continue;
          clear_sums(v, nl, rb(-7.0));
          for (int b = 0; b < 16; ++b)
            rrtmg_lw_band(nl, b, v.secdiff, v.semiss, v.cldfmc, v.taucmc, v.planklay, v.planklev, v.plankbnd, v.fracs,
                          v.taug, v.icldlyr, v.bu, v.bd, v.bcu, v.bcd, *tables, clear_col);
          const std::vector<char> ref = sums(v, nl);
          clear_sums(v, nl, rb(-9.0));
          for (int b = 0; b < 16; ++b)
            rrtmg_lw_bandsweep(nl, b, v.secdiff, v.semiss, v.cldfmc, v.taucmc, v.planklay, v.planklev, v.plankbnd,
                               v.fracs, v.taug, v.icldlyr, v.bu, v.bd, v.bcu, v.bcd, *tables, clear_col);
          const std::vector<char> got = sums(v, nl);
          if (got != ref) {
            std::printf("FAIL nlayers %d deck %d rep %d form %d: band sums differ\n", nl, deck, rep, form);
            ++fails;
          }
          clear_sums(v, nl, rb(-11.0));
          for (int b = 0; b < 16; ++b)
            rrtmg_lw_bandsweep2(nl, b, v.secdiff, v.semiss, v.cldfmc, v.taucmc, v.planklay, v.planklev, v.plankbnd,
                                v.fracs, v.taug, v.icldlyr, v.bu, v.bd, v.bcu, v.bcd, *tables, clear_col);
          if (sums(v, nl) != ref) {
            std::printf("FAIL nlayers %d deck %d rep %d form %d pass %d: rrtmg_lw_bandsweep2's band sums differ\n", nl,
                        deck, rep, form, pass);
            ++fails;
          }
          // the clear-sky sums differ from the all-sky ones in a cloudy column (the clear-sky rule is exercised)
          if (v.iscal[4] != 0 && std::memcmp(&v.bcu[0][0], &v.bu[0][0], sizeof(rb)) != 0) ++nonzero;
          ++columns;
        }
      }
  }
  std::printf("columns compared %d (cloudy with clear-sky sums apart %d)\n", columns, nonzero);
  std::printf("layer regimes: clear small %ld, clear table %ld; cloudy odtot < 0.06 %ld, odepth <= 0.06 %ld, table %ld; "
              "cf = 1 %ld\n", h.cl_small, h.cl_tab, h.cd_tot, h.cd_dep, h.cd_tab, h.cf1);
  if (h.cl_small == 0 || h.cl_tab == 0 || h.cd_tot == 0 || h.cd_dep == 0 || h.cd_tab == 0 || h.cf1 == 0 ||
      nonzero == 0) {
    std::printf("FAIL: a regime was not taken\n");
    ++fails;
  }
  std::printf("test_lw_bandsweep (%s): %s\n", precision_name, fails ? "FAILED" : "OK");
  return fails ? 1 : 0;
}
