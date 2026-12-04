// SPDX-License-Identifier: GPL-3.0-or-later
// rrtmg_sw_gpoint_gather (RRTMG SW's g-point stage with layer-chunk gathers, the GPU batch's CPPWRF_SW_GATHER=1 form)
// against rrtmg_sw_gpoint (spcvmc_sw per g-point): ccu, ccd, ccdd, cfu, cfd, cfdd of every level and gcld of all 112
// g-points compared byte for byte, with RRTMG's tables (data/rrtmg/rrtmg_sw_tables.bin), on generated columns with 44,
// 47 and 48 layers (chunk remainders 0 and 3) and several cloud decks (none, top, bottom, several, every layer), aerosols
// off and on (aer_opt 1's arrays), the cosine of the zenith angle small and near 1, optical depths from tiny (the
// polynomial branches) to beyond 500 x mu0 (the clamp), conservative scattering (no gas absorption: omega = 1); the
// branches taken are counted and required below.
#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>
#include <random>
#include <vector>

#include "core/data_dir.hpp"
#include "phys/ra_rrtmg_sw/rrtmg_sw_stages.hpp"
#include "phys/ra_rrtmg_sw/rrtmg_sw_tables.hpp"

using namespace cppwrf;
using namespace cppwrf::phys;

static int fails = 0;

namespace {

struct Hits { long poly = 0, table = 0, clamp = 0, cons = 0, noncons = 0, cloudy = 0, aer = 0; };

// deck: 0 clear, 1 top, 2 bottom, 3 several decks, 4 every layer
void make_column(std::mt19937& gen, int nl, int deck, bool aer, rb mu0, const SwViews& v, Hits& h) {
  std::uniform_real_distribution<double> U(0.0, 1.0);
  auto in_deck = [&](int l) {  // l: layer from the bottom (0) up
    switch (deck) {
      case 1: return l >= nl - 8 && l < nl - 2;
      case 2: return l < 6;
      case 3: return (l >= 3 && l < 7) || (l >= 18 && l < 23) || (l >= nl - 12 && l < nl - 9);
      case 4: return true;
      default: return false;
    }
  };
  v.iscal[0] = 1;
  v.iscal[1] = 0;
  v.iscal[2] = 2;  // inflag
  v.iscal[3] = 3;  // iceflag
  v.iscal[4] = 1;  // liqflag
  v.iscal[5] = deck != 0;
  v.dscal[0] = mu0;
  for (int q = 1; q <= 4; ++q) v.dscal[q] = rb(0.05 + 0.6 * U(gen));
  for (int g = 0; g < 112; ++g) v.sfluxzen[g] = rb(0.5 + 20.0 * U(gen));
  for (int l = 0; l < nl; ++l) {
    v.ciwpth[l] = rb(U(gen) < 0.5 ? 40.0 * U(gen) : 0.0);
    v.clwpth[l] = rb(U(gen) < 0.7 ? 200.0 * U(gen) : 0.0);
    v.cswpth[l] = rb(0.0);
    v.reicmc[l] = rb(5.0 + 125.0 * U(gen));
    v.relqmc[l] = rb(2.5 + 57.0 * U(gen));
    v.resnmc[l] = rb(10.0);
    for (int g = 0; g < 112; ++g) {
      const double r = U(gen);
      double tg, tr;
      if (r < 0.15) {  // no gas absorption: omega = 1 (conservative scattering)
        tg = 0.0;
        tr = 0.05 * U(gen);
      } else if (r < 0.45) {  // tiny: the polynomial branches
        tg = 0.01 * U(gen) * mu0;
        tr = 0.01 * U(gen) * mu0;
      } else if (r < 0.9) {
        tg = std::pow(10.0, 3.0 * U(gen) - 2.0);
        tr = 0.2 * U(gen);
      } else {  // beyond 500 mu0
        tg = 600.0 * mu0 + 100.0 * U(gen);
        tr = U(gen);
      }
      v.taug[l][g] = rb(tg);
      v.taur[l][g] = rb(tr);
      v.cldfmc[l][g] = rb(in_deck(l) && U(gen) < 0.6 ? 1.0 : 0.0);
      if (v.cldfmc[l][g] == rb(1.0)) ++h.cloudy;
    }
    if (aer)
      for (int b = 0; b < 14; ++b) {
        v.aert[l][b] = rb(U(gen) < 0.3 ? 0.0 : 0.3 * U(gen));
        v.aerw[l][b] = rb(0.8 + 0.2 * U(gen));
        v.aerg[l][b] = rb(0.5 + 0.3 * U(gen));
        ++h.aer;
      }
  }
  // branch counts of the clear pass (the direct beam's exponential and reftra's branches; aerosols left out)
  for (int l = 0; l < nl; ++l)
    for (int g = 0; g < 112; ++g) {
      const rb tauc = v.taur[l][g] + v.taug[l][g];
      const rb ze1 = tauc / mu0;
      if (ze1 <= rb(0.06)) ++h.poly;
      else ++h.table;
      if (ze1 > rb(500.0)) ++h.clamp;
      const rb om = tauc != rb(0.0) ? v.taur[l][g] / tauc : rb(0.0);
      if (reftra_sw_conservative(rb(0.0), om)) ++h.cons;
      else ++h.noncons;
    }
}

std::vector<char> outputs(const SwViews& v, int nl) {
  std::vector<char> c;
  for (const SD2* a : {&v.ccu, &v.ccd, &v.ccdd, &v.cfu, &v.cfd, &v.cfdd})
    for (int l = 0; l <= nl; ++l)
      for (int g = 0; g < 112; ++g) {
        const rb x = (*a)[l][g];
        const char* p = reinterpret_cast<const char*>(&x);
        c.insert(c.end(), p, p + sizeof(rb));
      }
  for (int g = 0; g < 112; ++g) {
    const int x = v.gcld[g];
    const char* p = reinterpret_cast<const char*>(&x);
    c.insert(c.end(), p, p + sizeof(int));
  }
  return c;
}

void fill_outputs(const SwViews& v, int nl, rb fill) {
  for (const SD2* a : {&v.ccu, &v.ccd, &v.ccdd, &v.cfu, &v.cfd, &v.cfdd})
    for (int l = 0; l <= nl; ++l)
      for (int g = 0; g < 112; ++g) (*a)[l][g] = fill;
  for (int g = 0; g < 112; ++g) v.gcld[g] = -3;
}

}  // namespace

int main() {
  auto tables = std::make_unique<RrtmgSwTables>();
  const std::string path = data_dir() + "/rrtmg/rrtmg_sw_tables.bin";
  if (!load_rrtmg_sw_tables(path, *tables)) {
    std::printf("FAIL: cannot read %s\n", path.c_str());
    return 1;
  }
  std::mt19937 gen(20261205);
  Hits h;
  int columns = 0, cloudy_gpoints = 0;
  for (int nl : {44, 47, 48})
    for (bool aer : {false, true}) {
      SwLayout lay(nl, aer);
      std::vector<rb> d(lay.nd, rb(0.0));
      std::vector<int> ip(lay.ni, 0);
      const SwViews v = lay.views(d.data(), ip.data(), 0, 1);
      RrtmgSwCallConfig c{};
      c.nlayers = nl;
      c.num_levels = nl - 1;
      c.adjflux = rb(1.0);
      for (int deck = 0; deck <= 4; ++deck)
        for (rb mu0 : {rb(0.02), rb(0.31), rb(0.97)}) {
          make_column(gen, nl, deck, aer, mu0, v, h);
          fill_outputs(v, nl, rb(-7.0));
          for (int iw = 0; iw < 112; ++iw) rrtmg_sw_gpoint<48>(c, iw, v, *tables);
          const std::vector<char> ref = outputs(v, nl);
          for (int iw = 0; iw < 112; ++iw) cloudy_gpoints += v.gcld[iw];
          fill_outputs(v, nl, rb(-7.0));  // the same fill: a clear subcolumn leaves cfu, cfd, cfdd as they were
          for (int iw = 0; iw < 112; ++iw) rrtmg_sw_gpoint_gather<48>(c, iw, v, *tables);
          if (outputs(v, nl) != ref) {
            std::printf("FAIL nlayers %d aer %d deck %d mu0 %g: rrtmg_sw_gpoint_gather differs\n", nl, int(aer), deck,
                        double(mu0));
            ++fails;
          }
          // the largest ML (the batch's form for more than 48 layers) gives the same
          fill_outputs(v, nl, rb(-7.0));
          for (int iw = 0; iw < 112; ++iw) rrtmg_sw_gpoint_gather<RRTMG_SW_COL_MAX>(c, iw, v, *tables);
          if (outputs(v, nl) != ref) {
            std::printf("FAIL nlayers %d aer %d deck %d mu0 %g: rrtmg_sw_gpoint_gather<%d> differs\n", nl, int(aer),
                        deck, double(mu0), RRTMG_SW_COL_MAX);
            ++fails;
          }
          ++columns;
        }
    }
  std::printf("columns compared %d (x 112 g-points; cloudy subcolumns %d)\n", columns, cloudy_gpoints);
  std::printf("clear-pass branches: direct beam polynomial %ld, table %ld, beyond 500 %ld; reftra conservative %ld, "
              "non-conservative %ld; cloudy layers %ld; aerosol values %ld\n",
              h.poly, h.table, h.clamp, h.cons, h.noncons, h.cloudy, h.aer);
  if (!h.poly || !h.table || !h.clamp || !h.cons || !h.noncons || !h.cloudy || !h.aer || !cloudy_gpoints) {
    std::printf("FAIL: a branch was not taken\n");
    ++fails;
  }
  std::printf("test_sw_gather (%s): %s\n", precision_name, fails ? "FAILED" : "OK");
  return fails ? 1 : 0;
}
