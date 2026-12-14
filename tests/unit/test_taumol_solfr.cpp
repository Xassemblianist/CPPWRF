// SPDX-License-Identifier: GPL-3.0-or-later
// RRTMG SW taumol_sw's solar source (taumol_sw_solfr, src/phys/ra_rrtmg_sw/rrtmg_sw_taumol.hpp) at the extremes of
// laytrop, against WRF 4.8.0 module_ra_rrtmg_sw.F taumol16 - taumol29 transliterated below:
//   band 26: sfluxzen(ngs25+ig) = sfluxref(ig) only at lay == laysolfr = laytrop inside do lay = 1, laytrop, so with
//            laytrop = 0 (every layer above ~96 hPa; synthetic) it keeps taumol_sw's zero;
//   bands 18 - 25 (lower loop, laysolfr = min(lay+1, laytrop)) and 16, 17, 27 - 29 (upper loop, laysolfr = lay): the
//            last layer whose lay == laysolfr (solfr), -1 where the loop never writes.
// WRF's reads of jp(0) (upper loop, laytrop = 0) and jp(nlayers+1) (lower loop, laytrop = nlayers) fall outside jp;
// the oracle skips them as the port does. Checked bit for bit: the 112 sfluxzen values (band 26 the table's, or 0;
// every other g-point 0, as the layer pass writes them) and the 14 solfr layers, for laytrop 0, 1, a middle value,
// nlayers - 1 and nlayers, on two jp profiles.
#include <cstdio>
#include <cstring>
#include <memory>
#include <vector>

#include "phys/ra_rrtmg_sw/rrtmg_sw_taumol.hpp"

using namespace cppwrf;
using namespace cppwrf::phys;

namespace {

int fails = 0;

bool same_bits(rb a, rb b) { return std::memcmp(&a, &b, sizeof(rb)) == 0; }

// WRF's layer (0-based) that last writes sfluxzen for one band, -1: none. jp1 is jp(1..nlayers) (0-based storage)
int wrf_upper(int nlayers, int laytrop, const std::vector<int>& jp1, int layreffr) {
  int laysolfr = nlayers, w = -1;  // 1-based
  for (int lay = laytrop + 1; lay <= nlayers; ++lay) {
    if (lay - 1 >= 1 && jp1[lay - 2] < layreffr && jp1[lay - 1] >= layreffr) laysolfr = lay;
    if (lay == laysolfr) w = lay - 1;
  }
  return w;
}

int wrf_lower(int nlayers, int laytrop, const std::vector<int>& jp1, int layreffr) {
  int laysolfr = laytrop, w = -1;
  for (int lay = 1; lay <= laytrop; ++lay) {
    if (lay + 1 <= nlayers && jp1[lay - 1] < layreffr && jp1[lay] >= layreffr)
      laysolfr = lay + 1 < laytrop ? lay + 1 : laytrop;
    if (lay == laysolfr) w = lay - 1;
  }
  return w;
}

int wrf_band26(int laytrop) { return laytrop >= 1 ? laytrop - 1 : -1; }  // laysolfr = laytrop

}  // namespace

int main() {
  auto tables = std::make_unique<RrtmgSwTables>();
  std::memset(tables.get(), 0, sizeof(RrtmgSwTables));
  for (int ig = 0; ig < 6; ++ig) tables->b26.sfluxref[ig] = rb(10.0 + ig);
  // reference levels of WRF's rrsw_kg* data (layreffr) and others that the profiles cross
  int* const ref[14] = {&tables->b16.layreffr, &tables->b17.layreffr, &tables->b18.layreffr, &tables->b19.layreffr,
                        &tables->b20.layreffr, &tables->b21.layreffr, &tables->b22.layreffr, &tables->b23.layreffr,
                        &tables->b24.layreffr, &tables->b25.layreffr, nullptr,              &tables->b27.layreffr,
                        &tables->b28.layreffr, &tables->b29.layreffr};
  const int refs[14] = {18, 30, 8, 2, 3, 8, 2, 6, 1, 2, 0, 32, 58, 49};
  for (int b = 0; b < 14; ++b)
    if (ref[b]) *ref[b] = refs[b];

  const int nlayers = 40;
  std::vector<std::vector<int>> profiles(2, std::vector<int>(nlayers));
  for (int l = 0; l < nlayers; ++l) {
    profiles[0][l] = 1 + (l * 59) / (nlayers - 1);  // jp rising from 1 to 60 (pressure falling with height)
    profiles[1][l] = 13 + l;                         // every layer above ~96 hPa (WRF's laytrop = 0)
  }
  int ncase = 0;
  for (const auto& jp : profiles) {
    for (int laytrop : {0, 1, 17, nlayers - 1, nlayers}) {
      ++ncase;
      std::vector<rb> sfluxzen(112, rb(-7.0));  // taumol_sw_solfr zeroes it first
      std::vector<int> solfr(14, -99);
      taumol_sw_solfr(nlayers, laytrop, jp.data(), SD{sfluxzen.data(), 1}, SI{solfr.data(), 1}, *tables);
      for (int g = 0; g < 112; ++g) {
        const bool b26 = g >= 80 && g < 86;
        const rb want = b26 && wrf_band26(laytrop) >= 0 ? tables->b26.sfluxref[g - 80] : rb(0.0);
        if (!same_bits(sfluxzen[g], want)) {
          ++fails;
          std::printf("FAIL laytrop %d: sfluxzen[%d] = %g, WRF %g\n", laytrop, g, double(sfluxzen[g]), double(want));
        }
      }
      for (int b = 0; b < 14; ++b) {
        const int band = 16 + b;
        int want;
        if (band == 26)
          want = -1;  // sfluxzen above
        else if (band >= 18 && band <= 25)
          want = wrf_lower(nlayers, laytrop, jp, refs[b]);
        else
          want = wrf_upper(nlayers, laytrop, jp, refs[b]);
        if (solfr[b] != want) {
          ++fails;
          std::printf("FAIL laytrop %d: band %d solfr = %d, WRF %d\n", laytrop, band, solfr[b], want);
        }
      }
    }
  }
  std::printf("test_taumol_solfr: %d cases (%zu-byte real)\n", ncase, sizeof(rb));
  std::printf(fails ? "FAIL (%d)\n" : "PASS\n", fails);
  return fails ? 1 : 0;
}
