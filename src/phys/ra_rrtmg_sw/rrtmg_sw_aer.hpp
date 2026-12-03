// SPDX-License-Identifier: GPL-3.0-or-later AND LicenseRef-AER-RRTMG
#pragma once
// RRTMG_SW's six ECMWF aerosol types (module_ra_rrtmg_sw.F swaerpr, rrsw_aer): rsrtaua (the ratio of the band's
// optical thickness to the one at 0.55 um), rsrpiza (single scattering albedo), rsrasya (asymmetry), as the
// DATA of swaerpr (rb literals). Bands 1, 2 and 14 share one row (group 0), 3-7 (1), 8-9 (2), 10-13 (3).
// rrtmg_sw_aer_layer: rrtmg_sw's iaer = 6 optical properties of one layer and band from the six layer AODs at
// 0.55 um (aer_opt = 1, ecaer).
#include "core/backend.hpp"
#include "phys/ra_rrtmg_common/parkind.hpp"

namespace cppwrf::phys {

CPPWRF_HD inline int swaer_group(int ib) {  // ib 0-based band (WRF 1..14)
  return (ib <= 1 || ib == 13) ? 0 : ib <= 6 ? 1 : ib <= 8 ? 2 : 3;
}

CPPWRF_HD inline rb swaer_rsrtaua(int g, int ia) {
  switch (g * 6 + ia) {
    case 0: return rb(0.10849);
    case 1: return rb(0.66699);
    case 2: return rb(0.65255);
    case 3: return rb(0.11600);
    case 4: return rb(0.06529);
    case 5: return rb(0.04468);
    case 6: return rb(0.20543);
    case 7: return rb(0.84642);
    case 8: return rb(0.84958);
    case 9: return rb(0.21673);
    case 10: return rb(0.28270);
    case 11: return rb(0.10915);
    case 12: return rb(0.52838);
    case 13: return rb(0.93285);
    case 14: return rb(0.93449);
    case 15: return rb(0.53078);
    case 16: return rb(0.67148);
    case 17: return rb(0.46608);
    case 18: return rb(1.69446);
    case 19: return rb(1.11855);
    case 20: return rb(1.09212);
    case 21: return rb(1.72145);
    case 22: return rb(1.03858);
    case 23: return rb(1.12044);
    default: return rb(0.);
  }
}
CPPWRF_HD inline rb swaer_rsrpiza(int g, int ia) {
  switch (g * 6 + ia) {
    case 0: return rb(.5230504);
    case 1: return rb(.7868518);
    case 2: return rb(.8531531);
    case 3: return rb(.4048149);
    case 4: return rb(.8748231);
    case 5: return rb(.2355667);
    case 6: return rb(.8287144);
    case 7: return rb(.9949396);
    case 8: return rb(.9279543);
    case 9: return rb(.6765051);
    case 10: return rb(.9467578);
    case 11: return rb(.9955938);
    case 12: return rb(.8970131);
    case 13: return rb(.9984940);
    case 14: return rb(.9245594);
    case 15: return rb(.7768385);
    case 16: return rb(.9532763);
    case 17: return rb(.9999999);
    case 18: return rb(.9148907);
    case 19: return rb(.9956173);
    case 20: return rb(.7504584);
    case 21: return rb(.8131335);
    case 22: return rb(.9401905);
    case 23: return rb(.9999999);
    default: return rb(0.);
  }
}
CPPWRF_HD inline rb swaer_rsrasya(int g, int ia) {
  switch (g * 6 + ia) {
    case 0: return rb(0.700610);
    case 1: return rb(0.818871);
    case 2: return rb(0.702399);
    case 3: return rb(0.689886);
    case 4: return rb(.4629866);
    case 5: return rb(.1907639);
    case 6: return rb(0.636342);
    case 7: return rb(0.802467);
    case 8: return rb(0.691305);
    case 9: return rb(0.627497);
    case 10: return rb(.6105750);
    case 11: return rb(.4760794);
    case 12: return rb(0.668431);
    case 13: return rb(0.788530);
    case 14: return rb(0.698682);
    case 15: return rb(0.657422);
    case 16: return rb(.6735182);
    case 17: return rb(.6519706);
    case 18: return rb(0.729019);
    case 19: return rb(0.803129);
    case 20: return rb(0.784592);
    case 21: return rb(0.712208);
    case 22: return rb(.7008249);
    case 23: return rb(.7270548);
    default: return rb(0.);
  }
}

// rrtmg_sw (iaer = 6): ztaua, zomga, zasya of a layer in band ib from ecaer(1..6)
CPPWRF_HD inline void rrtmg_sw_aer_layer(int ib, const rb* ecaer, int es, rb& ztaua, rb& zomga, rb& zasya) {
  const int g = swaer_group(ib);
  ztaua = rb(0.);
  zasya = rb(0.);
  zomga = rb(0.);
  for (int ia = 0; ia < 6; ++ia) {
    const rb tau = swaer_rsrtaua(g, ia), piz = swaer_rsrpiza(g, ia), asy = swaer_rsrasya(g, ia);
    const rb e = ecaer[ia * es];
    ztaua = ztaua + tau * e;
    zomga = zomga + tau * e * piz;
    zasya = zasya + tau * e * piz * asy;
  }
  if (zomga != rb(0.)) zasya = zasya / zomga;
  if (ztaua != rb(0.)) zomga = zomga / ztaua;
}

}  // namespace cppwrf::phys
