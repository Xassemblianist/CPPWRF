// SPDX-License-Identifier: GPL-3.0-or-later
// RRTMG SW's optional g-point / level forms (rrtmg_sw_stages.hpp kSwSfcDir: CPPWRF_SW_SFCDIR, kSwReuse:
// CPPWRF_SW_REUSE) against the default forms, through the whole per-column chain the GPU batch runs after taumol_sw
// (rrtmg_sw_gpoint or rrtmg_sw_gpoint_gather for the 112 g-points, rrtmg_sw_level for every level, rrtmg_sw_finish):
// every SwColumnOut value (gsw, swcf, the eight TOA / surface fluxes, the seven surface diagnostics swvisdir, swvisdif,
// swnirdir, swnirdif, swddir, swddif, swddirc), the total-sky and clear-sky heating rates, fu, fd, cu, cd at every
// level and each g-point's contributions (ccu, ccd, cfu, cfd at every level, ccdd, cfdd at the surface: the sums can
// round a difference away), compared byte for byte, with RRTMG's tables (data/rrtmg/rrtmg_sw_tables.bin). The work
// arrays are filled with NaN before each run, so a value the optional forms no longer write (ccdd / cfdd above the
// surface, the direct / UV / near-IR sums above the surface) cannot be read unnoticed. Columns: 44, 47 and 48 layers
// (chunk remainders 0 and 3), cloud decks none / top / bottom / several / every layer (cloudy McICA subcolumns: total
// sky), aerosols off and on (aer_opt 1's arrays: kSwReuse is not taken, rrtmg_sw_speed_flags), the cosine of the zenith
// angle small and near 1, and three input kinds: the gather test's (optical depths from tiny to beyond 500 x mu0,
// conservative scattering), every layer within kSwReuse's conditions (the cloudy pass's clear layers from zdbt), and
// layers outside them (taug < 0, taur = -0, taur = taug = 0, beyond 500 x mu0), and the edge values (edge_layer: omega
// at reftra's zwcrit, ze0 at od_lo and 500 and one ulp beyond, conservative tiny depths, the singular zdenr branch,
// subnormal depths; mu0 1, 1e-4, 1 / sqrt(1.75); snow, iceflag 5). With aerosols the kSwReuse forms are called too: a
// direct host call runs the form without kSwReuse (the batch never selects kSwReuse with aerosols). The layers inside
// and outside the conditions and the cloudy subcolumns whose clear pass was all inside are counted and required.
// The GPU batch itself (RrtmgSwBatch, its kernels): tests/unit/test_sw_batch_speed.cpp.
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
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

struct Hits { long in = 0, out = 0, cloudy_allin = 0, cloudy_notall = 0, cloudy_layers = 0; };

// kSwReuse's conditions on a clear-pass layer (no aerosols)
bool reuse_layer(rb tr, rb tg, rb mu0) {
  const rb tc = tr + tg + rb(0.0);
  return tr >= rb(0.0) && tg >= rb(0.0) && tc > rb(0.0) && tc / mu0 <= rb(500.0);
}

// kind 3's layer values at the forms' edges (S2): taur < 0; taug = -0 with taur > 0; omega just below / at / above
// reftra's zwcrit (0.9999995, float and double); conservative and tiny (ze2 = 1); ze0 = ztauc / mu0 at od_lo (0.06)
// and at 500 and one ulp beyond each; zw = 0.5 (the singular zdenr branch for mu0 = 1 / zrk = 1 / sqrt(1.75));
// subnormal optical depths (ze0 underflowing to 0)
constexpr int kEdges = 14;
void edge_layer(int e, rb mu0, rb& tr, rb& tg) {
  const rb tiny = std::numeric_limits<rb>::denorm_min();
  switch (e) {
    case 0: tr = rb(-1.0e-3); tg = rb(0.5); break;
    case 1: tr = rb(0.2); tg = rb(-0.0); break;
    case 2: tr = rb(0.9999994); tg = rb(6.0e-7); break;
    case 3: tr = rb(0.9999996); tg = rb(4.0e-7); break;
    case 4: tr = rb(0.9999995); tg = rb(5.0e-7); break;
    case 5: tr = rb(1.0e-20); tg = rb(0.0); break;
    case 6: tr = rb(0.0); tg = rb(0.06) * mu0; break;
    case 7: tr = rb(0.0); tg = std::nextafter(rb(0.06) * mu0, rb(1.0)); break;
    case 8: tr = rb(0.0); tg = rb(500.0) * mu0; break;
    case 9: tr = rb(0.0); tg = std::nextafter(rb(500.0) * mu0, rb(1.0e30)); break;
    case 10: tr = rb(0.15); tg = rb(0.15); break;
    case 11: tr = tiny; tg = rb(0.0); break;
    case 12: tr = tiny; tg = tiny; break;
    default: tr = rb(0.0); tg = rb(0.0); break;
  }
}

// deck: 0 clear, 1 top, 2 bottom, 3 several decks, 4 every layer; kind: 0 the gather test's inputs, 1 every layer
// within kSwReuse's conditions, 2 some layers outside them, 3 the edge values (edge_layer) and snow (iceflag 5)
void make_column(std::mt19937 gen, int nl, int deck, int kind, bool aer, rb mu0, const SwViews& v) {
  std::uniform_real_distribution<double> U(0.0, 1.0);
  auto in_deck = [&](int l) {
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
  v.iscal[3] = kind == 3 ? 5 : 3;  // iceflag (5: snow, cswpth)
  v.iscal[4] = 1;  // liqflag
  v.iscal[5] = deck != 0;
  v.dscal[0] = mu0;
  for (int q = 1; q <= 4; ++q) v.dscal[q] = rb(0.05 + 0.6 * U(gen));
  for (int g = 0; g < 112; ++g) v.sfluxzen[g] = rb(0.5 + 20.0 * U(gen));
  for (int l = 0; l <= nl; ++l) v.pdp[l] = rb(5.0 + 40.0 * U(gen));
  for (int l = 0; l < nl; ++l) {
    v.ciwpth[l] = rb(U(gen) < 0.5 ? 40.0 * U(gen) : 0.0);
    v.clwpth[l] = rb(U(gen) < 0.7 ? 200.0 * U(gen) : 0.0);
    v.cswpth[l] = rb(kind == 3 && U(gen) < 0.5 ? 30.0 * U(gen) : 0.0);
    v.reicmc[l] = rb(5.0 + 125.0 * U(gen));
    v.relqmc[l] = rb(2.5 + 57.0 * U(gen));
    v.resnmc[l] = rb(kind == 3 ? 10.0 + 110.0 * U(gen) : 10.0);
    for (int g = 0; g < 112; ++g) {
      const double r = U(gen);
      double tg, tr;
      if (r < 0.15) {  // no gas absorption: omega = 1 (conservative scattering)
        tg = 0.0;
        tr = 0.05 * U(gen);
      } else if (r < 0.45) {  // tiny: the polynomial branches
        tg = 0.01 * U(gen) * mu0;
        tr = 0.01 * U(gen) * mu0;
      } else if (r < 0.9 || kind == 1) {
        tg = std::pow(10.0, 3.0 * U(gen) - 2.0) * (kind == 1 ? mu0 : 1.0);
        tr = 0.2 * U(gen);
      } else {  // beyond 500 mu0
        tg = 600.0 * mu0 + 100.0 * U(gen);
        tr = U(gen);
      }
      if (kind == 2) {
        const double e = U(gen);
        if (e < 0.02) tg = -1.0e-3 * U(gen);       // taug < 0
        else if (e < 0.04) tr = -0.0;              // taur = -0
        else if (e < 0.06) tr = tg = 0.0;          // ztauc = 0
        else if (e < 0.07) { tr = -0.0; tg = -0.0; }
      }
      rb rtg = rb(tg), rtr = rb(tr);
      if (kind == 3 && U(gen) < 0.6) edge_layer(int(U(gen) * kEdges), mu0, rtr, rtg);
      v.taug[l][g] = rtg;
      v.taur[l][g] = rtr;
      v.cldfmc[l][g] = rb(in_deck(l) && U(gen) < 0.6 ? 1.0 : 0.0);
    }
    if (aer)
      for (int b = 0; b < 14; ++b) {
        v.aert[l][b] = rb(U(gen) < 0.3 ? 0.0 : 0.3 * U(gen));
        v.aerw[l][b] = rb(0.8 + 0.2 * U(gen));
        v.aerg[l][b] = rb(0.5 + 0.3 * U(gen));
      }
  }
}

void count(const SwViews& v, int nl, rb mu0, Hits& h) {
  for (int g = 0; g < 112; ++g) {
    bool all = true, cld = false;
    for (int l = 0; l < nl; ++l) {
      const bool in = reuse_layer(v.taur[l][g], v.taug[l][g], mu0);
      (in ? h.in : h.out)++;
      all = all && in;
      if (v.cldfmc[l][g] == rb(1.0)) {
        cld = true;
        ++h.cloudy_layers;
      }
    }
    if (cld) (all ? h.cloudy_allin : h.cloudy_notall)++;
  }
}

template <class T> void put(std::vector<char>& c, T x) {
  const char* p = reinterpret_cast<const char*>(&x);
  c.insert(c.end(), p, p + sizeof(T));
}

// one column through the chain: gather (0 / 1), F, the layout's sfc = F & kSwSfcDir; the bytes of every output
template <int F>
std::vector<char> run(bool gather, int nl, int deck, int kind, bool aer, rb mu0, const std::mt19937& gen,
                      const RrtmgSwTables& tables, Hits* h) {
  constexpr bool SFC = (F & kSwSfcDir) != 0;
  const SwLayout lay(nl, aer, SFC);
  std::vector<rb> d(lay.nd, std::numeric_limits<rb>::quiet_NaN());
  std::vector<int> ip(lay.ni, -9);
  const SwViews v = lay.views(d.data(), ip.data(), 0, 1);
  make_column(gen, nl, deck, kind, aer, mu0, v);
  if (h) count(v, nl, mu0, *h);
  RrtmgSwCallConfig c{};
  c.nlayers = nl;
  c.num_levels = nl - 1;
  c.adjflux = rb(1.0);
  c.heatfac = rb(8.4391);
  for (int iw = 0; iw < 112; ++iw) {
    if (gather) rrtmg_sw_gpoint_gather<48, F>(c, iw, v, tables);
    else rrtmg_sw_gpoint<48, F>(c, iw, v, tables);
  }
  for (int lev = 0; lev <= nl; ++lev) rrtmg_sw_level<SFC>(lev, v, tables);
  std::vector<rb> pi3d(nl - 1), thr(nl - 1), thrc(nl - 1);
  for (int k = 0; k < nl - 1; ++k) pi3d[k] = rb(0.7 + 0.003 * k);
  const SwColumnOut o = rrtmg_sw_finish(c, v, CSD{pi3d.data(), 1}, SD{thr.data(), 1}, SD{thrc.data(), 1});
  std::vector<char> out;
  for (rb x : {o.gsw, o.swcf, o.swupt, o.swuptc, o.swdnt, o.swdntc, o.swupb, o.swupbc, o.swdnb, o.swdnbc,
               o.swvisdir, o.swvisdif, o.swnirdir, o.swnirdif, o.swddir, o.swddif, o.swddirc})
    put(out, x);
  for (int k = 0; k < nl - 1; ++k) {
    put(out, thr[k]);
    put(out, thrc[k]);
  }
  for (int l = 0; l <= nl; ++l) {
    put(out, v.fu[l]);
    put(out, v.fd[l]);
    put(out, v.cu[l]);
    put(out, v.cd[l]);
  }
  for (int g = 0; g < 112; ++g) put(out, v.gcld[g]);
  // the g-point contributions (a difference the sums round away, e.g. below an opaque layer): ccu, ccd at every
  // level, ccdd at the surface; cfu, cfd, cfdd likewise for the cloudy subcolumns (gcld 1)
  for (int g = 0; g < 112; ++g) {
    const bool cld = v.gcld[g] != 0;
    for (int l = 0; l <= nl; ++l) {
      put(out, v.ccu[l][g]);
      put(out, v.ccd[l][g]);
      if (cld) {
        put(out, v.cfu[l][g]);
        put(out, v.cfd[l][g]);
      }
    }
    put(out, v.ccdd[0][g]);
    if (cld) put(out, v.cfdd[0][g]);
  }
  return out;
}

// the first differing output's name (the SwColumnOut fields, then the profiles)
const char* field_of(const std::vector<char>& a, const std::vector<char>& b) {
  static const char* names[17] = {"gsw", "swcf", "swupt", "swuptc", "swdnt", "swdntc", "swupb", "swupbc", "swdnb",
                                  "swdnbc", "swvisdir", "swvisdif", "swnirdir", "swnirdif", "swddir", "swddif",
                                  "swddirc"};
  if (a.size() != b.size()) return "size";
  for (std::size_t i = 0; i < a.size(); ++i)
    if (a[i] != b[i]) {
      const std::size_t k = i / sizeof(rb);
      return k < 17 ? names[k] : "heating rate / flux profile / gcld / g-point contribution";
    }
  return "none";
}

}  // namespace

int main() {
  auto tables = std::make_unique<RrtmgSwTables>();
  // the build's tables (radiation.cpp: the FP32 builds read the WRF real*4 dump)
  const std::string path =
      data_dir() + (sizeof(rb) == 4 ? "/rrtmg/rrtmg_sw_tables_r4.bin" : "/rrtmg/rrtmg_sw_tables.bin");
  if (!load_rrtmg_sw_tables(path, *tables)) {
    std::printf("FAIL: cannot read %s\n", path.c_str());
    return 1;
  }
  // the dispatch (RrtmgSwBatch): no kSwReuse with aerosols or above 48 layers, none at all above 48 layers
  {
    const bool lr =
#if defined(CPPWRF_LOCAL_ROUNDING)
        true;
#else
        false;
#endif
    struct { bool s, r, a; int nl, want; } cases[] = {
        {false, false, false, 45, 0},         {true, false, false, 45, kSwSfcDir},
        {false, true, false, 45, lr ? kSwReuse : 0}, {true, true, false, 48, kSwSfcDir | (lr ? kSwReuse : 0)},
        {false, true, true, 45, 0},          {true, true, true, 45, kSwSfcDir},
        {true, true, false, 49, 0},          {true, false, true, 90, 0}};
    for (const auto& k : cases)
      if (rrtmg_sw_speed_flags(k.s, k.r, k.a, k.nl) != k.want) {
        std::printf("FAIL rrtmg_sw_speed_flags(%d, %d, %d, %d) = %d, expected %d\n", int(k.s), int(k.r), int(k.a),
                    k.nl, rrtmg_sw_speed_flags(k.s, k.r, k.a, k.nl), k.want);
        ++fails;
      }
    // the surface-only layout: ccdd and cfdd one level each
    for (int nl : {44, 48})
      if (SwLayout(nl, false, false).nd - SwLayout(nl, false, true).nd != std::size_t(2) * nl * 112) {
        std::printf("FAIL SwLayout(%d) sfc: nd differs by other than 2 x nl x 112\n", nl);
        ++fails;
      }
  }
  std::mt19937 gen(20261215);
  Hits h;
  int columns = 0, runs = 0;
  for (int nl : {44, 47, 48})
    for (bool aer : {false, true})
      for (int kind = 0; kind <= 3; ++kind)
        for (int deck = 0; deck <= 4; ++deck)
          for (rb mu0 : kind == 3 ? std::vector<rb>{rb(1.0), rb(1.0e-4), rb(1.0 / std::sqrt(1.75)), rb(0.31)}
                                  : std::vector<rb>{rb(0.02), rb(0.31), rb(0.97)}) {
            gen.discard(17);
            const std::mt19937 g0 = gen;
            const std::vector<char> ref = run<0>(false, nl, deck, kind, aer, mu0, g0, *tables, aer ? nullptr : &h);
            auto check = [&](const char* what, const std::vector<char>& got) {
              ++runs;
              if (got != ref) {
                std::printf("FAIL nlayers %d aer %d kind %d deck %d mu0 %g: %s differs (%s)\n", nl, int(aer), kind,
                            deck, double(mu0), what, field_of(ref, got));
                ++fails;
              }
            };
            for (bool ga : {false, true}) {
              const char* const nm[2][4] = {{"gpoint F0", "gpoint sfc", "gpoint reuse", "gpoint sfc+reuse"},
                                            {"gather F0", "gather sfc", "gather reuse", "gather sfc+reuse"}};
              if (ga) check(nm[ga][0], run<0>(ga, nl, deck, kind, aer, mu0, g0, *tables, nullptr));
              check(nm[ga][1], run<kSwSfcDir>(ga, nl, deck, kind, aer, mu0, g0, *tables, nullptr));
              // kSwReuse never runs with aerosols in the batch (rrtmg_sw_speed_flags); a direct host call with
              // aerosols runs the form without kSwReuse (rrtmg_sw_gpoint / rrtmg_sw_gpoint_gather): the same bits
              check(nm[ga][2], run<kSwReuse>(ga, nl, deck, kind, aer, mu0, g0, *tables, nullptr));
              check(nm[ga][3], run<kSwSfcDir | kSwReuse>(ga, nl, deck, kind, aer, mu0, g0, *tables, nullptr));
            }
            ++columns;
          }
  std::printf("columns %d, form runs compared %d\n", columns, runs);
  std::printf("kSwReuse (no aerosols): layer x g-point inside the conditions %ld, outside %ld; cloudy subcolumns with "
              "the clear pass all inside %ld, not all inside %ld (cloudy layers %ld)\n",
              h.in, h.out, h.cloudy_allin, h.cloudy_notall, h.cloudy_layers);
  if (!h.in || !h.out || !h.cloudy_allin || !h.cloudy_notall || !h.cloudy_layers) {
    std::printf("FAIL: a case was not taken\n");
    ++fails;
  }
  std::printf("test_sw_speed (%s): %s\n", precision_name, fails ? "FAILED" : "OK");
  return fails ? 1 : 0;
}
