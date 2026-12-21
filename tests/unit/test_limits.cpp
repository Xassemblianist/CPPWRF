// SPDX-License-Identifier: GPL-3.0-or-later
// The column-size guards of the physics runners are errors in every build type (Release: NDEBUG): a column above
// kMaxLevels (or more soil / snow layers than the kernels hold) throws before any kernel is launched, with the
// scheme, the size and the limit in the message (src/core/limits.hpp). LSMINIT's SNOALB = MAXALB(IVGTYP) without
// rdmaxalb refuses an IVGTYP outside WRF's 50-entry MAXALB (the MODIS LCZ categories 51 .. 61, LU_INDEX 0).
#include <cstdio>
#include <stdexcept>
#include <string>
#include <vector>

#include "core/backend.hpp"
#include "core/precision.hpp"
#include "phys/bl_ysu/ysu.hpp"
#include "phys/cu_kf/kf.hpp"
#include "phys/lsm_noah/noah.hpp"
#include "phys/lsm_noah/noah_tables.hpp"
#include "phys/lsm_noahmp/noahmp.hpp"
#include "phys/driver/radiation.hpp"
#include "phys/mp_thompson/thompson.hpp"

using namespace cppwrf;
static int fails = 0;

// f() must throw std::runtime_error whose message contains want
template <class F> static void expect(const char* what, const std::string& want, F&& f) {
  try {
    f();
  } catch (const std::runtime_error& e) {
    if (std::string(e.what()).find(want) != std::string::npos) {
      std::printf("ok   %s: %s\n", what, e.what());
      return;
    }
    std::printf("FAIL %s: message '%s' lacks '%s'\n", what, e.what(), want.c_str());
    ++fails;
    return;
  }
  std::printf("FAIL %s: no error\n", what);
  ++fails;
}

// RRTMG LW's McICA seeds need four layers, nz + nint(p_top / 400 Pa): refused with three unless cldovrlp = 0
static void mcica_layers() {
  const auto message = [](int nz, double p_top, int cldovrlp, int lw = 4) -> std::string {
    Grid g;
    g.nz = nz;
    phys::driver::RadiationOptions o;
    o.ra_lw_physics = lw;
    o.p_top = real(p_top);
    o.cldovrlp = cldovrlp;
    o.ghg_input = 0;
    o.table_dir = "/nonexistent";
    const std::vector<real> one(1, real(0));
    try {
      phys::driver::RadiationDriver d(g, o, one, one);
    } catch (const std::exception& e) {  // (an accepted configuration may stop later: no table files)
      return e.what();
    }
    return "";
  };
  const auto check = [&](bool refused, const char* what, const std::string& m) {
    const bool ok = (m.find("McICA takes its seeds from four layers") != std::string::npos) == refused;
    std::printf("%s %s%s\n", ok ? "ok  " : "FAIL", what, ok ? "" : (": " + m).c_str());
    fails += !ok;
  };
  for (int c = 1; c <= 5; ++c)
    check(true, ("RRTMG LW, 3 levels, p_top 100 Pa, cldovrlp " + std::to_string(c) + ": refused").c_str(),
          message(3, 100, c));
  check(true, "p_top 199 Pa: no buffer layer, refused", message(3, 199, 2));
  check(false, "p_top 201 Pa: one buffer layer, four layers", message(3, 201, 2));
  check(false, "4 levels, p_top 100 Pa", message(4, 100, 2));
  check(false, "cldovrlp 0: no seeds", message(3, 100, 0));
  check(false, "RRTM LW: no McICA", message(3, 100, 2, 1));
}

int main() {
  mcica_layers();
  const Range2D cols{0, 1, 0, 1};
  {
    namespace y = phys::ysu;
    const int nz = y::kMaxLevels + 1;
    expect("YSU", "YSU: nz = " + std::to_string(nz) + " exceeds the column limit " + std::to_string(y::kMaxLevels),
           [&] { y::run_ysu({}, {}, {}, {}, {}, {}, {}, {}, {}, {}, {}, {}, {}, {}, {}, {}, {}, {}, {}, {}, {}, {}, {}, {}, {}, {}, {}, {}, {}, {}, {}, {}, {}, {}, {}, {}, {}, {}, {}, {}, {}, {}, {}, real(60), cols, nz); });
  }
  {
    namespace kf = phys::cu_kf;
    kf::KFKernel<real> k{};
    k.nz = kf::kMaxLevels + 1;
    expect("Kain-Fritsch", "Kain-Fritsch: nz = " + std::to_string(k.nz) + " exceeds the column limit",
           [&] { kf::run_kf(k, cols); });
  }
  {
    namespace th = phys::mp_thompson;
    const int nz = th::kMaxLevels + 1;
    const th::ThompsonTablesView<real> tables{};
    expect("Thompson", "Thompson: nz = " + std::to_string(nz) + " exceeds the column limit",
           [&] { th::run_thompson<real>({}, {}, {}, {}, {}, {}, {}, {}, {}, {}, {}, {}, {}, {}, {}, {}, {}, {}, {}, {}, real(60), cols, nz, tables); });
  }
  {
    namespace no = phys::noah;
    no::NoahKernel k{};
    k.nsoil = no::kMaxSoilLevels + 1;
    expect("Noah", "Noah: num_soil_layers = " + std::to_string(k.nsoil) + " exceeds the column limit",
           [&] { no::run_noah(k, cols); });
  }
  {
    namespace mp = phys::noahmp;
    mp::NoahmpKernel k{};
    k.nsoil = mp::kMaxSoilLayers + 1;
    expect("Noah-MP soil", "Noah-MP: num_soil_layers", [&] { mp::run_noahmp(k, cols); });
    k.nsoil = mp::kMaxSoilLayers;
    k.nsnow = mp::kMaxSnowLayers + 1;
    expect("Noah-MP snow", "Noah-MP: snow layers", [&] { mp::run_noahmp(k, cols); });
    mp::NoahmpInitKernel ki{};
    ki.nsoil = mp::kMaxSoilLayers + 1;
    expect("Noah-MP init", "Noah-MP: num_soil_layers", [&] { mp::run_noahmp_init(ki, cols); });
  }
  {
    phys::noah::NoahTables t{};
    for (int c = 0; c < phys::noah::kMaxVegCats; ++c) t.maxalb[c] = real(c + 1);
    for (int v : {0, 51, 61})
      expect("LSMINIT MAXALB", "IVGTYP = " + std::to_string(v) + " (outside 1 .. 50",
             [&] { phys::noah::lsminit_maxalb(t, v); });
    if (phys::noah::lsminit_maxalb(t, 1) != real(1) || phys::noah::lsminit_maxalb(t, 50) != real(50)) {
      std::printf("FAIL LSMINIT MAXALB: IVGTYP 1 / 50 do not read MAXALB(1) / MAXALB(50)\n");
      ++fails;
    }
  }
  std::printf("%s (%d failures)\n", fails ? "FAIL" : "PASS", fails);
  return fails ? 1 : 0;
}
