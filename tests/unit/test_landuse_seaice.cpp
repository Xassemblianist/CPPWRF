// SPDX-License-Identifier: GPL-3.0-or-later
// landuse_init (cases/real_physics.cpp, phy_init's landuse_init of module_physics_init.F) at fractional sea-ice
// points (fractional_seaice = 1): ALBEDO = XICE*ALBBCK + (1-XICE)*0.08 and EMISS = XICE*EMBCK + (1-XICE)*0.98 in the
// build's REAL. FP32 builds: WRF v4.8.0 real*4's values at sea-ice points of the SU1 reference (V2 domain, run_SU1_r4
// wrfout at 00:00; ALBD 55 and SFEM .95 of MODIFIED_IGBP_MODIS_NOAH's 'Snow and Ice'), bit for bit; the double
// evaluation of the blend rounds every one of these to another float. FP64 builds: the same statements in double.
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include <unistd.h>

#include "cases/model.hpp"

namespace {
struct Ref {
  float xice, albedo, emiss;
};
// SEAICE, ALBEDO, EMISS of WRF real*4 (run_SU1_r4, 2026-10-12_00:00:00)
constexpr Ref kRefs[] = {
    {1.8628898e-01f, 1.6755582e-01f, 9.7441137e-01f}, {8.373835e-02f, 1.1935703e-01f, 9.774879e-01f},
    {4.6738285e-01f, 2.9966992e-01f, 9.6597856e-01f}, {3.3102232e-01f, 2.355805e-01f, 9.700694e-01f},
    {2.4388689e-01f, 1.9462684e-01f, 9.726834e-01f},  {2.051138e-01f, 1.764035e-01f, 9.738467e-01f},
    {5.2000743e-01f, 3.244035e-01f, 9.643998e-01f},   {4.6944922e-01f, 3.0064112e-01f, 9.659165e-01f},
    {7.379227e-02f, 1.1468236e-01f, 9.7778624e-01f},  {5.8843094e-01f, 3.5656255e-01f, 9.6234703e-01f},
    {3.571717e-01f, 2.4787071e-01f, 9.692849e-01f},   {6.572172e-02f, 1.10889204e-01f, 9.7802836e-01f},
    {7.042543e-02f, 1.1309995e-01f, 9.778873e-01f},   {7.055457e-01f, 4.1160652e-01f, 9.588336e-01f},
    {6.691156e-01f, 3.9448434e-01f, 9.599265e-01f},   {6.4774305e-01f, 3.8443926e-01f, 9.605677e-01f},
};

template <class T>
bool same(T a, T b) {
  return std::memcmp(&a, &b, sizeof(T)) == 0;
}
}  // namespace

int main() {
  namespace fs = std::filesystem;
  const fs::path dir = fs::temp_directory_path() / ("cppwrf_test_landuse_" + std::to_string(::getpid()));
  fs::create_directories(dir);
  {
    std::ofstream t(dir / "LANDUSE.TBL");
    t << "TESTLU\n2,1, 'ALBD   SLMO   SFEM   SFZ0 THERIN   SCFX   SFHC   '\nSUMMER\n"
         "1,     55.,   .95,   .95,   0.1,    5.,    0., 9.0e25, 'Snow and Ice'\n"
         "2,      8.,   1.0,   .98,  0.01,    6.,    0., 9.0e25, 'Water'\n";
  }
  std::vector<double> lu, xice, snowc;
  for (const Ref& r : kRefs) {
    lu.push_back(1.0);  // 'Snow and Ice' (ISICE), as at the reference points
    xice.push_back(double(r.xice));
    snowc.push_back(0.0);
  }
  const cppwrf::cases::LanduseInit li =
      cppwrf::cases::landuse_init(dir.string(), "TESTLU", 285, 75.0, 2, 1, lu, xice, snowc, 1, false, {}, {});
  fs::remove_all(dir);
  int bad = 0;
  for (std::size_t n = 0; n < std::size(kRefs); ++n) {
    const double x = xice[n];
    if constexpr (sizeof(cppwrf::real) == 4) {
      const float a = float(li.albedo[n]), e = float(li.emiss[n]);
      if (!same(a, kRefs[n].albedo) || !same(e, kRefs[n].emiss)) {
        std::printf("FAIL xice %.9g: albedo %.9g (WRF real*4 %.9g), emiss %.9g (%.9g)\n", x, a, kRefs[n].albedo, e,
                    kRefs[n].emiss);
        ++bad;
      }
    } else {
      const double a = (x * (55.0 / 100.0)) + ((1.0 - x) * 0.08), e = (x * 0.95) + ((1.0 - x) * 0.98);
      if (!same(li.albedo[n], a) || !same(li.emiss[n], e)) {
        std::printf("FAIL xice %.17g: albedo %.17g (%.17g), emiss %.17g (%.17g)\n", x, li.albedo[n], a, li.emiss[n], e);
        ++bad;
      }
    }
  }
  std::printf("%s: %zu sea-ice points (%s)\n", bad ? "FAIL" : "PASS", std::size(kRefs),
              sizeof(cppwrf::real) == 4 ? "against WRF real*4" : "double");
  return bad ? 1 : 0;
}
