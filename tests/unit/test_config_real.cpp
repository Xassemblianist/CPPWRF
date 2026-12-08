// SPDX-License-Identifier: GPL-3.0-or-later
// Config::get_wrf_real / get_wrf_real_list (src/io/config.hpp), the reader of WRF's REAL namelist values: the FP32
// builds round the decimal once to float, as gfortran 14.2's namelist READ into a real*4 (strtof), the FP64 builds read
// the double (get_double). 60.000001907348633 is a decimal just above the midpoint of the floats 60.0 and 60.000004 whose nearest
// double is that midpoint: strtod and then a cast to float rounds it to even (60.0, 0x42700000), gfortran's real*4 READ
// gives 60.000004 (0x42700001). As lightning_start_seconds with a 60 s step, WRF real*4's LTNGACTTIME is then past the
// first step's window (module_lightning_driver.F:324: curr_secs <= LTNGACTTIME <= curr_secs + dt) and lightning
// starts on the second step; with the value rounded twice it would start on the first.
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <type_traits>
#include <vector>

#include "core/precision.hpp"
#include "io/config.hpp"

using cppwrf::real;
using cppwrf::io::Config;
using cppwrf::io::ConfigError;

namespace {
int fails = 0;
void check(bool ok, const char* what) {
  if (!ok) {
    ++fails;
    std::printf("FAIL %s\n", what);
  }
}
std::uint32_t bits(float f) {
  std::uint32_t u;
  std::memcpy(&u, &f, 4);
  return u;
}
}  // namespace

int main() {
  const Config cfg = Config::from_string(R"([phys]
lightning_start_seconds = 60.000001907348633
radt = +0.1
bad = 12.3.4
huge = 1e39
[diags]
press_levels = 60.000001907348633, 85000, -0.1
)");
  const double v = cfg.get_wrf_real("phys.lightning_start_seconds", 0.0);
  const std::vector<double> lv = cfg.get_wrf_real_list("diags.press_levels");
  check(lv.size() == 3, "get_wrf_real_list size");
  if constexpr (std::is_same_v<real, float>) {
    check(bits(real(v)) == 0x42700001u, "FP32 get_wrf_real: one rounding to real*4 (0x42700001)");
    check(v == double(real(v)), "FP32 get_wrf_real: a float value");
    check(bits(real(cfg.get_double("phys.lightning_start_seconds", 0.0))) == 0x42700000u,
          "the double read cast to float rounds twice (0x42700000)");
    check(lv.size() == 3 && bits(real(lv[0])) == 0x42700001u && lv[1] == 85000.0 && lv[2] == double(-0.1f),
          "FP32 get_wrf_real_list");
    check(cfg.get_wrf_real("phys.radt", 0.0) == double(0.1f), "FP32 get_wrf_real: a leading +");
    // the first step (curr_secs 0, dt 60) does not start the lightning, the second does
    const double act = double(real(v)), dt = 60.0;
    check(!(act >= 0.0 && act <= 0.0 + dt) && (act >= dt && act <= dt + dt), "lightning starts on the second step");
  } else {
    check(v == 60.000001907348633, "FP64 get_wrf_real: the double");
    check(lv.size() == 3 && lv[0] == 60.000001907348633 && lv[2] == -0.1, "FP64 get_wrf_real_list");
    check(cfg.get_wrf_real("phys.radt", 0.0) == 0.1, "FP64 get_wrf_real: a leading +");
  }
  // both builds: the default as given, a missing key without one, the checks of get_double
  check(cfg.get_wrf_real("phys.missing", 2.6) == 2.6, "get_wrf_real default");
  check(cfg.get_real4("phys.missing", 2.6) == 2.6, "get_real4 default");
  check(bits(float(cfg.get_real4("phys.lightning_start_seconds"))) == 0x42700001u, "get_real4");
  auto throws = [](auto f) {
    try {
      f();
    } catch (const ConfigError&) {
      return true;
    }
    return false;
  };
  check(throws([&] { (void)cfg.get_wrf_real("phys.missing"); }), "get_wrf_real: missing key");
  check(throws([&] { (void)cfg.get_wrf_real("phys.bad", 0.0); }), "get_wrf_real: a bad number");
  check(throws([&] { (void)cfg.get_real4("phys.huge", 0.0); }), "get_real4: outside real*4's range");
  check(throws([&] { (void)cfg.get_wrf_real_list("phys.missing"); }), "get_wrf_real_list: missing key");
  std::printf("%s\n", fails ? "test_config_real FAILED" : "test_config_real passed");
  return fails ? 1 : 0;
}
