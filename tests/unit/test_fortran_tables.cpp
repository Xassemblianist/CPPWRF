// SPDX-License-Identifier: GPL-3.0-or-later
// The table readers read numbers as Fortran's list-directed / NAMELIST input does (core/fortran_list.hpp): exponents
// with D, E or Q (2.00D+6 = 2000000, not 2), r*c repeats (19*0.45 = nineteen values), and an error for any token
// that is no Fortran number (std::stod / strtod took the prefix 1.76 of 1.76D-4). Checked on the helpers, on
// small Noah-MP (NoahmpTable.TBL), RUC (VEGPARM / SOILPARM / GENPARM.TBL) and P3 (p3_lookupTable_1) tables written
// here, and on Noah-MP's NINT of the soil time step (half away from zero, exact: 8388609.f is 8388609).
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <functional>
#include <string>
#include <vector>

#include <unistd.h>

#include "core/fortran_list.hpp"
#include "core/precision.hpp"
#include "phys/lsm_noahmp/noahmp_tables.hpp"
#include "phys/lsm_noahmp/noahmp_var.hpp"
#include "phys/lsm_ruc/ruc.hpp"
#include "phys/lsm_ruc/ruc_tables.hpp"
#include "phys/mp_p3/p3.hpp"

namespace fs = std::filesystem;
using cppwrf::real;
namespace fl = cppwrf::fortran_list;

namespace {
int fails = 0;
void check(bool ok, const std::string& what) {
  std::printf("%s %s\n", ok ? "ok  " : "FAIL", what.c_str());
  fails += !ok;
}
bool throws(const std::function<void()>& f) {
  try {
    f();
  } catch (const std::exception&) {
    return true;
  }
  return false;
}
void write(const fs::path& p, const std::string& text) {
  std::ofstream f(p);
  f << text;
}
}  // namespace

int run() {
  // ---- the helpers
  check(fl::real_value<double>("2.00D+6", "t") == 2.0e6, "2.00D+6 = 2000000");
  check(fl::real_value<double>("1.76D-4", "t") == 1.76e-4, "1.76D-4 = 1.76e-4");
  check(fl::real_value<double>("-1.25d+01", "t") == -12.5, "-1.25d+01 = -12.5");
  check(fl::real_value<double>("1.0+5", "t") == 1.0e5, "1.0+5 (exponent without letter) = 1e5");
  check(fl::real_value<double>("3q2", "t") == 300.0, "3q2 = 300");
  check(fl::real_value<double>(".5", "t") == 0.5 && fl::real_value<double>("5.", "t") == 5.0, ".5 and 5.");
  check(fl::real_value<float>("0.1", "t") == 0.1f, "real*4 0.1 rounded once");
  for (const char* bad : {"1.76x", "0x10", "inf", "nan", "", "1e", "1.0d", ".", "+", "1.0e+", "1,0", "--1"})
    check(throws([&] { (void)fl::real_value<double>(bad, "t"); }), std::string("'") + bad + "' refused as a real");
  check(fl::int_value("19", "t") == 19 && fl::int_value("-3", "t") == -3, "integers 19, -3");
  for (const char* bad : {"3.0", "3e0", "x", "", "1 2"})
    check(throws([&] { (void)fl::int_value(bad, "t"); }), std::string("'") + bad + "' refused as an integer");
  {
    std::vector<std::string> v;
    fl::expand_repeat("19*0.45", v, "t");
    fl::expand_repeat("'a*b'", v, "t");
    check(v.size() == 20 && v[0] == "0.45" && v[18] == "0.45" && v[19] == "'a*b'", "19*0.45 is 19 values, a quoted * "
          "is kept");
    check(throws([&] { fl::expand_repeat("3*", v, "t"); }), "the null value 3* refused");
    check(throws([&] { fl::expand_repeat("x*1", v, "t"); }), "x*1 refused");
    check(throws([&] { fl::expand_repeat("0*1", v, "t"); }), "0*1 refused");
  }

  const fs::path dir = fs::temp_directory_path() / ("cppwrf_test_fortran_tables_" + std::to_string(::getpid()));
  fs::create_directories(dir);

  // ---- Noah-MP: NAMELIST input of NoahmpTable.TBL
  namespace nm = cppwrf::phys::noahmp;
  auto noahmp = [&](const std::string& soil, const std::string& general) {
    write(dir / "NoahmpTable.TBL",
          "&noahmp_usgs_veg_categories\n VEG_DATASET_DESCRIPTION = \"USGS\"\n NVEG = 2\n/\n"
          "&noahmp_usgs_parameters\n ISURBAN = 1\n ISWATER = 2\n/\n"
          "&noahmp_stas_soil_categories\n SLTYPE = \"STAS\"\n SLCATS = 3\n/\n"
          "&noahmp_soil_stas_parameters\n" + soil + "/\n"
          "&noahmp_general_parameters\n" + general + "/\n");
    nm::NoahmpTables t{};
    const bool ok = nm::read_noahmp_tables((dir / "NoahmpTable.TBL").string(), "USGS", t);
    return std::make_pair(ok, t);
  };
  {
    auto [ok, t] = noahmp(" MAXSMC = 3*0.45\n BB = 2.79D0, 4.26d+0,\n  1.0+1\n", " CSOIL_DATA = 2.00D+6\n");
    check(ok && t.smcmax[1] == real(0.45) && t.smcmax[2] == real(0.45) && t.smcmax[3] == real(0.45),
          "Noah-MP MAXSMC = 3*0.45: three values");
    check(ok && t.bexp[1] == real(2.79) && t.bexp[2] == real(4.26) && t.bexp[3] == real(10.),
          "Noah-MP BB with D exponents and a continuation line");
    check(ok && t.csoil == real(2.0e6), "Noah-MP CSOIL_DATA = 2.00D+6 is 2000000");
  }
  check(throws([&] { (void)noahmp(" MAXSMC = 3*\n", " CSOIL_DATA = 2.0E6\n"); }), "Noah-MP null value refused");
  check(throws([&] { (void)noahmp(" MAXSMC = 0.45, 0.4x, 0.4\n", " CSOIL_DATA = 2.0E6\n"); }),
        "Noah-MP 0.4x refused");
  check(throws([&] { (void)noahmp(" MAXSMC = 3*0.45\n MAXSMC = 3*0.4\n", " CSOIL_DATA = 2.0E6\n"); }),
        "Noah-MP key given twice refused");
  check(throws([&] { (void)noahmp(" MAXSMC(2) = 0.45\n", " CSOIL_DATA = 2.0E6\n"); }),
        "Noah-MP element assignment refused");

  // ---- RUC: list-directed READ of VEGPARM / SOILPARM.TBL
  namespace rc = cppwrf::phys::ruc;
  auto ruc = [&](const std::string& satdk) {
    write(dir / "VEGPARM.TBL",
          "Vegetation Parameters\nUSGS-RUC\n2,1, 'ALBD SLMO SFEM SFZ0 ...'\n"
          "1, .17, .3, .92, .5, .3, 0, 200., 100., 42., 0.04, 4., 40., 'Urban'\n"
          "2, .19, .3, .92, .5, .3, 1, 70., 100., 36.25, 0.04, 4., 64., 'Crop'\n"
          "TOPT_DATA\n298.0\nCMCMAX_DATA\n0.2E-3\nCFACTR_DATA\n0.5D0\nRSMAX_DATA\n5000.0\n"
          "BARE\n19\nNATURAL\n5\nCROP\n2\nURBAN\n1\n");
    write(dir / "SOILPARM.TBL",
          "Soil Parameters\nSTAS-RUC\n2,1 'BB DRYSMC HC ...'\n"
          "1, 4.05, 0.002, 1.47, 0.395, 0.174, 0.121, " + satdk + ", 0.135E-3, 0.033, 0.92, 'SAND'\n"
          "2, 4.38, 0.035, 1.41, 0.421, 0.179, 0.090, 1.41E-5, 0.518E-4, 0.055, 0.82, 'LOAMY SAND'\n");
    write(dir / "GENPARM.TBL", "General Parameters\n");
    rc::RucTables t{};
    const std::string err = rc::read_ruc_tables(dir.string(), "USGS", t);
    return std::make_pair(err, t);
  };
  {
    auto [err, t] = ruc("1.76D-4");
    check(err.empty() && t.satdk[0] == real(1.76e-4) && t.cfactr_data == real(0.5),
          "RUC SATDK 1.76D-4 is 1.76e-4, CFACTR_DATA 0.5D0 (" + err + ")");
  }
  {
    auto [err, t] = ruc("1.76X-4");
    check(!err.empty(), "RUC SATDK 1.76X-4 refused (" + err + ")");
  }

  // ---- P3: list-directed READ (10,*) of p3_lookupTable_1.dat-v5.4_2momI
  namespace p3 = cppwrf::phys::mp_p3;
  auto p3table = [&](const std::string& last) {
    std::ofstream f(dir / "p3_lookupTable_1.dat-v5.4_2momI");
    f << " LOOKUP_TABLE_1-version:  5.4_2momI\n \n";
    for (int jj = 1; jj <= p3::densize; ++jj)
      for (int ii = 1; ii <= p3::rimsize; ++ii) {
        for (int i = 1; i <= p3::isize; ++i) {
          f << jj << ' ' << ii << ' ' << i;
          for (int n = 0; n < p3::tabsize; ++n) f << "    0.15624E-03";
          f << '\n';
        }
        for (int i = 1; i <= p3::isize; ++i)
          for (int j = 1; j <= p3::rcollsize; ++j)
            f << jj << ' ' << ii << ' ' << i << "    0.10000E-05    "
              << (jj == 1 && ii == 1 && i == 1 && j == 1 ? last : std::string("0.20000E-05")) << '\n';
      }
  };
  p3table("-1.25D+01");
  {
    const p3::P3Host<real> h = p3::p3_init<real>(dir.string());
    // (jj, ii, i, j, idx) = (1, 1, 1, 1, 2): densize * rimsize * isize * rcollsize
    check(h.itabcoll[std::size_t(p3::densize * p3::rimsize * p3::isize * p3::rcollsize)] == real(-12.5),
          "P3 collection value -1.25D+01 is -12.5");
  }
  p3table("-1.25X+01");
  check(throws([&] { (void)p3::p3_init<real>(dir.string()); }), "P3 -1.25X+01 refused");
  p3table("-1.25E+01  7.0");
  check(throws([&] { (void)p3::p3_init<real>(dir.string()); }), "P3 line with an extra value refused");

  // ---- Noah-MP's NINT (NoahmpDriverMainMod.F90: NINT(SOILTSTEP / DTBL))
  check(nm::nint_f(real(2.5)) == 3 && nm::nint_f(real(-2.5)) == -3 && nm::nint_f(real(2.4)) == 2, "NINT 2.5, -2.5, 2.4");
  if constexpr (sizeof(real) == 4) {
    check(nm::nint_f(8388609.f) == 8388609, "NINT(8388609.) = 8388609 in REAL*4");
    check(nm::nint_f(0.49999997f) == 0, "NINT(0.49999997) = 0 in REAL*4");
  } else {
    check(nm::nint_f(0.49999999999999994) == 0, "NINT(0.49999999999999994) = 0 in REAL*8");
  }

  fs::remove_all(dir);
  std::printf("%s\n", fails ? "FAILED" : "PASSED");
  return fails ? 1 : 0;
}

int main() {
  try {
    return run();
  } catch (const std::exception& e) {  // a reader that throws where a value was expected
    std::printf("FAIL uncaught: %s\nFAILED\n", e.what());
    return 1;
  }
}
