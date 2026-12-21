// SPDX-License-Identifier: GPL-3.0-or-later
// Inputs read as WRF reads them (the second physics audit wave): run.tiles is P or PxQ exactly; URBPARM.TBL values
// as Fortran list-directed input (D exponents, r*c repeats; a null value is an error); Noah's GENPARM.TBL by
// position after each heading record whatever its text, with Fortran numbers in GENPARM / SOILPARM / VEGPARM.TBL.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <string>
#include <vector>

#include <unistd.h>

#include "core/precision.hpp"
#include "core/tiles.hpp"
#include "phys/lsm_noah/noah_tables.hpp"
#include "phys/sf_urban/urban_tables.hpp"

namespace fs = std::filesystem;
using cppwrf::real;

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
}  // namespace

int main() {
  namespace tile = cppwrf::tile;
  // run.tiles
  check(tile::options("2x2").px == 2 && tile::options("2x2").py == 2, "run.tiles 2x2");
  check(tile::options("3").px == 3 && tile::options("3").py == 1, "run.tiles 3");
  check(tile::options("").px == 1, "run.tiles empty: serial");
  for (const char* bad : {"bad", "2x", "2x2junk", "x2", "2 x 2", "2y2"})
    check(throws([&] { tile::options(bad); }), std::string("run.tiles '") + bad + "' refused");

  // URBPARM values
  namespace urban = cppwrf::phys::urban;
  const std::vector<double> a = urban::urbparm_values(" 3*0.02D1", 3, "ALBR");
  check(a.size() == 3 && a[0] == double(real(0.2)) && a[2] == double(real(0.2)), "URBPARM 3*0.02D1 = 0.2 x 3");
  const std::vector<double> b = urban::urbparm_values(" 0.1, 0.2 0.3, ", 3, "ALBR");
  check(b[1] == double(real(0.2)) && b[2] == double(real(0.3)), "URBPARM 0.1, 0.2 0.3");
  check(throws([] { urban::urbparm_values(" 0.1,,0.3,0.4", 3, "ALBR"); }), "URBPARM null value ,, refused");
  check(throws([] { urban::urbparm_values(" ,0.1,0.3,0.4", 3, "ALBR"); }), "URBPARM leading comma refused");
  check(throws([] { urban::urbparm_values(" 2*, 0.3", 3, "ALBR"); }), "URBPARM r* refused");
  check(throws([] { urban::urbparm_values(" 0.1 0.2", 3, "ALBR"); }), "URBPARM too few values refused");
  check(throws([] { urban::urbparm_values(" 0.1 abc 0.2", 3, "ALBR"); }), "URBPARM word refused");

  // Noah tables
  const fs::path dir = fs::temp_directory_path() / ("cppwrf_test_aud2_inputs_" + std::to_string(::getpid()));
  fs::create_directories(dir);
  auto write = [&](const char* name, const std::string& text) { std::ofstream(dir / name) << text; };
  auto genparm = [](const std::string& csoil, const std::string& sbeta_head) {
    return "General Parameters\nSLOPE_DATA\n2\n0.1\n0.6\n" + sbeta_head + "\n-2.0\nFXEXP_DATA\n2.0\nCSOIL_DATA\n" + csoil +
           "\nSALP_DATA\n2.6\nREFDK_DATA\n2.0E-6\nREFKDT_DATA\n3.0\nFRZK_DATA\n0.15\nZBOT_DATA\n-8.0\nCZIL_DATA\n0.1\n"
           "SMLOW_DATA\n0.5\nSMHIGH_DATA\n3.0\nLVCOEF_DATA\n0.5\n";
  };
  write("SOILPARM.TBL", "Soil Parameters\nSTAS\n1,1   'BB      DRYSMC'\n1, 2.79,  0.010, -0.472, 0.339, 0.192, 0.069, "
                        "4.66D-5, 0.608E-6, 0.010, 0.92, 'SAND'\n");
  std::string veg = "Vegetation Parameters\nUSGS\n1,1, 'SHDFAC NROOT'\n1, .10, 1, 200., 999., 999.0, 0.04, 46., "
                    "1.00, 1.00, .880, .880, 0.15, 0.15, .50, .50, 0.00, 0.00, 'Urban and Built-Up Land'\n"
                    "TOPT_DATA\n298.0\nCMCMAX_DATA\n0.5D-3\nCFACTR_DATA\n0.5\nRSMAX_DATA\n5000.0\nBARE\n19\nNATURAL\n5\nCROP\n3\n";
  for (int n = 1; n <= 11; ++n) veg += "LCZ_" + std::to_string(n) + "\n" + std::to_string(50 + n) + "\n";
  write("VEGPARM.TBL", veg);
  namespace noah = cppwrf::phys::noah;
  noah::NoahTables t;
  write("GENPARM.TBL", genparm("2.00D+6", "SBETA_DATA"));
  bool ok = noah::read_noah_tables(dir.string(), "USGS", "STAS", t);
  check(ok && t.csoil_data == real(2.0e6), "GENPARM CSOIL_DATA 2.00D+6 = 2000000");
  check(ok && t.satdk[0] == real(4.66e-5), "SOILPARM SATDK 4.66D-5");
  check(ok && t.cmcmax_data == real(0.5e-3) && t.lcz[10] == 61 && t.natural == 5, "VEGPARM tail by position");
  write("GENPARM.TBL", genparm("2.00E+6", "sbeta_data (another heading)"));
  t = noah::NoahTables{};
  ok = noah::read_noah_tables(dir.string(), "USGS", "STAS", t);
  check(ok && t.sbeta_data == real(-2.0) && t.lvcoef_data == real(0.5), "GENPARM heading text ignored (by position)");
  write("GENPARM.TBL", genparm("2.00X+6", "SBETA_DATA"));
  check(throws([&] { noah::NoahTables u; noah::read_noah_tables(dir.string(), "USGS", "STAS", u); }),
        "GENPARM 2.00X+6 refused");
  fs::remove_all(dir);
  // WRF's own tables (optional: $CPPWRF_WRF_TABLES, a WRF run directory) read as before
  if (const char* wt = std::getenv("CPPWRF_WRF_TABLES"); wt && *wt) {
    for (const char* lu : {"USGS", "MODIFIED_IGBP_MODIS_NOAH", "NLCD40"}) {
      noah::NoahTables w;
      check(noah::read_noah_tables(wt, lu, "STAS", w) && w.lcz[10] > 0 && w.lvcoef_data == real(0.5),
            std::string("WRF's GENPARM / SOILPARM / VEGPARM.TBL with ") + lu);
    }
    for (int sfu : {1, 2, 3}) {
      urban::UrbanTables ut;
      urban::UrbanTableOptions uo;
      check(!throws([&] { urban::read_urban_table(std::string(wt) + "/URBPARM.TBL", 4, sfu, ut, uo); }),
            "WRF's URBPARM.TBL, sf_urban_physics " + std::to_string(sfu));
    }
  }
  std::printf("%s\n", fails ? "FAILED" : "PASSED");
  return fails ? 1 : 0;
}
