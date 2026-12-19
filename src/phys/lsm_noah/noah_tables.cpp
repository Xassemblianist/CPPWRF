// SPDX-License-Identifier: GPL-3.0-or-later
#include "phys/lsm_noah/noah_tables.hpp"
#include "core/fortran_list.hpp"
#include "core/parse_real.hpp"
#include "core/strings.hpp"

#include <algorithm>
#include <cctype>
#include <fstream>
#include <iostream>
#include <sstream>
#include <vector>

namespace cppwrf::phys::noah {

namespace {

// Tokenize a line separated by spaces or commas
std::vector<std::string> tokenize(const std::string& line) {
  std::vector<std::string> tokens;
  std::string cur;
  for (char c : line) {
    if (c == ',' || std::isspace(static_cast<unsigned char>(c))) {
      if (!cur.empty()) {
        tokens.push_back(cur);
        cur.clear();
      }
    } else {
      cur += c;
    }
  }
  if (!cur.empty()) tokens.push_back(cur);
  return tokens;
}

// the numbers of a record as Fortran's list-directed READ sees them (core/fortran_list.hpp: E / D / Q exponents, r*c
// repeats; quoted names are kept as tokens)
std::vector<std::string> fl_items(const std::string& line, const std::string& where) {
  std::vector<std::string> out;
  for (const std::string& t : tokenize(line)) fortran_list::expand_repeat(t, out, where);
  return out;
}

real fl_real(const std::string& tok, const std::string& where) { return fortran_list::real_value<real>(tok, where); }

// READ (19,*) X: the first value of the next record that has one (list-directed input skips blank records)
bool read_value_line(std::istream& f, std::string& tok, const std::string& where) {
  std::string line;
  while (std::getline(f, line)) {
    const std::vector<std::string> it = fl_items(line, where);
    if (!it.empty()) {
      tok = it[0];
      return true;
    }
  }
  return false;
}

bool read_real(std::istream& f, real& v, const std::string& where) {
  std::string tok;
  if (!read_value_line(f, tok, where)) return false;
  v = fl_real(tok, where);
  return true;
}

bool read_int(std::istream& f, int& v, const std::string& where) {
  std::string tok;
  if (!read_value_line(f, tok, where)) return false;
  v = fortran_list::int_value(tok, where);
  return true;
}

bool skip_record(std::istream& f) {  // READ (19,*) without a list: one record
  std::string line;
  return bool(std::getline(f, line));
}

// SOIL_VEG_GEN_PARM (module_sf_noahdrv.F:2318-2356): GENPARM.TBL by position, each value after one heading record
// whatever its text: two records, NUM_SLOPE, the slopes, then SBETA ... LVCOEF
bool read_genparm(const std::string& path, NoahTables& tables) {
  std::ifstream f(path);
  if (!f.is_open()) {
    std::cerr << "Cannot open GENPARM table: " << path << std::endl;
    return false;
  }
  const std::string where = path;
  int n_slope = 0;
  if (!skip_record(f) || !skip_record(f) || !read_int(f, n_slope, where)) return false;
  if (n_slope > kMaxSlopeCats || n_slope < 0) return false;  // WRF: 'NUM_SLOPE too large for slope_data array'
  tables.slpcats = n_slope;
  for (int i = 0; i < n_slope; ++i)
    if (!read_real(f, tables.slope_data[i], where)) return false;
  for (real* v : {&tables.sbeta_data, &tables.fxexp_data, &tables.csoil_data, &tables.salp_data, &tables.refdk_data,
                  &tables.refkdt_data, &tables.frzk_data, &tables.zbot_data, &tables.czil_data, &tables.smlow_data,
                  &tables.smhigh_data, &tables.lvcoef_data})
    if (!skip_record(f) || !read_real(f, *v, where)) {
      std::cerr << path << ": GENPARM.TBL ends before LVCOEF_DATA" << std::endl;
      return false;
    }
  return true;
}

bool read_soilparm(const std::string& path, const std::string& dataset, NoahTables& tables) {
  std::ifstream f(path);
  if (!f.is_open()) {
    std::cerr << "Cannot open SOILPARM table: " << path << std::endl;
    return false;
  }
  std::string line;
  bool found = false;
  while (std::getline(f, line)) {
    std::string t = trim(line);
    if (t == dataset) {
      found = true;
      break;
    }
  }
  if (!found) {
    std::cerr << "Soil dataset " << dataset << " not found in " << path << std::endl;
    return false;
  }
  if (!std::getline(f, line)) return false;
  auto tokens = fl_items(line, path);
  if (tokens.empty()) return false;
  int slcats = fortran_list::int_value(tokens[0], path);
  if (slcats > kMaxSoilCats) return false;  // WRF: 'Table sizes too small for value of SLCATS'
  tables.slcats = slcats;

  for (int lc = 0; lc < slcats; ++lc) {
    if (!std::getline(f, line)) return false;
    auto toks = fl_items(line, path);
    if (toks.size() < 11) return false;
    // Format: IINDEX, BB, DRYSMC, F11, MAXSMC, REFSMC, SATPSI, SATDK, SATDW, WLTSMC, QTZ
    real* dst[] = {&tables.bb[lc], &tables.drysmc[lc], &tables.f11[lc], &tables.maxsmc[lc], &tables.refsmc[lc],
                   &tables.satpsi[lc], &tables.satdk[lc], &tables.satdw[lc], &tables.wltsmc[lc], &tables.qtz[lc]};
    for (int c = 0; c < 10; ++c) *dst[c] = fl_real(toks[std::size_t(c + 1)], path);
  }
  return true;
}

bool read_vegparm(const std::string& path, const std::string& dataset, NoahTables& tables) {
  std::ifstream f(path);
  if (!f.is_open()) {
    std::cerr << "Cannot open VEGPARM table: " << path << std::endl;
    return false;
  }
  std::string line;
  bool found = false;
  while (std::getline(f, line)) {
    std::string t = trim(line);
    if (t == dataset) {
      found = true;
      break;
    }
  }
  if (!found) {
    std::cerr << "Vegetation dataset " << dataset << " not found in " << path << std::endl;
    return false;
  }
  if (!std::getline(f, line)) return false;
  auto tokens = fl_items(line, path);
  if (tokens.empty()) return false;
  int lucats = fortran_list::int_value(tokens[0], path);
  if (lucats > kMaxVegCats) return false;  // WRF: 'Table sizes too small for value of LUCATS'
  tables.lucats = lucats;

  for (int lc = 0; lc < lucats; ++lc) {
    if (!std::getline(f, line)) return false;
    auto toks = fl_items(line, path);
    if (toks.size() < 17) return false;
    // IINDEX, SHDTBL, NROTBL, RSTBL, RGLTBL, HSTBL, SNUPTBL, MAXALB,
    // LAIMINTBL, LAIMAXTBL, EMISSMINTBL, EMISSMAXTBL, ALBEDOMINTBL, ALBEDOMAXTBL,
    // Z0MINTBL, Z0MAXTBL, ZTOPVTBL, ZBOTVTBL
    tables.shdtbl[lc] = fl_real(toks[1], path);
    tables.nrotbl[lc] = fortran_list::int_value(toks[2], path);
    real* dst[] = {&tables.rstbl[lc], &tables.rgltbl[lc], &tables.hstbl[lc], &tables.snuptbl[lc], &tables.maxalb[lc],
                   &tables.laimintbl[lc], &tables.laimaxtbl[lc], &tables.emissmintbl[lc], &tables.emissmaxtbl[lc],
                   &tables.albedomintbl[lc], &tables.albedomaxtbl[lc], &tables.z0mintbl[lc], &tables.z0maxtbl[lc]};
    for (int c = 0; c < 13; ++c) *dst[c] = fl_real(toks[std::size_t(c + 3)], path);
    if (toks.size() >= 18 && toks[16][0] != '\'' && toks[16][0] != '"') {
      tables.ztopvtbl[lc] = fl_real(toks[16], path);
      tables.zbotvtbl[lc] = fl_real(toks[17], path);
    }
  }

  // module_sf_noahdrv.F:2146-2190: by position, each value after one heading record whatever its text: TOPT_DATA,
  // CMCMAX_DATA, CFACTR_DATA, RSMAX_DATA, BARE, NATURAL, two records (CROP), the LCZ_1 heading (a table of before
  // the LCZ classes has 'Vegetation Parameters' there: WRF stops), then LCZ_1 ... LCZ_11
  for (real* v : {&tables.topt_data, &tables.cmcmax_data, &tables.cfactr_data, &tables.rsmax_data})
    if (!skip_record(f) || !read_real(f, *v, path)) return false;
  if (!skip_record(f) || !read_int(f, tables.bare, path)) return false;
  if (!skip_record(f) || !read_int(f, tables.natural, path)) return false;
  if (!skip_record(f) || !skip_record(f) || !std::getline(f, line)) return false;
  if (line.rfind("Vegetation Parameters", 0) == 0) {
    std::cerr << "VEGPARM.TBL: dataset " << dataset << " lacks LCZ_1..LCZ_11 (older table?)" << std::endl;
    return false;
  }
  for (int n = 0; n < 11; ++n)
    if ((n > 0 && !skip_record(f)) || !read_int(f, tables.lcz[n], path)) {
      std::cerr << "VEGPARM.TBL: dataset " << dataset << " lacks LCZ_1..LCZ_11 (older table?)" << std::endl;
      return false;
    }
  return true;
}
}  // namespace

bool read_noah_tables(const std::string& table_dir,
                      const std::string& veg_dataset,
                      const std::string& soil_dataset,
                      NoahTables& tables) {
  std::string gen_path = table_dir + "/GENPARM.TBL";
  std::string soil_path = table_dir + "/SOILPARM.TBL";
  std::string veg_path = table_dir + "/VEGPARM.TBL";

  if (!read_genparm(gen_path, tables)) return false;
  if (!read_soilparm(soil_path, soil_dataset, tables)) return false;
  if (!read_vegparm(veg_path, veg_dataset, tables)) return false;
  return true;
}

}  // namespace cppwrf::phys::noah
