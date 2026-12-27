// SPDX-License-Identifier: GPL-3.0-or-later
#include "wrf_io/wrf_schema.hpp"
#include "core/strings.hpp"

#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <fstream>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>
#include <tuple>

namespace cppwrf::wrf_io {

namespace {

std::vector<std::string> split(const std::string& s, char sep) {
  std::vector<std::string> out;
  std::string cur;
  for (char c : s) {
    if (c == sep) {
      out.push_back(cur);
      cur.clear();
    } else {
      cur += c;
    }
  }
  out.push_back(cur);
  return out;
}

std::vector<SchemaCond> parse_conds(const std::string& s) {
  std::vector<SchemaCond> out;
  if (s.empty() || s == "-") return out;
  for (const std::string& c : split(s, '|')) {
    std::vector<std::string> p = split(c, '.');
    if (p.size() < 3) throw std::runtime_error("schema: bad condition " + c);
    std::string val = p[2];
    for (std::size_t k = 3; k < p.size(); ++k) val += "." + p[k];  // real values / .TRUE.
    out.push_back({p[0], p[1], val});
  }
  return out;
}

std::string rtrim(std::string s) {
  while (!s.empty() && (s.back() == ' ' || s.back() == '\0')) s.pop_back();
  return s;
}

bool is_true(const std::string& v) {
  std::string t = to_lower(v);
  if (!t.empty() && t[0] == '.') t = t.substr(1);
  return !t.empty() && t[0] == 't';
}

}  // namespace

WrfConfig::WrfConfig(const Namelist& nl, const std::map<std::string, std::pair<std::string, std::string>>& defaults,
                     int dom, const std::map<std::string, std::string>* entries)
    : nl_(nl), defaults_(defaults), entries_(entries), dom_(dom) {}

std::string WrfConfig::get(const std::string& name0, int dom) const {
  if (dom == 0) dom = dom_;
  const std::string name = to_lower(name0);
  // the derived values are this domain's (model_config_rec%x(dom_)): another domain's entry of a max_domains option
  // is its namelist value or the Registry default
  const bool other_domain = dom != dom_ && entries_ && [&] {
    auto e = entries_->find(name);
    return e != entries_->end() && e->second == "max_domains";
  }();
  auto dv = other_domain ? derived_.end() : derived_.find(name);
  if (dv != derived_.end()) return dv->second;
  auto d = defaults_.find(name);
  if (d != defaults_.end() && d->second.first != "derived") {
    if (entries_) {  // WRF's namelist read
      auto e = entries_->find(name);
      const std::vector<std::string> v = nl_.values(d->second.first, name);
      std::size_t at = e != entries_->end() && e->second == "max_domains" ? std::size_t(dom - 1) : 0;
      // initial_config (frame/module_configure.F): mp_physics(i) = mp_physics(max_dom) for every domain
      if (name == "mp_physics") at = std::size_t(std::max(1, integer("max_dom")) - 1);
      return at < v.size() && !v[at].empty() ? v[at] : d->second.second;  // "": a null value
    }
    auto r = nl_.raw(d->second.first, name, dom);
    if (r) return *r;
    return d->second.second;
  }
  return d == defaults_.end() ? std::string() : d->second.second;
}

double WrfConfig::value(const std::string& name, int dom, bool real4) const {
  std::string v = get(name, dom);
  if (v.empty()) return 0;
  std::string t = to_lower(v);
  if (!t.empty() && t[0] == '.') t = t.substr(1);
  if (!t.empty() && (t[0] == 't' || t[0] == 'f')) return t[0] == 't';  // a logical: [.]T... or [.]F...
  for (char& c : v)
    if (c == 'd' || c == 'D') c = 'e';
  return real4 ? double(std::strtof(v.c_str(), nullptr)) : std::strtod(v.c_str(), nullptr);
}

bool WrfConfig::logical(const std::string& name, int dom) const { return is_true(get(name, dom)); }

namespace {
// setup_physics_suite's change_to_lower_case(TRIM(physics_suite)): the namelist value without its quotes (a doubled
// quote is one), the trailing blanks dropped (leading and inner ones stay), lower case
std::string physics_suite_name(const std::string& raw) {
  std::string s = raw;
  if (s.size() >= 2 && (s.front() == '\'' || s.front() == '"') && s.back() == s.front()) {
    const char q = s.front();
    std::string in;
    for (std::size_t i = 1; i + 1 < s.size(); ++i) {
      in += s[i];
      if (s[i] == q && i + 2 < s.size() && s[i + 1] == q) ++i;
    }
    s = in;
  }
  while (!s.empty() && s.back() == ' ') s.pop_back();
  for (char& ch : s)
    if (ch >= 'A' && ch <= 'Z') ch = char(ch - 'A' + 'a');
  return s;
}
}  // namespace

bool physics_suite_known(const std::string& suite) {
  const std::string t = physics_suite_name(suite);
  return t == "none" || t == "conus" || t == "tropical";
}

int physics_suite_option(std::string suite, const std::string& option, int value) {
  if (value != -1) return value;
  suite = physics_suite_name(suite);
  static const std::map<std::string, std::map<std::string, int>> suites = {
      {"conus", {{"mp_physics", 8}, {"cu_physics", 6}, {"ra_lw_physics", 4}, {"ra_sw_physics", 4},
                 {"bl_pbl_physics", 2}, {"sf_sfclay_physics", 2}, {"sf_surface_physics", 2}}},
      {"tropical", {{"mp_physics", 6}, {"cu_physics", 16}, {"ra_lw_physics", 4}, {"ra_sw_physics", 4},
                    {"bl_pbl_physics", 1}, {"sf_sfclay_physics", 1}, {"sf_surface_physics", 2}}}};
  auto it = suites.find(suite);
  if (it == suites.end()) return value;
  auto o = it->second.find(option);
  return o == it->second.end() ? value : o->second;
}

std::string physics_domain_consistency(const WrfConfig& c, int max_dom) {
  const std::string suite = c.get("physics_suite");
  // setup_physics_suite (module_check_a_mundo.F:3138-3201): 'none', 'CONUS', 'tropical', else fatal
  if (!physics_suite_known(suite)) return "Unrecognized physics suite";
  auto opt = [&](const char* o, int id) {
    const int v = c.integer(o, id);
    return std::string(o) == "gwd_opt" ? v : physics_suite_option(suite, o, v);
  };
  for (int id = 2; id <= max_dom; ++id) {
    if (!c.logical("grid_allowed", id)) continue;
    for (const char* o : {"sf_surface_physics", "sf_sfclay_physics", "ra_lw_physics", "ra_sw_physics"})
      if (opt(o, id) != opt(o, 1)) return std::string(o) + " must be equal for all domains";
    for (const char* o : {"bl_pbl_physics", "gwd_opt", "cu_physics"})
      if (opt(o, id) != opt(o, 1) && opt(o, id) != 0) return std::string(o) + " must be equal for all domains (or = zero)";
  }
  return "";
}

void derive_config(WrfConfig& c, int max_dom, bool real_exe) {
  const std::string suite = c.get("physics_suite");
  // a domain's physics option after setup_physics_suite (-1: the suite's scheme; no suite: no package)
  auto phys_opt = [&](const char* opt, int id) { return std::max(0, physics_suite_option(suite, opt, c.integer(opt, id))); };
  // check_nml_consistency loops over 1..max_dom; this domain is one of them also when the namelist has fewer
  const int ndom = std::max(max_dom, c.domain());
  for (const char* p : {"mp_physics", "cu_physics", "ra_lw_physics", "ra_sw_physics", "sf_sfclay_physics",
                        "sf_surface_physics", "bl_pbl_physics"}) {
    const int v = c.integer(p);
    const int w = std::max(0, physics_suite_option(suite, p, v));  // no suite: -1 is no package
    if (w != v) c.set(p, std::to_string(w));
  }
  // set_physics_rconfigs (module_check_a_mundo.F:3588-3612): num_soil_layers follows domain 1's land surface model
  // whatever the namelist says (WRF v4.8.0 run G9F6A5: Noah with num_soil_layers = 5 writes 4 soil layers; G9F6A0:
  // no land surface model with 4 writes 5)
  {
    const int n = c.integer("num_soil_layers");
    int k = n;
    switch (phys_opt("sf_surface_physics", 1)) {
      case 0: case 1: k = 5; break;                   // NOLSMSCHEME, SLABSCHEME
      case 2: case 4: case 6: k = 4; break;           // LSMSCHEME, NOAHMPSCHEME, CTSMSCHEME
      case 3: k = (n == 6 || n == 9) ? n : 6; break;  // RUCLSMSCHEME
      case 5: k = 10; break;                          // CLMSCHEME
      case 7: k = 2; break;                           // PXLSMSCHEME
      case 8: k = 3; break;                           // SSIBSCHEME
      default: break;
    }
    if (k != n) c.set("num_soil_layers", std::to_string(k));
  }
  // check_nml_consistency (module_check_a_mundo.F:248-251): a specified boundary on domain 1 sets spec_zone = 1 and
  // relax_zone = spec_bdy_width - 1 whatever the namelist says (lbc_fcx_gcx's FCX / GCX, the feedback's margin)
  if (c.logical("specified", 1)) {
    c.set("spec_zone", "1");
    c.set("relax_zone", std::to_string(c.integer("spec_bdy_width") - 1));
  }
  // check_nml_consistency (module_check_a_mundo.F:289-312): a nest's km_opt / diff_opt of -1 (no namelist column)
  // takes domain 1's
  if (c.domain() > 1)
    for (const char* o : {"km_opt", "diff_opt"})
      if (c.integer(o) == -1) c.set(o, std::to_string(c.integer(o, 1)));
  // check_nml_consistency (module_check_a_mundo.F:1852-1890): the cumulus, shallow cumulus and gravity wave drag
  // packages are allocated on every domain when any domain uses the scheme (gwd_used 3 over 1)
  {
    bool cu = false, shcu = false;
    int gwd = 0;
    for (int id = 1; id <= ndom; ++id) {
      cu = cu || phys_opt("cu_physics", id) != 0;
      shcu = shcu || c.integer("shcu_physics", id) != 0;
      if (c.integer("gwd_opt", id) == 1) gwd = 1;
    }
    for (int id = 1; id <= ndom; ++id)
      if (c.integer("gwd_opt", id) == 3) gwd = 3;
    c.set("cu_used", cu ? "1" : "0");
    c.set("shcu_used", shcu ? "1" : "0");
    c.set("gwd_used", std::to_string(gwd));
    // gwd_diags_used (module_check_a_mundo.F:1894-1898): 3 with gwd_used = 3 and gwd_diags = 1 (package gwd_diags_used_3)
    c.set("gwd_diags_used", gwd == 3 && c.integer("gwd_diags") == 1 ? "3" : "0");
  }
  // check_nml_consistency (module_check_a_mundo.F:1063-1077): sf_urban_physics is the innermost domain's on every domain
  // (the model's own options are WrfHistory's, which sets them so)
  if (real_exe) c.set("sf_urban_physics", c.get("sf_urban_physics", ndom));
  // check_nml_consistency (module_check_a_mundo.F:1207-1218): the obsolete stoch_vertstruc_opt = 1 of any domain sets
  // skebs_vertstruc = 1
  for (int id = 1; id <= ndom; ++id)
    if (c.integer("stoch_vertstruc_opt", id) == 1) c.set("skebs_vertstruc", "1");
  // check_nml_consistency (module_check_a_mundo.F:1676-1701): with grid_sfdda = 1 on any domain a nest's rinblw of -1
  // is domain 1's
  if (c.domain() > 1 && c.num("rinblw") == -1)
    for (int id = 1; id <= ndom; ++id)
      if (c.integer("grid_sfdda", id) == 1) {
        c.set("rinblw", c.get("rinblw", 1));
        break;
      }
  c.set("aercu_used", c.integer("aercu_opt") > 0 ? "1" : "0");
  c.set("fft_used", "0");
  c.set("cam_used", "0");
  c.set("use_wps_input", real_exe ? "1" : "0");
  // check_nml_consistency (WRF 4.8): ghg_input is reset to 0 when a domain has no shortwave radiation (after
  // setup_physics_suite)
  if (c.integer("ghg_input") == 1)
    for (int id = 1; id <= ndom; ++id)
      if (phys_opt("ra_sw_physics", id) == 0) c.set("ghg_input", "0");
  // check_nml_consistency (module_check_a_mundo.F:2514-2526): MYNN mixing scalars, number concentrations or aerosols
  // turns this domain's scalar_pblmix off (the history attribute SCALAR_PBLMIX)
  if (c.integer("bl_pbl_physics") == 5 && (c.integer("bl_mynn_mixscalars") == 1 || c.integer("bl_mynn_mixnumcon") == 1 ||
                                           c.integer("bl_mynn_mixaerosols") == 1))
    c.set("scalar_pblmix", "0");
  // check_nml_consistency (module_check_a_mundo.F:3566-3612): domain 1's RRTMG gives the ozone / aerosol climatology
  // dimensions (levsiz, alevsiz, no_src_types)
  {
    const int lw = phys_opt("ra_lw_physics", 1), sw = phys_opt("ra_sw_physics", 1);
    if (lw == 4 || sw == 4 || lw == 14 || sw == 14 || lw == 24 || sw == 24) {
      c.set("levsiz", "59");
      c.set("alevsiz", "12");
      c.set("no_src_types", "6");
    }
  }
  // MYNN EDMF options only with the MYNN PBL (bl_pbl_physics = 5)
  if (c.integer("bl_pbl_physics") != 5) {
    c.set("bl_mynn_edmf", "0");
    c.set("bl_mynn_edmf_dd", "0");
    c.set("bl_mynn_output", "0");
  }
  // cu_diag = 1 exactly for the Grell schemes and KF-CuP (GD 93, GFL 3, KF-CuP 10, G3 5)
  {
    const int cu = c.integer("cu_physics");
    c.set("cu_diag", cu == 93 || cu == 3 || cu == 10 || cu == 5 ? "1" : "0");
  }
  // check_a_mundo (real.exe and wrf.exe, module_check_a_mundo.F:1390-1398): MSKF on a domain sets its
  // cu_rad_feedback = .true. and icloud (one value for every domain) = 1
  for (int id = 1; id <= ndom; ++id)
    if (phys_opt("cu_physics", id) == 11) c.set("icloud", "1");
  if (c.integer("cu_physics") == 11) c.set("cu_rad_feedback", ".true.");
  // phy_init (module_physics_init.F:1192-1206, wrf.exe only): icloud_cu = 2 for KF with cu_rad_feedback and for
  // MSKF (11), 1 for the Grell schemes with cu_rad_feedback, else 0 (the history attribute ICLOUD_CU)
  if (!real_exe) {
    const int cu = c.integer("cu_physics");
    int icloud_cu = 0;
    if (c.logical("cu_rad_feedback")) icloud_cu = cu == 1 ? 2 : (cu == 3 || cu == 5 || cu == 93) ? 1 : 0;
    if (cu == 11) icloud_cu = 2;
    c.set("icloud_cu", std::to_string(icloud_cu));
  }
  // check_a_mundo: mp_physics 28 / 29 have their own fog settling, grav_settling is reset to 0 (the history
  // attribute GRAV_SETTLING)
  if (c.integer("mp_physics") == 28 || c.integer("mp_physics") == 29) c.set("grav_settling", "0");
  // mfshconv only with the QNSE PBL (bl_pbl_physics = 4)
  if (c.integer("bl_pbl_physics") != 4) c.set("mfshconv", "0");
  // check_a_mundo (module_check_a_mundo.F:3429-3518): mp_physics 17 becomes 18 with 2-moment, hail, CCN and graupel
  // + hail volume; with 18 the unset (-1) NSSL options take their defaults (the packages nssl2mconc, nssl_hail,
  // nssl_ccn_opt, nssl_hailvol)
  for (int id = 1; id <= max_dom; ++id) {
    const int mp = c.integer("mp_physics", id);
    if (mp == 17) {
      c.set("mp_physics", "18");  // max_dom 1 (NSSL with nests is rejected)
      c.set("nssl_2moment_on", "1"); c.set("nssl_hail_on", "1"); c.set("nssl_ccn_on", "1");
      c.set("nssl_density_on", "2");
    }
    if (mp == 17 || mp == 18) {
      if (c.integer("nssl_ccn_on") < 0) c.set("nssl_ccn_on", "1");
      if (c.integer("nssl_2moment_on") < 0) c.set("nssl_2moment_on", "1");
      if (c.integer("nssl_hail_on") < 0) c.set("nssl_hail_on", c.integer("nssl_2moment_on") == 0 ? "2" : "1");
      if (c.integer("nssl_density_on") < 0) c.set("nssl_density_on", c.integer("nssl_hail_on") == 1 ? "2" : "1");
    }
  }
  // check_a_mundo: a domain without NSSL microphysics (mp_physics 18, or 17, 19, 21, 22 which become 18) turns the
  // NSSL options off (the scalar packages QNDROP, QZRAIN, ... depend on them)
  for (int id = 1; id <= max_dom; ++id) {
    const int mp = c.integer("mp_physics", id);
    if (mp != 17 && mp != 18 && mp != 19 && mp != 21 && mp != 22)
      for (const char* o : {"nssl_2moment_on", "nssl_hail_on", "nssl_density_on", "nssl_3moment", "nssl_ccn_on"})
        c.set(o, "0");
  }
  // check_a_mundo: nwp_diagnostics = 1 turns do_radar_ref on (module_check_a_mundo.F:2119); compute_radar_ref (the
  // package radar_refl: REFL_10CM, REFD_MAX) with do_radar_ref = 1 or a domain with mp_physics MILBRANDT2MOM (9) or
  // NSSL_2MOM (18) (module_check_a_mundo.F:3528-3536)
  if (c.integer("nwp_diagnostics") == 1) c.set("do_radar_ref", "1");
  {
    bool on = c.integer("do_radar_ref") == 1;
    for (int id = 1; id <= max_dom; ++id) on = on || c.integer("mp_physics", id) == 9 || c.integer("mp_physics", id) == 18;
    c.set("compute_radar_ref", on ? "1" : "0");
  }
  // check_nml_consistency (module_check_a_mundo.F:1124-1146): the bucket and prec_acc packages
  c.set("bucketr_opt", c.num("bucket_mm") > 0 ? "1" : "0");
  c.set("bucketf_opt", c.num("bucket_j") > 0 ? "1" : "0");
  {
    bool on = false;
    for (int id = 1; id <= max_dom; ++id) on = on || c.num("prec_acc_dt", id) > 0;
    c.set("prec_acc_opt", on ? "1" : "0");
  }
  // check_nml_consistency (module_check_a_mundo.F:1598-1636): grid_fdda = 0 zeroes this domain's gfdda end and
  // interval, grid_sfdda = 0 with pxlsm_soil_nudge = 0 the sgfdda ones; then dyn_em/namelist_remappings_em.h
  // copies gfdda_* to the auxinput10 stream options and sgfdda_* to auxinput9's
  for (const auto& [stream, src, on] :
       {std::tuple<const char*, const char*, bool>{"auxinput10", "gfdda", c.integer("grid_fdda") != 0},
        {"auxinput9", "sgfdda", c.integer("grid_sfdda") != 0 || c.integer("pxlsm_soil_nudge") != 0}}) {
    for (const char* x : {"begin_d", "begin_h", "begin_m", "begin_s", "begin_y", "end_d", "end_h", "end_m", "end_s",
                          "end_y", "inname", "interval", "interval_d", "interval_h", "interval_m", "interval_s",
                          "interval_y"}) {
      const std::string k = std::string(x);
      const bool zeroed = !on && (k.rfind("end_", 0) == 0 || k.rfind("interval", 0) == 0);
      c.set(std::string(stream) + "_" + k, zeroed ? std::string("0") : c.get(std::string(src) + "_" + k));
    }
    c.set(std::string("io_form_") + stream, c.get(std::string("io_form_") + src));
  }
  // wrf.exe: seed_dim from random_seed(size=...) of gfortran's runtime
  if (!real_exe) c.set("seed_dim", "8");
  // check_a_mundo (module_check_a_mundo.F:1148-1252): the stochastic schemes on any domain give the derived
  // skebs_on (also stoch_force_opt = 1, perturb_bdy = 1), sppt_on, rand_perturb_on, spp_on (spp, spp_conv, spp_pbl,
  // spp_lsm); the random fields have e_vert(1) levels (num_stoch_levels)
  {
    int skebs = 0, sppt = 0, rnd = 0, spp = 0;
    for (int id = 1; id <= max_dom; ++id) {
      if (c.integer("skebs", id) != 0 || c.integer("stoch_force_opt", id) == 1) skebs = 1;
      if (c.integer("sppt", id) != 0) sppt = 1;
      if (c.integer("rand_perturb", id) != 0) rnd = 1;
      if (c.integer("spp", id) != 0 || c.integer("spp_conv", id) != 0 || c.integer("spp_pbl", id) != 0 ||
          c.integer("spp_lsm", id) != 0)
        spp = 1;
    }
    if (c.integer("perturb_bdy") == 1) skebs = 1;
    c.set("skebs_on", std::to_string(skebs));
    c.set("sppt_on", std::to_string(sppt));
    c.set("rand_perturb_on", std::to_string(rnd));
    c.set("spp_on", std::to_string(spp));
    if (!c.get("e_vert", 1).empty()) c.set("num_stoch_levels", c.get("e_vert", 1));
  }
  // check_a_mundo (module_check_a_mundo.F:2156-2174): with the adaptive time step BMJ, the SAS schemes and Tiedtke
  // (d01's cu_physics: cu_physics(1), also in a nest's configuration) run every step, cudt = 0 on every domain
  if (!real_exe && c.logical("use_adaptive_time_step")) {
    const int cu = phys_opt("cu_physics", 1);
    if (cu == 2 || cu == 4 || cu == 94 || cu == 95 || cu == 14 || cu == 96 || cu == 6) c.set("cudt", "0");
  }
}

WrfSchema WrfSchema::load(const std::string& path) {
  std::ifstream f(path);
  if (!f) throw std::runtime_error("schema: cannot open " + path);
  WrfSchema s;
  std::string line;
  while (std::getline(f, line)) {
    if (line.empty() || line[0] == '#') continue;
    std::vector<std::string> t = split(line, '\t');
    if (t[0] == "RCONFIG" && t.size() >= 5) {
      s.defaults_[to_lower(t[1])] = {t[3], t[4]};
      if (t.size() >= 6) s.entries_[to_lower(t[1])] = t[5];
    } else if ((t[0] == "VAR" || t[0] == "ARRAY4D") && t.size() >= 15) {
      SchemaVar v;
      v.array4d = t[0] == "ARRAY4D";
      v.varname = t[1]; v.dataname = rtrim(t[2]); v.type = t[3]; v.ndim = std::atoi(t[4].c_str());
      v.memorder = t[5]; v.stagger = t[6]; v.ntl = std::atoi(t[7].c_str());
      v.s1 = std::uint32_t(std::strtoul(t[8].c_str(), nullptr, 10));
      v.s2 = std::uint32_t(std::strtoul(t[9].c_str(), nullptr, 10));
      if (!t[10].empty())
        for (const std::string& d : split(t[10], ';')) {
          std::size_t c = d.find(':');
          v.dims.push_back({d.substr(0, c), c == std::string::npos ? "" : d.substr(c + 1)});
        }
      v.dimnames = split(t[11], ';');
      v.desc = rtrim(t[12].substr(0, 80)); v.units = rtrim(t[13].substr(0, 80));  // CHARACTER*80 in WRF
      v.desc_full = rtrim(t[12]);
      v.conds = parse_conds(t[14]);
      if (t.size() >= 17) { v.nest_down = t[15]; v.nest_up = rtrim(t[16]); }
      s.vars_.push_back(std::move(v));
    } else if (t[0] == "MEMBER" && t.size() >= 10) {
      SchemaMember m;
      m.array = t[1]; m.member = t[2]; m.conds = parse_conds(t[3]); m.dname = rtrim(t[4]);
      m.desc = rtrim(t[5].substr(0, 80)); m.units = rtrim(t[6].substr(0, 80));
      m.s1 = std::uint32_t(std::strtoul(t[7].c_str(), nullptr, 10));
      m.s2 = std::uint32_t(std::strtoul(t[8].c_str(), nullptr, 10));
      m.boundary = is_true(t[9]);
      s.members_.push_back(std::move(m));
    }
  }
  return s;
}

bool WrfSchema::in_use(const std::vector<SchemaCond>& conds, const WrfConfig& c) const {
  if (conds.empty()) return true;
  for (const SchemaCond& k : conds) {
    double a = c.num(k.opt), b;
    std::string v = to_lower(k.val);
    if (v == ".true.") b = 1;
    else if (v == ".false.") b = 0;
    else b = std::strtod(k.val.c_str(), nullptr);
    bool r = k.op == "EQ" ? a == b : k.op == "NE" ? a != b : k.op == "GT" ? a > b : k.op == "GE" ? a >= b
             : k.op == "LT" ? a < b : a <= b;
    if (r) return true;
  }
  return false;
}

namespace {

// dimension bound expressions of the allocs tables
long eval_bound(const std::string& e0, const WrfConfig& c, int ide, int jde, int kde) {
  std::string e;
  for (char ch : e0)
    if (ch != ' ') e += ch;
  if (e.empty()) return 1;
  if (e.front() == '(' && e.back() == ')') e = e.substr(1, e.size() - 2);
  auto atom = [&](const std::string& a) -> long {
    if (a == "ids" || a == "jds" || a == "kds") return 1;
    if (a == "ide") return ide;
    if (a == "jde") return jde;
    if (a == "kde") return kde;
    if (a.rfind("config_flags%", 0) == 0) return long(c.num(a.substr(13)));
    if (a.rfind("model_config_rec%", 0) == 0) return long(c.num(a.substr(17, a.find('(') - 17)));
    if (a == "sr_x" || a == "sr_y") return long(c.num(a));
    return std::strtol(a.c_str(), nullptr, 10);
  };
  if (e.rfind("MAX(", 0) == 0) {  // MAX(1,ide * sr_x)
    std::string in = e.substr(4, e.size() - 5);
    std::size_t comma = in.find(',');
    long a = eval_bound(in.substr(0, comma), c, ide, jde, kde);
    long b = eval_bound(in.substr(comma + 1), c, ide, jde, kde);
    return std::max(a, b);
  }
  std::size_t op = e.find_first_of("-*+", 1);
  if (op != std::string::npos) {
    long a = atom(e.substr(0, op)), b = eval_bound(e.substr(op + 1), c, ide, jde, kde);
    return e[op] == '-' ? a - b : e[op] == '+' ? a + b : a * b;
  }
  return atom(e);
}

// false: a memory order WRF's netCDF output does not take, or a zero-length dimension (not written)
bool fill_out(OutVar& o, const SchemaVar& v, const WrfConfig& c, int ide, int jde, int kde, int real_bytes) {
  o.type = v.type == "r" ? (real_bytes == 8 ? 'd' : 'f') : v.type == "d" ? 'd' : v.type == "i" ? 'i'
           : v.type == "l" ? 'l' : 'c';
  std::vector<std::size_t> lens;
  for (int k = 0; k < v.ndim && k < int(v.dims.size()); ++k) {
    long lo = eval_bound(v.dims[std::size_t(k)].first, c, ide, jde, kde);
    long hi = eval_bound(v.dims[std::size_t(k)].second, c, ide, jde, kde);
    lens.push_back(std::size_t(std::max(0L, hi - lo + 1)));
  }
  // WRF writes X fastest, then Y, then Z: NetCDF order (Z, Y, X)
  const std::string& mo = v.memorder;
  auto pos = [&](char L) { return int(mo.find(L)); };
  std::vector<int> order;
  if (v.ndim == 0) {
    o.memorder_att = "0  ";
  } else if (mo == "XZY" || mo == "XYZ") {
    order = {pos('Z'), pos('Y'), pos('X')};
    o.memorder_att = "XYZ";
  } else if (mo == "XY") {
    order = {pos('Y'), pos('X')};
    o.memorder_att = "XY ";
  } else if (mo == "Z") {
    order = {0};
    o.memorder_att = "Z  ";
  } else if (mo == "C" || mo == "CC") {
    // io_netcdf's GetDim takes 'c' and 'cc' (ExtOrder's bad-order status for 'cc' is not checked: written in the
    // memory order); 'cz', 'ccz', 'zz' fail GetDim and ext_ncd_write_field returns without the variable
    for (int k = int(mo.size()) - 1; k >= 0; --k) order.push_back(k);  // slowest first
    o.memorder_att = mo + std::string(3 - mo.size(), ' ');
  } else {
    return false;
  }
  for (std::size_t l : lens)
    if (l == 0) return false;
  for (int p : order) {
    o.dimnames.push_back(v.dimnames[std::size_t(p)]);
    o.dimlens.push_back(lens[std::size_t(p)]);
  }
  o.stagger = v.stagger;
  if (mo.find('X') != std::string::npos && mo.find('Y') != std::string::npos) {
    const std::string& n = o.name;
    if (n == "XLAT" || n == "XLONG") o.coordinates = "XLONG XLAT";
    else if (n == "XLAT_U" || n == "XLONG_U") o.coordinates = "XLONG_U XLAT_U";
    else if (n == "XLAT_V" || n == "XLONG_V") o.coordinates = "XLONG_V XLAT_V";
    else if (v.stagger == "X") o.coordinates = "XLONG_U XLAT_U XTIME";
    else if (v.stagger == "Y") o.coordinates = "XLONG_V XLAT_V XTIME";
    else o.coordinates = "XLONG XLAT XTIME";
  }
  return true;
}

}  // namespace

bool WrfSchema::out_var(const SchemaVar& v, const SchemaMember* m, const WrfConfig& c, int ide, int jde, int kde,
                        int real_bytes, OutVar& o) const {
  o = OutVar{};
  o.var = &v;
  if (m) {
    o.name = m->dname; o.desc = m->desc; o.units = m->units; o.member = m;
  } else {
    o.name = v.dataname;
    if (v.ntl > 0) o.name = o.name.substr(0, o.name.size() - 2);
    o.desc = v.desc; o.units = v.units;
  }
  return fill_out(o, v, c, ide, jde, kde, real_bytes);
}

std::vector<OutVar> WrfSchema::stream_vars(const WrfConfig& c, int ide, int jde, int kde, int real_bytes, int word,
                                           int bit, bool all_levels) const {
  const std::uint32_t mask = 1u << bit;
  auto on = [&](std::uint32_t s1, std::uint32_t s2) { return ((word == 0 ? s1 : s2) & mask) != 0; };
  std::vector<OutVar> out;
  for (const SchemaVar& v : vars_) {
    if (!in_use(v.conds, c)) continue;
    if (!all_levels && v.ntl > 0 && v.ntl / 100 != v.ntl % 100) continue;
    if (!v.array4d) {
      if (!on(v.s1, v.s2)) continue;
      OutVar o;
      o.name = v.dataname;
      if (v.ntl > 0 && !all_levels) o.name = o.name.substr(0, o.name.size() - 2);
      o.desc = v.desc; o.units = v.units; o.var = &v;
      if (fill_out(o, v, c, ide, jde, kde, real_bytes)) out.push_back(std::move(o));
    } else {
      // output_wrf.F:1453-1460: a scalar array's members by their own stream masks (streams_table, which
      // iofields_filename changes), not the array's
      std::set<std::string> seen;
      for (const SchemaMember& m : members_) {
        if (m.array != v.varname || seen.count(m.member) || !in_use(m.conds, c)) continue;
        seen.insert(m.member);
        if (!on(m.s1, m.s2)) continue;
        OutVar o;
        o.name = m.dname; o.desc = m.desc; o.units = m.units; o.var = &v; o.member = &m;
        if (fill_out(o, v, c, ide, jde, kde, real_bytes)) out.push_back(std::move(o));
      }
    }
  }
  return out;
}

namespace {

std::string rtrim_blanks(std::string s) {  // Fortran TRIM: trailing blanks only
  while (!s.empty() && s.back() == ' ') s.pop_back();
  return s;
}

// frame/module_domain.F get_fieldstr: field ix (1-based) of `in` between separators c. A separator search
// starts two characters after the previous separator (an empty field swallows the next separator). false
// (and "") when there is no such field or it is longer than noutstr + 1 characters.
bool get_fieldstr(int ix, char c, const std::string& in, long noutstr, std::string& out) {
  out.clear();
  const long len = long(rtrim_blanks(in).size());
  std::vector<long> dexes = {1};
  long prev = 1;
  while (dexes.size() < 1000) {  // MAX_DEXES
    const std::size_t p = prev <= len ? in.find(c, std::size_t(prev - 1)) : std::string::npos;
    if (p != std::string::npos && long(p) < len) {
      dexes.push_back(long(p) + 2);  // idex + prev
      prev = dexes.back() + 1;
    } else {
      dexes.push_back(len + 2);
    }
  }
  if (ix < 1 || ix >= int(dexes.size())) return false;
  const long a = dexes[std::size_t(ix - 1)], b = dexes[std::size_t(ix)];
  if ((b - 2) - a > noutstr || a == b) return false;
  if (b - 1 > a) out = in.substr(std::size_t(a - 1), std::size_t(b - 1 - a));
  return true;
}

std::string lower_az(std::string s) {  // change_to_lower_case: A-Z only
  for (char& ch : s)
    if (ch >= 'A' && ch <= 'Z') ch = char(ch - 'A' + 'a');
  return s;
}

}  // namespace

IofieldsResult WrfSchema::apply_iofields(const std::string& path, const WrfConfig& c) {
  IofieldsResult r;
  std::ifstream f(path);
  if (!f) {
    r.warning = true;
    r.message = "W A R N I N G : Problem opening " + path;
    return r;
  }
  auto warn = [&](const std::string& m) { r.warning = true; r.message = "W A R N I N G : " + m; };
  // set_mask / reset_mask (frame/pack_utils.c): stream e is bit e % 31 of word e / 31 (two words)
  auto change = [&](std::uint32_t& s1, std::uint32_t& s2, char op, int e, const std::string& dname) {
    if (e < 0 || e / 31 > 1) return;
    std::uint32_t& w = e / 31 == 0 ? s1 : s2;
    const std::uint32_t m = 1u << (e % 31);
    const std::uint32_t old = w;
    if (op == '+') w |= m;
    else if (op == '-') w &= ~m;
    if (w != old) r.changed.push_back({e, dname});
  };
  std::string inln;
  int lineno = 0, strmtyp_int = -1;  // strmtyp_int keeps the previous line's value for an unknown stream type
  while (std::getline(f, inln)) {
    if (!inln.empty() && inln.back() == '\r') inln.pop_back();  // a CRLF line ends the record
    if (inln.size() > 8000) inln.resize(8000);                     // CHARACTER*8000 inln
    if (rtrim_blanks(inln).empty()) break;  // keepgoing = LEN(TRIM(inln)) > 0: a blank line ends the file
    ++lineno;
    const std::string at = " Line " + std::to_string(lineno) + " of " + path;
    if (rtrim_blanks(inln).size() >= 8000) warn("Line too long." + at);
    if (inln.find('#') != std::string::npos) continue;  // a comment: '#' anywhere on the line
    bool noerr = true;
    std::string t1;
    noerr = get_fieldstr(1, ':', inln, 1, t1) && noerr;
    const char op = t1.empty() ? ' ' : t1[0];  // CHARACTER*1 op
    if (op != '+' && op != '-') warn(std::string("unknown operation ") + op + " (should be + or -)." + at);
    noerr = get_fieldstr(2, ':', inln, 1, t1) && noerr;
    const char strmtyp = t1.empty() ? ' ' : lower_az(t1.substr(0, 1))[0];
    if (strmtyp == 'h') strmtyp_int = 1;        // first_history
    else if (strmtyp == 'i') strmtyp_int = 26;  // first_input
    else warn(std::string("unknown stream type ") + strmtyp + "." + at);
    noerr = get_fieldstr(3, ':', inln, 3, t1) && noerr;
    std::string strmid;  // READ(strmid,'(I3)'): CHARACTER*3, blanks ignored
    for (char ch : t1.substr(0, 3))
      if (ch != ' ') strmid += ch;
    int istrm = 0;
    if (!strmid.empty()) {
      std::size_t k = strmid[0] == '+' || strmid[0] == '-' ? 1 : 0;
      if (k == strmid.size() || strmid.find_first_not_of("0123456789", k) != std::string::npos)
        throw std::runtime_error("iofields_filename " + path + ": bad stream id '" + t1 + "' at line " +
                                 std::to_string(lineno) + " (a Fortran read error in WRF)");
      istrm = std::atoi(strmid.c_str());
    }
    if (istrm < 0 || istrm > 25) warn("invalid stream id " + std::to_string(istrm) + " (should be 0 <= id <= 25)." + at);
    std::string fieldlst;
    noerr = get_fieldstr(4, ':', inln, 8000, fieldlst) && noerr;
    if (!noerr) {
      warn("Problem reading " + path + " at line " + std::to_string(lineno));
      continue;
    }
    const int e = strmtyp_int < 0 ? -1 : strmtyp_int + istrm - 1;
    int fieldno = 1;
    noerr = get_fieldstr(fieldno, ',', fieldlst, 8000, t1);
    while (noerr) {
      const std::string lookee = rtrim_blanks(lower_az(t1.substr(0, 256)));  // CHARACTER*256 lookee
      bool found = false;
      for (SchemaVar& v : vars_) {
        if (v.array4d) {  // a scalar array: its members in use
          for (SchemaMember& m : members_)
            if (m.array == v.varname && in_use(m.conds, c) && rtrim_blanks(lower_az(m.dname)) == lookee) {
              found = true;
              change(m.s1, m.s2, op, e, m.dname);
            }
          continue;
        }
        if (!in_use(v.conds, c)) continue;  // not allocated: not on the state variable list
        std::string dn = v.dataname;
        if (v.ntl > 0 && dn.size() >= 2) dn.resize(dn.size() - 2);
        if (rtrim_blanks(lower_az(dn)) == lookee) {
          found = true;
          change(v.s1, v.s2, op, e, v.dataname);
        }
      }
      if (!found) warn("Unable to modify mask for " + lookee + ".  Variable not found. File: " + path + " at line " +
                       std::to_string(lineno));
      ++fieldno;
      noerr = get_fieldstr(fieldno, ',', fieldlst, 256, t1);
    }
  }
  return r;
}

void apply_iofields_option(WrfSchema& s, const WrfConfig& c, const std::string& dir, const std::vector<int>& input_bits,
                           const std::vector<std::string>& not_computed) {
  std::string io = c.get("iofields_filename");
  if (io.size() >= 2 && (io.front() == '"' || io.front() == '\'') && io.back() == io.front())
    io = io.substr(1, io.size() - 2);
  if (rtrim_blanks(io).empty() || rtrim_blanks(io) == "NONE_SPECIFIED") return;
  if (io.front() != '/' && !dir.empty()) io = dir + "/" + io;
  const IofieldsResult r = s.apply_iofields(io, c);
  if (r.warning && !c.logical("ignore_iofields_warning"))  // modify_io_masks1: wrf_error_fatal
    throw std::runtime_error("iofields_filename: " + r.message +
                             " (WRF stops: set ignore_iofields_warning to true in namelist to ignore)");
  for (const auto& [bit, name] : r.changed)
    if (std::find(input_bits.begin(), input_bits.end(), bit) != input_bits.end())
      throw std::runtime_error("iofields_filename " + io + ": " + name +
                               (bit >= 25 ? " on input stream i:" + std::to_string(bit - 25)
                                          : " on history stream h:" + std::to_string(bit)) +
                               " is not supported (CPPWRF reads and writes these files whole)");
  // a variable the file adds to an output stream that the model does not compute (its record would hold zeros)
  auto lower = [](std::string x) {
    std::transform(x.begin(), x.end(), x.begin(), [](unsigned char ch) { return char(std::tolower(ch)); });
    return x;
  };
  for (const auto& [bit, name] : r.changed) {
    if (bit >= 25) continue;
    const std::string ln = lower(name);
    if (std::none_of(not_computed.begin(), not_computed.end(), [&](const std::string& n) { return lower(n) == ln; }))
      continue;
    for (const SchemaVar& v : s.vars())
      if (!v.array4d && lower(v.dataname) == ln && ((v.s1 >> bit) & 1u))
        throw std::runtime_error("iofields_filename " + io + ": " + name + " on output stream h:" + std::to_string(bit) +
                                 " is not supported (CPPWRF does not compute it for this configuration)");
  }
}

const SchemaVar* WrfSchema::find(const std::string& varname) const {
  for (const SchemaVar& v : vars_)
    if (v.varname == varname) return &v;
  return nullptr;
}

std::vector<const SchemaMember*> WrfSchema::boundary_members(const std::string& array, const WrfConfig& c) const {
  std::vector<const SchemaMember*> out;
  std::set<std::string> seen;
  for (const SchemaMember& m : members_) {
    if (m.array != array || seen.count(m.member) || !in_use(m.conds, c)) continue;
    seen.insert(m.member);
    if (m.boundary) out.push_back(&m);
  }
  return out;
}

std::vector<const SchemaMember*> WrfSchema::members_in_use(const std::string& array, const WrfConfig& c) const {
  std::vector<const SchemaMember*> out;
  std::set<std::string> seen;
  for (const SchemaMember& m : members_) {
    if (m.array != array || seen.count(m.member) || !in_use(m.conds, c)) continue;
    seen.insert(m.member);
    out.push_back(&m);
  }
  return out;
}

}  // namespace cppwrf::wrf_io
