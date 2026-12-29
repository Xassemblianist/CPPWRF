// SPDX-License-Identifier: GPL-3.0-or-later
// Real-data start (WRF dyn_em/start_em.F for a single domain, no restart, use_theta_m = 1):
// grid, base state, map factors, Coriolis, terrain, initial state and lateral boundaries from
// real.exe's wrfinput_d01 / wrfbdy_d01 (read by the io_netcdf readers).
//   - 1D vertical arrays (znw, znu, dnw, dn, rdnw, rdn, fnm, fnp, c1..c4, cf1..cfn) as stored.
//   - pb = c3h*mub + c4h + p_top; alb from t_init (start_em, max_dom = 1); phb, mub as stored.
//   - prognostic theta: THM = (T + t0)(1 + Rv/Rd qv) - t0 (Registry dataname "thm" for t).
//   - al from ph (hypsometric_opt of the namelist, default 2), p from al and theta_m.
//   - w = 0 in the input -> set_w_surface with the znw^2 fill (start_em w_needs_to_be_set).
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>
#include <memory>
#include <stdexcept>
#include <type_traits>

#include "cases/nest_from_parent.hpp"
#include "cases/model.hpp"
#include "cases/verified_run.hpp"
#include "core/constants.hpp"
#include "core/halo.hpp"
#include "core/tiles.hpp"
#include "dyn/lateral_bc.hpp"
#ifdef CPPWRF_HAVE_NETCDF
#include "io_netcdf/wrf_readers.hpp"
#include "wrf_io/global_atts.hpp"

#include <netcdf.h>
#endif

namespace cppwrf::cases {

#ifdef CPPWRF_HAVE_NETCDF
std::string wrfinput_scalar_name(const std::string& q) {
  static const std::map<std::string, const char*> names = {
      {"qv", "QVAPOR"}, {"qc", "QCLOUD"}, {"qr", "QRAIN"}, {"qi", "QICE"}, {"qs", "QSNOW"}, {"qg", "QGRAUP"},
      {"qh", "QHAIL"}, {"qni", "QNICE"}, {"qnr", "QNRAIN"}, {"qns", "QNSNOW"}, {"qng", "QNGRAUPEL"}, {"qir", "QIR"},
      {"qib", "QIB"}, {"qndrop", "QNDROP"}, {"qnh", "QNHAIL"}, {"qvolg", "QVGRAUPEL"}, {"qvolh", "QVHAIL"},
      {"qt", "CWM"}, {"qnc", "QNCLOUD"}, {"qnn", "QNCCN"}, {"qnwfa", "QNWFA"}, {"qnifa", "QNIFA"}, {"qnbca", "QNBCA"},
      {"qke_adv", "qke_adv"}};
  // tke: not read (Registry tke has the restart stream only, Registry.EM_COMMON:313: wrf.exe starts it at 0)
  auto it = names.find(q);
  return it == names.end() ? "" : it->second;
}

namespace {
// Base-state parameters (scalar variables T00, P00, TLP, TISO, TLP_STRAT, P_STRAT of wrfinput)
struct BaseParams { double t00, p00, a, tiso, a_strat, p_strat; };
BaseParams read_base_params(const std::string& path) {
  int nc = 0;
  if (nc_open(path.c_str(), NC_NOWRITE, &nc) != NC_NOERR) throw std::runtime_error("real: cannot open " + path);
  auto get = [&](const char* name) {
    int v = 0;
    double x = 0;
    if (nc_inq_varid(nc, name, &v) != NC_NOERR || nc_get_var_double(nc, v, &x) != NC_NOERR) {
      nc_close(nc);
      throw std::runtime_error(std::string("real: wrfinput lacks base-state parameter ") + name);
    }
    return x;
  };
  BaseParams b{get("T00"), get("P00"), get("TLP"), get("TISO"), get("TLP_STRAT"), get("P_STRAT")};
  nc_close(nc);
  return b;
}

// The worker's window of a file's 3-D variables (a decomposed run reads its patch and halo only)
io_netcdf::Window input_window(int nx, int ny) {
  if (!tile::tiled()) return io_netcdf::Window{};
  const tile::PatchBox w = tile::input_window(nx, ny);
  return io_netcdf::Window{w.i0, w.i1, w.j0, w.j1};
}

// A whole (Time = 1) variable of wrfinput as doubles; empty if absent.
std::vector<double> read_var_if_present(const std::string& path, const char* name, std::size_t n) {
  int nc = 0, v = 0;
  std::vector<double> out;
  if (nc_open(path.c_str(), NC_NOWRITE, &nc) != NC_NOERR) throw std::runtime_error("real: cannot open " + path);
  if (nc_inq_varid(nc, name, &v) == NC_NOERR) {
    out.resize(n);
    if (nc_get_var_double(nc, v, out.data()) != NC_NOERR) out.clear();
  }
  nc_close(nc);
  return out;
}

// "YYYY-MM-DD_HH:MM:SS" -> seconds between two times (proleptic Gregorian, UTC)
double seconds_between(const std::string& a, const std::string& b) {
  auto secs = [](const std::string& s) {
    int Y, M, D, h, mi, se;
    if (std::sscanf(s.c_str(), "%d-%d-%d_%d:%d:%d", &Y, &M, &D, &h, &mi, &se) != 6) {
      throw std::runtime_error("seconds_between: invalid date string '" + s + "' (expected YYYY-MM-DD_HH:MM:SS)");
    }
    const int y = Y - (M <= 2), era = (y >= 0 ? y : y - 399) / 400, yoe = y - era * 400;
    const int doy = (153 * (M + (M > 2 ? -3 : 9)) + 2) / 5 + D - 1, doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    const double days = double(era) * 146097 + doe - 719468;
    return days * 86400.0 + h * 3600.0 + mi * 60.0 + se;
  };
  return secs(b) - secs(a);
}
}  // namespace
#endif

#ifndef CPPWRF_HAVE_NETCDF
bool input_has_hypsometric_opt(const std::string&) { return true; }
void init_real_case(const io::Config&, Model&) { throw std::runtime_error("case = real needs NetCDF"); }
void init_real_aerosols(const io::Config&, Model&) { throw std::runtime_error("case = real needs NetCDF"); }
#else
// input_wrf reads MMINLU, ISWATER, ISLAKE, ISICE, ISURBAN and ISOILWATER from wrfbdy_d01 as from wrfinput_d01, with the
// same defaults (share/input_wrf.F:595-900): Model::bdy_landuse when the two files do not agree
static void read_bdy_landuse(Model& m, const io::Config& cfg, const io_netcdf::WrfBdyData& bd, const std::string& input) {
  using phys::driver::landuse_default;
  auto& b = m.bdy_landuse;
  b.mminlu = bd.mminlu;
  auto of = [&](const char* a, int def) {  // any stored value counts, as for wrf_get_dom_ti_integer
    const auto it = bd.landuse.find(a);
    return it == bd.landuse.end() ? def : it->second;
  };
  b.iswater = of("ISWATER", landuse_default(bd.mminlu, "ISWATER"));
  b.isice = of("ISICE", landuse_default(bd.mminlu, "ISICE"));
  b.isurban = of("ISURBAN", landuse_default(bd.mminlu, "ISURBAN"));
  b.islake = of("ISLAKE", -1);
  b.isoilwater = of("ISOILWATER", 14);
  int nc = 0;
  if (nc_open(input.c_str(), NC_NOWRITE, &nc) != NC_NOERR) throw std::runtime_error("real: cannot open " + input);
  std::string lu;
  std::size_t len = 0;
  if (nc_inq_attlen(nc, NC_GLOBAL, "MMINLU", &len) == NC_NOERR) {
    lu.assign(len, ' ');
    if (nc_get_att_text(nc, NC_GLOBAL, "MMINLU", lu.data()) != NC_NOERR) lu.clear();
    lu = lu.substr(0, lu.find('\0'));
  }
  auto att = [&](const char* a, int def) {
    int v = 0;
    return nc_get_att_int(nc, NC_GLOBAL, a, &v) == NC_NOERR ? v : def;
  };
  const int water = att("ISWATER", landuse_default(lu, "ISWATER")), urban = att("ISURBAN", landuse_default(lu, "ISURBAN"));
  const bool physics = b.iswater != water || b.isurban != urban;
  auto trim = [](std::string t) { while (!t.empty() && t.back() == ' ') t.pop_back(); return t; };
  b.differs = physics || trim(lu) != trim(b.mminlu) || b.isice != att("ISICE", landuse_default(lu, "ISICE")) ||
              b.islake != att("ISLAKE", -1) || b.isoilwater != att("ISOILWATER", 14);
  // a hold: input_wrf takes these from wrfbdy_d01 too (input_wrf.F:530-589), the files opened later carry them. The
  // reference that lifts it: QTL, tests/verify/refs/parent_input5_refs.txt
  std::string proj;
  for (const auto& [a, v] : bd.projection) {
    double x = 0;
    // an input without it: the Registry's 0, until the boundary file's value replaces it
    if (nc_get_att_double(nc, NC_GLOBAL, a.c_str(), &x) != NC_NOERR) x = 0;
    if (real(x) != real(v)) proj += " " + a;
  }
  nc_close(nc);
  if (!proj.empty())
    throw std::runtime_error("real: the projection attributes" + proj + " of wrfbdy_d01 and " + input + " differ, which is not "
                             "supported (not compared with WRF). Make both files with the same real.exe run");
  if (!b.differs) return;
  // a hold: compared with WRF from a start for the Noah LSM (QU) and, on one domain in real*8, for Noah-MP (QUN)
  const bool restart = !cfg.get_string("run.restart_file", "").empty();
  // MMINLU is read in every step too (module_first_rk_step_part1.F:567): Noah-MP and the fog settling use it, Noah does not
  const bool name_differs = trim(lu) != trim(b.mminlu);
  const long lsm = cfg.get_int("phys.sf_surface_physics", 0);
  if (restart || ((physics || name_differs) && cfg.get_int("phys.grav_settling", 0) > 0) ||
      ((physics || name_differs) && ((lsm > 2 && !(lsm == 4 && std::is_same_v<real, double> && !cfg.get_bool("real.several_domains", false))) || cfg.get_int("phys.sf_urban_physics", 0) != 0 ||
                              cfg.get_int("phys.sf_lake_physics", 0) != 0 || cfg.get_int("dfi.opt", 0) != 0)))
    throw std::runtime_error("real: the land-use attributes (MMINLU, ISWATER, ISLAKE, ISICE, ISURBAN, ISOILWATER) of wrfbdy_d01 "
                             "and " + input + " differ; WRF then changes them at the first boundary input, which is not "
                             "supported on a restart or with sf_surface_physics > 2 (Noah-MP: on nested runs and in the FP32 build), urban physics, the lake model, grav_settling or dfi_opt. "
                             "Make both files with the same real.exe run");
}

bool input_has_hypsometric_opt(const std::string& path) {
  int nc = 0, v = -1;
  if (nc_open(path.c_str(), NC_NOWRITE, &nc) != NC_NOERR) return true;  // no such file: the reader's own error
  if (nc_get_att_int(nc, NC_GLOBAL, "HYPSOMETRIC_OPT", &v) != NC_NOERR) v = -1;
  nc_close(nc);
  return v == 1 || v == 2;
}

void init_real_case(const io::Config& cfg, Model& m) {
  const std::string dir = cfg.get_string("real.dir");
  const io_netcdf::WrfInputData d =
      io_netcdf::read_wrfinput(dir + "/" + cfg.get_string("real.wrfinput", "wrfinput_d01"), input_window);
  Grid& g = m.g;
  g.nx = d.nx; g.ny = d.ny; g.nz = d.nz;
  // grid%dx / grid%dy are the namelist's (rconfig dx, dy; a nest's dx(1) / parent ratios from check_a_mundo):
  // input_wrf only compares the file's DX / DY with them (checked below)
  g.dx = cfg.get_wrf_real("real.dx", d.dx); g.dy = cfg.get_wrf_real("real.dy", d.dy);
  g.dt = cfg.get_double("time.dt", d.dt);
  set_wrf_dt(cfg, g);
  g.p_top = d.p_top;
  g.bc_x = g.bc_y = BC::Specified;
  check_grid_size(g);
  tile::set_domain(g);
  m.run_time = cfg.get_double("run.run_time", 0.0);
  // the adaptive time step replaces time.dt by the starting time step (start_em; init_adaptive sets nsteps)
  const bool adaptive = cfg.get_bool("time.adaptive", false);
  if (!(g.clock_dt() > 0.0) && !adaptive) throw std::runtime_error("time.dt must be > 0");
  m.nsteps = g.clock_dt() > 0.0 ? std::lround(m.run_time / g.clock_dt()) : 0;
  m.xlat = d.xlat;
  m.xlong = d.xlong;
  m.hybrid_opt = d.hybrid_opt;
  // map_proj 6 (lat-lon): WRF's curvature terms take the tan(lat) form (module_big_step_utilities_em.F curvature),
  // not ported
  if (d.map_proj == 6) throw std::runtime_error("MAP_PROJ = 6 (lat-lon) is not supported");
  m.map_proj = d.map_proj;
  m.cen_lat = d.cen_lat;
  m.cen_lon = d.cen_lon;
  m.truelat1 = d.truelat1;
  m.truelat2 = d.truelat2;
  m.moad_cen_lat = d.moad_cen_lat;
  m.stand_lon = d.stand_lon;
  if (!d.start_date.empty()) m.start_date = d.start_date;
  const int nx = g.nx, ny = g.ny, nz = g.nz;

  // ---- base state and coefficients
  m.base = std::make_unique<dyn::BaseState>(g, false, true);
  dyn::BaseState& b = *m.base;
  for (int k = 0; k <= nz; ++k) { b.znw[k] = d.znw[k]; b.c1f[k] = d.c1f[k]; b.c2f[k] = d.c2f[k]; b.c3f[k] = d.c3f[k]; b.c4f[k] = d.c4f[k]; }
  for (int k = 0; k < nz; ++k) {
    b.znu[k] = d.znu[k]; b.dnw[k] = d.dnw[k]; b.rdnw[k] = d.rdnw[k];
    b.c1h[k] = d.c1h[k]; b.c2h[k] = d.c2h[k]; b.c3h[k] = d.c3h[k]; b.c4h[k] = d.c4h[k];
    // w-level arrays: file index = Fortran - 1 = C++ w level (dn(1) = 0 in WRF)
    b.dn[k] = d.dn[k]; b.rdn[k] = d.rdn[k]; b.fnm[k] = d.fnm[k]; b.fnp[k] = d.fnp[k];
  }
  b.dn[nz] = 0; b.rdn[nz] = 0; b.fnm[nz] = 0; b.fnp[nz] = 0;
  // start_em.F 580-594: c1f(1) /= 1 ("old non-HVC input") resets c1*/c2*/c3*/c4* to the terrain-following set
  // (fatal with hybrid_opt /= 0); real.exe of WRF v4 writes c1f(1) = 1
  if (d.c1f[0] != 1.0)
    throw std::runtime_error("real: C1F(1) /= 1 in the input (old non-HVC input data) is not supported");
  b.cf1 = d.cf1; b.cf2 = d.cf2; b.cf3 = d.cf3; b.cfn = d.cfn; b.cfn1 = d.cfn1;
  b.p_top = d.p_top;
  {  // WRF uses RDX, RDY and 1D *_BASE profiles of the input (registry 'i')
    const std::string wi = dir + "/" + cfg.get_string("real.wrfinput", "wrfinput_d01");
    const std::vector<double> rdx = read_var_if_present(wi, "RDX", 1), rdy = read_var_if_present(wi, "RDY", 1);
    if (!rdx.empty()) b.rdx = rdx[0];
    if (!rdy.empty()) b.rdy = rdy[0];
    auto load_base1d = [&](const char* name, Array1& dst) {
      const std::vector<double> v = read_var_if_present(wi, name, std::size_t(nz));
      for (int k = 0; k < nz && std::size_t(k) < v.size(); ++k) dst[k] = real(v[k]);
    };
    load_base1d("U_BASE", b.u_base);
    load_base1d("V_BASE", b.v_base);
    load_base1d("T_BASE", b.t_base);
    load_base1d("QV_BASE", b.qv_base_1d);
    load_base1d("Z_BASE", b.z_base);
  }
  b.upload_levels();

  auto cl = [](int a, int lo, int hi) { return a < lo ? lo : (a > hi ? hi : a); };
  auto m2 = [&](const std::vector<double>& v) {  // mass-point 2D, flat halo
    return [&v, nx, ny, cl](int i, int j, int) { return v[std::size_t(cl(j, 0, ny - 1)) * nx + cl(i, 0, nx - 1)]; };
  };
  b.ht.fill_host_halo(m2(d.hgt));
  b.msftx.fill_host_halo(m2(d.mapfac_mx));
  b.msfty.fill_host_halo(m2(d.mapfac_my));
  b.f.fill_host_halo(m2(d.f));
  b.e.fill_host_halo(m2(d.e));
  b.sina.fill_host_halo(m2(d.sinalpha));
  b.cosa.fill_host_halo(m2(d.cosalpha));
  b.coriolis = true;
  const int nxs = d.nx_stag, nys = d.ny_stag;
  auto u2 = [&](const std::vector<double>& v) {
    return [&v, nxs, ny, cl](int i, int j, int) { return v[std::size_t(cl(j, 0, ny - 1)) * nxs + cl(i, 0, nxs - 1)]; };
  };
  auto v2 = [&](const std::vector<double>& v) {
    return [&v, nx, nys, cl](int i, int j, int) { return v[std::size_t(cl(j, 0, nys - 1)) * nx + cl(i, 0, nx - 1)]; };
  };
  b.msfux.fill_host_halo(u2(d.mapfac_ux));
  b.msfuy.fill_host_halo(u2(d.mapfac_uy));
  b.msfvx.fill_host_halo(v2(d.mapfac_vx));
  b.msfvy.fill_host_halo(v2(d.mapfac_vy));
  {  // WRF reads MF_VX_INV from the input (registry 'i'); real.exe of WRF v4 writes it
    const std::string wi = dir + "/" + cfg.get_string("real.wrfinput", "wrfinput_d01");
    const std::vector<double> inv = read_var_if_present(wi, "MF_VX_INV", std::size_t(nx) * nys);
    if (inv.empty()) throw std::runtime_error("real: " + wi + " lacks MF_VX_INV (needs real.exe of WRF v4)");
    b.msfvx_inv.fill_host_halo(v2(inv));
  }

  auto m3 = [&](const io_netcdf::WArray& v, int nk) {
    return [&v, nx, ny, nk, cl](int i, int j, int k) {
      return v[(std::size_t(cl(k, 0, nk - 1)) * ny + cl(j, 0, ny - 1)) * nx + cl(i, 0, nx - 1)];
    };
  };
  // start_em (input_from_file, not restart): the base state is recomputed from the terrain and
  // the base-state parameters (start_em.F 590-620), not taken from wrfinput: p_surf, pb, t_init,
  // alb, mub, phb. Then (max_dom = 1) pb, alb again from mub. hypsometric_opt is the namelist's (Registry
  // default 2); input_wrf.F resets it to 1 only when the input has no valid HYPSOMETRIC_OPT attribute.
  const auto ha = d.attrs_int.find("HYPSOMETRIC_OPT");
  const bool hypso_attr = ha != d.attrs_int.end() && (ha->second == 1 || ha->second == 2);
  // (input_only: a restart keeps the namelist's)
  const bool from_rst = !cfg.get_string("run.restart_file", "").empty();
  const int hypso = hypso_attr || from_rst ? int(cfg.get_int("dyn.hypsometric_opt", 2)) : 1;
  // the FP32 builds' option rule: the value the input file chose (cases/verified_run.hpp), also over a configured value
  // (an input without a valid attribute runs 1 whatever the configuration says)
  if (!cfg.has("dyn.hypsometric_opt") || !hypso_attr) note_input_option("dyn.hypsometric_opt", std::to_string(hypso));
  const BaseParams bp = read_base_params(dir + "/" + cfg.get_string("real.wrfinput", "wrfinput_d01"));
  // start_em / input_wrf: the namelist values must agree with the input file (wrf.exe stops otherwise)
  if (cfg.has("real.p_top_requested") && cfg.get_wrf_real("real.p_top_requested") != double(real(d.p_top)))  // read into REALs
    throw std::runtime_error("start_em: p_top from the namelist does not match p_top from the input file.");
  if (bp.t00 < 100. || bp.p00 < 10000.)
    throw std::runtime_error("start_em: did not find base state parameters in wrfinput.");
  if (cfg.has("real.iso_temp") && cfg.get_wrf_real("real.iso_temp") != double(real(bp.tiso)))
    throw std::runtime_error("start_em: namelist iso_temp is not equal to iso_temp in wrfinput.");
  if (d.attrs_int.count("USE_THETA_M") && d.attrs_int.at("USE_THETA_M") != 1)
    throw std::runtime_error("use_theta_m values must be consistent: input file use_theta_m = " +
                             std::to_string(d.attrs_int.at("USE_THETA_M")) + ", CPPWRF use_theta_m = 1");
  {  // input_wrf.F (input stream): the namelist values the translator passes must agree with the file's attributes
    auto att = [&](const char* n, long def) {
      const auto it = d.attrs_int.find(n);
      return it == d.attrs_int.end() ? def : long(it->second);
    };
    auto mismatch = [](const std::string& what, long nl, long file) {
      throw std::runtime_error("input_wrf: mismatch between namelist and input file: namelist " + what + " = " +
                               std::to_string(nl) + ", input file " + std::to_string(file));
    };
    static constexpr std::pair<const char*, const char*> dims[] = {  // a named array: nvcc 12.4 cannot deduce a
        {"real.e_we", "WEST-EAST_GRID_DIMENSION"},                     // range-for over a braced list here
        {"real.e_sn", "SOUTH-NORTH_GRID_DIMENSION"},
        {"real.e_vert", "BOTTOM-TOP_GRID_DIMENSION"}};
    for (const auto& [k, a] : dims)
      if (cfg.has(k) && cfg.get_int(k) != att(a, -1)) mismatch(std::string(k).substr(5), cfg.get_int(k), att(a, -1));
    if (cfg.has("real.num_land_cat")) {  // a missing or invalid NUM_LAND_CAT: 20 for MODIFIED_IGBP_MODIS_NOAH, else 24
      long n = att("NUM_LAND_CAT", 0);
      if (n < 1 || n > 1000) {
        const auto m = d.attrs_str.find("MMINLU");
        n = phys::driver::num_land_cat_default(m != d.attrs_str.end() ? m->second : std::string());
      }
      if (cfg.get_int("real.num_land_cat") != n) mismatch("num_land_cat", cfg.get_int("real.num_land_cat"), n);
    }
    if (cfg.get_int("phys.mp_physics", 0) == 7 && std::is_same_v<real, float>)
      throw std::runtime_error("the Goddard 4-ice microphysics (mp_physics=7) is supported in FP64 only (no real*4 "
                               "reference)");
    const long lsm = cfg.get_int("phys.sf_surface_physics", 0), lsm_file = att("SF_SURFACE_PHYSICS", lsm);
    if (lsm != 0 && lsm_file != lsm && !(lsm == 2 && lsm_file == 4) && !(lsm == 4 && lsm_file == 2))
      mismatch("sf_surface_physics", lsm, lsm_file);  // Noah and Noah-MP inputs are interchangeable
    const long gwd = cfg.get_int("dyn.gwd_opt", 0);
    if (gwd != 0 && att("GWD_OPT", gwd) != gwd) mismatch("gwd_opt", gwd, att("GWD_OPT", gwd));
    if (cfg.get_bool("real.nested", false)) {  // a nest's start in its parent (the nest driver passes the namelist's)
      static constexpr std::pair<const char*, const char*> starts[] = {{"real.i_parent_start", "I_PARENT_START"},
                                                                       {"real.j_parent_start", "J_PARENT_START"}};
      for (const auto& [k, a] : starts)
        if (cfg.has(k) && cfg.get_int(k) != att(a, -1)) mismatch(std::string(k).substr(5), cfg.get_int(k), att(a, -1));
    }
  }
  // the columns of the worker's window (a decomposed run: its patch and halo; else the domain)
  const tile::PatchBox iw = tile::input_window(nx, ny);
  const io_netcdf::Window win = input_window(nx, ny);
  using io_netcdf::WArray;
  WArray pb = WArray::make(nx, ny, nz, win), alb = WArray::make(nx, ny, nz, win), t_init = WArray::make(nx, ny, nz, win);
  WArray phb = WArray::make(nx, ny, nz + 1, win);
  std::vector<double> mub(std::size_t(nx) * ny);
  if (!cfg.get_bool("real.input_from_file", true)) {
    // input_from_file = .false. of a domain of a nested run: start_em skips the terrain block; MUB and PHB are the
    // input's (a nest: its parent's interpolated), pb, t_init and alb follow from MUB (start_em.F:697-713)
    const std::string wi = dir + "/" + cfg.get_string("real.wrfinput", "wrfinput_d01");
    // max_dom = 1 (start_em.F:686-696): T_INIT is the input's, pb and alb follow from MUB and it
    const bool single = !cfg.get_bool("real.several_domains", false);
    if (single) {
      t_init = io_netcdf::read_window_var(wi, "T_INIT", win);
      if (t_init.empty()) throw std::runtime_error("real: " + wi + " lacks T_INIT");
    }
    mub = read_var_if_present(wi, "MUB", mub.size());
    phb = io_netcdf::read_window_var(wi, "PHB", win);
    if (mub.empty() || phb.empty()) throw std::runtime_error("real: " + wi + " lacks MUB or PHB");
    const from_parent::BaseProfile<real> q{real(bp.t00), real(bp.p00), real(bp.a), real(bp.tiso), real(bp.a_strat),
                                           real(bp.p_strat), real(d.p_top)};
    for (int j = iw.j0; j < iw.j1; ++j)
      for (int i = iw.i0; i < iw.i1; ++i)
        for (int k = 0; k < nz; ++k) {
          const std::size_t n = (std::size_t(k) * ny + j) * nx + i;
          real pbk, ti, al0;
          from_parent::base_from_mub(q, real(mub[std::size_t(j) * nx + i]), real(d.c3h[k]), real(d.c4h[k]), pbk, ti, al0);
          pb[n] = pbk;
          if (single) al0 = from_parent::base_alb(pbk, real(t_init[n]));
          else t_init[n] = ti;
          alb[n] = al0;
        }
  } else if constexpr (std::is_same_v<real, float>) {
    // WRF real*4: start_em's locals (p_surf, temp, pfu, pfd, phm) and the fields it stores (pb, t_init, alb, mub,
    // phb) are REAL, so every operation rounds to binary32 and each stored value feeds the next as stored.
    // The WArrays hold the binary32 values exactly.
    constexpr float g = 9.81f, r_d = 287.f, cp = 7.f * r_d / 2.f, cv = cp - r_d, cvpm = -cv / cp, rcp = r_d / cp;
    constexpr float p1000mb = 100000.f, t0 = 300.f;
    const float t00 = float(bp.t00), p00 = float(bp.p00), a = float(bp.a), tiso = float(bp.tiso),
                a_strat = float(bp.a_strat), p_strat = float(bp.p_strat), p_top = float(d.p_top);
    auto f = [](double x) { return float(x); };
    for (int j = iw.j0; j < iw.j1; ++j)
      for (int i = iw.i0; i < iw.i1; ++i) {
        const std::size_t ij = std::size_t(j) * nx + i;
        const float ht = f(d.hgt[ij]);
        const float p_surf = p00 * libm::exp(-t00 / a + libm::pow((t00 / a) * (t00 / a) - 2.f * g * ht / a / r_d, 0.5f));
        for (int k = 0; k < nz; ++k) {
          const std::size_t n = (std::size_t(k) * ny + j) * nx + i;
          const float pbk = f(d.c3h[k]) * (p_surf - p_top) + f(d.c4h[k]) + p_top;
          float temp = std::max(tiso, t00 + a * libm::log(pbk / p00));
          if (pbk < p_strat) temp = tiso + a_strat * libm::log(pbk / p_strat);
          const float ti = temp * libm::pow(p00 / pbk, rcp) - t0;
          pb[n] = pbk;
          t_init[n] = ti;
          alb[n] = (r_d / p1000mb) * (ti + t0) * libm::pow(pbk / p1000mb, cvpm);
        }
        const float mb = p_surf - p_top;
        mub[ij] = mb;
        phb[ij] = ht * g;
        for (int k = 1; k <= nz; ++k) {
          const std::size_t n = (std::size_t(k) * ny + j) * nx + i, nm = (std::size_t(k - 1) * ny + j) * nx + i;
          if (hypso == 1) {
            phb[n] = f(phb[nm]) - f(d.dnw[k - 1]) * (f(d.c1h[k - 1]) * mb + f(d.c2h[k - 1])) * f(alb[nm]);
          } else {
            const float pfu = f(d.c3f[k]) * mb + f(d.c4f[k]) + p_top;
            const float pfd = f(d.c3f[k - 1]) * mb + f(d.c4f[k - 1]) + p_top;
            const float phm = f(d.c3h[k - 1]) * mb + f(d.c4h[k - 1]) + p_top;
            phb[n] = f(phb[nm]) + f(alb[nm]) * phm * libm::log(pfd / pfu);
          }
        }
        for (int k = 0; k < nz; ++k) {  // max_dom = 1: pb, alb from mub and t_init
          const std::size_t n = (std::size_t(k) * ny + j) * nx + i;
          const float pbk = f(d.c3h[k]) * mb + f(d.c4h[k]) + p_top;
          pb[n] = pbk;
          alb[n] = (r_d / p1000mb) * (f(t_init[n]) + t0) * libm::pow(pbk / p1000mb, cvpm);
        }
      }
  } else {
    const double t00 = bp.t00, p00 = bp.p00, a = bp.a, tiso = bp.tiso, a_strat = bp.a_strat, p_strat = bp.p_strat;
    for (int j = iw.j0; j < iw.j1; ++j)
      for (int i = iw.i0; i < iw.i1; ++i) {
        const std::size_t ij = std::size_t(j) * nx + i;
        const double ht = d.hgt[ij];
        const double p_surf = p00 * libm::exp(-t00 / a + libm::pow((t00 / a) * (t00 / a) - 2. * cst::g * ht / a / cst::r_d, 0.5));  // WRF **0.5 is pow, not sqrt
        for (int k = 0; k < nz; ++k) {
          const std::size_t n = (std::size_t(k) * ny + j) * nx + i;
          pb[n] = d.c3h[k] * (p_surf - d.p_top) + d.c4h[k] + d.p_top;
          double temp = std::max(tiso, t00 + a * libm::log(pb[n] / p00));
          if (pb[n] < p_strat) temp = tiso + a_strat * libm::log(pb[n] / p_strat);
          t_init[n] = temp * libm::pow(p00 / pb[n], cst::r_d / cst::cp) - cst::t0;
          alb[n] = (cst::r_d / cst::p1000mb) * (t_init[n] + cst::t0) * libm::pow(pb[n] / cst::p1000mb, cst::cvpm);
        }
        mub[ij] = p_surf - d.p_top;
        phb[ij] = ht * cst::g;
        for (int k = 1; k <= nz; ++k) {
          const std::size_t n = (std::size_t(k) * ny + j) * nx + i, nm = (std::size_t(k - 1) * ny + j) * nx + i;
          if (hypso == 1) {
            phb[n] = phb[nm] - d.dnw[k - 1] * (d.c1h[k - 1] * mub[ij] + d.c2h[k - 1]) * alb[nm];
          } else {
            const double pfu = d.c3f[k] * mub[ij] + d.c4f[k] + d.p_top;
            const double pfd = d.c3f[k - 1] * mub[ij] + d.c4f[k - 1] + d.p_top;
            const double phm = d.c3h[k - 1] * mub[ij] + d.c4h[k - 1] + d.p_top;
            phb[n] = phb[nm] + alb[nm] * phm * libm::log(pfd / pfu);
          }
        }
        for (int k = 0; k < nz; ++k) {  // max_dom = 1: pb, alb from mub and t_init
          const std::size_t n = (std::size_t(k) * ny + j) * nx + i;
          pb[n] = d.c3h[k] * mub[ij] + d.c4h[k] + d.p_top;
          alb[n] = (cst::r_d / cst::p1000mb) * (t_init[n] + cst::t0) * libm::pow(pb[n] / cst::p1000mb, cst::cvpm);
        }
      }
  }
  b.mub.fill_host_halo(m2(mub));
  b.pb.fill_host_halo(m3(pb, nz));
  b.alb.fill_host_halo(m3(alb, nz));
  b.t_init.fill_host_halo(m3(t_init, nz));
  b.phb.fill_host_halo(m3(phb, nz + 1));
  // vertical_diffusion_mp (module_em.F:1395-1402, diff_opt 1 without a PBL scheme) diffuses qv - qv_base with the
  // 1-D QV_BASE of the input (0 in every real.exe file: module_initialize_real does not set it)
  b.qv_base.fill_host_halo([&](int, int, int k) { return k >= 0 && k < nz ? double(b.qv_base_1d[k]) : 0.0; });

  // ---- state
  m.st = std::make_unique<dyn::State>(g);
  m.tend = std::make_unique<dyn::Tendencies>(g);
  dyn::State& s = *m.st;
  for (const std::string& n : split_list(cfg.get_string("moist.species", "qv"))) {
    s.add_scalar(g, n, true);
    m.tend->add_scalar(g, n);
  }
  for (const std::string& n : split_list(cfg.get_string("tracers.names", ""))) {
    s.add_scalar(g, n, false);
    m.tend->add_scalar(g, n);
  }
  if ((cfg.get_int("dyn.km_opt", 1) == 2 || cfg.get_int("dyn.km_opt", 1) == 5) && s.P_TKE < 0) {
    s.add_scalar(g, "tke", false);
    m.tend->add_scalar(g, "tke");
  }
  if (cfg.get_int("phys.bl_pbl_physics", 0) == 5) {  // Registry package mynnpblscheme: scalar:qke_adv
    s.add_scalar(g, "qke_adv", false);
    m.tend->add_scalar(g, "qke_adv");
  }
  if (s.P_QV < 0) throw std::runtime_error("case = real needs qv in moist.species");
  const WArray& qv = d.qvapor;
  const std::string wi_path = dir + "/" + cfg.get_string("real.wrfinput", "wrfinput_d01");
  // t_2 = theta_m - t0: WRF reads it from wrfinput (Registry dataname THM)
  const WArray thm = io_netcdf::read_window_var(wi_path, "THM", win);
  if (thm.empty()) throw std::runtime_error("real: " + wi_path + " lacks THM (needs real.exe of WRF v4)");
  // a nest from input stream 2 is checked on its interpolated t_2 (recompute_start_domain, nest_driver.cpp)
  auto thm_corner = [&]() {  // THM(1, kte - 1, 1) of the file, also where a patch does not hold it
    if (!tile::tiled()) return real(thm[std::size_t(nz - 1) * std::size_t(ny) * std::size_t(nx)]);
    int nc = 0, id = 0;
    double v = 0;
    const std::size_t at[4] = {0, std::size_t(nz - 1), 0, 0};
    if (nc_open(wi_path.c_str(), NC_NOWRITE, &nc) != NC_NOERR) throw std::runtime_error("real: cannot open " + wi_path);
    const bool ok = nc_inq_varid(nc, "THM", &id) == NC_NOERR && nc_get_var1_double(nc, id, at, &v) == NC_NOERR;
    nc_close(nc);
    if (!ok) throw std::runtime_error("real: cannot read THM of " + wi_path);
    return real(v);
  };
  if (!cfg.get_bool("real.thm_from_parent", false) &&
      from_parent::old_thm(cfg.get_bool("real.input_from_file", true), !cfg.get_string("run.restart_file", "").empty(),
                           thm_corner()))
    throw std::runtime_error(std::string(from_parent::old_thm_message) + ": " + wi_path);
  auto idx3 = [&](int i, int j, int k, int ni, int nj) { return (std::size_t(k) * nj + j) * ni + i; };
  s.u_2.fill_host([&](int i, int j, int k) { return d.u[idx3(i, j, k, nxs, ny)]; });
  s.v_2.fill_host([&](int i, int j, int k) { return d.v[idx3(i, j, k, nx, nys)]; });
  s.w_2.fill_host([](int, int, int) { return 0.0; });
  s.t_2.fill_host([&](int i, int j, int k) { return thm[idx3(i, j, k, nx, ny)]; });
  s.ph_2.fill_host([&](int i, int j, int k) { return d.ph[idx3(i, j, k, nx, ny)]; });
  s.mu_2.fill_host([&](int i, int j, int) { return d.mu[std::size_t(j) * nx + i]; });
  s.q_2[s.P_QV].fill_host([&](int i, int j, int k) { return qv[idx3(i, j, k, nx, ny)]; });
  for (int q = 0; q < s.n_scalars(); ++q) {  // other moist/scalar species from wrfinput if present, else 0
    if (q == s.P_QV) continue;
    const std::string& nm = s.q_names[q];
    WArray extra_q;  // (qc ... qg: WrfInputData's)
    const std::string wrf_name = wrfinput_scalar_name(nm);
    if (!wrf_name.empty() && nm != "qc" && nm != "qr" && nm != "qi" && nm != "qs" && nm != "qg")
      extra_q = io_netcdf::read_window_var(wi_path, wrf_name.c_str(), win);
    const WArray* src = nm == "qc" ? &d.qcloud : nm == "qr" ? &d.qrain : nm == "qi" ? &d.qice
                                     : nm == "qs" ? &d.qsnow : nm == "qg" ? &d.qgraup
                                     : (!extra_q.empty() ? &extra_q : nullptr);
    const bool have = src && src->size() == qv.size();
    // start_em (f_qnn): without CCN in the input (MAXVAL over the whole domain < 1) NN = ccn_conc everywhere
    double nn_fill = -1.0;
    if (q == s.P_QNN) {
      const WArray whole = io_netcdf::read_window_var(wi_path, "QNCCN", io_netcdf::Window{});
      double mx = 0.0;  // MAXVAL of an all-zero (or absent: 0 as WRF's unread field) array
      if (whole.size() == qv.size()) {
        mx = whole[0];
        for (std::size_t n = 0; n < whole.size(); ++n) mx = std::max(mx, double(whole[n]));
      }
      // NSSL (mp_physics 18): nssl_2mom_init's ccn_is_ccna = 1 and start_em's ccn_conc = 0 for it
      if (mx < 1.0) nn_fill = cfg.get_int("phys.mp_physics", 0) == 18 ? 0.0 : cfg.get_wrf_real("phys.ccn_conc", 1.0e8);
    }
    s.q_2[q].fill_host([&](int i, int j, int k) {
      if (nn_fill >= 0.0) return nn_fill;
      return have ? (*src)[idx3(i, j, k, nx, ny)] : 0.0;
    });
    fill_halo(s.q_2[q], g);
    s.q_1[q].copy_from(s.q_2[q]);
  }
  // al (hypsometric_opt) and p from start_em, theta_m with qvf = 1
  WArray al = WArray::make(nx, ny, nz, win), p = WArray::make(nx, ny, nz, win);
  if constexpr (std::is_same_v<real, float>) {  // start_em.F 808-853 in REAL (pfu, pfd, phm, al, p REAL)
    constexpr float r_d = 287.f, cp = 7.f * r_d / 2.f, cpovcv = cp / (cp - r_d), p1000mb = 100000.f, t0 = 300.f;
    const float p_top = float(d.p_top);
    auto f = [](double x) { return float(x); };
    for (int k = 0; k < nz; ++k)
      for (int j = iw.j0; j < iw.j1; ++j)
        for (int i = iw.i0; i < iw.i1; ++i) {
          const std::size_t n = idx3(i, j, k, nx, ny), n1 = idx3(i, j, k + 1, nx, ny);
          const float mu = f(d.mu[std::size_t(j) * nx + i]), mb = f(mub[std::size_t(j) * nx + i]);
          const float albk = f(alb[n]);
          float a;
          if (hypso == 2) {
            const float pfu = f(d.c3f[k + 1]) * (mb + mu) + f(d.c4f[k + 1]) + p_top;
            const float pfd = f(d.c3f[k]) * (mb + mu) + f(d.c4f[k]) + p_top;
            const float phm = f(d.c3h[k]) * (mb + mu) + f(d.c4h[k]) + p_top;
            a = (f(d.ph[n1]) - f(d.ph[n]) + f(phb[n1]) - f(phb[n])) / phm / libm::log(pfd / pfu) - albk;
          } else {
            const float c1 = f(d.c1h[k]);
            a = -1.f / ((c1 * mb + f(d.c2h[k])) + c1 * mu) * (albk * (c1 * mu) + f(d.rdnw[k]) * (f(d.ph[n1]) - f(d.ph[n])));
          }
          al[n] = a;
          p[n] = p1000mb * libm::pow((r_d * (t0 + f(thm[n]))) / (p1000mb * (a + albk)), cpovcv) - f(pb[n]);
        }
  } else
  for (int k = 0; k < nz; ++k)
    for (int j = iw.j0; j < iw.j1; ++j)
      for (int i = iw.i0; i < iw.i1; ++i) {
        const std::size_t n = idx3(i, j, k, nx, ny), n1 = idx3(i, j, k + 1, nx, ny);
        const double mu = d.mu[std::size_t(j) * nx + i], mt = mub[std::size_t(j) * nx + i] + mu;
        double a;
        if (hypso == 2) {
          const double pfu = d.c3f[k + 1] * mt + d.c4f[k + 1] + d.p_top, pfd = d.c3f[k] * mt + d.c4f[k] + d.p_top;
          const double phm = d.c3h[k] * mt + d.c4h[k] + d.p_top;
          a = (d.ph[n1] - d.ph[n] + phb[n1] - phb[n]) / phm / libm::log(pfd / pfu) - alb[n];
        } else {
          // start_em.F:812: (c1h mub + c2h) + c1h mu_1, not c1h (mub + mu_1) + c2h
          const double mb = mub[std::size_t(j) * nx + i];
          a = -1.0 / ((d.c1h[k] * mb + d.c2h[k]) + d.c1h[k] * mu) * (alb[n] * (d.c1h[k] * mu) + d.rdnw[k] * (d.ph[n1] - d.ph[n]));
        }
        al[n] = a;
        p[n] = cst::p1000mb * libm::pow((cst::r_d * (cst::t0 + thm[n])) / (cst::p1000mb * (a + alb[n])), cst::cpovcv) - pb[n];
      }
  s.al.fill_host([&](int i, int j, int k) { return al[idx3(i, j, k, nx, ny)]; });
  s.p.fill_host([&](int i, int j, int k) { return p[idx3(i, j, k, nx, ny)]; });
  // start_em.F:856: alt = al + alb (the history's first frame; the solver sets it again in every step)
  s.alt.fill_host([&](int i, int j, int k) {
    const std::size_t n = idx3(i, j, k, nx, ny);
    return double(real(al[n]) + real(alb[n]));
  });
  fill_halos({&s.u_2, &s.v_2, &s.w_2, &s.t_2, &s.ph_2, &s.al, &s.p, &s.q_2[s.P_QV]}, g);
  fill_halo(s.mu_2, g);
  s.u_1.copy_from(s.u_2); s.v_1.copy_from(s.v_2); s.t_1.copy_from(s.t_2); s.ph_1.copy_from(s.ph_2);
  s.mu_1.copy_from(s.mu_2); s.q_1[s.P_QV].copy_from(s.q_2[s.P_QV]);
  dyn::set_w_surface(s.w_1, s.u_1, s.v_1, b, g, true);
  dyn::set_w_surface(s.w_2, s.u_2, s.v_2, b, g, true);
  m.ap.hypsometric_opt = hypso;

  // input_wrf: "DX and DY do not match comparing namelist to the input file" (fatal; a nest's wrfinput too,
  // against check_a_mundo's dx(1) / accumulated parent_grid_ratio, which src/cases/nest_driver.cpp passes)
  for (const char* k : {"real.dx", "real.dy"})
    if (cfg.has(k)) {
      const double file = k[5] == 'x' ? d.dx : d.dy;
      if (std::fabs(file - cfg.get_double(k)) > 1.e-5 * file)
        throw std::runtime_error("DX and DY do not match comparing namelist to the input file");
    }

  // ---- nested domain (WRF config_flags%nested): no wrfbdy; the boundary slabs are written by the
  // nest forcing from the parent each parent step (src/cases/nest*), dtbc reset there.
  if (cfg.get_bool("real.nested", false)) {
    m.bc = std::make_unique<dyn::LateralBC>(g, g.dt, cfg.get_int("real.spec_bdy_width", 5), 1, 4, true);
    return;
  }

  // ---- lateral boundaries: wrfbdy record r covers [t_r, t_r + interval); the record needed for
  // a step is loaded before it, and dtbc is the time since the start of that interval.
  auto bd = std::make_shared<io_netcdf::WrfBdyData>(
      io_netcdf::read_wrfbdy(dir + "/" + cfg.get_string("real.wrfbdy", "wrfbdy_d01")));
  if (bd->bdy_width != 5) throw std::runtime_error("real: spec_bdy_width must be 5");
  read_bdy_landuse(m, cfg, *bd, dir + "/" + cfg.get_string("real.wrfinput", "wrfinput_d01"));
  m.bc = std::make_unique<dyn::LateralBC>(g, g.dt, bd->bdy_width);
  // flow_dep_bdy_qnn (NSSL: start_em's ccn_conc = 0, the inflow of flow_dep_bdy)
  if (s.P_QNN >= 0)
    m.bc->set_qnn(s.P_QNN, cfg.get_int("phys.mp_physics", 0) == 18 ? real(0) : real(cfg.get_wrf_real("phys.ccn_conc", 1.0e8)));
  double interval = cfg.get_double("real.bdy_interval", 0.0);
  if (interval <= 0 && !bd->this_bdy_times.empty() && !bd->next_bdy_times.empty())
    interval = seconds_between(bd->this_bdy_times[0], bd->next_bdy_times[0]);
  if (interval <= 0) throw std::runtime_error("real: cannot determine the boundary interval (set real.bdy_interval)");
  m.bdy_interval_s = interval;
  // WRF's dtbc is a running sum of dt, reset only when the model time equals a boundary time exactly
  // (mediation_integrate.F); dtbc = t0 - need * interval below is that sum only when dt is an integer
  // (exact sums) that divides the interval
  if (!adaptive && (g.clock_dt() != std::floor(g.clock_dt()) || std::fmod(interval, g.clock_dt()) != 0.0))
    throw std::runtime_error("real: time.dt must be an integer number of seconds that divides the boundary interval");
  if (adaptive && (interval != std::floor(interval) ||
                   std::lround(interval) != cfg.get_int("time.interval_seconds", std::lround(interval))))
    throw std::runtime_error("real: time.interval_seconds (WRF interval_seconds) differs from the wrfbdy interval");
  // record r is used for [start + r * interval, start + (r + 1) * interval): WRF selects records by their times
  // (mediation_integrate.F), so the file must start at the simulation start with a uniform interval
  if (!d.start_date.empty())
    for (std::size_t r = 0; r < bd->this_bdy_times.size(); ++r)
      if (bd->this_bdy_times[r].substr(0, 19) != wrf_io::add_seconds(d.start_date, std::lround(double(r) * interval)).substr(0, 19))
        throw std::runtime_error("real: wrfbdy record " + std::to_string(r) + " starts at " + bd->this_bdy_times[r] +
                                 ", not at the simulation start " + d.start_date + " + " + std::to_string(r) +
                                 " boundary intervals");
  dyn::LateralBC* bc = m.bc.get();
  const int p_qv = m.st->P_QV;
  auto load = [bd, bc, nx, ny, nz, nxs, nys, p_qv](int rec) {
    using LB = dyn::LateralBC;
    if (rec >= bd->n_times) throw std::runtime_error("real: run longer than the boundary file");
    auto put = [&](LB::Var v, int npx, int npy, int nk, const std::vector<double>* const (&a)[8]) {
      const int npos[4] = {npx, npx, npy, npy};
      for (int sd = 0; sd < 4; ++sd) {
        const std::size_t n = std::size_t(npos[sd]) * nk * bd->bdy_width;
        auto cut = [&](const std::vector<double>& all) {
          if (std::size_t((rec + 1) * n) > all.size()) {
            throw std::runtime_error("real: boundary record " + std::to_string(rec) + " exceeds buffer size (" +
                                     std::to_string(all.size()) + ")");
          }
          return std::vector<double>(all.begin() + std::ptrdiff_t(rec * n), all.begin() + std::ptrdiff_t((rec + 1) * n));
        };
        bc->set(v, LB::Side(sd), cut(*a[sd]), cut(*a[4 + sd]));
      }
    };
    const io_netcdf::WrfBdyData& d = *bd;
    { const std::vector<double>* a[8] = {&d.u_bxs, &d.u_bxe, &d.u_bys, &d.u_bye, &d.u_btxs, &d.u_btxe, &d.u_btys, &d.u_btye};
      put(LB::U, ny, nxs, nz, a); }
    { const std::vector<double>* a[8] = {&d.v_bxs, &d.v_bxe, &d.v_bys, &d.v_bye, &d.v_btxs, &d.v_btxe, &d.v_btys, &d.v_btye};
      put(LB::V, nys, nx, nz, a); }
    { const std::vector<double>* a[8] = {&d.t_bxs, &d.t_bxe, &d.t_bys, &d.t_bye, &d.t_btxs, &d.t_btxe, &d.t_btys, &d.t_btye};
      put(LB::T, ny, nx, nz, a); }
    { const std::vector<double>* a[8] = {&d.ph_bxs, &d.ph_bxe, &d.ph_bys, &d.ph_bye, &d.ph_btxs, &d.ph_btxe, &d.ph_btys, &d.ph_btye};
      put(LB::PH, ny, nx, nz + 1, a); }
    { const std::vector<double>* a[8] = {&d.mu_bxs, &d.mu_bxe, &d.mu_bys, &d.mu_bye, &d.mu_btxs, &d.mu_btxe, &d.mu_btys, &d.mu_btye};
      put(LB::MU, ny, nx, 1, a); }
    { const std::vector<double>* a[8] = {&d.qvapor_bxs, &d.qvapor_bxe, &d.qvapor_bys, &d.qvapor_bye,
                                         &d.qvapor_btxs, &d.qvapor_btxe, &d.qvapor_btys, &d.qvapor_btye};
      for (int sd = 0; sd < 4; ++sd) {  // QVAPOR -> scalar P_QV
        const std::size_t n = std::size_t(sd < 2 ? ny : nx) * nz * bd->bdy_width;
        auto cut = [&](const std::vector<double>& all) {
          if (std::size_t((rec + 1) * n) > all.size()) throw std::runtime_error("real: QVAPOR boundary record too short");
          return std::vector<double>(all.begin() + std::ptrdiff_t(rec * n), all.begin() + std::ptrdiff_t((rec + 1) * n));
        };
        bc->set_scalar(p_qv, LB::Side(sd), cut(*a[sd]), cut(*a[4 + sd]));
      } }
  };
  load(0);
  auto rec_now = std::make_shared<int>(0);
  const double dt = g.clock_dt();
  m.before_step = [load, bc, rec_now, interval, dt](long n) {
    const double t0 = double(n - 1) * dt;  // model time at the start of step n
    const int need = int(std::floor(t0 / interval + 1e-9));
    if (need != *rec_now) { load(need); *rec_now = need; }
    bc->dtbc = t0 - need * interval;  // RK3::step adds dt (solve_em: dtbc = dtbc + dt)
  };
  if (adaptive) {  // med_latbound_in (mediation_integrate.F:1507-1536) at the exact time of the adaptive clock
    const long iv = std::lround(interval);
    m.before_step = nullptr;
    m.before_step_time = [load, bc, rec_now, iv](const wrf_time::Interval& t) {
      // the records while current time >= next_bdy_time; dtbc = 0 only at this_bdy_time exactly (otherwise
      // the running sum of dt goes on)
      while (t >= wrf_time::make(std::int64_t(*rec_now + 1) * iv)) {
        ++*rec_now;
        load(*rec_now);
      }
      if (t == wrf_time::make(std::int64_t(*rec_now) * iv)) bc->dtbc = 0;
    };
  }
}

// start_em.F:655-891 and 1514-1567 again on the model's state (a first trip, not a restart, one domain), as
// start_domain does at each stage of the digital filter initialisation (share/dfi.F dfi_*_init): W from the surface
// condition (set_w_surface, fill), t_1 = t_2, ph_1 = ph_2, mu_1 = mu_2; the
// base state (pb, alb, phb, mub) is the one init_real_case computed (start_em recomputes it from the terrain alone); al
// from ph_1 and mu_1 (hypsometric_opt), p from al and t_1 (theta_m: qvf = 1), alt = al + alb. One patch.
void start_em_state(Model& m) {
  const Grid& g = m.g;
  dyn::State& s = *m.st;
  const dyn::BaseState& b = *m.base;
  const int nz = g.nz, hypso = m.ap.hypsometric_opt;
  fill_halos({&s.u_2, &s.v_2, &s.w_2, &s.t_2, &s.ph_2}, g);
  fill_halo(s.mu_2, g);
  s.t_1.copy_from(s.t_2);
  s.ph_1.copy_from(s.ph_2);
  s.mu_1.copy_from(s.mu_2);
  std::vector<real> t, ph, mu, mub, alb, phb, pb, al, p, alt;
  s.t_2.download(t); s.ph_2.download(ph); s.mu_2.download(mu);
  b.mub.download(mub); b.alb.download(alb); b.phb.download(phb); b.pb.download(pb);
  s.al.download(al); s.p.download(p); s.alt.download(alt);
  const Layout &Lm = s.t_2.layout(), &Lw = s.ph_2.layout(), &L2 = s.mu_2.layout();
  const Layout &Bm = b.alb.layout(), &Bw = b.phb.layout(), &B2 = b.mub.layout();
  const real p_top = real(b.p_top);
  for (int k = 0; k < nz; ++k)
    for (int j = 0; j < g.ny; ++j)
      for (int i = 0; i < g.nx; ++i) {
        const std::size_t n = Lm.index(i, j, k);
        const real mu1 = mu[L2.index(i, j, 0)], mb = mub[B2.index(i, j, 0)], albk = alb[Bm.index(i, j, k)];
        const real dph = ph[Lw.index(i, j, k + 1)] - ph[Lw.index(i, j, k)];
        real a;
        if (hypso == 2) {
          const real mt = mb + mu1;
          const real pfu = b.c3f[k + 1] * mt + b.c4f[k + 1] + p_top, pfd = b.c3f[k] * mt + b.c4f[k] + p_top;
          const real phm = b.c3h[k] * mt + b.c4h[k] + p_top;
          a = (dph + phb[Bw.index(i, j, k + 1)] - phb[Bw.index(i, j, k)]) / phm / libm::log(pfd / pfu) - albk;
        } else {  // start_em.F:812: (c1h mub + c2h) + c1h mu_1
          a = real(-1) / ((b.c1h[k] * mb + b.c2h[k]) + b.c1h[k] * mu1) * (albk * (b.c1h[k] * mu1) + b.rdnw[k] * dph);
        }
        al[n] = a;
        if constexpr (std::is_same_v<real, float>) {  // start_em in REAL (as init_real_case's FP32 branch)
          constexpr float r_d = 287.f, cp = 7.f * r_d / 2.f, cpovcv = cp / (cp - r_d), p1000mb = 100000.f, t0 = 300.f;
          p[n] = p1000mb * libm::pow((r_d * (t0 + t[n])) / (p1000mb * (a + albk)), cpovcv) - pb[Bm.index(i, j, k)];
        } else {
          p[n] = cst::p1000mb * libm::pow((cst::r_d * (cst::t0 + t[n])) / (cst::p1000mb * (a + albk)), cst::cpovcv) -
                 pb[Bm.index(i, j, k)];
        }
        alt[n] = a + albk;
      }
  // start_em.F:1514-1567 (start_of_simulation, not a restart): without use_input_w, W is set again from the
  // kinematic surface condition (set_w_surface with the znw^2 fill) whatever it holds; WRF's w_1 comes from u_1, which
  // the next step's small_step_prep replaces, so w_1 = w_2 here
  dyn::set_w_surface(s.w_2, s.u_2, s.v_2, b, g, true);
  s.w_1.copy_from(s.w_2);
  copy_to_dev(s.al.data() - Lm.offset, al.data(), s.al.bytes());
  copy_to_dev(s.p.data() - Lm.offset, p.data(), s.p.bytes());
  copy_to_dev(s.alt.data() - s.alt.layout().offset, alt.data(), s.alt.bytes());
  fill_halos({&s.al, &s.p, &s.alt}, g);
}

void init_real_aerosols(const io::Config& cfg, Model& m) {
  dyn::PhysicsCoupling* pc = m.rk->physics();
  const Grid& g = m.g;
  const int nx = g.nx, ny = g.ny;
  const std::string wi_path = cfg.get_string("real.dir") + "/" + cfg.get_string("real.wrfinput", "wrfinput_d01");
  // QNWFA2D / QNIFA2D: Registry i01, from wrfinput (real.exe writes 0 with aer_init_opt = 0)
  for (auto [f, name] : {std::pair{&pc->qnwfa2d, "QNWFA2D"}, std::pair{&pc->qnifa2d, "QNIFA2D"}}) {
    const std::vector<double> v = read_var_if_present(wi_path, name, std::size_t(nx) * ny);
    f->fill_host([&](int i, int j, int) { return v.empty() ? 0.0 : v[std::size_t(j) * nx + i]; });
  }
  pc->init_aerosols(*m.st, *m.base);
}
#endif

}  // namespace cppwrf::cases
