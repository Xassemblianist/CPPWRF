// SPDX-License-Identifier: GPL-3.0-or-later
// The stochastic physics of a run (&stoch; src/phys/stoch/stoch.hpp): the options of the [stoch] section (WRF's
// namelist names), the configurations WRF 4.8.0 is ported for here, INITIALIZE_STOCH at the start and the pattern state
// of a run resumed from WRF's restart file.
#include <array>
#include <cmath>
#include <cstdio>
#include <memory>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <vector>

#include "cases/model.hpp"
#include "core/parse_real.hpp"
#include "core/tiles.hpp"
#include "phys/driver/suite.hpp"
#include "phys/stoch/stoch.hpp"

#ifdef CPPWRF_HAVE_NETCDF
#include <netcdf.h>

#include "io_netcdf/wrf_readers.hpp"
#endif

namespace cppwrf::cases {

namespace {
// check_a_mundo (module_check_a_mundo.F:1148-1232): spp = 1 sets spp_conv / spp_pbl / spp_lsm, stoch_force_opt = 1
// sets skebs, stoch_vertstruc_opt = 1 sets skebs_vertstruc
phys::stoch::StochOptions stoch_options(const io::Config& cfg) {
  phys::stoch::StochOptions o;
  auto gi = [&](const char* k, int d) { return int(cfg.get_int(k, d)); };
  // a REAL namelist value: gfortran's READ rounds the decimal once to real*4 (strtof), not through double
  auto gf = [&](const char* k, float d) { return cfg.has(k) ? sto_kind<float>(cfg.get_string(k)) : d; };
  // the scheme switches are 0 or 1: WRF turns a scheme's package on for a value /= 0 (check_a_mundo) but updates the
  // SPP patterns for == 1 only (module_first_rk_step_part2.F: spp_conv 2 writes a zero PATTERN_SPP_CONV); other
  // values are refused (tools/wrf2cppwrf.py translate_stoch too)
  auto sw = [&](const char* k) {
    const int v = gi(k, 0);
    if (v != 0 && v != 1)
      throw std::runtime_error(std::string("stochastic physics (&stoch): ") + k + " = " + std::to_string(v) +
                               " is not supported (0 or 1)");
    return v;
  };
  const int skebs = sw("stoch.skebs"), force = sw("stoch.stoch_force_opt");
  o.skebs = skebs != 0 || force == 1 ? 1 : 0;
  o.sppt = sw("stoch.sppt") != 0 ? 1 : 0;
  o.rand_perturb = sw("stoch.rand_perturb") != 0 ? 1 : 0;
  const bool spp = sw("stoch.spp") != 0;
  o.spp_conv = spp || sw("stoch.spp_conv") != 0 ? 1 : 0;
  o.spp_pbl = spp || sw("stoch.spp_pbl") != 0 ? 1 : 0;
  o.spp_lsm = spp || sw("stoch.spp_lsm") != 0 ? 1 : 0;
  o.nens = gi("stoch.nens", o.nens);
  o.skebs_vertstruc = gi("stoch.stoch_vertstruc_opt", 0) == 1 ? 1 : gi("stoch.skebs_vertstruc", 0);
  o.sppt_vertstruc = gi("stoch.sppt_vertstruc", 0);
  o.rand_pert_vertstruc = gi("stoch.rand_pert_vertstruc", 0);
  o.vertstruc_spp_conv = gi("stoch.vertstruc_spp_conv", 0);
  o.vertstruc_spp_pbl = gi("stoch.vertstruc_spp_pbl", 0);
  o.vertstruc_spp_lsm = gi("stoch.vertstruc_spp_lsm", 0);
  o.tot_backscat_psi = gf("stoch.tot_backscat_psi", o.tot_backscat_psi);
  o.tot_backscat_t = gf("stoch.tot_backscat_t", o.tot_backscat_t);
  o.ztau_psi = gf("stoch.ztau_psi", o.ztau_psi);
  o.ztau_t = gf("stoch.ztau_t", o.ztau_t);
  o.rexponent_psi = gf("stoch.rexponent_psi", o.rexponent_psi);
  o.rexponent_t = gf("stoch.rexponent_t", o.rexponent_t);
  o.kminforct = gi("stoch.kminforct", o.kminforct);
  o.lminforct = gi("stoch.lminforct", o.lminforct);
  o.kmaxforct = gi("stoch.kmaxforct", o.kmaxforct);
  o.lmaxforct = gi("stoch.lmaxforct", o.lmaxforct);
  o.iseed_skebs = gi("stoch.iseed_skebs", o.iseed_skebs);
  o.iseed_sppt = gi("stoch.iseed_sppt", o.iseed_sppt);
  o.iseed_rand_pert = gi("stoch.iseed_rand_pert", o.iseed_rand_pert);
  o.iseed_spp_conv = gi("stoch.iseed_spp_conv", o.iseed_spp_conv);
  o.iseed_spp_pbl = gi("stoch.iseed_spp_pbl", o.iseed_spp_pbl);
  o.iseed_spp_lsm = gi("stoch.iseed_spp_lsm", o.iseed_spp_lsm);
  o.gridpt_stddev_sppt = gf("stoch.gridpt_stddev_sppt", o.gridpt_stddev_sppt);
  o.stddev_cutoff_sppt = gf("stoch.stddev_cutoff_sppt", o.stddev_cutoff_sppt);
  o.lengthscale_sppt = gf("stoch.lengthscale_sppt", o.lengthscale_sppt);
  o.timescale_sppt = gf("stoch.timescale_sppt", o.timescale_sppt);
  o.gridpt_stddev_rand_pert = gf("stoch.gridpt_stddev_rand_pert", o.gridpt_stddev_rand_pert);
  o.stddev_cutoff_rand_pert = gf("stoch.stddev_cutoff_rand_pert", o.stddev_cutoff_rand_pert);
  o.lengthscale_rand_pert = gf("stoch.lengthscale_rand_pert", o.lengthscale_rand_pert);
  o.timescale_rand_pert = gf("stoch.timescale_rand_pert", o.timescale_rand_pert);
  o.gridpt_stddev_spp_conv = gf("stoch.gridpt_stddev_spp_conv", o.gridpt_stddev_spp_conv);
  o.stddev_cutoff_spp_conv = gf("stoch.stddev_cutoff_spp_conv", o.stddev_cutoff_spp_conv);
  o.lengthscale_spp_conv = gf("stoch.lengthscale_spp_conv", o.lengthscale_spp_conv);
  o.timescale_spp_conv = gf("stoch.timescale_spp_conv", o.timescale_spp_conv);
  o.gridpt_stddev_spp_pbl = gf("stoch.gridpt_stddev_spp_pbl", o.gridpt_stddev_spp_pbl);
  o.stddev_cutoff_spp_pbl = gf("stoch.stddev_cutoff_spp_pbl", o.stddev_cutoff_spp_pbl);
  o.lengthscale_spp_pbl = gf("stoch.lengthscale_spp_pbl", o.lengthscale_spp_pbl);
  o.timescale_spp_pbl = gf("stoch.timescale_spp_pbl", o.timescale_spp_pbl);
  o.gridpt_stddev_spp_lsm = gf("stoch.gridpt_stddev_spp_lsm", o.gridpt_stddev_spp_lsm);
  o.stddev_cutoff_spp_lsm = gf("stoch.stddev_cutoff_spp_lsm", o.stddev_cutoff_spp_lsm);
  o.lengthscale_spp_lsm = gf("stoch.lengthscale_spp_lsm", o.lengthscale_spp_lsm);
  o.timescale_spp_lsm = gf("stoch.timescale_spp_lsm", o.timescale_spp_lsm);
  return o;
}
}  // namespace

bool wants_stoch(const io::Config& cfg) {
  for (const char* k : {"stoch.skebs", "stoch.stoch_force_opt", "stoch.sppt", "stoch.rand_perturb", "stoch.spp",
                        "stoch.spp_conv", "stoch.spp_pbl", "stoch.spp_lsm", "stoch.multi_perturb", "stoch.perturb_bdy",
                        "stoch.perturb_chem_bdy"})
    if (cfg.get_int(k, 0) != 0) return true;
  return false;
}

void check_stoch_config(const io::Config& cfg) {
  if (!wants_stoch(cfg)) return;
  auto no = [](const std::string& why) { throw std::runtime_error("stochastic physics (&stoch): " + why); };
  if (cfg.get_int("stoch.multi_perturb", 0) != 0) no("multi_perturb (STOCHPERT.TBL perturbations) is not ported");
  if (cfg.get_int("stoch.perturb_bdy", 0) != 0) no("perturb_bdy (spec_bdy_dry_perturb) is not ported");
  if (cfg.get_int("stoch.perturb_chem_bdy", 0) != 0) no("perturb_chem_bdy (WRF-Chem) is not ported");
  const phys::stoch::StochOptions o = stoch_options(cfg);
  // hrrr_cycling = .false. (Registry default .true.; tools/wrf2cppwrf.py writes it to [stoch]): on a restart WRF draws
  // new SKEBS / SPPT / RAND_PERTURB seeds from the namelist (module_stoch.F:160 / 202 / 226); a resumed run here keeps
  // the restart file's (load_stoch_wrfrst), and CPPWRF's own restart file carries no pattern state
  if (!cfg.get_bool("stoch.hrrr_cycling", true) && (o.skebs || o.sppt || o.rand_perturb) &&
      !cfg.get_string("run.restart_file", "").empty())
    no("hrrr_cycling = false with skebs / sppt / rand_perturb in a resumed run (run.restart_file) is not supported: "
       "WRF draws new seeds from the namelist there (module_stoch.F:160 / 202 / 226), CPPWRF keeps the restart file's");
  // the SPP consumers of WRF 4.8.0 are not ported: MYNN (PBL and surface layer) and GSL drag read pattern_spp_pbl,
  // RUC reads pattern_spp_lsm; with the other schemes the patterns are output only (cumulus_driver replaces
  // pattern_spp_conv by a local zero array: no scheme reads it). The keys the suite reads (gwd_opt: [dyn])
  if (o.spp_pbl && (cfg.get_int("phys.bl_pbl_physics", 0) == 5 || cfg.get_int("phys.sf_sfclay_physics", 0) == 5 ||
                    cfg.get_int("dyn.gwd_opt", 0) == 3))
    no("spp_pbl with MYNN (bl_pbl_physics / sf_sfclay_physics = 5) or gwd_opt = 3 is not ported");
  if (o.spp_lsm && cfg.get_int("phys.sf_surface_physics", 0) == 3)
    no("spp_lsm with the RUC land-surface model is not ported");
}

void init_stoch(const io::Config& cfg, Model& m) {
  if (!wants_stoch(cfg)) return;
  auto no = [](const std::string& why) { throw std::runtime_error("stochastic physics (&stoch): " + why); };
  check_stoch_config(cfg);
  // WRF's -r8 build passes its promoted 8-byte REAL / 16-byte COMPLEX arrays to FFTPACK5's cfft1i / cfft1b, which
  // declare real(kind=4) / complex(kind=4) (module_stoch.F:81, 1368-1390; external/fftpack/fftpack5/cfft1b.F:84-90):
  // its transforms are garbage and there is no FP64 reference
  if (!std::is_same_v<real, float>)
    no("supported in the FP32 builds only (cmake -DCPPWRF_DOUBLE=OFF): WRF's -r8 build passes 8-byte REAL / 16-byte "
       "COMPLEX arrays to FFTPACK5's real(kind=4) / complex(kind=4) cfft1i / cfft1b, so there is no FP64 reference");
  if (!m.suite) no("needs the column physics (surface-layer, land-surface, PBL or cumulus physics)");
  if (cfg.get_bool("real.nested", false)) no("nests are not supported (the patterns of domain 1 interpolated to a nest)");
  if (tile::options(cfg.get_string("run.tiles", "1")).on() || !cfg.get_string("run.ranks", "").empty() || tile::tiled())
    no("run.tiles / MPI ranks are not supported (WRF's serial pattern generator, one tile)");
  if (cfg.get_bool("time.adaptive", false)) no("the adaptive time step (use_adaptive_time_step) is not supported");
  const phys::stoch::StochOptions o = stoch_options(cfg);
  // check_a_mundo stops for SPPT, RAND_PERTURB and SPP with kminforct etc. changed (they are for SKEBS)
  if ((o.sppt || o.rand_perturb || o.spp_on()) &&
      (o.kminforct != 1 || o.kmaxforct != 1000000 || o.lminforct != 1 || o.lmaxforct != 1000000))
    no("--- ERROR: If you really want to modify \"kminforct\" etc.,  edit module_check a_mundo. (they are for SKEBS "
       "only and must keep their defaults with sppt, rand_perturb or spp)");
  for (int v : {o.skebs_vertstruc, o.sppt_vertstruc, o.rand_pert_vertstruc, o.vertstruc_spp_conv,
                o.vertstruc_spp_pbl, o.vertstruc_spp_lsm})
    if (v != 0 && v != 1) no("the vertical structure options are 0 or 1");
  const Grid& g = m.g;
  if (g.dt != std::floor(g.dt)) no("a time step with a fraction (time_step_fract) is not supported");
  // rand_seed: start_year * (start_month * 100 + start_day) + start_hour of the run's start
  const std::string sd = cfg.get_string("run.start_date", m.start_date);
  std::array<int, 4> start{};
  if (sd.size() < 13 || std::sscanf(sd.c_str(), "%d-%d-%d_%d", &start[0], &start[1], &start[2], &start[3]) != 4)
    no("the run's start date is unknown (" + sd + ")");
  // num_stoch_levels = e_vert (check_a_mundo), the spectral domain the staggered e_we x e_sn
  auto sp = std::make_unique<phys::stoch::StochPhysics>(o, g.nx + 1, g.ny + 1, g.nz + 1, int(g.dt), float(g.dx),
                                                        float(g.dy), start);
  // SPFORCC2..4 / SPFORCS2..4 are in WRF's input stream (registry.stoch I/O irh): a cold start begins UPDATE_STOCH's
  // AR(1) recursion from wrfinput's values (real.exe writes zeros; a wrfinput from a wrfout carries the coefficients);
  // a resumed run reads them from wrfrst (load_stoch_wrfrst)
  if (o.spp_on() && cfg.get_string("run.restart_file", "").empty() && cfg.get_string("run.case", "") == "real")
    load_stoch_wrfinput(cfg.get_string("real.dir", ".") + "/" + cfg.get_string("real.wrfinput", "wrfinput_d01"), *sp);
  sp->init(false);
  m.suite->enable_stoch(std::move(sp));
}

#ifdef CPPWRF_HAVE_NETCDF
namespace {
// read one stochastic-physics variable of an open file into out (n values after Time); a missing variable throws
// unless optional (then out keeps its values)
void read_stoch_var(int id, const std::string& path, const char* name, void* out, bool ints, std::size_t n,
                    bool optional) {
  int var;
  if (nc_inq_varid(id, name, &var) != NC_NOERR) {
    if (optional) return;
    nc_close(id);
    throw std::runtime_error(path + ": no " + std::string(name) + " (stochastic physics state)");
  }
  std::size_t len = 1;
  int nd;
  nc_inq_varndims(id, var, &nd);
  std::vector<int> dims(static_cast<std::size_t>(nd));
  nc_inq_vardimid(id, var, dims.data());
  for (int d = 1; d < nd; ++d) {  // (Time, ...)
    std::size_t l;
    nc_inq_dimlen(id, dims[std::size_t(d)], &l);
    len *= l;
  }
  if (len != n) {
    nc_close(id);
    throw std::runtime_error(path + ": " + name + " has " + std::to_string(len) + " values, not " + std::to_string(n));
  }
  const int rc = ints ? io_netcdf::get_start_record(id, var, static_cast<int*>(out))
                      : io_netcdf::get_start_record(id, var, static_cast<float*>(out));
  if (rc != NC_NOERR) {
    nc_close(id);
    throw std::runtime_error(path + ": cannot read " + name);
  }
}
}  // namespace

// A cold start with SPP (package stoch_param_perturb): SPFORCC2..4 / SPFORCS2..4 of wrfinput (input_wrf of the
// Registry i fields; a variable the file lacks keeps its initial 0, as input_wrf leaves it)
void load_stoch_wrfinput(const std::string& path, phys::stoch::StochPhysics& sp) {
  int id;
  if (nc_open(path.c_str(), NC_NOWRITE, &id) != NC_NOERR) throw std::runtime_error("cannot open " + path);
  const std::size_t n2 = std::size_t(sp.ide()) * std::size_t(sp.jde());
  struct P { const char *c, *s; phys::stoch::Pattern* p; };
  for (const P& p : {P{"SPFORCC2", "SPFORCS2", &sp.spp_conv}, P{"SPFORCC3", "SPFORCS3", &sp.spp_pbl},
                     P{"SPFORCC4", "SPFORCS4", &sp.spp_lsm}}) {
    read_stoch_var(id, path, p.c, p.p->forcc.data(), false, n2, true);
    read_stoch_var(id, path, p.s, p.p->forcs.data(), false, n2, true);
  }
  nc_close(id);
}

// A run resumed from WRF's restart file: the spectral coefficients (Registry r; the three SPP patterns' whenever SPP is
// on, package stoch_param_perturb) and the seeds (ISEEDARR_*, rh) of the schemes on, then INITIALIZE_STOCH's restart
// path (hrrr_cycling = .true.: amplitudes and vertical structure again, no new seeds, no spin-up)
void load_stoch_wrfrst(const std::string& path, phys::stoch::StochPhysics& sp) {
  int id;
  if (nc_open(path.c_str(), NC_NOWRITE, &id) != NC_NOERR) throw std::runtime_error("cannot open " + path);
  auto read = [&](const char* name, void* out, bool ints, std::size_t n) {
    read_stoch_var(id, path, name, out, ints, n, false);
  };
  const auto& o = sp.options();
  const std::size_t n2 = std::size_t(sp.ide()) * std::size_t(sp.jde());
  // on: the scheme runs (its seeds); coeffs: its coefficients are allocated (SPP: any of the three)
  struct P { const char *c, *s, *seed; phys::stoch::Pattern* p; bool on, coeffs; };
  const bool spp = o.spp_on();
  const P ps[] = {{"SPSTREAMFORCC", "SPSTREAMFORCS", "ISEEDARR_SKEBS", &sp.psi, o.skebs != 0, o.skebs != 0},
                  {"SPTFORCC", "SPTFORCS", nullptr, &sp.t, o.skebs != 0, o.skebs != 0},
                  {"SPPTFORCC", "SPPTFORCS", "ISEEDARR_SPPT", &sp.sppt, o.sppt != 0, o.sppt != 0},
                  {"SPFORCC", "SPFORCS", "ISEEDARR_RAND_PERTURB", &sp.rand, o.rand_perturb != 0, o.rand_perturb != 0},
                  {"SPFORCC2", "SPFORCS2", "ISEEDARRAY_SPP_CONV", &sp.spp_conv, o.spp_conv != 0, spp},
                  {"SPFORCC3", "SPFORCS3", "ISEEDARRAY_SPP_PBL", &sp.spp_pbl, o.spp_pbl != 0, spp},
                  {"SPFORCC4", "SPFORCS4", "ISEEDARRAY_SPP_LSM", &sp.spp_lsm, o.spp_lsm != 0, spp}};
  for (const P& p : ps) {
    if (p.coeffs) {
      read(p.c, p.p->forcc.data(), false, n2);
      read(p.s, p.p->forcs.data(), false, n2);
    }
    if (p.on && p.seed) read(p.seed, p.p->seed.data(), true, p.p->seed.size());
  }
  nc_close(id);
  sp.init(true);
}
#else
void load_stoch_wrfinput(const std::string&, phys::stoch::StochPhysics&) {}
void load_stoch_wrfrst(const std::string&, phys::stoch::StochPhysics&) {
  throw std::runtime_error("stochastic physics: restart files need NetCDF");
}
#endif

}  // namespace cppwrf::cases
