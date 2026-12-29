// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// Model assembly from a config (host side): grid, case, vertical levels, base and initial
// state, scalars, numerical parameters and the RK3 integrator. Shared by main and tests.
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "cases/adapt_timestep.hpp"
#include "cases/cases.hpp"
#include "core/wrf_time.hpp"
#include "dyn/lateral_bc.hpp"
#include "dyn/diffusion_driver.hpp"
#include "dyn/rk3.hpp"
#include "io/config.hpp"
#include "phys/driver/suite.hpp"

namespace cppwrf::cases {

struct Model {
  Grid g;
  CaseDef cd;
  std::vector<double> eta;
  std::vector<double> xlat;
  std::vector<double> xlong;
  std::unique_ptr<dyn::BaseState> base;
  std::unique_ptr<dyn::State> st;
  std::unique_ptr<dyn::Tendencies> tend;
  dyn::LargeStepParams lp;
  dyn::AcousticParams ap;
  dyn::ScalarParams sp;
  double run_time = 0;
  long nsteps = 0;
  int n_sound = 0;
  int diff_opt = 0;
  int km_opt = 1;
  int hybrid_opt = 0;
  int map_proj = 0;
  double cen_lat = 0.0, cen_lon = 0.0;
  double truelat1 = 0.0, truelat2 = 0.0;
  double moad_cen_lat = 0.0, stand_lon = 0.0;
  std::string start_date;
  // fields only the initialisation sets, for the history output (ideal runs: TSK, TMN, the first frame's T)
  std::map<std::string, std::vector<double>> init_out;
  std::unique_ptr<dyn::RK3> rk;  // null when nsteps == 0
  std::unique_ptr<dyn::LateralBC> bc;  // real data: specified lateral boundaries
  double bdy_interval_s = 0.0;          // real data: the wrfbdy interval (seconds)
  // input_wrf (share/input_wrf.F:595-900) reads the land-use attributes at every boundary input too: from domain 1's
  // first step on, the surface physics and the files opened later have wrfbdy_d01's. Set only when they are not
  // wrfinput_d01's (real_case.cpp); on: the first boundary input is done
  struct BdyLanduse {
    bool differs = false, on = false;
    std::string mminlu;
    int iswater = 0, islake = -1, isice = 0, isurban = 0, isoilwater = 14;
  } bdy_landuse;
  std::unique_ptr<dyn::DiffusionDriver> diff;
  std::unique_ptr<phys::driver::PhysicsSuite> suite;  // column physics (sfclay/LSM/PBL), null: off  // WRF diff_opt 1 / sixth-order diffusion (null: off)
  // Called before step n (1-based) of the time loop: boundary interval switching (real data).
  std::function<void(long)> before_step;

  // ---- use_adaptive_time_step (time.adaptive = true): WRF's clock and adapt_timestep ----
  std::unique_ptr<AdaptTimeStep> adapt;  // null: a fixed time step
  // a fixed time step: WRF's clock step (set_timekeeping.F: time_step + time_step_fract_num / den for d01, the
  // parent's / parent_time_step_ratio for a nest; time.dt_den = that denominator, which the nest driver sets); the
  // clock after n steps is n times it, exactly (ESMF_ClockAdvance)
  wrf_time::Interval dt_clock;
  wrf_time::Interval now;         // current time - this run's start (the start of the coming step)
  wrf_time::Interval step_end;    // now + the step's dt (set by adapt_step)
  wrf_time::Interval sim_offset;  // this run's start - the simulation start (a resumed run: the restart time)
  wrf_time::Interval run_length;  // stop time - this run's start
  // med_latbound_in at the time since the simulation start: the boundary records and dtbc (real data)
  std::function<void(const wrf_time::Interval&)> before_step_time;
  // solve_em.F:352-386 at the start of step n: the boundary input, adapt_timestep, the new dt of every component,
  // the CFL maxima zeroed; step_end = now + dt
  void adapt_step(long n);
  // ESMF_ClockAdvance after step n
  void advance_clock() { now = step_end; }
  // the large step of every component and the acoustic step count of solve_em.F:458 (adaptive time step)
  void set_dt(double dt);

  static Model build(const io::Config& cfg);
};

// after g.dt = time.dt: that is the clock's step (Grid::dt_exact); time.dt_wrf, set by the nest driver for a nest
// whose WRF grid%dt (the parent's REAL grid%dt / parent_time_step_ratio, set_timekeeping.F:368) is not time.dt rounded
// to real (the FP32 build's nests of nests), is WRF's grid%dt, the model's dt
inline void set_wrf_dt(const io::Config& cfg, Grid& g) {
  g.dt_exact = 0;
  if (!cfg.has("time.dt_wrf")) return;
  g.dt_exact = g.dt;
  g.dt = cfg.get_double("time.dt_wrf");
}
// The nest driver builds a nest's model inside this scope: with use_adaptive_time_step the nest's start_em adapts its
// step from the parent's (adapt_timestep_em.F:213-227)
struct AdaptNestScope {
  explicit AdaptNestScope(const AdaptTimeStep* parent);
  ~AdaptNestScope();
  AdaptNestScope(const AdaptNestScope&) = delete;
  AdaptNestScope& operator=(const AdaptNestScope&) = delete;
};

// case = real: grid, base and initial state, boundaries from wrfinput/wrfbdy (src/cases/real_case.cpp)
void init_real_case(const io::Config& cfg, Model& m);
// a wrfinput with a valid HYPSOMETRIC_OPT attribute (1 or 2); without one wrf.exe runs hypsometric_opt = 1 in every
// domain (share/input_wrf.F:1043-1058). true for a file that cannot be opened (its reader reports it)
bool input_has_hypsometric_opt(const std::string& path);
// mp_physics = 28: QNWFA2D / QNIFA2D from wrfinput, then thompson_init's aerosol profiles (real_case.cpp)
void init_real_aerosols(const io::Config& cfg, Model& m);
// start_em's state part again (the digital filter's start_domain calls): t_1, ph_1, mu_1 from the stage values, al,
// p and alt from them and the base state (real_case.cpp)
void start_em_state(Model& m);
// phy_init again on the model's fields, as start_domain runs it at a digital-filter stage's start (not a restart, not
// moved, start_of_simulation): the resets of phy_init, ra_init, bl_init (LSMINIT), cu_init and mp_init for the
// physics run_dfi accepts (dfi.cpp); julday: the stage start's day of the year (landuse_init's season)
void phy_init_dfi(const io::Config& cfg, Model& m, int julday);
// Column physics (real data, P1 suite): true if any of phys.sf_sfclay_physics,
// sf_surface_physics, bl_pbl_physics is set; init_real_physics builds the suite, fills the
// initial surface state as WRF start_domain/phy_init and attaches it to m.rk (real_physics.cpp).
bool wants_column_physics(const io::Config& cfg);
void init_real_physics(const io::Config& cfg, Model& m);
// &stoch (src/cases/stoch_setup.cpp): any scheme set in [stoch]; init_stoch checks the configuration, builds domain 1's
// pattern generator on m.suite and runs INITIALIZE_STOCH; load_stoch_wrfrst: its state from WRF's restart file
bool wants_stoch(const io::Config& cfg);
// check_stoch_config: the refusals that need only the configuration (Model::build runs them before any input)
void check_stoch_config(const io::Config& cfg);
void init_stoch(const io::Config& cfg, Model& m);
void load_stoch_wrfrst(const std::string& path, phys::stoch::StochPhysics& sp);
// a cold start with SPP: SPFORCC2..4 / SPFORCS2..4 from wrfinput (WRF's input stream; absent: 0)
void load_stoch_wrfinput(const std::string& path, phys::stoch::StochPhysics& sp);
// med_nest_initial's second start_domain of the nest and of its parent (two-way: after the feedback; one-way: on its
// own fields): phy_init again (landuse_init, TSK_SAVE, XICEM, Noah's SNOALB without rdmaxalb, the LSM / lake / ocean
// inits), on this worker's patch; fed_back = false for a domain nothing was fed back to (a nest, a one-way parent)
void phy_init_after_feedback(const io::Config& cfg, Model& m, bool fed_back = true);
// start_em's terrain part (not a restart) again: CTOPO / CTOPO2 (topo_wind) and the slope / shading arrays from the
// domain's current HT (a nest's blended terrain, a parent's fed-back one) and XLAND
void phy_init_topo(const io::Config& cfg, Model& m);
// start_em's phy_init on a moved nest's new points (grid%moved, set_tiles with imask_nostag; strip at the domain's
// points j * nx + i, lu_index the nest's moved LU_INDEX there); the physics options it is ported for, others throw.
// Returns landuse_init's THC at the domain's points (valid on the strip).
std::vector<double> phy_init_moved(const io::Config& cfg, Model& m, const std::vector<unsigned char>& strip,
                                   const std::vector<double>& lu_index);
// The options phy_init_moved is ported for (a column-physics suite, no grid_fdda, ...): throws otherwise (checked
// when the run starts, for every nest a move names; tag names the domain in the message)
void check_phy_init_moved(const io::Config& cfg, const Model& m, const std::string& tag);
// sst_update = 1: the auxinput4 record of `date` (WRF date string) from wrflowinp_d0N into the suite's fields
void read_wrflowinp(const std::string& path, const std::string& date, phys::driver::PhysicsSuite& su);
// grid_fdda = 1: the auxinput10 record of `date` from wrffdda_d0N into the suite's analyses (fdda3d, fdda2d)
void read_wrffdda(const std::string& path, const std::string& date, phys::driver::PhysicsSuite& su);
// grid_sfdda = 1: the auxinput9 record of `date` from wrfsfdda_d0N into the suite's surface analyses (Registry i9)
void read_wrfsfdda(const std::string& path, const std::string& date, phys::driver::PhysicsSuite& su);
// phy_init's landuse_init (LANDUSE.TBL for the season of julday) on the wrfinput LU_INDEX, SEAICE, SNOWC;
// usemonalb: ALBBCK keeps the wrfinput value (albbck_in) and snow-covered points take ALBEDO = SNOALB
// (snoalb_in, the wrfinput SNOALB); both may be empty without usemonalb
struct LanduseInit {
  std::vector<double> albbck, albedo, z0, embck, emiss, mavail, xland, thc;
  int isn = 1;                  // season (1 summer, 2 winter)
  int lucats = 0, luseas = 0;   // LANDUSE.TBL categories and seasons
  std::vector<double> lu_state;  // WRF's LU_STATE: per category SCFX, then per season ALBD SLMO SFEM SFZ0 SFHC THERIN
};
LanduseInit landuse_init(const std::string& table_dir, const std::string& mminlu, int julday, double cen_lat,
                         int iswater, int isice, const std::vector<double>& lu, const std::vector<double>& xice,
                         const std::vector<double>& snowc, int fractional_seaice, bool usemonalb,
                         const std::vector<double>& albbck_in, const std::vector<double>& snoalb_in);

// The wrfinput variable of a State scalar (Registry dataname: qc QCLOUD, qnn QNCCN, ...); "" for one no input stream
// reads (tke, passive tracers)
std::string wrfinput_scalar_name(const std::string& q);
// Comma-separated list (whitespace trimmed, empty entries dropped).
std::vector<std::string> split_list(const std::string& s);
// domain.bc_x / bc_y: periodic | symmetric | specified | open
BC parse_bc(const std::string& s);
// The smallest grids the kernels index within their halos (throws): nz >= 3 (e_vert >= 4: the 3-level stencils of
// the surface w, phy_prep, the microphysics fall speeds); a symmetric axis of at least Grid::halo points (the mirror
// of a narrower axis reads the other side's halo); specified boundaries: at least 9 x 9 points (e_we, e_sn >= 10,
// WRF's smallest decomposed patch; the relaxation rows reach i +- 1 from row 4)
void check_grid_size(const Grid& g);
// A decomposed run: run.tiles / CPPWRF_TILES, run.ranks, or the calling thread a worker of tiles or of an MPI run
// (an mpirun needs neither run.ranks nor CPPWRF_RANKS: tiles_mpi.cpp mpi_run takes the most square layout)
bool decomposed_run(const io::Config& cfg);

}  // namespace cppwrf::cases
