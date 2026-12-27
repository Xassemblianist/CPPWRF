#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""The verified option values of the FP32 builds (data/verified_options.txt): the secondary options (every option of
a run besides the ten physics selectors of data/verified_combos.txt) and the values of each that a suite case
(tests/verify/cases) of the build runs against WRF real*4, and the rule that src/io/verified_options.cpp applies to a
run of an FP32 build (the same rule as option_misses below; docs/USER_GUIDE.md "Verified combinations").

  verified_options.py             rewrite data/verified_options.txt from the cases and the model's sources
  verified_options.py --check     exit 1 when data/verified_options.txt differs (ctest verified_options_current)
  verified_options.py --print     print the table
  verified_options.py --unproven  print the option values that an FP64 suite case runs and no case of an FP32 build
                                  does (what the rule refuses there), per build

The table has two kinds of rows.

  key <key> <class> <default>     an option the rule looks at, from the model's sources (src/: the readers of the
                                  configuration, Config::get_int / get_bool / get_double / get_wrf_real and the local
                                  helpers)
    class    switch    an integer or logical option: each value is proven by itself
             quantity  a real-valued option (and the integer magnitudes of INT_QUANTITIES: counts, intervals, levels):
                       proven away from its default when a case of the build runs it away from its default
             word      a name (run.case): each value is proven by itself
    default  the value the model takes without the key (always accepted), or ? when the sources give no single
             literal (then only the values of the rows below are accepted)
  <build> <key> <value> <case>    a value a suite run of the build has: build cpu_sp, cuda_sp_id (FP32 identity) or
                                  cuda_fast (the fast CUDA FP32 build's tolerance cases); value * for a quantity
                                  away from its default; case the first suite case (in the cases' order) with it

  nodefault <build> <key> -      no case of the build runs the key at its default (where the key acts): the
                                  default is refused in the build too, set or not, where the key acts (dyn.damp_opt 0:
                                  every FP32 real case runs 3)
  acts <key> <ctl>=<def> <vals>  the key's code runs only where the controller ctl (def without it) has one of the
                                  values (!vals: none of them); a key acts where one of its acts rows holds (ACTS_WHEN);
                                  a row of several terms (<c1>=<d1>&<c2>=<d2> <v1>&<v2>) holds where all of them hold.
                                  A value away from the default gets a row of the build only from a case where the key
                                  acts (and, for DATA_ACTIVE keys, only from the cases whose data are known to reach
                                  the key's code)
  paired <key>=<def> <ctl>=<def> <skip>
                                  the key's value is proven only together with the controller's value it ran with
                                  (PAIRED: a run's (ctl, key) values, defaults where unset, need a pair row of the
                                  build; skip "-" or !v1,v2: controller values where the pair is not checked)
  pair <build> <key>=<v> <ctl>=<w> <case>
                                  a (key, controller) pair of values a suite run of the build has

The keys feature.restart and feature.decomposed (no options: 1 when the run resumes from a restart file / runs as
several patches, tools/verified_combos.py run_features) take part in the pairs only.

The rule, for a run of an FP32 build (the FP64 builds are not looked at): in each domain's configuration (one domain:
the run's; nests: the run's with each domain's [d0N] entries, or a d0N.config file with them, as
src/cases/nest_driver.cpp parse_nest_specs builds it), normalised (normalize: WRF's aliases and derived values), every
key of the sections GATED_SECTIONS and of EXTRA_KEYS that is set, and every key of a nodefault row of the build, must
  - be inert there (INERT: an option the domain's other options switch off, e.g. km_opt 1 / 4 without diffusion), or
  - equal the key's default (and the build has no nodefault row of the key, or the key does not act in the domain
    by its acts rows), or
  - have a row of the build (cuda_fast: also cuda_sp_id's) with the same value (a quantity with a default: a * row; a
    signed quantity: * above zero, -* below).
  and every PAIRED (key, controller) of the domain (but where the controller has a skip value) must have a pair row
of the build with the same two values (each the domain's entry or the pair's default; cuda_fast: also cuda_sp_id's).
A key the table does not list (the sources read it in a way the scan does not see) is a switch without a default. Keys
that are no options (FREE_KEYS: paths, internal keys) and text or list values are not looked at. Values the model takes
from its input files when the configuration has no key (dyn.hybrid_opt and dyn.hypsometric_opt from wrfinput,
phys.convtrans_avglen_m from namelist.input) are checked by the model as if set (src/cases/model.cpp).
"""
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
TABLE = os.path.join(REPO, "data", "verified_options.txt")
sys.path.insert(0, HERE)
import verified_combos as vc  # noqa: E402

# the builds the rule applies to (the model: every build whose real is float) and the rows each is checked against
BUILDS = ("cpu_sp", "cuda_sp_id", "cuda_fast")
LOOKUP = {"cpu_sp": ("cpu_sp",), "cuda_sp_id": ("cuda_sp_id",), "cuda_fast": ("cuda_fast", "cuda_sp_id")}
# every key of these sections is an option of the rule (but the selectors, FREE_KEYS, and text / list values)
GATED_SECTIONS = ("phys", "dyn", "fdda", "stoch", "diags")
# and these keys of other sections: the case (an idealised case is its own initialisation and boundary code), the
# nest feedback and its smoother (per domain: [d0N] feedback / smooth_option), the options of the time step
EXTRA_KEYS = ("run.case", "domains.feedback", "domains.smooth_option", "domains.spec_bdy_width", "domains.blend_width",
              "domains.track_level", "domains.corral_dist", "domains.vortex_interval", "domains.max_vortex_speed",
              "domains.time_to_move", "tracers.names", "time.time_step_sound",
              "time.step_to_output_time", "time.adaptation_domain", "time.target_cfl", "time.target_hcfl",
              "time.max_step_increase_pct", "time.max_time_step", "time.min_time_step", "time.starting_time_step",
              "time.max_time_step_den", "time.min_time_step_den", "time.starting_time_step_den")
SELECTOR_KEYS = tuple(f"phys.{k}" for _, k in vc.SELECTORS)
# keys of the gated sections that are no options: the keys parse_nest_specs writes into a nest's configuration, and
# stoch.hrrr_cycling (it acts only on a resumed run with skebs / sppt / rand_perturb, which the model refuses with
# hrrr_cycling = false: src/cases/stoch_setup.cpp)
FREE_KEYS = ("fdda.obs_grid_id", "fdda.obs_levidn", "fdda.obs_parent_grid_ratio", "fdda.obs_twindo_cg",
             "stoch.hrrr_cycling")
# integer options whose value is a magnitude (a count, an interval, a level, a seed), not a choice of code: a quantity
INT_QUANTITIES = (r"time\.(?!step_to_output_time$|adaptation_domain$).*", r"phys\.lagday", r"phys\.ocean_levels", r"phys\.auxhist3_interval",
                  r"phys\.nwp_history_interval", r"fdda\.s?gfdda_interval_m", r"fdda\.s?gfdda_end_h",
                  r"fdda\.d?k_zfac_(uv|t|ph|q)", r"fdda\.[xy]wavenum", r"fdda\.ktrop", r"fdda\.max_obs", r"fdda\.obs_prt_freq", r"fdda\.obs_ionf",
                  r"stoch\.nens", r"stoch\.iseed_.*", r"stoch\.[kl](min|max)forc[ht]")
# real-valued options whose value chooses code: each value proven by itself
EXACT_REALS = ("phys.bl_mynn_closure",)
# quantities whose sign chooses code: proven above zero (*) and below zero (-*) separately (fdda dtramp_min: the ramp
# after end_h or before it, src/phys/driver/fdda_driver.cpp)
SIGNED_QUANTITIES = ("fdda.dtramp_min",)
WORD_KEYS = ("run.case", "tracers.names")
# defaults the sources give in a form the scan cannot read: dyn.hypsometric_opt and dyn.hybrid_opt (real.exe writes
# WRF's defaults 2 into wrfinput, the real cases' values; the model checks an input file's value as if set, and the
# idealised cases' own default is the value the case runs without the key), phys.convtrans_avglen_m (WRF's namelist
# default 30, read from namelist.input when the configuration has no key: the model checks another value as if set)
DEFAULT_OVERRIDES = {"dyn.hypsometric_opt": ("switch", 2.0), "dyn.hybrid_opt": ("switch", 2.0),
                     "phys.convtrans_avglen_m": ("quantity", 30.0)}
# the moving nests' per-domain keys ([d0N] corral_dist, ...; src/cases/nest_move.cpp reads them through a list of
# names): (class, default)
NEST_KEYS = {"domains.corral_dist": ("quantity", 8.0), "domains.vortex_interval": ("quantity", 15.0),
             "domains.max_vortex_speed": ("quantity", 40.0), "domains.time_to_move": ("quantity", 0.0)}
# options the sources read through a table of key names, where the scan sees no reader: (pattern, class, default).
# src/cases/real_physics.cpp, observation nudging: the full / ramp heights of the regimes 1, 2, 4
# (`gd(vk[r][v][0], r == 2 ? -5000 : 50)`, `gd(vk[r][v][1], 50)`)
TABLE_READ_KEYS = ((r"fdda\.obs_nudgezfullr4_(uv|t|q)", "quantity", -5000.0),
                   (r"fdda\.obs_nudgez(full|ramp)r[124]_(uv|t|q)", "quantity", 50.0))
# options whose code runs only where another option switches it on (the scheme or feature they belong to; the
# model reads or uses them only there): key -> ((controller, controller's default, values, True: the key acts where
# the controller has one of the values / False: where it has none of them), ...); the key acts where any entry holds.
# A case credits a key's default to its build only where the key acts (else a nodefault row: the default is refused
# where the key acts), and a nodefault key at its default is refused only where it acts. A value set away from the
# default is checked everywhere, as before. The table writes them as rows "acts <key> <controller>=<default> <values>"
# (!values: none of them). Sources: src/cases/real_physics.cpp (the guarded reads), src/phys/driver/radiation.cpp and
# suite.cpp (radt: the radiation and topo_shading steps), src/cases/wrf_history.cpp (the p / z level diagnostics),
# src/cases/model.cpp init_adaptive (the adaptive time step), src/cases/domain_runner.cpp (auxinput4).
_ON = lambda k: ((k, 0.0, (0.0,), False),)  # noqa: E731  the controller is not 0
_IS = lambda k, *v: ((k, 0.0, tuple(float(x) for x in v), True),)  # noqa: E731
_NOT = lambda k, *v: ((k, 0.0, tuple(float(x) for x in v), False),)  # noqa: E731  none of the values


def _AND(*parts):
    """One acts entry of several terms (each a one-entry _ON / _IS / _NOT): it holds where every term holds."""
    return (tuple(t for p in parts for t in p),)


def _terms(entry):
    """The terms (controller, default, values, inside) of an acts entry: one, or several (_AND)."""
    return entry if isinstance(entry[0], tuple) else (entry,)


_OBS = ("fdda.obs_nudge_wind", "fdda.obs_nudge_temp", "fdda.obs_nudge_mois", "fdda.obs_nudge_pstr",
        "fdda.obs_coef_wind", "fdda.obs_coef_temp", "fdda.obs_coef_mois", "fdda.obs_coef_pstr", "fdda.obs_rinxy",
        "fdda.obs_twindo", "fdda.obs_ionf", "fdda.obs_prt_freq", "fdda.obs_no_pbl_nudge_uv",
        "fdda.obs_no_pbl_nudge_t", "fdda.obs_no_pbl_nudge_q", "fdda.fdda_end", "fdda.obs_idynin", "fdda.obs_dtramp",
        "fdda.obs_sfc_scheme_horiz", "fdda.obs_sfc_scheme_vert", "fdda.obs_max_sndng_gap", "fdda.obs_sfcfact",
        "fdda.obs_sfcfacr", "fdda.obs_dpsmx", "fdda.obs_nudgezfullmin", "fdda.obs_nudgezrampmin", "fdda.obs_nudgezmax",
        "fdda.obs_scl_neg_qv_innov", "fdda.max_obs") + tuple(
        f"fdda.obs_nudgez{a}r{r}_{v}" for a in ("full", "ramp") for r in (1, 2, 4) for v in ("uv", "t", "q"))
_ADAPT = ("time.target_cfl", "time.target_hcfl", "time.max_step_increase_pct", "time.starting_time_step",
          "time.starting_time_step_den", "time.max_time_step_den", "time.min_time_step", "time.min_time_step_den",
          "time.adaptation_domain")
# observation nudging (src/phys/driver/obs_nudging.cpp; WRF phys/module_fddaobs_driver.F, module_fddaobs_rtfdda.F):
# a variable's coefficient acts where the variable is nudged (obs_nudge_<v> = 1); the surface observations' options
# (sfc_scheme_horiz / _vert, sfcfact, sfcfacr, dpsmx) act only inside `if (nudge_pbl)`, i.e. where some nudged
# variable is nudged in the PBL (obs_no_pbl_nudge_<v> != 1); the vertical influence heights (nudgez*, compute_VIH)
# act only with sfc_scheme_vert 0 there, per variable for the _uv / _t / _q ones; obs_dtramp only with obs_idynin 1;
# obs_scl_neg_qv_innov only on moisture
_OBV = (("wind", "uv"), ("temp", "t"), ("mois", "q"))
_OBS_ON = _IS("fdda.obs_nudge_opt", 1)
_PBL = {v: _AND(_OBS_ON, _IS(f"fdda.obs_nudge_{n}", 1), _NOT(f"fdda.obs_no_pbl_nudge_{v}", 1)) for n, v in _OBV}
_PBL_ANY = _PBL["uv"] + _PBL["t"] + _PBL["q"]
_VERT0 = _IS("fdda.obs_sfc_scheme_vert", 0)
_VIH = {v: _AND(*(_PBL[v][0][i:i + 1] for i in range(3)), _VERT0) for v in ("uv", "t", "q")}
_VIH_ANY = _VIH["uv"] + _VIH["t"] + _VIH["q"]
# the microphysics schemes with species in WRF's `scalar` array (src/dyn/state.hpp wrf_scalar: number concentrations,
# Thompson's aerosols, Ferrier's total condensate, P3's ice properties, NSSL's volumes): scalar_mix*_off act only there
# (or with MYNN's advected QKE, bl_mynn_tkeadvect)
SCALAR_MP = (5, 8, 9, 10, 14, 16, 17, 18, 19, 21, 22, 28, 38, 40, 50, 51, 52, 53, 55, 56)
_SCALARS = _IS("phys.mp_physics", *SCALAR_MP) + _IS("phys.bl_mynn_tkeadvect", 1)
ACTS_WHEN = {
    # the scalars' advection (src/dyn/scalars.cpp: scalar_adv_opt only for WRF's `scalar` array, not the moist
    # species or TKE): only where the domain has WRF scalars
    "dyn.scalar_adv_opt": _SCALARS,
    # the nest's smoother of the fed-back fields (nest_feedback.hpp, reached from nest_driver.cpp only with
    # feedback != 0; feedback's default 1)
    "domains.smooth_option": (("domains.feedback", 1.0, (0.0,), False),),
    "phys.mfshconv": _IS("phys.bl_pbl_physics", 4),  # QNSE's EDKF: 0 unless bl_pbl_physics = 4
    "phys.radt": _ON("phys.ra_lw_physics") + _ON("phys.ra_sw_physics") + _ON("phys.topo_shading"),
    **{k: _OBS_ON for k in _OBS},
    **{f"fdda.obs_coef_{n}": _AND(_OBS_ON, _IS(f"fdda.obs_nudge_{n}", 1)) for n in ("wind", "temp", "mois", "pstr")},
    **{k: _PBL_ANY for k in ("fdda.obs_sfc_scheme_horiz", "fdda.obs_sfc_scheme_vert", "fdda.obs_sfcfact",
                             "fdda.obs_sfcfacr", "fdda.obs_dpsmx")},
    **{k: _VIH_ANY for k in ("fdda.obs_nudgezfullmin", "fdda.obs_nudgezrampmin", "fdda.obs_nudgezmax")},
    **{f"fdda.obs_nudgez{a}r{r}_{v}": _VIH[v] for a in ("full", "ramp") for r in (1, 2, 4) for v in ("uv", "t", "q")},
    "fdda.obs_dtramp": _AND(_OBS_ON, _IS("fdda.obs_idynin", 1)),
    "fdda.obs_scl_neg_qv_innov": _AND(_OBS_ON, _IS("fdda.obs_nudge_mois", 1)),
    **{k: _IS("diags.p_lev_diags", 1) for k in ("diags.use_tot_or_hyd_p", "diags.extrap_below_grnd")},
    # p_lev_missing: written where pld leaves a level unset (src/cases/plz_diags.cpp), i.e. below the ground with
    # extrap_below_grnd 1 (its default; 2 extrapolates there) or at a level above the model top; only the first is
    # credited (a level list is no controller of the table)
    "diags.p_lev_missing": _AND(_IS("diags.p_lev_diags", 1), (("diags.extrap_below_grnd", 1.0, (1.0,), True),)),
    "diags.z_lev_missing": _IS("diags.z_lev_diags", 1),
    **{k: _ON("fdda.grid_fdda") for k in ("fdda.guv", "fdda.gt", "fdda.gq", "fdda.gfdda_interval_m",
                                          "fdda.gfdda_end_h", "fdda.if_ramping")},
    **{k: _IS("fdda.grid_fdda", 2) for k in ("fdda.gph", "fdda.xwavenum", "fdda.ywavenum")},
    **{k: _ON("fdda.grid_sfdda") for k in ("fdda.sgfdda_interval_m", "fdda.sgfdda_end_h", "fdda.guv_sfc",
                                           "fdda.gt_sfc", "fdda.gq_sfc", "fdda.rinblw")},
    **{k: _IS("phys.sf_surface_physics", 7) for k in ("phys.pxlsm_smois_init", "phys.pxlsm_modis_veg",
                                                      "fdda.pxlsm_soil_nudge")},
    "phys.auxinput4_interval": _IS("phys.sst_update", 1),
    **{k: _ON("phys.lightning_option") for k in ("phys.lightning_dt", "phys.lightning_start_seconds")},
    # the IC:CG partition and flashrate_factor: skipped for lightning_option 3 (module_lightning_driver.F: GOTO 100);
    # the cell count: the cloud-resolving schemes 1, 2; cldtop_adjustment: the CPM scheme 11
    **{k: _NOT("phys.lightning_option", 0, 3) for k in ("phys.flashrate_factor", "phys.iccg_method",
                                                        "phys.iccg_prescribed_num", "phys.iccg_prescribed_den")},
    "phys.cellcount_method": _IS("phys.lightning_option", 1, 2),
    "phys.cldtop_adjustment": _IS("phys.lightning_option", 11),
    "phys.nwp_history_interval": _ON("phys.nwp_diagnostics"),
    **{k: _ON("phys.sf_lake_physics") for k in ("phys.use_lakedepth", "phys.lakedepth_default",
                                                "phys.lake_min_elev")},
    **{k: _IS("time.adaptive", 1) for k in _ADAPT},
    # max_time_step: the adaptive step's, and nwp_diagnostics' (cal_helicity)
    "time.max_time_step": _IS("time.adaptive", 1) + _ON("phys.nwp_diagnostics"),
    # grid nudging's ramp: with if_ramping 1 only (module_fdda_psufddagd.F, fdda_driver.cpp)
    "fdda.dtramp_min": _AND(_ON("fdda.grid_fdda"), _IS("fdda.if_ramping", 1)),
    # the scalars' diffusion switches: only where the domain has WRF scalars; _mix2_off with diffusion (diff_opt not
    # 0), _mix6_off with the 6th-order filter
    "dyn.scalar_mix2_off": tuple(_AND((t,), _ON("dyn.diff_opt"))[0] for t in _SCALARS),
    "dyn.scalar_mix6_off": tuple(_AND((t,), _ON("dyn.diff_6th_opt"))[0] for t in _SCALARS),
}

def _both(*tags):
    """The cpu_sp cases real_<tag>_fp32_cpu<suffix> and their cuda_sp_id twins (tag "name:suffix,suffix")."""
    out = []
    for t in tags:
        tag, _, sfx = t.partition(":")
        for x in [""] + [f"_{s}" for s in sfx.split(",") if s]:
            out += [f"real_{tag}_fp32_cpu{x}", f"real_{tag}_fp32_cuda_id{x}"]
    return tuple(out)


# keys whose code runs only where the input data reach it (no configuration condition says so): a value away from the
# default gets a row only from the cases named here (the evidence the case reaches the code: a mutant of the value
# fails the case, RULES 15), none: never. A key "<key>=<value>" names one value of the key (the table's value: * / -*
# for a quantity), the others then follow the key's own entry or acts
DATA_ACTIVE = {
    # w_damp (large_step.cpp: the w tendency's damping where the vertical Courant number passes w_beta 1; with
    # w_crit_cfl in the damping's size): the 60-180 s steps of the real-data cases stay below 1 (OPD: at most 0.17 at
    # 60 s); W1C runs R3 at dt 450 s (as the FP64 W1)
    "dyn.w_damping": _both("w1c:75m"),
    "dyn.w_crit_cfl": _both("w1c:75m"),
    # the adaptive step's limits (adapt_timestep.cpp calc_dt): they act only where they bind, i.e. a target below
    # the run's CFL (the step shrinks), min_time_step above the targets' step; ADS's targets (1.0 / 0.84) stay above
    # its CFL (the step only grows to max_time_step): ADSC (target_cfl 0.15), ADSH (target_hcfl 0.1), ADSM
    # (target_hcfl 0.05, min_time_step 45) on domain 1
    "time.target_cfl": _both("adsc:1h"),
    "time.target_hcfl": _both("adsh:1h"),
    # min_time_step: a mutant setting ADSM's 45 back to the default passes real_adsm_fp32_cpu{,_1h} (GitLab
    # 3184048343): the step never falls to the limit, so no case reaches it
    "time.min_time_step": (),
    # grid nudging's ramp after the end (dtramp_min > 0, fdda_driver.cpp): the factor is 1 until end_h, so only a run
    # past gfdda_end_h reaches it (SN4C / SN5C are compared at 60 min; SN4CL runs 100 min)
    "fdda.dtramp_min=*": ("real_sn4cl_r4_fp32_cpu_100m", "real_sn4cl_r4_fp32_cuda_id_100m"),
    # Noah-MP's opt_stc 3 (noahmp_energy.hpp: SnowDepth > 0.05 m over ground warmer than freezing): X4OB's input has
    # at most 0.035 m of snow outside glaciers (run_X4GL_r4, the same X4 inputs): no case reaches it
    "phys.opt_stc=3": (),
    # smooth_option 0 with feedback (N2S0): no mutant has failed the case on its results yet (GitLab 3184048343's
    # mutant stopped N2S0 at the run-wide check instead): unproven
    "domains.smooth_option=0": (),
    # values with no code path of their own (the same code as another value; no other reader): never proven
    # (manager's decision: not normalised to the other value). opt_runsub 6 and 7 take opt_runsub 3's branch
    # (noahmp_water.hpp); bl_mynn_mixscalars is read only for the range check and the global attribute (WRF reads it
    # nowhere else either); iccg_method 2 is iccg_method 0's formula (lightning.hpp)
    "phys.opt_runsub=6": (),
    "phys.opt_runsub=7": (),
    "phys.bl_mynn_mixscalars=1": (),
    "phys.iccg_method=2": (),
    # Noah-MP's glacier treatment: only at land-use cells IVGTYP == ISICE (NoahmpDriverMainMod.F90 198-201,
    # noahmp.hpp NoahmpMainGlacier); the FP32 cases' X4 domain (Anatolia) has none: X4GL's wrfinput has 60 (the
    # highest land points set to ISICE, tests/verify/refs/fp32par3_prep.sh), but at 00 UTC under a snow pack:
    # SNOW >= 9.94, ISNOW < 0, TSK <= 270.7 K, TSLB <= 263.8 K, SH2O 0 on all 60 cells, so no opt_gla 2 branch
    # (SurfaceEnergyFluxGlacierMod 148 / 188, GlacierPhaseChangeMod 130 / 186 / 417, SnowpackHydrologyGlacierMod
    # 69 / 83, WaterMainGlacierMod 118-139) is taken; a mutant with opt_gla 1 (GitLab 3176095261) differs only by the
    # 1-ULP LH round trip of WaterMainGlacierMod 141-144 (LH / EVB / ACLHF, at most 2e-6 W m-2 on 8 cells): no case
    # reaches its physics
    "phys.opt_gla": (),
    # the cap of the vertical influence heights (module_fddaobs_driver.F 599-601): reached only where the PBL top
    # (regime heights) passes obs_nudgezmax - obs_nudgezrampmin; OBV caps at 500 m (PBLH up to 977 m, run_OBY_r4)
    "fdda.obs_nudgezmax": ("real_obv_fp32_cpu", "real_obv_fp32_cpu_1h", "real_obv_fp32_cuda_id",
                           "real_obv_fp32_cuda_id_1h"),
    # the slab's snow limit (module_sf_slab.F, lsm_slab/slab.hpp): only at points with SNOWC > 0 whose TSK / top
    # soil layer pass 273.16 K; the slab never sets SNOWC, real.exe sets it 1 where SNOW >= 10 kg m-2. SLAB0's input
    # (P4, 2026-10-12 06 UTC) has SNOWC 0 everywhere (SNOW at most 7.8 kg m-2), and a mutant without ifsnow 0
    # passes it (GitLab 3175622699): no case reaches the code
    "phys.ifsnow": (),
}
# keys whose values in these cases' data never reach the code (the cases prove the key's other values; a mutant
# without the case's value passes it): key -> cases not counted for the key
DATA_INERT = {
    # aer_opt 3's shortwave aerosol (gt_aod -> calc_aerosol_rrtmg_sw): a mutant halving gt_aod's column AOD in the
    # shortwave aerosol properties passes real_aer3_fp32_cpu{,_1h} (GitLab 3176095261): not shown to reach the
    # compared outputs
    "phys.aer_opt": ("real_aer3_fp32_cpu", "real_aer3_fp32_cpu_1h", "real_aer3_fp32_cuda_id",
                     "real_aer3_fp32_cuda_id_1h"),
    # the vortex search radius 60 * vortex_interval * max_vortex_speed / dx (mediation_nest_move.F 468-485,
    # nest/vortex_center.hpp 111-115): VX2's first search (00:02) covers the whole domain whatever the values, and
    # the later radii (0.24 cells; 0.48 at the defaults) give the same moves (-1, 0) at every minute; a mutant with
    # vortex_interval 15 passes real_vx2_fp32_cpu (GitLab 3176096273). The max_vortex_speed mutant (GitLab
    # 3176095611) has no result (its suite job did not run)
    "domains.vortex_interval": ("real_vx2_fp32_cpu", "real_vx2_fp32_cuda_id"),
    "domains.max_vortex_speed": ("real_vx2_fp32_cpu", "real_vx2_fp32_cuda_id"),
    # tmn_update 1 in the fast build's SKV: KTmnDay (surface_driver.cpp) fires once, at the first step, with tlag =
    # tyr = tmn, so TMN is rewritten as itself, and the case compares U / W / THM / QV only (the fast build accepts
    # the identity build's row, whose cases reach it)
    "phys.tmn_update": ("real_skv_fp32_1h",),
}


def data_excluded(key, value, name):
    """True when DATA_ACTIVE / DATA_INERT do not count the case name for the key's table value (text or canon;
    None: the key as a whole)."""
    ks = [key] + ([f"{key}={text(value)}"] if value is not None else [])
    return any((k in DATA_ACTIVE and name not in DATA_ACTIVE[k]) or name in DATA_INERT.get(k, ()) for k in ks)


def credited(key, raw, c, name, keys):
    """True when the case name's domain c proves its value raw of the key (build_table's rule: the key is not inert,
    acts, and the data reach it)."""
    if inert(key, raw, c) or not acts(key, c, keys):
        return False
    return not data_excluded(key, proven_value(key, raw, keys), name)


def unproven_by_data(key, name, domains, keys):
    """True when no domain of the run that sets the key proves its value (credited): a value the run may carry only
    with cppwrf.allow_unverified."""
    return not any(credited(key, c[key], c, name, keys) for c in domains if key in c)
# controllers outside the gated sections: one value for the run (the root configuration's), carried into each domain
RUN_CONTROLLERS = ("time.adaptive",)
# values proven only together with another option's value (each row (key, key's default, controller, controller's
# default (run.case: the model needs one; real for a configuration without it) or None: no default, controller values
# where the pair is not checked)): what the FP32 cases run on the
# idealized cases (run.case em_*: WRF real*4's ideal.exe and its boundaries; their FP32 cases run hybrid_opt 0,
# periodic / open boundaries, one patch, cold starts) and lightning (its FP32 cases are cold starts); the real-data
# cases' values of the same keys say nothing of an idealized case's code. The feature.* keys are the run's
# composition (FEATURE_KEYS)
PAIRED = (("dyn.hybrid_opt", "2", "run.case", "real", ()),
          ("domain.bc_x", "periodic", "run.case", "real", ("real",)),
          ("domain.bc_y", "periodic", "run.case", "real", ("real",)),
          ("feature.decomposed", "0", "run.case", "real", ()),
          ("feature.restart", "0", "run.case", "real", ()),
          ("feature.restart", "0", "phys.lightning_option", "0", ()))
# the composition features of a run (tools/verified_combos.py run_features) as keys of a domain's configuration: "1"
# when the run has the feature (no entry: 0)
FEATURE_KEYS = {"restart": "feature.restart", "decomposed": "feature.decomposed"}
# the keys a domain's configuration carries for the pairs besides the gated ones (domain.bc_x / bc_y: the run's)
_PAIR_RUN_KEYS = ("domain.bc_x", "domain.bc_y")
# the model's readers of a configuration key: Config's and the local helpers of src/cases (gi, gd, gf, sw, stepc)
READERS = {"get_int": "int", "gi": "int", "sw": "int", "get_bool": "bool", "get_double": "real", "get_wrf_real": "real",
           "gd": "real", "gf": "real", "get_string": "text", "get_double_list": "list", "get_wrf_real_list": "list",
           "stepc": "text"}
HEADER = """\
# The verified option values of CPPWRF's FP32 builds: generated by tools/verified_options.py from the suite cases
# (tests/verify/cases) and the model's sources (src/): do not edit by hand (ctest verified_options_current fails when
# it is stale).
#
# key <key> <class> <default>    an option the rule looks at (every option besides the ten physics selectors of
#                                data/verified_combos.txt): class switch (each value proven by itself), quantity (a
#                                real value or an integer magnitude: proven away from its default as a whole) or word;
#                                default: the model's value without the key, ? when the sources give no single one
# <build> <key> <value> <case>   a value a suite run of the build has, compared with WRF real*4 (cuda_fast: the fast
#                                CUDA FP32 build's tolerance cases); * = a quantity away from its default; case: the
#                                first suite case with it
# sections <section> ...         the sections whose every key is an option of the rule (key rows: the ones the
#                                sources' readers name, and the options of other sections)
# nodefault <build> <key> -      no case of the build runs the key's default where the key acts: refused there
# acts <key> <ctl>=<def> <vals>  the key acts only where ctl (def without it) has one of vals (!vals: none of them)
# paired <key>=<def> <ctl>=<def> <skip>
#                                the key's value is proven only with the controller's value it ran with (? no default;
#                                skip: - or !values, the controller values where the pair is not checked)
# pair <build> <key>=<v> <ctl>=<w> <case>
#                                a pair of values a suite run of the build has (feature.restart / feature.decomposed:
#                                1 for a resumed / decomposed run)
#
# A run of an FP32 build (cpu_sp, cuda_sp_id, cuda_fast: also checked against cuda_sp_id's rows) is verified in its
# options when every listed key that a domain's configuration sets has the key's default or a value with a row of the
# build, and every paired (key, controller) has a pair row of the build (src/io/verified_options.cpp;
# docs/USER_GUIDE.md "Verified combinations"). A key of the sections without a
# key row is a switch without a default. Otherwise the model stops unless
# cppwrf.allow_unverified = true (then it runs, and its files carry the values in CPPWRF_UNVERIFIED_OPTIONS). The FP64
# builds are not checked against this table.
"""


# ---------------------------------------------------------------------------------------------------------------
# values
# ---------------------------------------------------------------------------------------------------------------

_DECIMAL = re.compile(r'[-+]?(?:\d+\.?\d*|\.\d+)(?:e[-+]?\d+)?')


def canon(v):
    """A value as the rule compares it: a decimal number (true / yes = 1, false / no = 0) or a lower-case word (hex,
    nan, inf, 1_0: words, as src/io/verified_options.cpp canon has them)."""
    t = str(v).strip().lower()
    if t in ("true", "yes", ".true."):
        return 1.0
    if t in ("false", "no", ".false."):
        return 0.0
    if _DECIMAL.fullmatch(t):
        x = float(t)
        if x == x and abs(x) != float("inf"):
            return x
    return t


def text(x):
    """canon's value as the table writes it (a whole number without a fraction)."""
    if isinstance(x, float):
        return str(int(x)) if x == int(x) and abs(x) < 1e15 else repr(x)
    return x


# ---------------------------------------------------------------------------------------------------------------
# the keys: the model's sources
# ---------------------------------------------------------------------------------------------------------------

_READ = re.compile(r'\b(' + "|".join(READERS) + r')\s*\(\s*"([a-z0-9_]+\.[A-Za-z0-9_]+)"\s*'
                   r'(?:,\s*((?:[^()"]|\([^()]*\)|"[^"]*")*?)\s*)?\)')
_NUMBER = re.compile(r'[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?')
_MEMBER = re.compile(r'[A-Za-z_]\w*\.([A-Za-z_]\w*)')


_CODE = re.compile(r'//[^\n]*|/\*.*?\*/|"(?:\\.|[^"\\\n])*"|\'(?:\\.|[^\'\\\n])*\'', re.S)


def _strip_comments(src):
    """C++ source without its // and /* */ comments (which name options and values in prose); string and character
    literals kept as they are."""
    return _CODE.sub(lambda m: m[0] if m[0][0] in "\"'" else ("\n" * m[0].count("\n") or " "), src)


def _sources(headers=False):
    out = []
    for root, _, files in sorted(os.walk(os.path.join(REPO, "src"))):
        for f in sorted(files):
            if f.endswith((".hpp", ".h") if headers else (".cpp", ".hpp", ".cu", ".h")):
                with open(os.path.join(root, f), encoding="utf-8") as fh:
                    out.append(_strip_comments(fh.read()))
    return out


def _literal(expr, sources):
    """The value of a default written in the sources: a number, true / false, or a struct member (nm.dveg) whose
    declarations in src/'s headers (sources) give one literal initialiser (`int dveg = 4;`). None: no single literal."""
    e = expr.strip()
    e = re.sub(r'^(?:real|Real|double|float|int)\((.*)\)$', r'\1', e).strip()
    if e in ("true", "false"):
        return canon(e)
    m = _NUMBER.fullmatch(e[:-1] if e.endswith(("f", "F")) and not e.lower().startswith("0x") else e)
    if m:
        return float(m[0])
    m = _MEMBER.fullmatch(e)
    if m:  # a declarator of a member list in a header: `int a = 1, member = 4;`
        decl = re.compile(r'(?<![\w.>])' + re.escape(m[1]) + r'\s*=\s*([^,;{}()]+?)\s*[,;]')
        vals = {_literal(d, ()) for s in sources for d in decl.findall(s)}
        if len(vals) == 1 and None not in vals:
            return vals.pop()
    return None


def scan_keys():
    """{key: (class, default or None)} of the options the rule looks at, from the model's sources."""
    sources, headers = _sources(), _sources(headers=True)
    reads = {}
    for s in sources:
        for m in _READ.finditer(s):
            reads.setdefault(m[2], []).append((READERS[m[1]], "0" if m[1] == "sw" else m[3]))
    keys = {}
    for key, rd in sorted(reads.items()):
        sec = key.split(".", 1)[0]
        if not (sec in GATED_SECTIONS or key in EXTRA_KEYS) or key in SELECTOR_KEYS or key in FREE_KEYS:
            continue
        kinds = {k for k, _ in rd}
        if key in WORD_KEYS:
            keys[key] = ("word", None)
            continue
        if kinds & {"list"} or not kinds & {"int", "bool", "real"}:
            continue  # a list or a text (a path, a file): no option value
        if key in SIGNED_QUANTITIES:
            cls = "signed"
        elif "real" in kinds:
            cls = "switch" if key in EXACT_REALS else "quantity"
        else:
            cls = "quantity" if any(re.fullmatch(p, key) for p in INT_QUANTITIES) else "switch"
        # the default: the one literal of every read that gives a default (a read without one follows a has())
        defs = {_literal(d, headers) for k, d in rd if d is not None and k in ("int", "bool", "real")}
        keys[key] = (cls, defs.pop() if len(defs) == 1 and None not in defs else None)
    keys.update(DEFAULT_OVERRIDES)
    keys.update(NEST_KEYS)
    # the keys read through a table: every "section.key" literal of the sources that a pattern names
    for key in sorted({k for s in sources for k in re.findall(r'"([a-z0-9_]+\.[A-Za-z0-9_]+)"', s)} - set(keys)):
        for pat, cls, default in TABLE_READ_KEYS:
            if re.fullmatch(pat, key):
                keys[key] = (cls, default)
                break
    return keys


# ---------------------------------------------------------------------------------------------------------------
# a run's domains (src/cases/nest_driver.cpp parse_nest_specs) and the rule (src/io/verified_options.cpp)
# ---------------------------------------------------------------------------------------------------------------

_DOM_KEY = re.compile(r'(?:d(\d\d)\.|domains\.d(\d\d)_)(.+)')
# [d0N] entries that are the nest's geometry, files and steps (parse_nest_specs map_key): no option of the rule
_STRUCT = ("config", "parent_id", "i_parent_start", "j_parent_start", "parent_grid_ratio", "parent_time_step_ratio",
           "fine_input_stream", "input_from_file", "spec_bdy_width", "blend_width", "wrfinput", "wrfbdy", "dir", "bdy_interval", "nested",
           "e_we", "e_sn", "e_vert", "wrflowinp", "wrffdda", "wrfsfdda", "dt", "out_interval", "diag_interval",
           "format", "out_dir", "restart_interval", "auxhist22_interval", "auxhist23_interval", "nx", "ny", "nz", "dx",
           "dy")
# [d0N] entries of the moving nests (src/cases/nest_move.cpp): the domain's domains.<key> (NEST_KEYS)
_MOVE = ("corral_dist", "vortex_interval", "max_vortex_speed", "time_to_move")
# the run-wide [domains] keys a nest's configuration carries (parse_nest_specs: one value for the run)
_RUN_WIDE = ("domains.feedback", "domains.smooth_option", "domains.spec_bdy_width", "domains.blend_width",
             "domains.track_level")


def held_by_tier(c):
    """True when the run's cppwrf.allow_unverified is for a nest without an input file (input_from_file = false): the
    model's option tiers refuse that in every build (nest structure, no option of this table), so the run's option
    values are checked as any other run's."""
    return any(k.endswith(".input_from_file") and canon(v) == 0.0 for k, v in c.items())


def _gated_key(k):
    return k.split(".", 1)[0] in GATED_SECTIONS or k in EXTRA_KEYS


def normalize(c, cfg):
    """A domain's entries with WRF's aliases and derived values written as the model reads them
    (src/io/verified_options.cpp normalize_option_entries): stoch_force_opt = 1 is skebs = 1 and stoch_vertstruc_opt =
    1 is skebs_vertstruc = 1 (src/cases/stoch_setup.cpp), prec_acc_opt equal to its derived value (prec_acc_dt > 0:
    src/cases/real_physics.cpp) is no entry, nor an empty tracers.names; num_soil_layers is the number of layers the
    model runs (soil_layers) where the domain sets it or a land surface model."""
    c = dict(c)
    if "stoch.stoch_force_opt" in c:
        v = canon(c.pop("stoch.stoch_force_opt"))
        if v == 1.0:
            c["stoch.skebs"] = "1"
        elif v != 0.0:
            c["stoch.stoch_force_opt"] = cfg.get("stoch.stoch_force_opt")
    if "stoch.stoch_vertstruc_opt" in c:
        v = canon(c.pop("stoch.stoch_vertstruc_opt"))
        if v == 1.0:
            c["stoch.skebs_vertstruc"] = "1"
        elif v != 0.0:
            c["stoch.stoch_vertstruc_opt"] = cfg.get("stoch.stoch_vertstruc_opt")
    if "phys.prec_acc_opt" in c:
        dt = canon(c.get("phys.prec_acc_dt", "0"))
        if isinstance(dt, float) and canon(c["phys.prec_acc_opt"]) == (1.0 if dt > 0 else 0.0):
            del c["phys.prec_acc_opt"]
    if "tracers.names" in c and not str(c["tracers.names"]).strip():
        del c["tracers.names"]
    if ("phys.num_soil_layers" in c or "phys.sf_surface_physics" in c) and soil_layers(c) is not None:
        c["phys.num_soil_layers"] = soil_layers(c)
    return c


def soil_layers(c):
    """The soil layers the model runs (src/cases/real_physics.cpp, WRF's set_physics_rconfigs): 5 without a land
    surface model and with the slab, 4 for Noah and Noah-MP, 6 or 9 for RUC (another value: 6), 10 CLM, 2 Pleim-Xiu,
    3 SSiB; the configuration's value is replaced by it. None when sf_surface_physics is no number (the model stops)."""
    lsm = canon(c.get("phys.sf_surface_physics", "0"))
    given = canon(c.get("phys.num_soil_layers", "-1"))
    if not isinstance(lsm, float):
        return None
    n = (5 if lsm in (0.0, 1.0) else (int(given) if given in (6.0, 9.0) else 6) if lsm == 3.0 else 10 if lsm == 5.0
         else 2 if lsm == 7.0 else 3 if lsm == 8.0 else 4)
    return str(n)


def _num(c, key, default):
    x = canon(c.get(key, default))
    return x if isinstance(x, float) else None


def inert(key, value, c):
    """True when the domain's other options switch the key off (src/dyn/diffusion_driver.cpp): km_opt 0, 1 or 4
    without diffusion (diff_opt 0; km_opt 2, 3, 5 allocate the TKE fields even then), khdif without diffusion or with
    another km_opt than 1, kvdif without diffusion, with a PBL scheme or with diff_opt 2 and another km_opt than 1 (the
    vertical diffusion that reads it does not run). diff_opt's default: 1 when khdif or kvdif > 0, else 0
    (src/cases/model.cpp). smooth_option without feedback (the nest's smoother runs only in the feedback,
    nest_driver.cpp; feedback's default 1)."""
    if key == "domains.smooth_option":
        return _num(c, "domains.feedback", 1.0) == 0.0
    if key not in ("dyn.km_opt", "dyn.khdif", "dyn.kvdif"):
        return False
    kh, kv = _num(c, "dyn.khdif", 0.0), _num(c, "dyn.kvdif", 0.0)
    diff = _num(c, "dyn.diff_opt", 1.0 if (kh or 0) > 0 or (kv or 0) > 0 else 0.0)
    if key == "dyn.km_opt":
        km = canon(value)
        return diff == 0.0 and km not in (2.0, 3.0, 5.0)
    if key == "dyn.kvdif":
        # read only by the vertical diffusion, which runs without a PBL scheme (diffusion_driver.cpp: diff_opt 1's
        # with kvdif itself, diff_opt 2's with km_opt 1's constant K, km_kh.hpp)
        pbl = _num(c, "phys.bl_pbl_physics", 0.0)
        return diff == 0.0 or pbl != 0.0 or not (diff == 1.0 or _num(c, "dyn.km_opt", 1.0) == 1.0)
    return diff == 0.0 or _num(c, "dyn.km_opt", 1.0) != 1.0


def acts(key, c, keys=None):
    """True when the key's code runs in the domain c (ACTS_WHEN; a table's acts rows): a key without an entry acts
    everywhere."""
    rel = (getattr(keys, "acts", None) if keys is not None else None)
    rel = (ACTS_WHEN if rel is None else rel).get(key)
    if not rel:
        return True
    for entry in rel:
        if all((canon(c.get(ctl, text(default))) in values) == inside for ctl, default, values, inside in _terms(entry)):
            return True
    return False


def _with_features(doms, cfg, features):
    """The domains with the run's FEATURE_KEYS entries ("1"; features None: tools/verified_combos.py run_features of
    cfg) and the run's _PAIR_RUN_KEYS entries."""
    if features is None:
        try:
            features = vc.run_features(cfg)
        except ValueError:
            features = ()
    extra = {FEATURE_KEYS[f]: "1" for f in sorted(features) if f in FEATURE_KEYS}
    extra.update({k: cfg[k] for k in _PAIR_RUN_KEYS if k in cfg})
    return [{**d, **extra} for d in doms]


def domain_configs(cfg, features=None):
    """Each domain's option entries (domain_configs_only) with the run's composition (FEATURE_KEYS: features, a set of
    tools/verified_combos.py FEATURES, or None: run_features of cfg) and boundary keys for the pairs (PAIRED)."""
    return _with_features(domain_configs_only(cfg), cfg, features)


def domain_configs_only(cfg):
    """Each domain's option entries {key: value}, d01 first, normalised (normalize). One domain: the run's keys of the
    gated sections and EXTRA_KEYS (but the [domains] ones). Nests (as parse_nest_specs builds them): the run's keys,
    or the d0N.config file's (domains.d0N_config) for a domain with one, then the domain's [d0N] (or domains.d0N_*)
    entries over them, d01's too (phys_x -> phys.x, time_x -> time.x, fdda_x -> fdda.x, section.key as it is,
    time_step_sound -> time., the moving nests' keys -> domains., any other -> dyn.x); a nest (d02 on) carries the
    run-wide [domains] keys (feedback, smooth_option, spec_bdy_width, blend_width, track_level) and its feedback and
    smoother: its own entry, else the run's."""
    n = vc._int(cfg.get("domains.max_dom", 1), "domains.max_dom")
    base = {k: v for k, v in cfg.items() if _gated_key(k) and not k.startswith("domains.")}
    run = {k: cfg[k] for k in RUN_CONTROLLERS if k in cfg}  # (not options: acts reads them)
    if n <= 1:
        return [normalize({**base, **run}, cfg)]
    out = []
    for d in range(1, n + 1):
        tag = f"{d:02d}"
        ext = cfg.get(f"d{tag}.config", cfg.get(f"domains.d{tag}_config"))
        if ext:
            try:
                ec = vc.configuration(str(ext))
            except (OSError, ValueError) as e:
                raise ValueError(f"d{tag}.config: {e}") from e
            c = {k: v for k, v in ec.items() if _gated_key(k) and not k.startswith("domains.")}
        else:
            c = dict(base)
        if d > 1:
            for k in _RUN_WIDE:
                if k in cfg:
                    c[k] = cfg[k]
        # (Config's keys in sorted order: a [d0N] entry is applied before a domains.d0N_ one, which then holds)
        for k in sorted(cfg):
            m = _DOM_KEY.fullmatch(k)
            if not m or (m[1] or m[2]) != tag:
                continue
            sub, v = m[3], cfg[k]
            if sub in ("feedback", "smooth_option"):
                # parse_nest_specs get_int_dom: [d0N] first, then domains.d0N_ (d01: one value for the run)
                if d > 1 and (m[1] or f"d{tag}.{sub}" not in cfg):
                    c[f"domains.{sub}"] = v
            elif sub in _MOVE:
                if d > 1:
                    c[f"domains.{sub}"] = v
            elif sub in _STRUCT:
                continue
            elif sub == "time_step_sound":
                c["time.time_step_sound"] = v
            elif sub.startswith(("phys_", "time_", "fdda_")):
                c[f"{sub[:4]}.{sub[5:]}"] = v
            elif "." in sub:
                c[sub] = v
            else:
                c[f"dyn.{sub}"] = v
        out.append(normalize({**{k: v for k, v in c.items() if _gated_key(k)}, **run}, cfg))
    return out


class Keys(dict):
    """{key: (class, default or None)} of a table: classes switch, quantity, signed, word and free (no option value);
    sections: the sections whose every key is an option of the rule; nodefault: {(build, key)} of nodefault rows;
    acts: {key: ((controller, default, values, inside), ...)} of acts rows (ACTS_WHEN); paired: the PAIRED rows
    (paired rows); pairs: {(build, key, value, controller, value)} of pair rows (canon values)."""

    def __init__(self, *a, sections=GATED_SECTIONS, nodefault=(), acts=None, paired=None, pairs=(), **kw):
        super().__init__(*a, **kw)
        self.sections = tuple(sections)
        self.nodefault = set(nodefault)
        self.acts = dict(ACTS_WHEN if acts is None else acts)
        self.paired = tuple(PAIRED if paired is None else paired)
        self.pairs = set(pairs)  # (build, key, value, controller, value) of the pair rows


def gated(key, keys):
    """The key's (class, default) when the rule looks at it, else None."""
    if key in keys:
        return None if keys[key][0] == "free" else keys[key]
    sections = getattr(keys, "sections", GATED_SECTIONS)
    if key.split(".", 1)[0] in sections and key not in SELECTOR_KEYS and key not in FREE_KEYS:
        return ("switch", None)
    return None


def proven_value(key, value, keys):
    """The table value of a run's entry: None when it is the key's default or the key is no option of the rule; * for
    a quantity (with a default) away from it (a signed quantity: * above zero, -* below); else the value."""
    g = gated(key, keys)
    if g is None:
        return None
    cls, default = g
    x = canon(value)
    if default is not None and x == default:
        return None
    if cls == "signed" and default is not None:
        return "-*" if isinstance(x, float) and x < 0 else "*"
    if cls == "quantity" and default is not None:
        return "*"
    return x


def _nodefault(keys, build):
    nd = getattr(keys, "nodefault", set())
    return sorted(k for b, k in nd if b == build)


def _pair_value(c, key, default):
    v = c.get(key)
    return canon(v if v is not None else ("" if default is None else default))


def pair_misses(table, build, domains):
    """The pairs of the rule: {(key, value text): [domain numbers]} of the domains' (key, controller) values without a
    pair row of the build; the value text is "<value>,<controller>=<value>"."""
    keys = table[0]
    pairs = getattr(keys, "paired", PAIRED)
    have = getattr(keys, "pairs", None)
    if have is None:
        have = set()
    have = {(k, v, ck, cv) for b, k, v, ck, cv in have if b in LOOKUP.get(build, (build,))}
    miss = {}
    for d, c in enumerate(domains, 1):
        for key, kdef, ctl, cdef, skip in pairs:
            cv = _pair_value(c, ctl, cdef)
            if cv in tuple(canon(x) for x in skip):
                continue
            kv = _pair_value(c, key, kdef)
            if (key, kv, ctl, cv) in have:
                continue
            miss.setdefault((key, f"{text(kv)},{ctl}={text(cv)}"), []).append(d)
    return miss


def option_misses(table, build, domains):
    """The rule: [(key, value text, [domain numbers])] of the entries of a run's domains (domain_configs) that the
    build has no row for; [] when the run's options are verified. table: (keys, rows) of load_table / build_table.
    A key of a nodefault row of the build at its default (set or not) is a miss too (value: the default), where the
    key acts (acts)."""
    keys, rows = table[0], table[1]
    have = {(k, v) for b, k, v, _ in rows if b in LOOKUP.get(build, (build,))}
    nodef = _nodefault(keys, build)
    miss = {}
    for d, c in enumerate(domains, 1):
        for k in sorted(set(c) | set(nodef)):
            g = gated(k, keys)
            if g is None:
                continue
            raw = c[k] if k in c else text(g[1])
            if inert(k, raw, c):
                continue
            v = proven_value(k, raw, keys)
            if v is None:
                if k in nodef and g[1] is not None and canon(raw) == g[1] and acts(k, c, keys):
                    miss.setdefault((k, str(raw).strip()), []).append(d)
                continue
            if (k, v) not in have:
                miss.setdefault((k, str(raw).strip()), []).append(d)
    for kv, ds in pair_misses(table, build, domains).items():
        miss.setdefault(kv, []).extend(x for x in ds if x not in miss.get(kv, []))
    return [(k, v, ds) for (k, v), ds in sorted(miss.items())]


def applies(build):
    """The builds the model applies the rule in: the FP32 ones."""
    return build in BUILDS or build.endswith("_sp")


# ---------------------------------------------------------------------------------------------------------------
# the table
# ---------------------------------------------------------------------------------------------------------------

def _free_keys():
    sources = _sources()
    kinds = {}
    for s in sources:
        for m in _READ.finditer(s):
            kinds.setdefault(m[2], set()).add(READERS[m[1]])
    return {k for k, v in kinds.items() if k.split(".", 1)[0] in GATED_SECTIONS and
            (v & {"list"} or not v & {"int", "bool", "real"}) and k not in WORD_KEYS} | set(FREE_KEYS)


def _fp32_legs():
    legs, missing = vc.suite_legs()
    if missing:
        raise SystemExit("drop-in cases without DROPIN_LIKE (tests/verify/cases): " + ", ".join(missing))
    for build, name, cfg_path, sets, _ in legs:
        if build in BUILDS:
            yield build, name, vc.configuration(
                cfg_path, [s.replace("${CPPWRF_SCRATCH:-/nonexistent}", "/nonexistent") for s in sets])


def build_table():
    """(keys, rows, free): the key rows of the sources (keys: a Keys with the nodefault rows) and the rows of the
    suite's FP32 runs."""
    scanned = scan_keys()
    free = _free_keys()
    keys = Keys(scanned, sections=GATED_SECTIONS)
    for k in free:
        keys.setdefault(k, ("free", None))
    seen, rows = set(), []
    at_default = {b: set() for b in BUILDS}  # keys a case of the build runs at their default, where they act
    pair_rows = []
    for build, name, cfg in _fp32_legs():
        for c in domain_configs(cfg):
            for key, kdef, ctl, cdef, skip in PAIRED:
                cv = _pair_value(c, ctl, cdef)
                if cv in tuple(canon(x) for x in skip):
                    continue
                item = (build, key, _pair_value(c, key, kdef), ctl, cv)
                if item not in keys.pairs:
                    keys.pairs.add(item)
                    pair_rows.append(item + (name,))
            for k, (cls, default) in scanned.items():
                if default is None:
                    continue
                raw = c.get(k, text(default))
                if canon(raw) == default and not inert(k, raw, c) and acts(k, c, keys):
                    at_default[build].add(k)
            for k in sorted(c):
                if inert(k, c[k], c) or not acts(k, c, keys):
                    continue
                v = proven_value(k, c[k], keys)
                if data_excluded(k, v, name):
                    continue
                if v is not None and (build, k, v) not in seen:
                    seen.add((build, k, v))
                    rows.append((build, k, v, name))
    order = {b: i for i, b in enumerate(BUILDS)}
    rows.sort(key=lambda r: (order[r[0]], r[1], (isinstance(r[2], str), r[2])))
    keys.nodefault = {(b, k) for b in BUILDS for k, (_, d) in scanned.items()
                      if d is not None and not any(k in at_default[x] for x in LOOKUP[b])}
    keys.pair_rows = sorted(pair_rows, key=lambda r: (order[r[0]], r[1], r[3], str(r[4]), str(r[2])))
    return keys, rows, free


def render(keys, rows, free):
    out = [HEADER]
    opts = {k: v for k, v in keys.items() if v[0] != "free"}
    w = max(len(k) for k in list(opts) + [r[1] for r in rows] + list(free))
    out.append(f"\nsections {' '.join(keys.sections)}")
    out.append(f"\n# keys: {len(opts)} options")
    for k, (cls, d) in sorted(opts.items()):
        out.append(f"key {k:<{w}} {cls:<8} {'?' if d is None else text(d)}")
    out.append(f"\n# free: {len(free)} keys of the sections that are no option values (paths, file names, level lists, "
               "the keys the model writes into a nest's configuration)")
    for k in sorted(free):
        out.append(f"key {k:<{w}} free     -")
    nd = sorted(keys.nodefault, key=lambda r: (BUILDS.index(r[0]), r[1]))
    out.append(f"\n# nodefault: {len(nd)} keys whose default no case of the build runs where the key acts (refused "
               "there, set or not)")
    for b, k in nd:
        out.append(f"nodefault {b:<10} {k:<{w}} -")
    ac = [(k, r) for k in sorted(keys.acts) if k in opts for r in keys.acts[k]]
    out.append(f"\n# acts: {len(ac)} conditions of keys whose code runs only where another option switches it on "
               "(controller=default values; !values: none of them; a key acts where one of its rows holds)")
    for k, entry in ac:
        terms = _terms(entry)
        ctls = "&".join(f"{ctl}={text(default)}" for ctl, default, _, _ in terms)
        vals = "&".join(("" if inside else "!") + ",".join(text(x) for x in values) for _, _, values, inside in terms)
        out.append(f"acts {k:<{w}} {ctls} {vals}")
    out.append(f"\n# paired: {len(keys.paired)} keys whose values are proven only with the controller's value they ran "
               "with (key=default controller=default (? none) skip: - or !values where the pair is not checked)")
    for key, kdef, ctl, cdef, skip in keys.paired:
        out.append(f"paired {key}={kdef} {ctl}={'?' if cdef is None else cdef} "
                   f"{'!' + ','.join(skip) if skip else '-'}")
    pr = getattr(keys, "pair_rows", [])
    out.append(f"\n# pairs: {len(pr)} (key, controller) values of the builds' runs")
    for b, k, v, ctl, cv, name in pr:
        out.append(f"pair {b:<10} {k + '=' + text(v):<28} {ctl + '=' + text(cv):<28} {name}")
    cur = None
    for b, k, v, name in rows:
        if b != cur:
            out.append(f"\n# {b}: {sum(1 for r in rows if r[0] == b)} rows")
            cur = b
        out.append(f"{b:<10} {k:<{w}} {text(v):<12} {name}")
    return "\n".join(out) + "\n"


def parse_table(txt, source="data/verified_options.txt"):
    """(keys, rows) of a table text: keys a Keys (free keys with class free, the sections, the nodefault rows)."""
    keys, rows = Keys(sections=(), acts={}, paired=()), []
    sections = None
    for n, line in enumerate(txt.splitlines(), 1):
        f = line.split("#", 1)[0].split()
        if not f:
            continue
        if f[0] == "sections":
            sections = tuple(f[1:])
            continue
        if f[0] == "pair" and len(f) == 5:
            k, eq1, v = f[2].partition("=")
            ck, eq2, cv = f[3].partition("=")
            if f[1] not in BUILDS or not eq1 or not eq2 or not k or not ck:
                raise ValueError(f"{source}:{n}: a pair row is pair <build> <key>=<value> <controller>=<value> <case>")
            keys.pairs.add((f[1], k, canon(v), ck, canon(cv)))
            continue
        if f[0] == "paired" and len(f) == 4:
            k, eq1, kd = f[1].partition("=")
            ck, eq2, cd = f[2].partition("=")
            if not eq1 or not eq2 or not k or not ck or not (f[3] == "-" or f[3].startswith("!")):
                raise ValueError(f"{source}:{n}: a paired row is paired <key>=<default> <controller>=<default> <skip>")
            keys.paired += ((k, kd, ck, None if cd == "?" else cd, () if f[3] == "-" else tuple(f[3][1:].split(","))),)
            continue
        if len(f) != 4:
            raise ValueError(f"{source}:{n}: a row is key <key> <class> <default>, nodefault <build> <key> - or "
                             "<build> <key> <value> <case>")
        if f[0] == "key":
            if f[2] == "free":
                keys[f[1]] = ("free", None)
            elif f[2] in ("switch", "quantity", "signed", "word"):
                keys[f[1]] = (f[2], None if f[3] == "?" else canon(f[3]))
            else:
                raise ValueError(f"{source}:{n}: unknown class '{f[2]}'")
        elif f[0] == "nodefault":
            if f[1] not in BUILDS:
                raise ValueError(f"{source}:{n}: unknown build '{f[1]}'")
            keys.nodefault.add((f[1], f[2]))
        elif f[0] == "acts":
            ctls, valss = f[2].split("&"), f[3].split("&")
            terms = []
            for c2, v2 in zip(ctls, valss):
                ctl, eq, default = c2.partition("=")
                vals = v2[1:] if v2.startswith("!") else v2
                if not eq or not ctl or not default or not vals:
                    terms = None
                    break
                terms.append((ctl, canon(default), tuple(canon(x) for x in vals.split(",")), not v2.startswith("!")))
            if not terms or len(ctls) != len(valss):
                raise ValueError(f"{source}:{n}: an acts row is acts <key> <controller>=<default> <values>")
            keys.acts.setdefault(f[1], ())
            keys.acts[f[1]] += (terms[0] if len(terms) == 1 else tuple(terms),)
        elif f[0] in BUILDS:
            rows.append((f[0], f[1], f[2] if f[2] in ("*", "-*") else canon(f[2]), f[3]))
        else:
            raise ValueError(f"{source}:{n}: unknown build '{f[0]}'")
    keys.sections = sections or ()
    return keys, rows


def load_table():
    with open(TABLE, encoding="utf-8") as f:
        return parse_table(f.read())


def unproven(pairs=False):
    """{build: [(key, value text, first FP64 case)]}: the option values an FP64 suite run has that the rule refuses
    in the build (pairs: the PAIRED values instead, value text "<value>,<controller>=<value>")."""
    table = build_table()
    legs, _ = vc.suite_legs()
    paired = {p[0] for p in PAIRED}
    out = {}
    for b in BUILDS:
        seen = {}
        for build, name, cfg_path, sets, _ in legs:
            if build not in ("cpu_dp", "cuda_dp"):
                continue
            cfg = vc.configuration(cfg_path, [s.replace("${CPPWRF_SCRATCH:-/nonexistent}", "/nonexistent") for s in sets])
            for k, v, _ in option_misses(table, b, domain_configs(cfg)):
                g = gated(k, table[0])
                if pairs != ("," in v and k in paired) or (g is None and not pairs):
                    continue
                if pairs:
                    seen.setdefault((k, v), name)
                    continue
                pv = proven_value(k, v, table[0])
                seen.setdefault((k, text(pv) if pv is not None else text(g[1])), name)
        out[b] = [(k, v, n) for (k, v), n in sorted(seen.items())]
    return out


def main(argv):
    if "--unproven" in argv:
        for b, items in unproven().items():
            print(f"# {b}: {len(items)} option values of the FP64 cases without a case of the build")
            for k, v, n in items:
                print(f"{b:<10} {k} = {v}   ({n})")
        for b, items in unproven(pairs=True).items():
            print(f"# {b}: {len(items)} paired values (key=value,controller=value) of the FP64 cases without a case "
                  "of the build")
            for k, v, n in items:
                print(f"{b:<10} {k} = {v}   ({n})")
        return 0
    new = render(*build_table())
    if "--print" in argv:
        sys.stdout.write(new)
        return 0
    if "--check" in argv:
        cur = open(TABLE, encoding="utf-8").read() if os.path.exists(TABLE) else ""
        if cur != new:
            sys.stderr.write("data/verified_options.txt is out of date with tests/verify/cases or src/: run "
                             "tools/verified_options.py\n")
            return 1
        print("data/verified_options.txt: current")
        return 0
    with open(TABLE, "w", encoding="utf-8") as f:
        f.write(new)
    print(f"wrote {TABLE}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
