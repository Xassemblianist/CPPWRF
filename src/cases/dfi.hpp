// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// Digital filter initialisation (WRF 4.8.0 main/module_wrf_top.F wrf_dfi, share/dfi.F, share/set_timekeeping.F):
// [dfi] opt = 1 (DFL: filtering forward from the start), 2 (DDFI: an adiabatic backward integration to bckstop, then
// the filtering forward to fwdstop), 3 (TDFI: the backward integration filtered too, then the filtering forward from
// half the backward window to fwdstop). The forecast starts from the filtered state (DFL: half the forward window after
// the start). One domain, the column physics of check_phy_init_moved (src/cases/real_physics.cpp).
#include <string>
#include <vector>

#include "cases/model.hpp"
#include "core/precision.hpp"
#include "io/config.hpp"

namespace cppwrf::cases {

// dfi.opt (0: none; a run resumed from a restart file runs none, as check_a_mundo sets dfi_opt = 0 on a restart)
int dfi_opt(const io::Config& cfg);
// the DFI refusals that need only the configuration (main runs them before the model reads any input or table)
void check_dfi_config(const io::Config& cfg);
// The configuration of the forecast model: cfg; DFL (opt 1) with dyn.km_opt / dyn.diff_opt = dfi.km_opt_dfi /
// dfi.diff_opt_dfi (dfi_fwd_init sets them from km_opt_dfi / diff_opt_dfi, which only dfi_bck_init saves the namelist's
// values in), and the dfi.* keys marked read
io::Config dfi_forecast_config(const io::Config& cfg);
// optfil_driver + dfcoef: the filter weights hcoeff(1 .. n) of a window of window_s seconds and time step dt (signed:
// the backward integration's), n = window_s / |dt| + 1 (the states the integration accumulates), WRF's REAL arithmetic
std::vector<real> dfi_weights(long window_s, real dt, int nfilter, int cutoff_seconds);
// wrf_dfi before the forecast: mf is the forecast model (Model::build of cfg_f = dfi_forecast_config(cfg)), not
// stepped. Afterwards mf holds the forecast's start (dfi_fst_init's start_domain on the filtered state), its start
// date, run length and boundary schedule (DFL: half the forward window later)
void run_dfi(const io::Config& cfg, const io::Config& cfg_f, Model& mf);

}  // namespace cppwrf::cases
