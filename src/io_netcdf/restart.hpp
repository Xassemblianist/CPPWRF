// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <string>
#include <utility>
#include <vector>

#include "io_netcdf/netcdf_common.hpp"

namespace cppwrf::io_netcdf {

// the format of CPPWRF's own restart file (the global attribute CPPWRF_RESTART_VERSION): raise it when the file's
// contents change; a file of another version is refused (WRF's wrfrst files are the cross-version restart)
inline constexpr int kRestartVersion = 9;  // 2: WRF_ALARM_SECS_TIL_NEXT_RING_51; 3: the scalars (SCALAR_*);
// 4: WW, WW_M, PHP, ALT, the carried diagnostics of the restart stream (O3RAD, HRANG, URATX, ...); 5: the run's start
// step (RUN_START_STEP), convtrans_prep's STEPAVE_COUNT, the history / auxhist3 / auxinput4 / auxinput10 alarms,
// REFL_10CM, Noah-MP's noahmp_ranland; 6: RUN_START_STEP without column physics too, the configured history /
// auxhist3 intervals (HIST_IV_CFG, AUX3_IV_CFG), the restart alarm's PrevRingTime and one-shot RingTime (RST_PREV,
// RST_RING_TIME); 7: the column physics' sfc_var2d (VAR), the halo points HALO_<name> of every real field in every
// file, of a decomposed run too (gathered from the edge patches), each required on reading (rank 1, its halo count);
// 8: DFI_Q* (the filtered moisture sums of WRF's restart stream) of a configuration with dfi.opt; 9: the integer fields as doubles, PHYI_* and
// FROM_WRFRST of a run that goes back to a wrfrst file

struct RestartMeta {
  int version = kRestartVersion;  // read: 0 when the file has none (written before the version was recorded)
  std::string commit;             // CPPWRF_COMMIT: the commit of the sources that wrote it
  std::string options;            // CPPWRF_OPTIONS: the run's options, "section.key = value" lines
  long step = 0;
  double time_sec = 0.0;
  int nx = 0, ny = 0, nz = 0;
  double dx = 0.0, dy = 0.0, dt = 0.0;
  std::string case_name;
  std::string date_str = "0001-01-01_00:00:00";
  // the simulation start the run's dates count from (SIMULATION_START_DATE, as in WRF's wrfrst files: a run resumed
  // from the file dates its files from it); "": not written
  std::string sim_start_date;
  // the restart alarm's seconds to its next ring, as WRF's wrfrst attribute WRF_ALARM_SECS_TIL_NEXT_RING_51 (a run
  // resumed from the file rings first at its time + these seconds); < 0: not written (no restart alarm)
  long restart_secs_to_ring = -1;
  // the model's scalar state of WRF's restart stream (Registry r scalars: NSTEPS, DECLIN, SOLCON, ...), global
  // attributes SCALAR_<name> (double)
  std::vector<std::pair<std::string, double>> scalars;
  double scalar(const std::string& name, double missing) const {
    for (const auto& [n, v] : scalars)
      if (n == name) return v;
    return missing;
  }
};

// CPPWRF's own restart file (restart_NNNNNN.nc; WRF's wrfrst_d0N files are WrfHistory::write_restart):
// the given fields (the caller's list of state and carried physics fields) at their exact precision
// (NC_FLOAT for F32, NC_DOUBLE for F64).
void write_restart(const std::string& path, const RestartMeta& meta,
                   const std::vector<VarView>& vars);

// Reads such a file: fills meta and every given field into its pre-allocated buffer; a field missing from
// the file or of another size is an error.
void read_restart(const std::string& path, RestartMeta& meta,
                  std::vector<VarView>& vars);

// The global attributes alone (version, commit, options, step, time, grid), to check a file before reading it.
RestartMeta read_restart_meta(const std::string& path);

}  // namespace cppwrf::io_netcdf
