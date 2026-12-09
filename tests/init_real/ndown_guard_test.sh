#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# cppwrf_ndown's refusals: each case changes WRF's ndown reference run base_NDN_r8 (ndown_data.tar) and expects
# cppwrf_ndown to stop with its message, and the unchanged run to succeed.
#   usage: ndown_guard_test.sh [BUILD_DIR]   (exit 77 without ${CPPWRF_WRF_RUNS}/base_NDN_r8)
set -uo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"
BUILD_DIR=${1:-${REPO_ROOT}/build}
EXE=${BUILD_DIR}/src/init_real/cppwrf_ndown
REF=${CPPWRF_WRF_RUNS:-}/base_NDN_r8
[ -n "${CPPWRF_WRF_RUNS:-}" ] && [ -d "$REF" ] || { echo "SKIP: no base_NDN_r8"; exit 77; }
BASE=${CPPWRF_SCRATCH:-$HOME/cppwrf_scratch}
mkdir -p "$BASE" && WORK=$(mktemp -d "$BASE/ndown_guard.XXXXXX") || exit 1
trap 'rm -rf "$WORK"' EXIT
fail=0
# check NAME EXPECTED-MESSAGE [namelist sed expressions ...]: EXPECTED-MESSAGE empty: success; "OK:text": success
# with text in the log; otherwise a refusal with that message. WRFNDI_PY: python changing wrfndi_d02; IOFIELDS: the
# content of io.txt in the run directory; CHECK_PY: python run on the run directory after a success (exit 0: pass)
check() {
  local name=$1 want=$2; shift 2
  local d=$WORK/$name
  mkdir "$d" && for f in "$REF"/*; do ln -s "$(readlink -f "$f")" "$d/"; done
  rm "$d/namelist.input" && cp "$REF/namelist.input" "$d/"
  for e in "$@"; do sed -i "$e" "$d/namelist.input"; done
  if [ -n "${WRFNDI_PY:-}" ]; then
    rm "$d/wrfndi_d02" && cp "$REF/wrfndi_d02" "$d/" && python3 -c "$WRFNDI_PY" "$d/wrfndi_d02"
  fi
  [ -z "${IOFIELDS:-}" ] || printf '%s\n' "$IOFIELDS" > "$d/io.txt"
  "$EXE" --dir "$d" --out-dir "$d" > "$d/log" 2>&1; local rc=$?
  if [ -z "$want" ] || [ "${want#OK:}" != "$want" ]; then
    if [ $rc -ne 0 ]; then echo "FAIL $name: $(tail -1 "$d/log")"; fail=1
    elif [ -n "$want" ] && ! grep -q -- "${want#OK:}" "$d/log"; then echo "FAIL $name: no '${want#OK:}' in the log"; fail=1
    elif [ -n "${CHECK_PY:-}" ] && ! python3 -c "$CHECK_PY" "$d"; then echo "FAIL $name: check"; fail=1
    else echo "PASS $name"; fi
  elif [ $rc -ne 0 ] && grep -q -- "$want" "$d/log"; then echo "PASS $name"
  else echo "FAIL $name (exit $rc): $(tail -1 "$d/log")"; fail=1; fi
  rm -rf "$d"
}
check unchanged ""
check vert_refine_fact "vert_refine_fact 2 (vertical refinement" '/&domains/a\ vert_refine_fact = 2,'
check io_form_auxinput2 "Please set io_form_auxinput2" 's/^ *io_form_auxinput2 *=.*/ io_form_auxinput2 = 0,/'
check max_dom3 "max_dom must be 2" 's/^ *max_dom *=.*/ max_dom = 3,/'
check edge "beyond the coarse grid" 's/^ *i_parent_start *=.*/ i_parent_start = 1, 2,/'
# the configuration values no WRF reference has checked (the reference: ratio 3, hypsometric_opt 2, use_theta_m 1,
# hybrid_opt 2, spec_bdy_width 5, blend_width 5, on both domains the P4 physics without lake and urban, MODIS land use
# with 21 categories): unverified, refused without &cppwrf allow_unverified = .true.
UNV="not verified against WRF ndown.exe; &cppwrf allow_unverified = .true. in namelist.input runs it"
check ratio5 "parent_grid_ratio 5 (verified against WRF: parent_grid_ratio = 3): $UNV" \
  's/^ *parent_grid_ratio *=.*/ parent_grid_ratio = 1, 5,/'
check ratio2 "parent_grid_ratio 2 (verified against WRF" 's/^ *parent_grid_ratio *=.*/ parent_grid_ratio = 1, 2,/'
check hypsometric_opt1 "hypsometric_opt 1 (verified against WRF" '/&domains/a\ hypsometric_opt = 1, 1,'
check use_theta_m0 "use_theta_m 0 (verified against WRF" 's/^ *use_theta_m *=.*/ use_theta_m = 0,/'
check hybrid_opt0 "hybrid_opt 0 (verified against WRF" 's/^ *hybrid_opt *=.*/ hybrid_opt = 0,/'
check sf_surface_physics1 "sf_surface_physics 1 (verified against WRF" \
  's/^ *sf_surface_physics *=.*/ sf_surface_physics = 1, 1,/'
# domain 1's land model alone (it sets num_soil_layers of both grids), the nest's microphysics, the lake model
check sf_surface_physics_d01 "sf_surface_physics 1 (verified against WRF" \
  's/^ *sf_surface_physics *=.*/ sf_surface_physics = 1, 2,/'
check mp_physics_d02 "mp_physics(2) 8 (verified against WRF: mp_physics(2) = 6)" 's/^ *mp_physics *=.*/ mp_physics = 6, 8,/'
check sf_lake_physics "sf_lake_physics 1 (verified against WRF" '/&physics/a\ sf_lake_physics = 1, 1,'
check spec_bdy_width "spec_bdy_width 6 (verified against WRF" 's/^ *spec_bdy_width *=.*/ spec_bdy_width = 6,/'
# with &cppwrf allow_unverified = .true.: runs, one warning per value (rebalance's hypsometric_opt 1 form)
# and its wrfinput_d02 / wrfbdy_d02 carry the value in CPPWRF_UNVERIFIED_OPTIONS, as the model's files do (PRETAG182
# 1.5); the verified run's files have no such attribute
CHECK_PY='
import sys, netCDF4
for f in ("wrfinput_d02", "wrfbdy_d02"):
    with netCDF4.Dataset(sys.argv[1] + "/" + f) as nc:
        a = nc.getncattr("CPPWRF_UNVERIFIED_OPTIONS") if "CPPWRF_UNVERIFIED_OPTIONS" in nc.ncattrs() else ""
    if a != "ndown:hypsometric_opt=1:unverified":
        print(f, "CPPWRF_UNVERIFIED_OPTIONS", repr(a)); sys.exit(1)' \
check hypsometric_opt1_allowed "OK:warning: hypsometric_opt 1 (verified against WRF: hypsometric_opt = 2) is not verified" \
  '/&domains/a\ hypsometric_opt = 1, 1,' '1i &cppwrf allow_unverified = .true. /'
CHECK_PY='
import sys, netCDF4
for f in ("wrfinput_d02", "wrfbdy_d02"):
    with netCDF4.Dataset(sys.argv[1] + "/" + f) as nc:
        if "CPPWRF_UNVERIFIED_OPTIONS" in nc.ncattrs():
            print(f, "marked unverified"); sys.exit(1)' \
  check unchanged_unmarked ""
# file formats other than NetCDF and a time step fraction of zero denominator: refused (not ported)
check io_form_input "io_form_input 11 is not supported (2, NetCDF)" 's/^ *io_form_input *=.*/ io_form_input = 11,/'
check fract_den0 "time_step_fract_den must be > 0" 's/^ *time_step_fract_den *=.*/ time_step_fract_den = 0,/'
# iofields_filename (modify_io_masks): a change of domain 1's history stream h:0 (the coarse wrfout ndown reads) or
# of the nest's i:0 / i:2 is refused; a change of another stream (auxhist 7) does not reach ndown's files: runs
IOFIELDS='-:h:0:QCLOUD' check iofields_h0 "QCLOUD on history stream h:0 is not supported" \
  "/&time_control/a\\ iofields_filename = 'io.txt', 'io.txt',"
IOFIELDS='+:i:2:QCLOUD' check iofields_i2 "QCLOUD on input stream i:2 is not supported" \
  "/&time_control/a\\ iofields_filename = 'io.txt', 'io.txt',"
IOFIELDS='+:h:7:QCLOUD' check iofields_h7 "" "/&time_control/a\\ iofields_filename = 'io.txt', 'io.txt',"
# DT of wrfinput_d02 and wrfbdy_d02 with a time step fraction: set_timekeeping's (time_step + num / den) / the nest's
# parent_time_step_ratio (WRF share/set_timekeeping.F:343), (60 + 1/2) / 3 in real*8
CHECK_PY='
import sys, netCDF4
for f in ("wrfinput_d02", "wrfbdy_d02"):
    with netCDF4.Dataset(sys.argv[1] + "/" + f) as nc:
        dt = float(nc.getncattr("DT"))
    if dt != (60.0 + 1.0 / 2.0) / 3.0:
        print(f, "DT", repr(dt)); sys.exit(1)' \
  check dt_fract "" 's/^ *time_step_fract_num *=.*/ time_step_fract_num = 1,/' \
  's/^ *time_step_fract_den *=.*/ time_step_fract_den = 2,/'
WRFNDI_PY='
import sys, numpy, netCDF4
with netCDF4.Dataset(sys.argv[1], "a") as f:
    f.setncattr("MMINLU", "USGS"); f.setncattr("NUM_LAND_CAT", numpy.int32(24))' \
  check landuse_usgs "MMINLU \"USGS\", NUM_LAND_CAT 24) is not supported"
WRFNDI_PY='
import sys, numpy, netCDF4
with netCDF4.Dataset(sys.argv[1], "a") as f:
    v = f["C3F"]; x = v[:]; x[0, 5] = x[0, 5] * 1.001; v[:] = x' \
  check levels "vertical coordinate"
exit $fail
