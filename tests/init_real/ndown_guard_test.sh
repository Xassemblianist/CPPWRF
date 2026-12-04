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
# check NAME EXPECTED-MESSAGE (empty: success) [namelist sed expressions ...]; WRFNDI_PY: python changing wrfndi_d02
check() {
  local name=$1 want=$2; shift 2
  local d=$WORK/$name
  mkdir "$d" && for f in "$REF"/*; do ln -s "$(readlink -f "$f")" "$d/"; done
  rm "$d/namelist.input" && cp "$REF/namelist.input" "$d/"
  for e in "$@"; do sed -i "$e" "$d/namelist.input"; done
  if [ -n "${WRFNDI_PY:-}" ]; then
    rm "$d/wrfndi_d02" && cp "$REF/wrfndi_d02" "$d/" && python3 -c "$WRFNDI_PY" "$d/wrfndi_d02"
  fi
  "$EXE" --dir "$d" --out-dir "$d" > "$d/log" 2>&1; local rc=$?
  if [ -z "$want" ]; then
    if [ $rc -eq 0 ]; then echo "PASS $name"; else echo "FAIL $name: $(tail -1 "$d/log")"; fail=1; fi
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
# hybrid_opt 2, sf_surface_physics 2, MODIS land use with 21 categories)
check ratio5 "parent_grid_ratio 5 is not supported (verified against WRF: parent_grid_ratio = 3)" \
  's/^ *parent_grid_ratio *=.*/ parent_grid_ratio = 1, 5,/'
check ratio2 "parent_grid_ratio 2 is not supported" 's/^ *parent_grid_ratio *=.*/ parent_grid_ratio = 1, 2,/'
check hypsometric_opt1 "hypsometric_opt 1 is not supported" '/&domains/a\ hypsometric_opt = 1, 1,'
check use_theta_m0 "use_theta_m 0 is not supported" 's/^ *use_theta_m *=.*/ use_theta_m = 0,/'
check hybrid_opt0 "hybrid_opt 0 is not supported" 's/^ *hybrid_opt *=.*/ hybrid_opt = 0,/'
check sf_surface_physics1 "sf_surface_physics 1 is not supported" \
  's/^ *sf_surface_physics *=.*/ sf_surface_physics = 1, 1,/'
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
