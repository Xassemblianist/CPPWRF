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
WRFNDI_PY='
import sys, netCDF4
with netCDF4.Dataset(sys.argv[1], "a") as f:
    v = f["C3F"]; x = v[:]; x[0, 5] = x[0, 5] * 1.001; v[:] = x' \
  check levels "vertical coordinate"
exit $fail
