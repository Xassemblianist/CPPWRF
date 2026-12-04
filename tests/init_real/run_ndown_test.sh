#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# cppwrf_ndown against WRF 4.8.0's ndown.exe: in each reference directory (namelist.input, the coarse run's wrfout_d01_*,
# wrfndi_d02 and ndown.exe's wrfinput_d02 / wrfbdy_d02) run cppwrf_ndown and compare both files with WRF's: every
# variable of every frame at tolerance 0, the variable list and order, dimensions, types and attributes
# (tests/init_real/compare_real.py).
#   usage: run_ndown_test.sh [BUILD_DIR] [DIR ...]
# Without DIR: ${CPPWRF_WRF_RUNS}/base_NDN_r8 (real*8, --precision double) and base_NDN_r4 (real*4, --precision float)
# of ndown_data.tar (tests/verify/refs/ndown_refs.txt). Exit 77 when none of them exists.
set -uo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"
BUILD_DIR=${1:-${REPO_ROOT}/build}; shift || true
EXE=${BUILD_DIR}/src/init_real/cppwrf_ndown
SCHEMA=${REPO_ROOT}/data/wrf_schema/wrf-4.8.0.tsv
dirs=("$@")
if [ ${#dirs[@]} -eq 0 ]; then
  [ -n "${CPPWRF_WRF_RUNS:-}" ] || { echo 'SKIP: CPPWRF_WRF_RUNS is not set'; exit 77; }
  for f in r8 r4; do [ ! -d "$CPPWRF_WRF_RUNS/base_NDN_$f" ] || dirs+=("$CPPWRF_WRF_RUNS/base_NDN_$f"); done
  [ ${#dirs[@]} -gt 0 ] || { echo "SKIP: no base_NDN_* in $CPPWRF_WRF_RUNS"; exit 77; }
fi
BASE=${CPPWRF_SCRATCH:-$HOME/cppwrf_scratch}
mkdir -p "$BASE" && WORK=$(mktemp -d "$BASE/ndown_test.XXXXXX") || exit 1
trap 'rm -rf "$WORK"' EXIT
fail=0
for i in "${!dirs[@]}"; do
  ref=${dirs[$i]} out=$WORK/$i
  mkdir "$out" || exit 1
  case $ref in *_r4|*_r4/) prec=float ;; *) prec=double ;; esac
  if ! "$EXE" --dir "$ref" --out-dir "$out" --precision "$prec" --schema "$SCHEMA" > "$out/run.log" 2>&1; then
    echo "FAIL $ref: cppwrf_ndown failed"; tail -3 "$out/run.log"; fail=1; continue
  fi
  ok=1
  for f in wrfinput_d02 wrfbdy_d02; do
    if [ ! -f "$ref/$f" ] || [ ! -f "$out/$f" ]; then echo "FAIL $ref: $f missing"; ok=0; continue; fi
    python3 "${SCRIPT_DIR}/compare_real.py" "$out/$f" "$ref/$f" > "$out/cmp_$f.log" 2>&1 || { ok=0; head -40 "$out/cmp_$f.log"; }
  done
  if ((ok)); then echo "PASS $ref ($prec)"; else echo "FAIL $ref ($prec)"; fail=1; fi
done
exit "$fail"
