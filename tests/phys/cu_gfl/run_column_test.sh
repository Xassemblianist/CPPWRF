#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Grell-Freitas-Li (cu_physics = 3) on synthetic columns (generate_inputs.py): the C++ cu_grell_freitas_li per column
# (driver_gfl_cpu, double) against WRF v4.8.0's (harness.f90 on the -r8 -double-8 build, WRF_R8D8_DIR) and, with
# WRF_R4_DIR (a real*4 build), driver_gfl_cpu_sp (float) against WRF real*4's; deep and shallow + deep, tolerance 0
# in every output of every column. The model replay of P8's steps is run_test.sh.
#   run_column_test.sh BUILD_DIR   (BUILD_DIR: the directory of driver_gfl_cpu; the work files go there)
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
RUN_DIR="$(cd "${1:?usage: run_column_test.sh BUILD_DIR}" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../../.." && pwd)"
HEAVY="${REPO_ROOT}/tools/heavy.sh"
. "${SCRIPT_DIR}/../wrf_fortran.sh"
cd "${RUN_DIR}"
ulimit -s unlimited
IN="${RUN_DIR}/gfl_in.bin" OUT="${RUN_DIR}/gfl_out.bin"
# nx ny nz seed ishallow dt dx
CFGS=("40 30 44 1 1 60 15000" "33 21 44 2 0 60 15000" "25 20 60 3 1 90 12000" "37 17 35 4 1 30 20000")
run_kind() {  # run_kind r8d8|r4 C++_DRIVER
  wrf_need "$1"
  local cpp=$2 fort="${RUN_DIR}/gfl_harness_$1"
  wrf_fortran "$fort" "${SCRIPT_DIR}/harness.f90"
  for cfg in "${CFGS[@]}"; do
    set -- $cfg
    echo "=== Grell-Freitas-Li column test ($WRF_KIND): $1 x $2 columns, $3 levels, seed $4, ishallow $5, dt $6, dx $7 ==="
    python3 "${SCRIPT_DIR}/generate_inputs.py" --nx "$1" --ny "$2" --nz "$3" --seed "$4" --out "$IN"
    "${HEAVY}" "$cpp" "$IN" "$OUT" "$5" 0 "$6" "$7"
    r=$("${HEAVY}" "$fort" "$OUT" "$5" 0 "$6" "$7" 1 | tail -1)
    echo "$r"
    # at least one convecting column, none differing
    echo "$r" | awk '{exit !($3 > 0 && $6 == 0)}' || { echo "FAIL"; exit 1; }
  done
}
run_kind r8d8 "${RUN_DIR}/driver_gfl_cpu"
if [ -n "${WRF_R4_DIR:-}" ]; then run_kind r4 "${RUN_DIR}/driver_gfl_cpu_sp"; fi
echo "=== Grell-Freitas-Li column test PASSED ==="
