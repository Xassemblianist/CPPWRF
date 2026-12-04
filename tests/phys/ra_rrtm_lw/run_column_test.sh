#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# RRTM longwave (ra_lw_physics = 1) on synthetic columns (generate_inputs.py): the C++ rrtm_lw_column per column
# (driver_rrtm_cpu, double) against WRF v4.8.0's RRTMLWRAD (harness.f90 on the -r8 build, WRF_DIR, with
# RRTM_DATA_DBL) and, with WRF_R4_DIR (a real*4 build), driver_rrtm_cpu_sp (float) against WRF real*4's (RRTM_DATA);
# clouds on / off, with and without ice and snow, warm rain, ghg_input 0 and 1, two model tops; tolerance 0 in
# RTHRATEN, RTHRATENC, GLW and OLR of every column.
#   run_column_test.sh BUILD_DIR   (BUILD_DIR: the directory of driver_rrtm_cpu; the work files go there)
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
RUN_DIR="$(cd "${1:?usage: run_column_test.sh BUILD_DIR}" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../../.." && pwd)"
HEAVY="${REPO_ROOT}/tools/heavy.sh"
. "${SCRIPT_DIR}/../wrf_fortran.sh"
ulimit -s unlimited
# ncol nz ptop seed icloud warm_rain has_qi has_qs ghg_input
CFGS=("200 44 5000 1 1 0 1 1 0" "150 44 5000 2 1 0 1 1 1" "120 60 1000 3 1 0 0 0 0" "100 35 2000 4 0 0 1 1 0"
      "100 44 5000 5 1 1 0 0 1")
run_kind() {  # run_kind r8|r4 C++_DRIVER TABLE
  wrf_need "$1"
  local cpp=$2 table=$3 work="${RUN_DIR}/rrtm_lw_$1"
  rm -rf "$work"; mkdir -p "$work"
  local fort="$work/harness"
  # WRF reads its unformatted files big-endian (configure.wrf: -fconvert=big-endian; the main program sets it)
  wrf_fortran "$fort" -fconvert=big-endian "${SCRIPT_DIR}/harness.f90"
  # WRF reads RRTM_DATA and CAMtr_volume_mixing_ratio from the working directory
  cp "$W/run/$table" "$work/RRTM_DATA"
  cp "$(readlink -f "$W/run/CAMtr_volume_mixing_ratio")" "$work/CAMtr_volume_mixing_ratio"
  cd "$work"
  for cfg in "${CFGS[@]}"; do
    set -- $cfg
    echo "=== RRTM LW column test ($WRF_KIND): $1 columns, $2 levels, p_top $3, seed $4, icloud $5, warm_rain $6," \
         "F_QI $7, F_QS $8, ghg_input $9 ==="
    python3 "${SCRIPT_DIR}/generate_inputs.py" --ncol "$1" --nz "$2" --ptop "$3" --seed "$4" --icloud "$5" \
      --warm-rain "$6" --has-qi "$7" --has-qs "$8" --ghg "$9" --out in.bin
    "${HEAVY}" "$cpp" in.bin out.bin RRTM_DATA CAMtr_volume_mixing_ratio | tail -1
    "${HEAVY}" "$fort" out.bin | grep -v "TBOUND" | tail -6 || { echo "FAIL"; exit 1; }
  done
  cd "$RUN_DIR"; rm -rf "$work"
}
run_kind r8 "${RUN_DIR}/driver_rrtm_cpu" RRTM_DATA_DBL
if [ -n "${WRF_R4_DIR:-}" ]; then run_kind r4 "${RUN_DIR}/driver_rrtm_cpu_sp" RRTM_DATA; fi
echo "=== RRTM LW column test PASSED ==="
