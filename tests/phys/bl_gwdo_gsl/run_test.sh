#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# NOAA/GSL drag (gwd_opt = 3) column test: WRF v4.8.0's gwdo_gsl (module_bl_gwdo_gsl.o of the -r8 build, WRF_DIR)
# against the C++ gwdo_gsl_run in double (driver_gsl_cpu, built here with the C++ compiler), tolerance 0 in the
# tendencies and every gwd_diags output; dx 15 km (all parts untapered), 8 km and 2 km (tapered, the sine), 500 m (no
# drag). With WRF_R4_DIR (a real*4 build) also WRF real*4's gwdo_gsl against the kernel in float.
#   run_test.sh WORK_DIR
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../../.." && pwd)"
. "${SCRIPT_DIR}/../wrf_fortran.sh"
mkdir -p "${1:?usage: run_test.sh WORK_DIR}"
RUN_DIR="$(cd "$1" && pwd)"
cd "${RUN_DIR}"
CXX_COMMON=(-std=c++20 -O3 -march=native -ffp-contract=off -I"${REPO_ROOT}/src")
# shellcheck disable=SC2086
g++ ${CPPWRF_VENDOR_DEF} "${CXX_COMMON[@]}" -DCPPWRF_DOUBLE "${SCRIPT_DIR}/driver_gsl.cpp" -o driver_gsl_cpu
# shellcheck disable=SC2086
g++ ${CPPWRF_VENDOR_DEF} "${CXX_COMMON[@]}" "${SCRIPT_DIR}/driver_gsl.cpp" -o driver_gsl_cpu_sp
# columns, levels, dx, dt, seed
CFGS=("3000 44 15000 60 1" "2000 45 15000 90 2" "2000 60 8000 30 3" "1500 33 2000 10 4" "500 44 500 5 5")
run_kind() {  # run_kind r8|r4 FLAG
  wrf_need "$1"
  local fort="${RUN_DIR}/driver_gsl_fortran_$1" cpp=driver_gsl_cpu
  [ -z "$FLAG" ] || cpp=driver_gsl_cpu_sp
  wrf_fortran "$fort" "${SCRIPT_DIR}/driver_gsl.f90"
  for cfg in "${CFGS[@]}"; do
    set -- $cfg
    echo "=== GSL drag column test ($WRF_KIND): $1 columns x $2 levels, dx $3, dt $4 ==="
    python3 "${SCRIPT_DIR}/generate_inputs.py" --cols "$1" --nz "$2" --dx "$3" --dt "$4" --seed "$5" $FLAG --out gsl_in.bin
    "$fort" gsl_in.bin gsl_out_fortran.bin
    "./$cpp" gsl_in.bin gsl_out_cpp.bin $FLAG
    python3 "${SCRIPT_DIR}/compare.py" gsl_out_fortran.bin gsl_out_cpp.bin --cols "$1" --nz "$2" $FLAG
  done
}
FLAG= run_kind r8
if [ -n "${WRF_R4_DIR:-}" ]; then FLAG=--fp32 run_kind r4; fi
echo "=== GSL drag column test PASSED ==="
