#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Shin-Hong PBL (bl_pbl_physics = 11) column test: WRF v4.8.0's bl_shinhong_run (physics_mmm/bl_shinhong.o of the
# -r8 build, WRF_DIR) against the C++ shinhong_run in double (driver_shinhong_cpu, built here with the C++ compiler),
# tolerance 0 in the tendencies, EXCH_H / EXCH_M, the TKE and mixing length (from the same input TKE), PBLH, WSTAR,
# DELTA, KPBL, U10 / V10. Options: the SH15 nonlocal flux (default) or YSU's counter-gradient form, the Scu top-down
# mixing, the dissipative heating, with and without qc / qi; 44 levels (vdifq's vectorised pow: an odd trip count,
# the scalar tail) and 41 (even); DX2D from 250 m to 30 km. With WRF_R4_DIR (a real*4 build) also WRF real*4's
# bl_shinhong_run against the kernel in float (driver_shinhong_cpu_sp, the CPU FP32 build's: vdifq's pow in 4-lane
# powf calls, the n mod 4 remainder scalar).
#   run_test.sh WORK_DIR
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../../.." && pwd)"
. "${SCRIPT_DIR}/../wrf_fortran.sh"
mkdir -p "${1:?usage: run_test.sh WORK_DIR}"
RUN_DIR="$(cd "$1" && pwd)"
cd "${RUN_DIR}"
CXX_COMMON=(-std=c++20 -O3 ${CPPWRF_TEST_MARCH--march=native} -ffp-contract=off -I"${REPO_ROOT}/src")
# shellcheck disable=SC2086
g++ ${CPPWRF_VENDOR_DEF} "${CXX_COMMON[@]}" -DCPPWRF_DOUBLE "${SCRIPT_DIR}/driver_shinhong.cpp" -o driver_shinhong_cpu \
  -lmvec -lm
# shellcheck disable=SC2086
g++ ${CPPWRF_VENDOR_DEF} "${CXX_COMMON[@]}" "${SCRIPT_DIR}/driver_shinhong.cpp" -o driver_shinhong_cpu_sp -lmvec -lm
# columns, levels, seed, flags: f_qc f_qi nonlocal_flux scu_mixing dissipative_heating
CFGS=("2500 44 1 1 1 1 0 0" "2500 41 2 1 1 1 0 1" "2500 44 3 1 1 0 1 1" "2500 44 4 0 0 1 0 0" "2499 41 5 1 1 0 0 0"
      "2500 44 6 1 1 0 1 0" "2500 42 7 1 1 1 0 0" "2500 43 8 1 1 0 1 1")
run_kind() {  # run_kind r8|r4 FLAG
  wrf_need "$1"
  local fort="${RUN_DIR}/driver_shinhong_fortran_$1" cpp=driver_shinhong_cpu
  [ -z "$FLAG" ] || cpp=driver_shinhong_cpu_sp
  wrf_fortran "$fort" "${SCRIPT_DIR}/driver_shinhong.f90"
  for cfg in "${CFGS[@]}"; do
    set -- $cfg
    echo "=== Shin-Hong column test ($WRF_KIND): $1 columns x $2 levels, seed $3, f_qc $4 f_qi $5 nonlocal $6 scu $7" \
      "dissip $8 ==="
    python3 "${SCRIPT_DIR}/generate_inputs.py" --cols "$1" --nz "$2" --seed "$3" --flags "$4" "$5" "$6" "$7" "$8" \
      --out sh_in.bin $FLAG
    "$fort" sh_in.bin sh_out_fortran.bin
    "./$cpp" sh_in.bin sh_out_cpp.bin $FLAG
    python3 "${SCRIPT_DIR}/compare.py" sh_out_fortran.bin sh_out_cpp.bin --cols "$1" --nz "$2" $FLAG
  done
}
FLAG= run_kind r8
if [ -n "${WRF_R4_DIR:-}" ]; then FLAG=--fp32 run_kind r4; fi
echo "=== Shin-Hong column test PASSED ==="
