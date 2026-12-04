#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# WSM5 (mp_physics = 4) and WSM3 (mp_physics = 3) column test: WRF v4.8.0's wsm5init / wsm5 and wsm3init / wsm3
# (module_mp_wsm5.o, module_mp_wsm3.o of the -r8 build, WRF_DIR) against the C++ Wsm5Kernel (+ WSM6's effective radii)
# and Wsm3Kernel (driver_wsm_cpu of the CMake build), three calls in a row, tolerance 0 in every output and in
# wsm5init's / wsm3init's constants. With WRF_R4_DIR (a real*4 build) also WRF real*4's wsm5 / wsm3 against the C++ in
# float (driver_wsm_cpu_sp).
#   run_test.sh BUILD_DIR      (BUILD_DIR: the directory of driver_wsm_cpu; the work files go there)
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
RUN_DIR="$(cd "${1:?usage: run_test.sh BUILD_DIR}" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../../.." && pwd)"
HEAVY="${REPO_ROOT}/tools/heavy.sh"
. "${SCRIPT_DIR}/../wrf_fortran.sh"
cd "${RUN_DIR}"
INPUT_BIN="${RUN_DIR}/wsm_input.bin"
FORT_OUT="${RUN_DIR}/wsm_output_fortran.bin"
CPP_OUT="${RUN_DIR}/wsm_output_cpp.bin"
run_kind() {  # run_kind r8|r4 C++_DRIVER
  wrf_need "$1"
  local cpp=$2 fort="${RUN_DIR}/driver_wsm_fortran_$1"
  wrf_fortran "$fort" "${SCRIPT_DIR}/driver_wsm5.f90"
  # odd and even ni (the scalar tail of the vectorised i loops; ni = 1: no vector lanes; ni mod 4 for real*4's
  # 4-lane loops), levels in the 48 / 128 tiers, dt 60 / 120 s (one microphysics loop), 180 s (nint(1.5) = 2 loops),
  # 300 s (3 loops)
  for scheme in 5 3; do
    for cfg in "41 25 44 60 7" "40 20 50 180 8" "1 30 60 120 9" "33 9 90 300 10" "64 12 35 240 11" "6 15 44 60 12"; do
      set -- $cfg
      echo "=== WSM${scheme} Differential Test ($WRF_KIND): $1 x $2 columns, $3 levels, dt $4 s ==="
      python3 "${SCRIPT_DIR}/generate_inputs.py" --ni "$1" --nj "$2" --nz "$3" --dt "$4" --steps 3 --scheme "$scheme" \
        --seed "$5" --out "${INPUT_BIN}"
      "${HEAVY}" "$fort" "${INPUT_BIN}" "${FORT_OUT}"
      "${HEAVY}" "$cpp" "${INPUT_BIN}" "${CPP_OUT}"
      python3 "${SCRIPT_DIR}/compare.py" "${INPUT_BIN}" "${FORT_OUT}" "${CPP_OUT}"
    done
  done
}
run_kind r8 "${RUN_DIR}/driver_wsm_cpu"
if [ -n "${WRF_R4_DIR:-}" ]; then run_kind r4 "${RUN_DIR}/driver_wsm_cpu_sp"; fi
echo "=== WSM5 / WSM3 Differential Test PASSED ==="
