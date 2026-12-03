#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Shin-Hong PBL (bl_pbl_physics = 11) column test: WRF v4.8.0's bl_shinhong_run (physics_mmm/bl_shinhong.o of the
# -r8 build, WRF_DIR) against the C++ shinhong_run in double (driver_shinhong_cpu, built here with the C++ compiler),
# tolerance 0 in the tendencies, EXCH_H / EXCH_M, the TKE and mixing length (from the same input TKE), PBLH, WSTAR,
# DELTA, KPBL, U10 / V10. Options: the SH15 nonlocal flux (default) or YSU's counter-gradient form, the Scu top-down
# mixing, the dissipative heating, with and without qc / qi; 44 levels (vdifq's vectorised pow: an odd trip count,
# the scalar tail) and 41 (even); DX2D from 250 m to 30 km.
#   run_test.sh WORK_DIR
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../../.." && pwd)"
. "${SCRIPT_DIR}/../wrf_fortran.sh"
mkdir -p "${1:?usage: run_test.sh WORK_DIR}"
RUN_DIR="$(cd "$1" && pwd)"
cd "${RUN_DIR}"
wrf_need r8
# shellcheck disable=SC2086
g++ ${CPPWRF_VENDOR_DEF} -std=c++20 -O3 ${CPPWRF_TEST_MARCH--march=native} -ffp-contract=off -I"${REPO_ROOT}/src" \
  -DCPPWRF_DOUBLE "${SCRIPT_DIR}/driver_shinhong.cpp" -o driver_shinhong_cpu -lmvec -lm
wrf_fortran "${RUN_DIR}/driver_shinhong_fortran" "${SCRIPT_DIR}/driver_shinhong.f90"
# columns, levels, seed, flags: f_qc f_qi nonlocal_flux scu_mixing dissipative_heating
CFGS=("2500 44 1 1 1 1 0 0" "2500 41 2 1 1 1 0 1" "2500 44 3 1 1 0 1 1" "2500 44 4 0 0 1 0 0" "2499 41 5 1 1 0 0 0"
      "2500 44 6 1 1 0 1 0")
for cfg in "${CFGS[@]}"; do
  set -- $cfg
  echo "=== Shin-Hong column test: $1 columns x $2 levels, seed $3, f_qc $4 f_qi $5 nonlocal $6 scu $7 dissip $8 ==="
  python3 "${SCRIPT_DIR}/generate_inputs.py" --cols "$1" --nz "$2" --seed "$3" --flags "$4" "$5" "$6" "$7" "$8" \
    --out sh_in.bin
  ./driver_shinhong_fortran sh_in.bin sh_out_fortran.bin
  ./driver_shinhong_cpu sh_in.bin sh_out_cpp.bin
  python3 "${SCRIPT_DIR}/compare.py" sh_out_fortran.bin sh_out_cpp.bin --cols "$1" --nz "$2"
done
echo "=== Shin-Hong column test PASSED ==="
