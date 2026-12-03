#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# BEP (sf_urban_physics = 2) column test: WRF v4.8.0's urban_param_init and SUBROUTINE BEP (module_sf_bep.o of the
# -r8 build, WRF_DIR, and of the real*4 build, WRF_R4_DIR; WRF's run/URBPARM.TBL) against the C++ read_urban_table,
# bep_classes and bep1d (src/phys/sf_urban), tolerance 0 (every output and state value of every point and step);
# then BEP+BEM (sf_urban_physics = 3): SUBROUTINE BEP_BEM (module_sf_bep_bem.o, module_sf_bem.o) against
# bem_classes and bep_bem1d, the same way.
#   run_test.sh WORK_DIR [r8|r4]      (the drivers are built there; default r8, and r4 too when WRF_R4_DIR is set)
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
mkdir -p "${1:?usage: run_test.sh WORK_DIR [r8|r4]}"
WORK_DIR="$(cd "$1" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../../.." && pwd)"
. "${SCRIPT_DIR}/../wrf_fortran.sh"
# the kinds: the one given, else r8 and (with WRF_R4_DIR set) r4
KINDS=${2:-r8}
if [ -z "${2:-}" ] && [ -n "${WRF_R4_DIR:-}" ]; then KINDS="r8 r4"; fi
for KIND in ${KINDS}; do
  ( wrf_need "${KIND}"
    cd "${WORK_DIR}"
    cp -L "${W}/run/URBPARM.TBL" .
    FORT_BIN="${WORK_DIR}/driver_bep_fortran_${KIND}"
    CPP_BIN="${WORK_DIR}/driver_bep_cpu_${KIND}"
    wrf_fortran "${FORT_BIN}" "${SCRIPT_DIR}/driver_bep.f90"
    PREC=-DCPPWRF_DOUBLE; R4=
    if [ "${KIND}" = r4 ]; then PREC=; R4=--r4; fi
    g++ ${CPPWRF_VENDOR_DEF} -std=c++20 -O3 -march=native -ffp-contract=off ${PREC} -I"${REPO_ROOT}/src" \
      "${SCRIPT_DIR}/driver_bep.cpp" "${REPO_ROOT}/src/phys/sf_urban/bep.cpp" \
      "${REPO_ROOT}/src/phys/sf_urban/urban_tables.cpp" "${REPO_ROOT}/src/core/backend.cpp" -o "${CPP_BIN}" \
      -fopenmp -lmvec
    for seed in 20261203 7; do
      echo "=== BEP Differential Test (${KIND}), seed ${seed} ==="
      python3 "${SCRIPT_DIR}/generate_inputs.py" bep_input.bin --seed "${seed}" ${R4}
      "${FORT_BIN}" bep_input.bin bep_output_fortran.bin
      "${CPP_BIN}" bep_input.bin bep_output_cpp.bin
      python3 "${SCRIPT_DIR}/compare.py" bep_input.bin bep_output_fortran.bin bep_output_cpp.bin ${R4}
    done
    # BEP+BEM
    FORT_BEM="${WORK_DIR}/driver_bem_fortran_${KIND}"
    CPP_BEM="${WORK_DIR}/driver_bem_cpu_${KIND}"
    wrf_fortran "${FORT_BEM}" "${SCRIPT_DIR}/driver_bem.f90"
    g++ ${CPPWRF_VENDOR_DEF} -std=c++20 -O3 -march=native -ffp-contract=off ${PREC} -I"${REPO_ROOT}/src" \
      "${SCRIPT_DIR}/driver_bem.cpp" "${REPO_ROOT}/src/phys/sf_urban/bep.cpp" \
      "${REPO_ROOT}/src/phys/sf_urban/urban_tables.cpp" "${REPO_ROOT}/src/core/backend.cpp" -o "${CPP_BEM}" \
      -fopenmp -lmvec
    for seed in 20261203 7 11; do
      echo "=== BEP+BEM Differential Test (${KIND}), seed ${seed} ==="
      python3 "${SCRIPT_DIR}/generate_inputs.py" bem_input.bin --seed "${seed}" --bem ${R4}
      "${FORT_BEM}" bem_input.bin bem_output_fortran.bin
      "${CPP_BEM}" bem_input.bin bem_output_cpp.bin
      python3 "${SCRIPT_DIR}/compare.py" bem_input.bin bem_output_fortran.bin bem_output_cpp.bin --bem ${R4}
    done )
done
echo "=== BEP Differential Test PASSED ==="
