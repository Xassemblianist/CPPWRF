#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# SMS-3DTKE (km_opt 5): WRF v4.8.0's own nonlocal_flux, free_atmos_length, meso_length_scale, calculate_km_kh,
# tke_rhs and vertical_diffusion_implicit (the -r8 build, WRF_DIR; with WRF_R4_DIR set also the real*4 build against
# the FP32 kernels; tests/phys/wrf_fortran.sh) called by driver_sms.f90 against the C++ kernels (driver_sms.cpp) on
# the inputs of generate_inputs.py (several seeds), every output at tolerance 0. With nvcc and a GPU also the CUDA
# FP64 build (r8) and the CUDA FP32 identity build (r4).
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../../.." && pwd)"
HEAVY="${REPO_ROOT}/tools/heavy.sh"
. "${REPO_ROOT}/tests/phys/wrf_fortran.sh"
SEEDS="${SMS_SEEDS:-20261203 7 11 12345}"
BUILD_ROOT="${DIFF_TEST_BUILD_DIR:-${SCRIPT_DIR}/build}/sms3dtke"

run_kind() {  # kind (r8 / r4), C++ precision define
  local kind=$1 def=$2
  wrf_need "$kind"
  local B="${BUILD_ROOT}/${kind}"
  mkdir -p "$B"
  echo "== ${kind}: Fortran driver (WRF objects of ${W})"
  wrf_fortran "$B/driver_sms_f90" "${SCRIPT_DIR}/driver_sms.f90"
  echo "== ${kind}: C++ driver"
  "${HEAVY}" g++ ${CPPWRF_VENDOR_DEF} -std=c++20 ${def} -O3 -march=native -ffp-contract=off -fopenmp \
    -I "${REPO_ROOT}/src" "${SCRIPT_DIR}/driver_sms.cpp" "${REPO_ROOT}/src/core/backend.cpp" -lmvec \
    -o "$B/driver_sms_cpp"
  for s in ${SEEDS}; do
    python3 "${SCRIPT_DIR}/generate_inputs.py" "$B/in_$s.bin" "$s"
    "${HEAVY}" "$B/driver_sms_f90" "$B/in_$s.bin" "$B/out_f90_$s.bin"
    "${HEAVY}" "$B/driver_sms_cpp" "$B/in_$s.bin" "$B/out_cpp_$s.bin"
    echo "-- ${kind} seed $s"
    python3 "${SCRIPT_DIR}/compare.py" 11 9 34 "$B/out_f90_$s.bin" "$B/out_cpp_$s.bin"
  done
  if command -v nvcc > /dev/null && nvidia-smi > /dev/null 2>&1; then
    # r8: the CUDA FP64 build; r4: the CUDA FP32 identity build (CMakeLists.txt's flags of each)
    local cdef="-DCPPWRF_DOUBLE --fmad=false" what="CUDA FP64"
    if [ "$kind" = r4 ]; then
      cdef="-DCPPWRF_FP32_IDENTITY --fmad=false --ftz=false --prec-div=true --prec-sqrt=true"
      what="CUDA FP32 identity"
    fi
    echo "== ${kind}: C++ ${what} driver"
    # shellcheck disable=SC2086
    "${HEAVY}" nvcc ${CPPWRF_VENDOR_DEF} -std=c++20 ${cdef} -DCPPWRF_USE_CUDA -O3 -arch=native \
      -Xcompiler=-ffp-contract=off --expt-relaxed-constexpr --extended-lambda -I "${REPO_ROOT}/src" \
      -x cu "${SCRIPT_DIR}/driver_sms.cpp" -x cu "${REPO_ROOT}/src/core/backend.cpp" \
      -x cu "${REPO_ROOT}/src/core/column_work.cpp" -lmvec -o "$B/driver_sms_cuda"
    for s in ${SEEDS}; do
      "${HEAVY}" "$B/driver_sms_cuda" "$B/in_$s.bin" "$B/out_cuda_$s.bin"
      echo "-- ${what} seed $s"
      python3 "${SCRIPT_DIR}/compare.py" 11 9 34 "$B/out_f90_$s.bin" "$B/out_cuda_$s.bin"
    done
  fi
}

run_kind r8 -DCPPWRF_DOUBLE
if [ -n "${WRF_R4_DIR:-}" ]; then
  run_kind r4 ""
fi
