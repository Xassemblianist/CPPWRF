#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# The reference stream of tests/unit/test_stoch.cpp: oracle.F90 (WRF 4.8.0's INITIALIZE_STOCH, RAND_PERT_UPDATE,
# UPDATE_STOCH_TEN and perturb_physics_tend in first_rk_step_part2's order) linked with WRF's real*4 build
# (WRF_R4_DIR: main/libwrflib.a, FFTPACK5's libfftpack.a; gfortran 14.2 / libgfortran 14) and run for test_stoch's
# cases; prints each stream's FNV-1a hash and length (kCases), and with test_stoch's binary compares the streams
# byte for byte. ORACLE_KIND=r8 with WRF_DIR (the -r8 build) runs the same driver against WRF's -r8 objects: the
# amplitudes and spectral coefficients agree with real*4's to rounding, the transformed patterns are garbage (every
# point at the cutoff, e.g. RT_TENDF_STOCH +-1.0 instead of ~5e-6 after the first step: the -r8 build passes 8-byte
# REAL / 16-byte COMPLEX arrays to FFTPACK5's real(kind=4) / complex(kind=4) cfft1i / cfft1b)
#   WRF_R4_DIR=... make_oracle.sh WORK_DIR [TEST_STOCH_BINARY]
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORK="$(mkdir -p "${1:?usage: make_oracle.sh WORK_DIR [TEST_STOCH]}" && cd "$1" && pwd)"
. "${SCRIPT_DIR}/../wrf_fortran.sh"
wrf_need ${ORACLE_KIND:-r4}
wrf_fortran "${WORK}/oracle_r4" "${SCRIPT_DIR}/oracle.F90"
if [ -n "${2:-}" ]; then (cd "${WORK}" && "$2" "${WORK}/cpp.bin" || true); fi
n=0
for c in "31 26 6 4 1 1" "45 40 5 3 0 3"; do  # NX NY NZ STEPS VERTSTRUC NENS, test_stoch.cpp's kCases in order
  d="${WORK}/case${n}"; mkdir -p "$d"
  # shellcheck disable=SC2086
  (cd "$d" && "${WORK}/oracle_r4" $c > oracle.log)
  python3 -c "
import sys
b = open(sys.argv[1], 'rb').read()
h = 0xcbf29ce484222325
for x in b:
    h ^= x; h = (h * 0x100000001b3) & 0xffffffffffffffff
print(f'case {sys.argv[2]}: {{..., 0x{h:016x}ULL, {len(b)}}}')" "$d/oracle.bin" "$c"
  if [ -n "${2:-}" ]; then cmp "$d/oracle.bin" "${WORK}/cpp.bin.${n}" && echo "case ${n}: identical"; fi
  n=$((n + 1))
done
