#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# The differential tests on a VM (tools/gcp/remote_suite.sh for the full suite, remote_difftests.sh alone): a CPU
# FP64 build with -DCPPWRF_DIFF_TESTS=ON, `ctest -L diff` against the WRF objects of tools/gcp/stage_diff_data.sh's
# tar, then the other ctest tests (unit, io_netcdf, real_vs_wrf: cppwrf_real against WRF real.exe in the 43 run
# directories of ${CPPWRF_WRF_RUNS}/real, real_exe_data.tar of tests/verify/ctest_data.txt) except wrf_files_vs_wrf
# (the suite's files tests run it) and the translator's (run on its own).
#
#   run_diff_tests.sh SRC BUILD DATA OUT [FAULT.patch ...]
#
# DATA: the unpacked data tars (DATA/wrf_build/{r8,r8d8}; the runs of DATA/wrf_runs where there, else
# DATA/wrf_runs_diff). OUT gets diff.log and ctest.log, each ending with "exit N" (ctest's status; a skipped test
# is a failure here: "SKIPPED" line). Each FAULT.patch (patch -p1 on SRC; a line "# tests: REGEX" names the ctest
# tests it must break) is applied after these, built, its tests run, and taken back: OUT/faults.log gets
# "FAULT NAME DETECTED" when one of them failed and "FAULT NAME MISSED" when all passed. DIFF_TESTS (a ctest -R
# regex) limits both runs to those tests.
#
# CPPWRF_CTEST_FP32=1: the ctest tests of a CPU FP32 build instead (-DCPPWRF_DOUBLE=OFF, no differential tests, the
# same flags and data): `ctest -LE diff` except wrf_files_vs_wrf, the translator's tests included (their model runs on
# the FP32 binary), into OUT/ctest_sp.log ("exit N"; a skipped test is a failure). The FP32 builds' option rule
# (data/verified_options.txt) refuses runs the FP64 build makes, so the tests that run the model must handle it there;
# no fault patches in this mode. cppwrf-data's ci/job.sh (diff job "sp") runs it.
set -uo pipefail
SRC=$(readlink -f "$1") BUILD=$2 DATA=$(readlink -f "$3") OUT=$(readlink -f "$4"); shift 4
FP32=${CPPWRF_CTEST_FP32:-0}
mkdir -p "$BUILD" "$OUT"
if [ "$FP32" = 1 ]; then
  cmake -S "$SRC" -B "$BUILD" -DCMAKE_BUILD_TYPE=Release -DCPPWRF_DOUBLE=OFF -DCPPWRF_ENABLE_CUDA=OFF \
    -DCPPWRF_NATIVE=OFF -DCPPWRF_DIFF_TESTS=OFF -DCMAKE_CXX_FLAGS="-march=skylake -mtune=skylake" \
    > "$OUT/ctest_sp_cmake.log" 2>&1 && cmake --build "$BUILD" -j"$(nproc)" >> "$OUT/ctest_sp_cmake.log" 2>&1 ||
    { echo "BUILD_FAILED fp32 (ctest_sp_cmake.log)"; echo "exit 1" > "$OUT/ctest_sp.log"; exit 1; }
else
  cmake -S "$SRC" -B "$BUILD" -DCMAKE_BUILD_TYPE=Release -DCPPWRF_DOUBLE=ON -DCPPWRF_ENABLE_CUDA=OFF -DCPPWRF_NATIVE=OFF \
    -DCPPWRF_DIFF_TESTS=ON -DCMAKE_CXX_FLAGS="-march=skylake -mtune=skylake" > "$OUT/diff_cmake.log" 2>&1 &&
    cmake --build "$BUILD" -j"$(nproc)" >> "$OUT/diff_cmake.log" 2>&1 ||
    { echo "BUILD_FAILED (diff_cmake.log)"; echo "exit 1" > "$OUT/diff.log"; exit 1; }
fi

# the WRF runs the tests read, file by file: the diff tar's files (those the tests read), then the suite's others
# (a suite run directory need not hold them, or holds reduced references: run_R0_r8, run_P4_r8 wrfout)
RUNS=$OUT/diff_runs; rm -rf "$RUNS"; mkdir -p "$RUNS"
for d in "$DATA"/wrf_runs/*; do
  [ -e "$DATA/wrf_runs_diff/$(basename "$d")" ] || ln -s "$d" "$RUNS/"
done
for d in "$DATA"/wrf_runs_diff/*; do
  [ -e "$d" ] || continue
  for s in "$d" "$DATA/wrf_runs/$(basename "$d")"; do
    [ -d "$s" ] || continue
    ( cd "$s" && find -L . -type d ) | while read -r p; do mkdir -p "$RUNS/$(basename "$d")/$p"; done
    ( cd "$s" && find -L . ! -type d ) | while read -r p; do
      # a link that does not resolve here is left to the next source: the diff tar's steps/*.TBL point into
      # DATA/wrf_build/r8/run, which the FP32 mode's job does not fetch (the suite tar's copies are used then)
      [ -e "$s/$p" ] || continue
      [ -e "$RUNS/$(basename "$d")/$p" ] || ln -s "$s/$p" "$RUNS/$(basename "$d")/$p"
    done
  done
done
export WRF_DIR=$DATA/wrf_build/r8 WRF_R8D8_DIR=$DATA/wrf_build/r8d8 CPPWRF_WRF_RUNS=$RUNS
export OMP_NUM_THREADS=${OMP_NUM_THREADS:-4} OMP_WAIT_POLICY=passive

ctest_log() {  # LOG ctest-args...: the run, the skipped tests as SKIPPED lines, "exit N" (N > 0 also when no test ran)
  local log=$1; shift
  ( cd "$BUILD" && ctest --output-on-failure --no-tests=error --timeout 5400 "$@" ) > "$log" 2>&1; local s=$?
  # ctest: "  12 - test_phys_wsm6 (Skipped)" / "(Not Run)" under "The following tests did not run:"
  grep -E '^\s+[0-9]+ - .* \((Skipped|Not Run|Disabled)\)' "$log" | sed 's/^/SKIPPED /' >> "$log"
  grep -q '^SKIPPED ' "$log" && [ $s = 0 ] && s=1
  # no test (an empty selection, a build without tests): ctest without --no-tests=error exits 0
  grep -q 'No tests were found' "$log" && [ $s = 0 ] && s=1
  echo "exit $s" >> "$log"
  return $s
}
if [ "$FP32" = 1 ]; then
  ctest_log "$OUT/ctest_sp.log" -LE diff -E '^wrf_files_vs_wrf$' -j"$(nproc)"
  exit $?
fi
# DIFF_TESTS as cppwrf-data's ci/job.sh writes it for a diff part ("^(name|name...)$", re.escape'd names): the
# planned tests. A part may plan no test of one of the two runs (the differential tests all in other parts, or the
# other ctest tests in another part): that run is not made ("no tests planned for this part", exit 0); the gate checks
# that every test passed in some part (ci/gate.py, diff_expected.txt). A planned test the build does not have fails
# the part. Any other DIFF_TESTS regex, or none: a run without tests fails (ctest_log).
planned=""
if [ -n "${DIFF_TESTS:-}" ]; then
  planned=$(python3 -c 'import re, sys
m = re.fullmatch(r"\^\((.*)\)\$", sys.argv[1], re.S)
if m: print("\n".join(re.sub(r"\\(.)", r"\1", x) for x in re.split(r"(?<!\\)\|", m.group(1)) if x))
else: print("@regex")' "$DIFF_TESTS")
fi
names() { ( cd "$BUILD" && ctest -N "$@" ) | sed -n 's/^ *Test *#[0-9]*: *//p' | sort -u; }
part_run() {  # LOG LABEL-ARGS...: ctest_log of the planned tests with those labels, or "no tests planned" when none
  local log=$1; shift
  if [ -n "$planned" ] && [ "$planned" != "@regex" ] && \
     [ -z "$(comm -12 <(names "$@") <(sort -u <<< "$planned"))" ]; then
    printf 'no tests planned for this part (%s; DIFF_TESTS names none of them)\nexit 0\n' "$*" > "$log"
    return 0
  fi
  ctest_log "$log" "$@" "${sel[@]}"
}
# serial: the column tests of one directory share its work files
sel=(); [ -n "${DIFF_TESTS:-}" ] && sel=(-R "$DIFF_TESTS")
part_run "$OUT/diff.log" -L diff; st=$?
part_run "$OUT/ctest.log" -LE diff -E '^(wrf_files_vs_wrf|wrf2cppwrf_translator)$' -j"$(nproc)" || st=1
if [ -n "$planned" ] && [ "$planned" != "@regex" ]; then
  absent=$(comm -23 <(sort -u <<< "$planned") <(names))
  if [ -n "$absent" ]; then  # planned, not in this build: its run would not find it
    sed -i '$d' "$OUT/diff.log"  # its "exit N" line: the log ends with "exit 1"
    { sed 's/^/PLANNED_NOT_IN_BUILD /' <<< "$absent"; echo "exit 1"; } >> "$OUT/diff.log"; st=1
  fi
fi

: > "$OUT/faults.log"
for f in "$@"; do
  name=$(basename "$f" .patch) re=$(sed -n 's/^# tests: //p' "$f" | head -1)
  if [ -z "$re" ] || ! patch -p1 -d "$SRC" -s --dry-run < "$f" > /dev/null 2>&1; then
    echo "FAULT $name NOT-APPLIED" >> "$OUT/faults.log"; continue
  fi
  patch -p1 -d "$SRC" -s < "$f"
  if cmake --build "$BUILD" -j"$(nproc)" > "$OUT/fault_$name.log" 2>&1; then
    ( cd "$BUILD" && ctest --output-on-failure --timeout 5400 -R "$re" ) >> "$OUT/fault_$name.log" 2>&1 && r=MISSED || r=DETECTED
    grep -qE '\((Skipped|Not Run)\)|No tests were found' "$OUT/fault_$name.log" && r=MISSED
  else r=BUILD-FAILED; fi
  echo "FAULT $name $r ($re)" >> "$OUT/faults.log"
  patch -p1 -R -d "$SRC" -s < "$f"
done
[ $# = 0 ] || cmake --build "$BUILD" -j"$(nproc)" > /dev/null 2>&1  # the sources as they were
exit $st
