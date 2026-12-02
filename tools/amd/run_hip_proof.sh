#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# The HIP proof on a rented AMD GPU machine (one MI300X, gfx942), unattended and inside a time budget: one command
# from a checkout of the commit to test (docs/HIP.md, "Unattended proof on a rented GPU").
#
#   tools/amd/run_hip_proof.sh [--hours H] [--work DIR] [--cuda-hashes FILE|URL] [--arch GFX] [--smoke-only]
#                              [--keep-going] [--with-cpu] [--install-rocm VER] [--run-hours H]
#
# It drives tools/amd/amd_run.sh (which does every step: dependencies, builds, data, ctest, device math proofs, the
# suite at tolerance 0, the comparison with CUDA) in phases, each resumable, and stops when the budget is spent:
#   1 smoke   HIP FP64 and HIP FP32 identity builds for the GPU, ctest of both (the device IEEE, min / max, fatal-slot
#             and math tests; the tests that read WRF runs are skipped here), the device math proofs, and a 1-2 h
#             subset: P4, D0, N3, MORR, MYNN and NMP (FP64), P4, N3, MORR, MYNN and NMP (FP32 identity)
#   2 data    the data of every check of both flavours (about 240 GB from cppwrf-data's public releases), ctest
#             again with the WRF runs in place
#   3 dp      every other FP64 check that is not slow, then 4 id (the same for FP32 identity), then 5 dp-slow and
#             6 id-slow (the slow ones: 5 h - 7 h simulations, nest stacks, tiled layouts)
# A flavour whose smoke checks pass less than half the time is not run further (a systematic failure: triage it
# first; --keep-going runs it anyway). The fast FP32 build (not bit-identical by design) and the CPU build (triage)
# are left out (--with-cpu builds the CPU FP64 too).
#
# --hours: the budget in hours from the start of this command (default 30; MI300X credit is billed by the hour):
#   when it is spent, the running phase is stopped (its finished checks are kept: every PASS / FAIL line is written as
#   the check ends) and the results are packed. 15 minutes are kept for that.
# --work: amd_run.sh's directory (default: cppwrf_amd on the file system with the most free space among $HOME,
#   /mnt/*, /scratch*, /data*; 300 GB free needed).
# --cuda-hashes: the CUDA FP64 build's output hashes (wrf_suite.py --cuda-dp ... --hash-out on an NVIDIA GPU, the
#   same device code): step cross_dp compares every variable of every output file. Without it the run goes on with
#   --no-cross (HIP = CUDA shown only where both equal WRF).
# --smoke-only: phase 1 only. --run-hours: the longest one model run may take (amd_run.sh, default 3).
#
# Results (all under WORK): res/ (amd_run.sh's: summary.txt of the last phase, steps/, suite logs and hashes),
# proof/progress.txt (rewritten every 5 minutes and after each phase: PASS / FAIL counts per flavour, time used and
# left), proof/phase_<name>.txt (each phase's summary), proof/run_hip_proof.log, and at the end
# proof/hip_proof_results.tgz (res/ without the build trees and data: copy it off the machine before deleting it).
# The last line of proof/progress.txt is "HIP PROOF DONE ..." or "HIP PROOF STOPPED ...".
# Exit 0 when every phase that ran passed; 1 otherwise (and when the budget stopped a phase).
set -uo pipefail
export LC_ALL=C
REPO=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
HOURS=30 WORK= CUDA_HASHES= ARCH= SMOKE_ONLY=0 KEEP_GOING=0 WITH_CPU=0 INSTALL_ROCM= RUN_HOURS=3
usage() { sed -n '3,37p' "$0"; exit 2; }
need() { [ $# -ge 2 ] && [ -n "$2" ] || { echo "run_hip_proof.sh: $1 needs a value" >&2; usage; }; }
while [ $# -gt 0 ]; do
  case $1 in
    --hours | --work | --cuda-hashes | --arch | --install-rocm | --run-hours)
      need "$@"
      case $1 in
        --hours) HOURS=$2 ;; --work) WORK=$2 ;; --cuda-hashes) CUDA_HASHES=$2 ;; --arch) ARCH=$2 ;;
        --install-rocm) INSTALL_ROCM=$2 ;; --run-hours) RUN_HOURS=$2 ;;
      esac
      shift 2 ;;
    --smoke-only) SMOKE_ONLY=1; shift ;; --keep-going) KEEP_GOING=1; shift ;; --with-cpu) WITH_CPU=1; shift ;;
    *) usage ;;
  esac
done
[[ $HOURS =~ ^[0-9]+([.][0-9]+)?$ ]] || { echo "run_hip_proof.sh: --hours $HOURS: a number" >&2; exit 2; }
T0=$(date +%s)
DEADLINE=$((T0 + $(awk -v h="$HOURS" 'BEGIN {printf "%d", h * 3600}') - 900))  # 15 min kept for packing up

# ---- the work directory: the file system with the most free space (a cloud GPU machine's scratch disk)
if [ -z "$WORK" ]; then
  best= bestfree=0
  for d in "$HOME" /mnt/* /scratch* /data*; do
    [ -d "$d" ] && [ -w "$d" ] || continue
    f=$(df -Pk "$d" 2> /dev/null | awk 'NR == 2 {print $4}')
    [ -n "$f" ] && [ "$f" -gt "$bestfree" ] && { best=$d bestfree=$f; }
  done
  [ -n "$best" ] || { echo "run_hip_proof.sh: no writable directory for the work (pass --work)" >&2; exit 2; }
  WORK=$best/cppwrf_amd
fi
mkdir -p "$WORK/proof" || exit 1
WORK=$(cd "$WORK" && pwd)
P=$WORK/proof
exec > >(tee -a "$P/run_hip_proof.log") 2>&1
log() { printf '[hip_proof] %s %s\n' "$(date '+%F %T')" "$*"; }
free_gb=$(df -Pk "$WORK" | awk 'NR == 2 {printf "%d", $4 / 1048576}')
log "commit $(git -C "$REPO" rev-parse HEAD 2> /dev/null), work $WORK ($free_gb GB free), budget $HOURS h (until $(date -d @"$DEADLINE" '+%F %T') + 15 min)"
if [ "$free_gb" -lt 300 ] && [ "$SMOKE_ONLY" = 0 ]; then
  log "WARNING: $free_gb GB free on $WORK; the data of every check need about 240 GB (the run goes on; a full disk fails the data step)"
fi
export PYTHONUNBUFFERED=1  # every suite line reaches the logs as the check ends (a stopped phase keeps them)

# ---- the checks
SMOKE_DP="real_p4_r8_fp64_cuda_1h real_d0_r8_fp64_cuda_1h real_n3_r8_fp64_cuda_1h real_morr_r8_fp64_cuda_1h real_mynn_r8_fp64_cuda_1h real_nmp1_r8_fp64_cuda_1h"
SMOKE_ID="real_p4_fp32_cuda_id_1h real_n3_fp32_cuda_id_1h real_morr_fp32_cuda_id_1h real_mynn_fp32_cuda_id_1h real_nmp1_fp32_cuda_id_1h"
list() { python3 "$REPO/tools/amd/amd_cases.py" list "$@"; }
key_of() { case $1 in dp) echo cuda_dp ;; id) echo cuda_sp_id ;; esac; }
# the checks of flavour $1 with a result (PASS or FAIL) in any suite log of this work directory
done_of() { cat "$WORK/res/suite_$1"/*/*.log 2> /dev/null | awk '$1 == "PASS" || $1 == "FAIL" {print $2}' | sort -u; }
pass_of() { cat "$WORK/res/suite_$1"/*/*.log 2> /dev/null | awk '$1 == "PASS" {print $2}' | sort -u; }
fail_of() { comm -23 <(cat "$WORK/res/suite_$1"/*/*.log 2> /dev/null | awk '$1 == "FAIL" {print $2}' | sort -u) <(pass_of "$1"); }
todo_of() {  # todo_of FL fast|slow: the checks of that kind without a result yet, in the suite's order
  local all fast
  all=$(list "$(key_of "$1")" --slow) fast=$(list "$(key_of "$1")")
  if [ "$2" = fast ]; then grep -xF -f <(echo "$fast") <<< "$all"; else grep -vxF -f <(echo "$fast") <<< "$all"; fi |
    grep -vxF -f <(done_of "$1"; echo '#none#') || true
}

progress() {  # proof/progress.txt: where the run stands
  local fl n np nf now=$(date +%s)
  {
    echo "CPPWRF HIP proof, commit $(git -C "$REPO" rev-parse --short HEAD 2> /dev/null), $(date -u '+%F %T') UTC"
    echo "time used $(((now - T0) / 60)) min of $(awk -v h="$HOURS" 'BEGIN {print h * 60}') min; phase $(cat "$P/.phase" 2> /dev/null || echo none)"
    for fl in dp id; do
      n=$(list "$(key_of "$fl")" --slow | grep -c .) np=$(pass_of "$fl" | grep -c .) nf=$(fail_of "$fl" | grep -c .)
      echo "$fl ($(key_of "$fl") checks): PASS $np, FAIL $nf, not run $((n - np - nf)) of $n"
      [ "$nf" = 0 ] || echo "  failed: $(fail_of "$fl" | paste -sd' ')"
    done
    echo "phases: $(cat "$P/.phases" 2> /dev/null || echo none)"
    [ -n "${1:-}" ] && echo "$1"
  } > "$P/progress.tmp" && mv "$P/progress.tmp" "$P/progress.txt"
}
( while sleep 300; do progress; done ) &
TICKER=$!
trap 'kill $TICKER 2> /dev/null' EXIT

# ---- one phase: amd_run.sh in its own process group, stopped (TERM, then KILL) at the deadline
STOPPED=0 FAIL=0 PHASES_DONE=
rm -f "$P/.phase" "$P/.phases"
phase() {  # phase NAME AMD_RUN_ARGS...
  local name=$1 pid rc
  shift
  echo "$name" > "$P/.phase"
  if [ "$(date +%s)" -ge "$DEADLINE" ]; then log "$name: not started (budget spent)"; STOPPED=1; return 1; fi
  local -a a=(--work "$WORK" --run-hours "$RUN_HOURS")
  [ -n "$ARCH" ] && a+=(--arch "$ARCH")
  [ -n "$INSTALL_ROCM" ] && a+=(--install-rocm "$INSTALL_ROCM")
  [ "$WITH_CPU" = 1 ] || a+=(--no-cpu)
  if [ -n "$CUDA_HASHES" ]; then a+=(--cuda-hashes "$CUDA_HASHES" --redo cross_dp); else a+=(--no-cross); fi
  local shown=$* c= x prev=
  for x in "$@"; do [ "$prev" = --cases ] && c=$x; prev=$x; done
  [ -n "$c" ] && shown="${shown/"$c"/$(cut -d, -f1-3 <<< "$c"),... ($(tr , '\n' <<< "$c" | grep -c .) checks)}"
  log "$name: amd_run.sh $shown (budget left $(((DEADLINE - $(date +%s)) / 60)) min)"
  progress
  set -m  # job control: amd_run.sh gets a process group of its own (pgid = its pid), which the deadline stops whole
  bash "$REPO/tools/amd/amd_run.sh" "${a[@]}" "$@" < /dev/null &
  pid=$!
  set +m
  while kill -0 "$pid" 2> /dev/null; do
    if [ "$(date +%s)" -ge "$DEADLINE" ]; then
      log "$name: budget spent, stopping it (its finished checks are kept)"
      kill -TERM -- "-$pid" 2> /dev/null
      for _ in 1 2 3 4 5 6 7 8 9 10 11 12; do kill -0 -- "-$pid" 2> /dev/null || break; sleep 5; done
      kill -KILL -- "-$pid" 2> /dev/null
      STOPPED=1
      break
    fi
    sleep 20
  done
  wait "$pid" 2> /dev/null
  rc=$?
  cp "$WORK/res/summary.txt" "$P/phase_$name.txt" 2> /dev/null
  [ "$STOPPED" = 1 ] && rc=124
  log "$name: exit $rc"
  PHASES_DONE+="${PHASES_DONE:+, }$name (exit $rc)"
  echo "$PHASES_DONE" > "$P/.phases"
  [ "$rc" = 0 ] || FAIL=1
  progress
  return "$rc"
}
csv() { tr ' ' '\n' <<< "$*" | grep . | paste -sd,; }

# ---- 1 smoke: builds, ctest, proofs and the subset
phase smoke --flavours dp,id --cases "$(csv "$SMOKE_DP $SMOKE_ID")"
smoke_rc=$?
if [ "$smoke_rc" != 0 ] && ! [ -x "$WORK/b-hip-dp/cppwrf" ] && ! [ -x "$WORK/b-hip-id/cppwrf" ]; then
  progress "HIP PROOF STOPPED: no HIP build (res/steps/build_*.txt, res/build_*.log)"
  log "no HIP build: stopping"
  exit 1
fi
FLAVS=
for fl in dp id; do
  smoke=$([ $fl = dp ] && echo "$SMOKE_DP" || echo "$SMOKE_ID")
  np=$(grep -cxF -f <(pass_of $fl; echo '#none#') <(tr ' ' '\n' <<< "$smoke" | grep .))
  nt=$(tr ' ' '\n' <<< "$smoke" | grep -c .)
  if [ $((2 * np)) -ge "$nt" ] || [ "$KEEP_GOING" = 1 ]; then FLAVS+=" $fl"
  else log "$fl: $np of $nt smoke checks passed: not run further (triage first; --keep-going runs it anyway)"; fi
done
if [ "$SMOKE_ONLY" = 1 ] || [ -z "$FLAVS" ] || [ "$STOPPED" = 1 ]; then
  :
else
  # ---- 2 the data of every check (one data step for the phases after it) and ctest with the WRF runs
  first=$(for fl in $FLAVS; do todo_of "$fl" fast; done | head -1)
  if [ -n "$first" ]; then
    phase data --flavours dp,id --data-all --cases "$first"
  fi
  # ---- 3-6 the rest, the quick checks of both flavours before the slow ones
  for kind in fast slow; do
    for fl in $FLAVS; do
      [ "$STOPPED" = 1 ] && break 2
      todo=$(todo_of "$fl" "$kind")
      [ -n "$todo" ] || { log "$fl-$kind: nothing left"; continue; }
      phase "$fl-$kind" --flavours dp,id --data-all --cases "$(csv "$todo")"
    done
  done
fi

# ---- pack the results (no build trees, no data, no model outputs)
tar czf "$P/hip_proof_results.tgz" -C "$WORK" --exclude='res/suite_*/old' res proof/progress.txt proof/phase_*.txt \
  proof/run_hip_proof.log 2> /dev/null
if [ "$STOPPED" = 1 ]; then
  progress "HIP PROOF STOPPED (budget of $HOURS h spent): results in $P/hip_proof_results.tgz"
elif [ "$FAIL" = 0 ]; then
  progress "HIP PROOF DONE: every phase passed; results in $P/hip_proof_results.tgz"
else
  progress "HIP PROOF DONE with failures: results in $P/hip_proof_results.tgz"
fi
tail -1 "$P/progress.txt"
log "copy $P/hip_proof_results.tgz off this machine, then delete the machine (a stopped machine is still billed)"
[ "$FAIL" = 0 ] && [ "$STOPPED" = 0 ]
