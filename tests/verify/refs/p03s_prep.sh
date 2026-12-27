# SPDX-License-Identifier: GPL-3.0-or-later
# wrfref prep of the restart alarm references without output files, run in /w/wrf_runs with no reference lines; FL (set
# by a line before this script in the dispatch's prep): r8 or r4. All in base_P03S<FL>/, P4's inputs, d01's step 60 s:
#   run_P03S    8 min: history every 2 min, stream 9 every 5 min without files, wrfrst every 2 min. No &cppwrf switch:
#               a plain accepted namelist (alarm 10 in every wrfrst file)
#   run_P03SL   resumed at 2 min without stream 9's interval: WRF keeps its 180 s
#   run_P03SO   resumed at 2 min, restart_interval 3 and override_restart_timers: wrfrst at 5 and 8 min (the file's
#               pending ring would give 4 min)
#   run_P03Z    8 min, history window 0-2 min every 3 min, wrfrst every 3 min: at 3 min the interval is the time since
#               the last ring, WRF_ALARM_SECS_TIL_NEXT_RING_01 = 0;  run_P03ZR: resumed there, no window: WRF's own frames
#   run_P03F    8 min, history every 100 s from 60 s, wrfrst every 2 min: 40 s left, no multiple of the step;
#               run_P03FR: resumed at 2 min with an ordinary interval of 2 min
# (wrf_ref_run.py drops history_interval from a namelist: history_interval_m here)
set -euo pipefail
case $FL in r8) P4=wrf_runs/run_P4_r8 ;; r4) P4=wrf_runs/run_P4_cpu_sp ;; *) echo "FL=$FL"; exit 1 ;; esac
D=${WRFREF_DATA:-/w/data} X=${WRFREF_WRF:-/w/wrf}/wrf_$FL.exe W=${WRFREF_RUNS:-/w/wrf_runs}
R=${WRFREF_SRC:-/w/src}/tools/gcp/wrf_ref_run.py B=$W/base_P03S$FL
PREP=${WRFREF_PREPARE_ONLY:+--prepare-only}
rm -rf "$B"
mkdir -p "$B/src_P4"
for f in "$D/$P4"/*; do
  case $(basename "$f") in wrfout*|wrfrst*|auxhist*|rsl.*|*.log|*.exe|steps) ;; *) cp -L "$f" "$B/src_P4/" ;; esac
done
if [ "$FL" = r4 ]; then  # run_P4_cpu_sp is CPPWRF's own run: WRF reads the real*4 build's RRTMG tables
  for t in RRTMG_LW_DATA RRTMG_SW_DATA; do rm -f "$B/src_P4/$t"; cp -L "${X%/*}/WRF-4.8.0-r4/run/$t" "$B/src_P4/"; done
fi
failed() { tail -20 "$B/run_$1/wrf.log" || true; exit 1; }
leg() { python3 "$R" "$D" "$B" "$X" "$@" run.steps=0 $PREP || failed "$1"; }
resume() {  # resume NAME FIRST TIME section.key=value ...
  local name=$1 first=$2 at=$3 f
  shift 3
  python3 "$R" "$D" "$B" "$X" "$name" "$B/run_$first" "$@" time_control.restart=.true. run.steps=0 --prepare-only
  find "$B/run_$name" -type l -lname "*/run_$first/*" -delete  # the first run's output, linked as if inputs
  [ -z "$PREP" ] || return 0
  touch "$B/resumed"
  for f in "$B/run_$first"/wrfrst_d0?_"$at"; do ln -s "../run_$first/${f##*/}" "$B/run_$name/"; done
  (cd "$B/run_$name" && MALLOC_PERTURB_=128 OMP_NUM_THREADS=1 ./wrf.exe > wrf.log 2>&1) || true
  grep -q 'SUCCESS COMPLETE WRF' "$B/run_$name/wrf.log" || failed "$name"
  f=$(find "$B/run_$first" -type f -newer "$B/resumed")
  [ -z "$f" ] || { echo "$name FAILED: it changed $f"; exit 1; }
}
T=time_control
leg P03S "$B/src_P4" $T.run_seconds=480 $T.history_interval_m=2 $T.auxhist9_interval=5 $T.restart_interval=2
resume P03SL P03S 2026-10-12_00:02:00 $T.start_minute=2 $T.run_seconds=360 $T.auxhist9_interval=0
resume P03SO P03S 2026-10-12_00:02:00 $T.start_minute=2 $T.run_seconds=360 $T.restart_interval=3 \
  $T.override_restart_timers=.true. cppwrf.allow_unverified=.true.
leg P03Z "$B/src_P4" $T.run_seconds=480 $T.history_interval_m=3 $T.history_end_m=2 $T.restart_interval=3 \
  cppwrf.allow_unverified=.true.
resume P03ZR P03Z 2026-10-12_00:03:00 $T.start_minute=3 $T.run_seconds=300 $T.history_end_m=0
leg P03F "$B/src_P4" $T.run_seconds=480 $T.history_interval_s=100 $T.history_begin_s=60 \
  $T.restart_interval=2 cppwrf.allow_unverified=.true.
resume P03FR P03F 2026-10-12_00:02:00 $T.start_minute=2 $T.run_seconds=360 $T.history_interval_m=2 \
  $T.history_interval_s=0 $T.history_begin_s=0
rm -f "$B"/run_*/wrf.exe "$B/resumed"
find "$B" -type l | while read -r f; do ln -sfnr "$(readlink -f "$f")" "$f"; done
f=$(find "$B" -type l ! -lname '../*'; find "$B" -xtype l)
[ -z "$f" ] || { echo "links out of $B: $f"; exit 1; }
