# SPDX-License-Identifier: GPL-3.0-or-later
# wrfref prep of the output stream references (history windows, auxiliary history streams, their restarts), run in
# /w/wrf_runs with no reference lines. FL (set by a line before this script in the dispatch's prep): r8 or r4. The runs,
# all in base_P03<FL>/ (the resumed ones need the wrfrst files of the first):
#   run_P03B   P4, 12 min: history window 1-7 min every 2 min (adjust_output_times), stream 7 every 150 s in 95-420 s, 8
#              one frame (begin 125 s, no interval), 24 every 2 min (the _m component over the bare 3) to 8 min, 9 an
#              alarm without files; wrfrst every 5 min
#   run_P03BR  resumed at 5 min: the file's alarms (the interval is the time left, no window end)
#   run_P03BO  the same with override_restart_timers = .true.;  run_P03BW: with write_hist_at_0h_rst = .true.
#   run_P03E   N3T20 (three domains, d03's step 20 / 9 s), 3 min: streams 7 (2 frames per file) and 8 (one file) every
#              20 / 10 / 5 s, wrfrst every minute;  run_P03ER: resumed at 1 min
#   run_P03D   A09 (output_diagnostics, stream 3), 12 min: history window 3-9 min, streams 1 and 7 (r8 only)
# Both in one dispatch: "for FL in r4 r8; do (", this script, "); done".
# &cppwrf allow_unverified: read by CPPWRF alone (WRF looks for its own groups).
set -euo pipefail
case $FL in r8) P4=wrf_runs/run_P4_r8 ;; r4) P4=wrf_runs/run_P4_cpu_sp ;; *) echo "FL=$FL"; exit 1 ;; esac
D=${WRFREF_DATA:-/w/data} X=${WRFREF_WRF:-/w/wrf}/wrf_$FL.exe W=${WRFREF_RUNS:-/w/wrf_runs}
R=${WRFREF_SRC:-/w/src}/tools/gcp/wrf_ref_run.py B=$W/base_P03$FL
PREP=${WRFREF_PREPARE_ONLY:+--prepare-only}
[ -n "$PREP" ] || test -x "$X"
rm -rf "$B"
mkdir -p "$B/src_P4" "$B/src_N3" "$B/src_A09"
copies() {  # copies DIR BASE: BASE's inputs and tables, so that the references hold all they need
  for f in "$2"/*; do
    case $(basename "$f") in wrfout*|wrfrst*|auxhist*|rsl.*|*.log|*.exe|steps) ;; *) cp -L "$f" "$1"/ ;; esac
  done
}
copies "$B/src_P4" "$D/$P4"
if [ "$FL" = r4 ]; then  # run_P4_cpu_sp is CPPWRF's own run: it has no RRTMG tables; WRF reads the real*4 build's
  for t in RRTMG_LW_DATA RRTMG_SW_DATA; do rm -f "$B/src_P4/$t"; cp -L "${X%/*}/WRF-4.8.0-r4/run/$t" "$B/src_P4/"; done
fi
copies "$B/src_N3" "$D/wrf_runs/run_N3T20_$FL"
[ "$FL" != r8 ] || copies "$B/src_A09" "$D/wrf_runs/run_A09_r8"
printf '%s\n' '+:h:7:U,V,W,QVAPOR,QCLOUD,XTIME' '+:h:8:T2,PSFC' '-:h:24:C1H' '+:h:24:U,XTIME' > "$B/src_P4/p03_b.txt"
for d in 1 2 3; do printf '%s\n' '+:h:7:U,V,W,PH,MU,QVAPOR,XTIME' '+:h:8:U,V,W,PH,MU,QVAPOR,XTIME' > "$B/src_N3/p03_e$d.txt"; done
echo '+:h:8:QCLOUD' >> "$B/src_N3/p03_e3.txt"
printf '%s\n' '-:h:1:T2' '+:h:1:QCLOUD' '+:h:3:QVAPOR,QCLOUD' '+:h:7:T2,QVAPOR,QCLOUD' > "$B/src_A09/p03_d.txt"
failed() {  # failed NAME: the end of the run's logs, for the job log
  local f
  for f in "$B/run_$1"/wrf.log "$B/run_$1"/rsl.*.0000; do [ ! -f "$f" ] || { echo "== $f"; tail -20 "$f"; }; done
  exit 1
}
leg() { python3 "$R" "$D" "$B" "$X" "$@" run.steps=0 cppwrf.allow_unverified=.true. $PREP || failed "$1"; }
resume() {  # resume NAME FIRST TIME section.key=value ...
  local name=$1 first=$2 at=$3 f
  shift 3
  python3 "$R" "$D" "$B" "$X" "$name" "$B/run_$first" "$@" time_control.restart=.true. run.steps=0 --prepare-only
  # wrf_ref_run.py links the first run's stream files as if they were inputs: WRF would write a file of the same name
  # through the link, over the first run's
  find "$B/run_$name" -type l -lname "*/run_$first/*" -delete
  [ -z "$PREP" ] || return 0
  touch "$B/resumed"
  for f in "$B/run_$first"/wrfrst_d0?_"$at"; do ln -s "../run_$first/${f##*/}" "$B/run_$name/"; done
  (cd "$B/run_$name" && MALLOC_PERTURB_=128 OMP_NUM_THREADS=1 ./wrf.exe > wrf.log 2>&1) || true
  grep -q 'SUCCESS COMPLETE WRF' "$B/run_$name/wrf.log" || failed "$name"
  f=$(find "$B/run_$first" -type f -newer "$B/resumed")
  [ -z "$f" ] || { echo "$name FAILED: it changed $f"; exit 1; }
  echo "$name SUCCESS"
}
T=time_control
leg P03B "$B/src_P4" $T.run_seconds=720 $T.history_interval_s=0 $T.history_interval_m=2 $T.history_begin_m=1 \
  $T.history_end_m=7 $T.frames_per_outfile=2 $T.io_form_auxhist7=2 $T.auxhist7_interval_s=150 $T.auxhist7_begin_s=95 \
  $T.auxhist7_end_s=420 $T.frames_per_auxhist7=2 "$T.auxhist7_outname='seven_d<domain>_<date>'" $T.io_form_auxhist8=2 \
  $T.auxhist8_begin_s=125 $T.io_form_auxhist24=2 $T.auxhist24_interval=3 $T.auxhist24_interval_m=2 $T.auxhist24_end=8 \
  $T.frames_per_auxhist24=2 $T.auxhist9_interval=5 $T.adjust_output_times=.true. $T.restart_interval=5 \
  "$T.iofields_filename='p03_b.txt'"
S5=2026-10-12_00:05:00
resume P03BR P03B $S5 $T.start_minute=5 $T.run_seconds=420 $T.frames_per_outfile=2
resume P03BO P03B $S5 $T.start_minute=5 $T.run_seconds=420 $T.frames_per_outfile=2 $T.override_restart_timers=.true.
resume P03BW P03B $S5 $T.start_minute=5 $T.run_seconds=420 $T.frames_per_outfile=2 $T.write_hist_at_0h_rst=.true.
leg P03E "$B/src_N3" $T.run_seconds=180 $T.history_interval_s=60,60,60 $T.restart_interval=1 $T.io_form_auxhist7=2 \
  $T.auxhist7_interval_s=20,10,5 $T.frames_per_auxhist7=2,2,2 $T.io_form_auxhist8=2 $T.auxhist8_interval_s=20,10,5 \
  $T.frames_per_auxhist8=100,100,100 "$T.iofields_filename='p03_e1.txt','p03_e2.txt','p03_e3.txt'"
resume P03ER P03E 2026-10-12_00:01:00 $T.start_minute=1,1,1 $T.run_seconds=120
if [ "$FL" = r8 ]; then
  leg P03D "$B/src_A09" $T.run_seconds=720 $T.history_interval_s=0 $T.history_interval_m=3 $T.history_begin_m=3 \
    $T.history_end_m=9 $T.io_form_auxhist1=2 $T.auxhist1_interval=2 $T.frames_per_auxhist1=2 $T.io_form_auxhist7=2 \
    $T.auxhist7_interval=3 $T.auxhist7_begin=3 $T.auxhist7_end=9 $T.restart_interval=6 "$T.iofields_filename='p03_d.txt'"
fi
# links relative to the references' own directory, none out of it
rm -f "$B"/run_*/wrf.exe "$B/resumed"
find "$B" -type l | while read -r f; do ln -sfnr "$(readlink -f "$f")" "$f"; done
f=$(find "$B" -type l ! -lname '../*'; find "$B" -xtype l)
[ -z "$f" ] || { echo "links out of $B: $f"; exit 1; }
[ -n "$PREP" ] || (cd "$B" && ls -la run_P03*/ | grep -E 'run_|wrfout|wrfrst|auxhist|seven')
