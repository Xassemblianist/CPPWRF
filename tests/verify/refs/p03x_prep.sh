# SPDX-License-Identifier: GPL-3.0-or-later
# wrfref prep of the last output stream, restart alarm and real*4 clock references, run in /w/wrf_runs with no reference
# lines (flavors r8 r4). Four legs at a time; all in base_P03X<FL>/ (FL r8 or r4):
#   run_P03X   P4, 3 min, dt 60 s: stream 7 with every restart-only field (p03x_fields.txt), each step from 0 s
#   run_P03XB  P03B's run to 5 min;  run_P03XR: resumed there for 9 min, two past the first run's window end (7 min)
#   run_P03XE  P03E's run (N3T20, three domains) to 1 min;  run_P03XW: resumed there with write_hist_at_0h_rst (feedback)
#   run_P03XA  N3's two domains with the adaptive step, one frame per history file (its DT attribute), stream 7 with the
#              restart-only fields of a nest's deferred frames
#   run_P03XI  P4, 6 min: inputout_interval 2 min, wrfrst every 3 min (alarms 52, 53)
#   run_P03XN  P4, 6 min: auxiliary input 8 every 10 min from 60 min (never read), wrfrst every 3 min (alarm 34)
#   run_P03XG  P4, 3 min: gfdda_begin_m = sgfdda_begin_m = 3 without nudging, wrfrst at 3 min (alarms 35, 36)
#   run_P03XV  P4, 70 min: interval_seconds 3600 with a 6 h wrfbdy, wrfrst every 35 min (DTBC, WE_JUST_D01_LBC, 52)
#   run_P03XD  A09's run_P03D in real*4 (r4 only)
#   run_P03XL  P4 from the 72 h inputs, dt 50 s, 33 h, swint_opt, slope_rad, topo_shading, radt 7 (r4 only: past the
#              first day XTIME in REAL is not the rounded double);  run_P03XLR: resumed at 33 h for 20 min
#   run_P03XT  N3 with dt 50 s (d02 50/3 s), 5 h (r4 only);  run_P03XTR: resumed at 5 h for 20 min
#   run_P03XQ  em_quarter_ss (WRF real*4's ideal.exe), 2 min, wrfrst every minute (r4 only);  run_P03XQW: resumed at
#              1 min with write_hist_at_0h_rst (P_HYD of a frame at the restart time without column physics)
# A leg that fails is named at the end, the others are kept.
set -uo pipefail
D=${WRFREF_DATA:-/w/data} W=${WRFREF_RUNS:-/w/wrf_runs} WX=${WRFREF_WRF:-/w/wrf} SRC=${WRFREF_SRC:-/w/src}
R=$SRC/tools/gcp/wrf_ref_run.py PREP=${WRFREF_PREPARE_ONLY:+--prepare-only}
T=time_control U=cppwrf.allow_unverified=.true.
copies() {  # copies DIR BASE FL: BASE's inputs and tables; real*4 takes its own build's radiation tables
  local f t
  mkdir -p "$1"
  for f in "$2"/*; do
    case $(basename "$f") in wrfout*|wrfrst*|auxhist*|rsl.*|*.log|*.exe|steps) ;; *) cp -L "$f" "$1"/ ;; esac
  done
  [ "$3" != r4 ] || for t in RRTM_DATA RRTMG_LW_DATA RRTMG_SW_DATA; do
    rm -f "$1/$t"; cp -L "$WX/WRF-4.8.0-r4/run/$t" "$1/" 2>/dev/null || true
  done
}
leg() {  # leg FL NAME BASE section.key=value ...
  local fl=$1 name=$2 base=$3; shift 3
  python3 "$R" "$D" "$W/base_P03X$fl" "$WX/wrf_$fl.exe" "$name" "$W/base_P03X$fl/$base" "$@" run.steps=0 $PREP
}
resume() {  # resume FL NAME FIRST DATE section.key=value ...
  local fl=$1 name=$2 first=$3 at=$4 B=$W/base_P03X$1 f; shift 4
  python3 "$R" "$D" "$B" "$WX/wrf_$fl.exe" "$name" "$B/run_$first" "$@" $T.restart=.true. run.steps=0 --prepare-only
  find "$B/run_$name" -type l -lname "*/run_$first/*" -delete  # the first run's output, linked as if inputs
  [ -z "$PREP" ] || return 0
  for f in "$B/run_$first"/wrfrst_d0?_"$at"; do ln -s "../run_$first/${f##*/}" "$B/run_$name/"; done
  (cd "$B/run_$name" && MALLOC_PERTURB_=128 OMP_NUM_THREADS=1 ./wrf.exe > wrf.log 2>&1) || true
  if grep -q 'SUCCESS COMPLETE WRF' "$B/run_$name/wrf.log"; then echo "$name $fl SUCCESS"
  else echo "$name $fl FAILED"; tail -20 "$B/run_$name/wrf.log"; fi
}
S=2026-10-12
group() {  # group NAME FL
  local fl=$2
  case $1 in
  X) leg $fl P03X src_P4 $T.run_seconds=180 $T.history_interval_s=60 $T.io_form_auxhist7=2 $T.auxhist7_interval_s=60 \
       $T.frames_per_auxhist7=10 "$T.iofields_filename='p03x_fields.txt'" $T.restart_interval=1 $U ;;
  B) leg $fl P03XB src_P4 $T.run_seconds=300 $T.history_interval_s=0 $T.history_interval_m=2 $T.history_begin_m=1 \
       $T.history_end_m=7 $T.frames_per_outfile=2 $T.restart_interval=5 $U
     resume $fl P03XR P03XB ${S}_00:05:00 $T.start_minute=5 $T.run_seconds=540 ;;
  E) leg $fl P03XE src_N3T $T.run_seconds=60 $T.history_interval_s=60,60,60 $T.restart_interval=1 $T.io_form_auxhist7=2 \
       $T.auxhist7_interval_s=20,10,5 $T.frames_per_auxhist7=2,2,2 $T.io_form_auxhist8=2 $T.auxhist8_interval_s=20,10,5 \
       $T.frames_per_auxhist8=100,100,100 "$T.iofields_filename='p03_e1.txt','p03_e2.txt','p03_e3.txt'" $U
     resume $fl P03XW P03XE ${S}_00:01:00 $T.start_minute=1,1,1 $T.run_seconds=60 $T.write_hist_at_0h_rst=.true. ;;
  A) leg $fl P03XA src_N3 $T.run_seconds=480 $T.history_interval_s=120,60 $T.frames_per_outfile=1,1 $T.restart_interval=4 \
       $T.io_form_auxhist7=2 $T.auxhist7_interval_s=120,60 $T.frames_per_auxhist7=1,1 \
       "$T.iofields_filename='p03x_fields.txt','p03x_fields.txt'" domains.use_adaptive_time_step=.true. \
       domains.step_to_output_time=.true. domains.target_cfl=1.2,1.2 domains.target_hcfl=0.84,0.84 \
       domains.max_step_increase_pct=5,51 domains.starting_time_step=-1,-1 domains.max_time_step=-1,-1 \
       domains.min_time_step=-1,-1 domains.adaptation_domain=1 $U ;;
  I) leg $fl P03XI src_P4 $T.run_seconds=360 $T.history_interval_s=180 $T.inputout_interval=2 $T.restart_interval=3 ;;
  N) leg $fl P03XN src_P4 $T.run_seconds=360 $T.history_interval_s=180 $T.auxinput8_interval=10 $T.auxinput8_begin=60 \
       $T.restart_interval=3 ;;
  G) leg $fl P03XG src_P4 $T.run_seconds=180 $T.history_interval_s=180 fdda.gfdda_begin_m=3 fdda.sgfdda_begin_m=3 \
       $T.restart_interval=3 ;;
  V) leg $fl P03XV src_P4 $T.run_seconds=4200 $T.history_interval_s=2100 $T.interval_seconds=3600 $T.restart_interval=35 ;;
  D) leg $fl P03XD src_A09 $T.run_seconds=720 $T.history_interval_s=0 $T.history_interval_m=3 $T.history_begin_m=3 \
       $T.history_end_m=9 $T.io_form_auxhist1=2 $T.auxhist1_interval=2 $T.frames_per_auxhist1=2 $T.io_form_auxhist7=2 \
       $T.auxhist7_interval=3 $T.auxhist7_begin=3 $T.auxhist7_end=9 $T.restart_interval=6 \
       "$T.iofields_filename='p03_d.txt'" $U ;;
  L) leg $fl P03XL src_P472 $T.run_seconds=118800 $T.history_interval_s=39600 $T.restart_interval=1980 \
       domains.time_step=50 physics.radt=7 physics.swint_opt=1 physics.slope_rad=1 physics.topo_shading=1
     resume $fl P03XLR P03XL 2026-10-13_09:00:00 $T.start_day=13 $T.start_hour=9 $T.run_seconds=1200 \
       $T.history_interval_s=300 $T.override_restart_timers=.true. $T.restart_interval=20 $U ;;
  T) leg $fl P03XT src_N3 $T.run_seconds=18000 $T.history_interval_s=9000,9000 $T.restart_interval=300 domains.time_step=50
     resume $fl P03XTR P03XT ${S}_05:00:00 $T.start_hour=5,5 $T.run_seconds=1200 $T.history_interval_s=300,300 \
       $T.override_restart_timers=.true. $T.restart_interval=20 $U ;;
  Q) [ -n "$PREP" ] || (cd "$W" && BASES=QSS bash "$SRC/tests/verify/refs/fp32par1_prep.sh" > "$W/qss.log" 2>&1) ||
       { echo "P03XQ $fl FAILED (ideal.exe)"; tail -20 "$W/qss.log"; return; }
     [ -n "$PREP" ] || mv "$W/base_QSSR4" "$W/base_P03X$fl/src_QSS"
     [ -d "$W/base_P03X$fl/src_QSS" ] || return
     leg $fl P03XQ src_QSS $T.run_seconds=120 $T.history_interval_s=60 $T.restart_interval=1
     resume $fl P03XQW P03XQ 0001-01-01_00:01:00 $T.start_minute=1 $T.run_seconds=60 $T.write_hist_at_0h_rst=.true. $U ;;
  esac 2>&1 | sed "s/^/$1 $fl: /"
}
for FL in ${P03X_FLAVORS:-r8 r4}; do
  B=$W/base_P03X$FL
  rm -rf "$B"; mkdir -p "$B"
  case $FL in r8) P4=run_P4_r8 ;; r4) P4=run_P4_cpu_sp ;; esac
  copies "$B/src_P4" "$D/wrf_runs/$P4" $FL
  copies "$B/src_N3" "$D/wrf_runs/run_N3h_r8" $FL  # real*4 too: every double read into a float, as N3T20's
  copies "$B/src_N3T" "$D/wrf_runs/run_N3T20_$FL" $FL
  cp "$SRC/tests/verify/refs/p03x_fields.txt" "$B/src_P4/"; cp "$SRC/tests/verify/refs/p03x_fields.txt" "$B/src_N3/"
  for d in 1 2 3; do printf '%s\n' '+:h:7:U,V,W,PH,MU,QVAPOR,XTIME' '+:h:8:U,V,W,PH,MU,QVAPOR,XTIME' > "$B/src_N3T/p03_e$d.txt"; done
  echo '+:h:8:QCLOUD' >> "$B/src_N3T/p03_e3.txt"
  [ $FL = r8 ] || { copies "$B/src_A09" "$D/wrf_runs/run_A09_r8" $FL; copies "$B/src_P472" "$D/wrf_runs/run_P4_72h_r8" $FL
    printf '%s\n' '-:h:1:T2' '+:h:1:QCLOUD' '+:h:3:QVAPOR,QCLOUD' '+:h:7:T2,QVAPOR,QCLOUD' > "$B/src_A09/p03_d.txt"; }
done
# the long legs first
for g in ${P03X_GROUPS:-Lr4 Tr4 Qr4 Vr8 Vr4 Ar8 Ar4 Er8 Er4 Br8 Br4 Xr8 Xr4 Ir8 Ir4 Nr8 Nr4 Gr8 Gr4 Dr4}; do
  while [ "$(jobs -rp | wc -l)" -ge "${P03X_JOBS:-4}" ]; do sleep 2; done
  group "${g%r?}" "${g#?}" &
done
wait
rm -f "$W"/base_P03X*/run_*/wrf.exe
rm -f "$W"/base_P03X*/run_*/*_DBL "$W"/base_P03X*/src_*/*_DBL
find "$W"/base_P03X* -xtype l -delete
find "$W"/base_P03X* -type l | while read -r f; do ln -sfnr "$(readlink -f "$f")" "$f"; done
[ -n "$PREP" ] || (cd "$W" && ls -la base_P03X*/run_P03*/ | grep -E 'run_|wrfout|wrfrst|auxhist|wrfinput')
bad=
[ -n "$PREP" ] || for d in "$W"/base_P03X*/run_*; do grep -q 'SUCCESS COMPLETE WRF' "$d/wrf.log" || bad="$bad ${d##*base_}"; done
[ -z "$bad" ] || { echo "WITHOUT SUCCESS:$bad"; exit 1; }
