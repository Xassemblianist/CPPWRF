# SPDX-License-Identifier: GPL-3.0-or-later
# wrfref prep of the alarms that ring without a file (flavors r8 r4), run in /w/wrf_runs with no reference lines. The
# functions are p03x_prep.sh's; all in base_P03Y<FL>/ (FL r8 or r4), P4's inputs, dt 60 s:
#   run_P03YA  6 min: auxinput8_interval and auxinput11_interval 2 min, io_form 0 (nothing read), wrfrst every 3 min
#   run_P03YAR resumed at 3 min for 6 min without those settings (the restart file's finite alarms 34 and 37)
#   run_P03YG  3 min: gfdda_begin_m = 1 without nudging, wrfrst at 3 min (alarm 36 has rung)
#   run_P03YH  3 min: auxinput8 every 2 min from a file (wrfinput_d01: the Registry gives stream 8 no field)
#   run_P03YF  the same without the file (wrf.exe is expected to stop; its log is the result)
#   run_P03YI  6 min: inputout_interval 2 min;  run_P03YIR: resumed at 3 min for 6 min with it
#   run_P03YB  8 h, inputout_interval 2 min, wrfrst every 2 h: the boundary alarm past the wrfbdy file's 6 h (r4 only)
#   run_P03YQ  em_quarter_ss, 3 min, inputout_interval_s 40, wrfrst every minute: no specified boundary (r4 only)
set -uo pipefail
missing_auxinput8() {
  ! grep -q 'SUCCESS COMPLETE WRF' "$1" &&
    grep -q 'open_aux_u : error opening no_such_file for reading' "$1"
}
if [ "${1:-}" = --check-yf-log ]; then
  missing_auxinput8 "$2"
  exit $?
fi
SRC=${WRFREF_SRC:-/w/src}
eval "$(sed -n '/^D=/,/^S=/p' "$SRC/tests/verify/refs/p03x_prep.sh" | sed 's/base_P03X/base_P03Y/g')"
group() {  # group NAME FL
  local fl=$2 B=$W/base_P03Y$2
  case $1 in
  A) leg $fl P03YA src_P4 $T.run_seconds=360 $T.history_interval_s=180 $T.auxinput8_interval=2 $T.auxinput11_interval=2 \
       $T.restart_interval=3
     resume $fl P03YAR P03YA ${S}_00:03:00 $T.start_minute=3 $T.run_seconds=360 $T.auxinput8_interval=0 $T.auxinput11_interval=0 ;;
  G) leg $fl P03YG src_P4 $T.run_seconds=180 $T.history_interval_s=180 fdda.gfdda_begin_m=1 $T.restart_interval=3 ;;
  H) leg $fl P03YH src_P4 $T.run_seconds=180 $T.history_interval_s=180 $T.auxinput8_interval=2 $T.io_form_auxinput8=2 \
       "$T.auxinput8_inname='wrfinput_d01'" $T.restart_interval=3 ;;
  F) leg $fl P03YF src_P4 $T.run_seconds=180 $T.history_interval_s=180 $T.auxinput8_interval=2 $T.io_form_auxinput8=2 \
       "$T.auxinput8_inname='no_such_file'" $T.restart_interval=3
     [ -n "$PREP" ] || tail -30 "$B/run_P03YF/wrf.log" ;;
  I) leg $fl P03YI src_P4 $T.run_seconds=360 $T.history_interval_s=180 $T.inputout_interval=2 $T.restart_interval=3
     resume $fl P03YIR P03YI ${S}_00:03:00 $T.start_minute=3 $T.run_seconds=360 ;;
  B) leg $fl P03YB src_P4 $T.run_seconds=28800 $T.history_interval_s=14400 $T.inputout_interval=2 $T.restart_interval=120 ;;
  Q) [ -n "$PREP" ] || (cd "$W" && BASES=QSS bash "$SRC/tests/verify/refs/fp32par1_prep.sh" > "$W/qss.log" 2>&1) ||
       { echo "P03YQ $fl FAILED (ideal.exe)"; tail -20 "$W/qss.log"; return; }
     [ -n "$PREP" ] || mv "$W/base_QSSR4" "$B/src_QSS"
     [ -d "$B/src_QSS" ] || return
     leg $fl P03YQ src_QSS $T.run_seconds=180 $T.history_interval_s=60 $T.inputout_interval_s=40 $T.restart_interval=1 ;;
  esac 2>&1 | sed "s/^/$1 $fl: /"
}
for FL in ${P03Y_FLAVORS:-r8 r4}; do
  B=$W/base_P03Y$FL
  rm -rf "$B"; mkdir -p "$B"
  case $FL in r8) P4=run_P4_r8 ;; r4) P4=run_P4_cpu_sp ;; esac
  copies "$B/src_P4" "$D/wrf_runs/$P4" $FL
done
for g in ${P03Y_GROUPS:-Br4 Qr4 Ar8 Ar4 Ir8 Ir4 Gr8 Gr4 Hr8 Hr4 Fr4}; do  # the long leg first
  while [ "$(jobs -rp | wc -l)" -ge "${P03Y_JOBS:-4}" ]; do sleep 2; done
  group "${g%r?}" "${g#?}" &
done
wait
rm -f "$W"/base_P03Y*/run_*/wrf.exe "$W"/base_P03Y*/run_*/*_DBL "$W"/base_P03Y*/src_*/*_DBL
find "$W"/base_P03Y* -xtype l -delete
find "$W"/base_P03Y* -type l | while read -r f; do ln -sfnr "$(readlink -f "$f")" "$f"; done
[ -n "$PREP" ] || (cd "$W" && ls -la base_P03Y*/run_P03*/ | grep -E 'run_|wrfout|wrfrst|wrfinput')
bad=
[ -n "$PREP" ] || for d in "$W"/base_P03Y*/run_*; do
  case $d in
    *_P03YF)
      if ! missing_auxinput8 "$d/wrf.log"; then
        bad="$bad ${d##*base_} (expected missing auxinput8)"
      fi
      continue ;;
  esac
  grep -q 'SUCCESS COMPLETE WRF' "$d/wrf.log" || bad="$bad ${d##*base_}"
done
[ -z "$bad" ] || { echo "WITHOUT SUCCESS:$bad"; exit 1; }
