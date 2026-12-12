#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# The dispatches of the week-long reference (tools/longrun/README.md). Prints the command; --run sends it (once; no
# waiting: the wrfref / stage run ids are read with `gh run list -R Xassemblianist/cppwrf-data -w wrfref -L 3`).
#
#   tools/longrun/dispatch.sh kit [--run]                      upload LR-wpskit.tar.gz (KIT, default
#                                                              ~/cppwrf_scratch/longrun1/LR-wpskit.tar.gz) to `wrfref`
#   tools/longrun/dispatch.sh a [--run]                        stage A: WPS + real.exe (tag lr7a)
#   tools/longrun/dispatch.sh b TAG A B PREV [--run]           stage B: WRF parts A..B (12 h each, 0..13) resumed
#                                                              from PREV's wrfrst at 12*A h (PREV - for A = 0)
#   tools/longrun/dispatch.sh c TAG "TAG1 TAG2 ..." [--run]    stage C: assemble + checks (data long72_data.tar)
#   tools/longrun/dispatch.sh stage CTAG [--run]               stage.yml: longrun7_data.tar into data-v3
#   tools/longrun/dispatch.sh text b A PREV | text c "TAGS" | text sets   the filled prep script / the refs settings
#                                                              (what b and c send; tests/tools/test_longrun.py)
#
# SRC (the CPPWRF commit whose tools/gcp/wrf_ref_run.py and tools/longrun run: this branch's pushed commit) is
# required for b and c: SRC=<sha> tools/longrun/dispatch.sh b ...
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
R=Xassemblianist/cppwrf-data STAGEA=lr7a
RUN=0; args=()
for x in "$@"; do [ "$x" = --run ] && RUN=1 || args+=("$x"); done
set -- "${args[@]}"
go() {  # go CMD...: print it (the prep text shortened), run it with --run
  local x; for x in "$@"; do case $x in prep=*) printf '%s ' "prep=<$(wc -c <<< "${x#prep=}") bytes: tools/longrun/prep_stage_*.sh, filled>" ;; *) printf '%q ' "$x" ;; esac; done; echo
  [ $RUN = 0 ] || "$@"
}
SETS="time_control.run_seconds=604800 time_control.history_interval_s=10800 time_control.restart_interval=720"
SETS="$SETS time_control.end_day=19 time_control.end_hour=00 run.steps=0 run.segment=43200"
prep_b() { sed -e "s/@A@/$1/" -e "s/@PREV@/$2/" -e "s/@STAGEA@/$STAGEA/" "$HERE/prep_stage_b.sh"; }
prep_c() { sed -e "s/@TAGS@/$1/" -e "s/@STAGEA@/$STAGEA/" "$HERE/prep_stage_c.sh"; }
case ${1:-} in
  text)
    case ${2:-} in b) prep_b "$3" "${4/#-/}" ;; c) prep_c "$3" ;; sets) echo "$SETS" ;; *) exit 2 ;; esac ;;
  kit)
    KIT=${KIT:-$HOME/cppwrf_scratch/longrun1/LR-wpskit.tar.gz}
    go gh release upload wrfref "$KIT" -R $R ;;
  a)
    go gh workflow run wrfref.yml -R $R -f tag=$STAGEA -f flavors="r8 r4" -f data= -f refs= -f rerun= -f src_ref=main \
      -f prep="$(cat "$HERE/prep_stage_a.sh")" ;;
  b)
    [ $# = 5 ] && [ -n "${SRC:-}" ] || { sed -n '5,19p' "$0"; exit 2; }
    TAG=$2 A=$3 B=$4 PREV=$5; [ "$PREV" != - ] || PREV=
    [ "$A" -le "$B" ] && [ "$B" -le 13 ] && { [ "$A" = 0 ] || [ -n "$PREV" ]; } || { echo "bad A B PREV"; exit 2; }
    prep=$(prep_b "$A" "$PREV")
    go gh workflow run wrfref.yml -R $R -f tag="$TAG" -f flavors="r8 r4" -f data= -f rerun= -f src_ref="$SRC" \
      -f prep="$prep" \
      -f refs="LR7_r8 /w/wrf_runs/in_LR7_r8 r8 $SETS run.parts=$A-$B;LR7_r4 /w/wrf_runs/in_LR7_r4 r4 $SETS run.parts=$A-$B" ;;
  c)
    [ $# = 3 ] && [ -n "${SRC:-}" ] || { sed -n '5,19p' "$0"; exit 2; }
    prep=$(prep_c "$3")
    go gh workflow run wrfref.yml -R $R -f tag="$2" -f flavors=r8 -f data=long72_data.tar -f refs= -f rerun= \
      -f src_ref="$SRC" -f prep="$prep" ;;
  stage)
    [ $# = 2 ] || { sed -n '5,19p' "$0"; exit 2; }
    go gh workflow run stage.yml -R $R -f prefixes="$STAGEA,$2" -f tar=longrun7_data.tar -f data_tag=data-v3 \
      -f drop='^(rst|rsm)_|^base_LR7_r[48]$|^base_LRKAGGLE$' \
      -f rename="base_LR7R8=run_LR7_r8 base_LR7R4=run_LR7_r4 base_LRMET=met_LR7" ;;
  *) sed -n '3,19p' "$0"; exit 2 ;;
esac
