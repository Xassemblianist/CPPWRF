#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# The dispatches of the week-long reference (tools/longrun/README.md). Prints the command; --run sends it (once; no
# waiting: the wrfref run ids are read with `gh run list -R Xassemblianist/cppwrf-data -w wrfref -L 3`).
#
#   tools/longrun/dispatch.sh kit [--run]                      upload LR-wpskit.tar.gz (KIT, default
#                                                              ~/cppwrf_scratch/longrun1/LR-wpskit.tar.gz) to `wrfref`
#   SRC=<sha> tools/longrun/dispatch.sh a [--run]              stage A: WPS + real.exe (tag lr7a)
#   SRC=<sha> tools/longrun/dispatch.sh b TAG A B PREV [--run] stage B: WRF parts A..B (12 h each, 0..13) resumed
#                                                              from PREV's wrfrst at 12*A h (PREV - for A = 0)
#   SRC=<sha> tools/longrun/dispatch.sh c TAG "TAG1 TAG2 ..." [--run]   stage C: assemble + checks
#   SRC=<sha> tools/longrun/dispatch.sh text a | text b A PREV | text c "TAGS" | text sets   the filled prep / settings
#                                                              (what b and c send; tests/tools/test_longrun.py)
#
# SRC: the full 40-hex commit of CPPWRF whose tools run (this branch's pushed commit), for every stage. Tags: lr7
# followed by 1-12 lower-case letters / digits; a tag the wrfref release already has an asset of is refused (a
# repeated dispatch takes a new tag; when the release's assets cannot be listed, nothing is sent). With --run, SRC must
# be a commit of Xassemblianist/CPPWRF; the prep scripts refuse a checkout that is not SRC. The final data tar is made
# and staged locally (README.md: make_data_tar.py, stage_local_tars.sh), so that it is scanned before any upload.
# (GH: the gh command, tests/tools/test_longrun.py)
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
R=Xassemblianist/cppwrf-data STAGEA=lr7a GH=${GH:-gh}
KIT_SHA=$(sed -nE 's/^KIT_SHA=([0-9a-f]{64})$/\1/p' "$HERE/prep_stage_a.sh")
RUN=0; args=()
for x in "$@"; do [ "$x" = --run ] && RUN=1 || args+=("$x"); done
set -- "${args[@]}"
usage() { sed -n '3,20p' "$0"; exit 2; }
go() {  # go CMD...: print it (the prep text by its size), run it with --run
  local x; for x in "$@"; do
    case $x in prep=*) printf '%s ' "prep=<$(wc -c <<< "${x#prep=}") bytes: tools/longrun/prep_stage_*.sh, filled>" ;;
                *) printf '%q ' "$x" ;; esac
  done; echo
  [ $RUN = 0 ] || "$@"
}
tag_ok() { [[ $1 =~ ^lr7[a-z0-9]{1,12}$ ]] || { echo "tag $1: not lr7 + 1-12 of [a-z0-9]"; exit 2; }; }
src_ok() {
  [[ ${SRC:-} =~ ^[0-9a-f]{40}$ ]] || { echo "SRC=${SRC:-}: not a full commit sha"; exit 2; }
  [ $RUN = 1 ] || return 0
  [ "$($GH api "repos/Xassemblianist/CPPWRF/commits/$SRC" --jq .sha 2>/dev/null)" = "$SRC" ] ||
    { echo "SRC=$SRC: not a commit of Xassemblianist/CPPWRF (or it cannot be checked)"; exit 2; }
}
fresh() {  # fresh TAG: the wrfref release has no asset of TAG yet (fails closed when it cannot be listed)
  [ $RUN = 1 ] || return 0
  local id names
  id=$($GH api "repos/$R/releases/tags/wrfref" --jq .id) && [[ $id =~ ^[0-9]+$ ]] ||
    { echo "the wrfref release cannot be read: nothing sent"; exit 2; }
  names=$($GH api --paginate "repos/$R/releases/$id/assets?per_page=100" --jq '.[].name') ||
    { echo "the wrfref assets cannot be listed: nothing sent"; exit 2; }
  if grep -q "^$1-" <<< "$names"; then echo "wrfref already has assets of $1: use a new tag"; exit 2; fi
}
SETS="time_control.run_seconds=604800 time_control.history_interval_s=10800 time_control.restart_interval=720"
SETS="$SETS time_control.end_day=19 time_control.end_hour=00 run.steps=0 run.segment=43200"
prep_a() { sed -e "s/@SRC@/$SRC/" "$HERE/prep_stage_a.sh"; }
prep_b() { sed -e "s/@A@/$1/" -e "s/@PREV@/$2/" -e "s/@STAGEA@/$STAGEA/" -e "s/@SRC@/$SRC/" "$HERE/prep_stage_b.sh"; }
prep_c() { sed -e "s/@TAGS@/$1/" -e "s/@STAGEA@/$STAGEA/" -e "s/@SRC@/$SRC/" "$HERE/prep_stage_c.sh"; }
case ${1:-} in
  text)
    src_ok
    case ${2:-} in a) prep_a ;; b) prep_b "$3" "${4/#-/}" ;; c) prep_c "$3" ;; sets) echo "$SETS" ;; *) usage ;; esac ;;
  kit)
    KIT=${KIT:-$HOME/cppwrf_scratch/longrun1/LR-wpskit.tar.gz}
    [ "$(sha256sum < "$KIT" | cut -d' ' -f1)" = "$KIT_SHA" ] || { echo "the kit's sha256 is not prep_stage_a.sh's"; exit 2; }
    echo "gh release upload wrfref $(basename "$KIT") (sha256 $KIT_SHA) -R $R"
    [ $RUN = 0 ] || $GH release upload wrfref "$KIT" -R $R ;;
  a)
    [ $# = 1 ] || usage; src_ok; fresh $STAGEA
    go $GH workflow run wrfref.yml -R $R -f tag=$STAGEA -f flavors="r8 r4" -f data= -f refs= -f rerun= -f src_ref="$SRC" \
      -f prep="$(prep_a)" ;;
  b)
    [ $# = 5 ] || usage; src_ok
    TAG=$2 A=$3 B=$4 PREV=$5; [ "$PREV" != - ] || PREV=
    tag_ok "$TAG"; [ -z "$PREV" ] || tag_ok "$PREV"
    [[ $A =~ ^[0-9]+$ && $B =~ ^[0-9]+$ ]] && [ "$A" -le "$B" ] && [ "$B" -le 13 ] || { echo "parts $A-$B: not within 0-13"; exit 2; }
    if [ "$A" = 0 ]; then [ -z "$PREV" ] || { echo "part 0 has no PREV"; exit 2; }
    else [ -n "$PREV" ] && [ "$PREV" != "$TAG" ] || { echo "part $A needs PREV (another tag)"; exit 2; }; fi
    fresh "$TAG"
    go $GH workflow run wrfref.yml -R $R -f tag="$TAG" -f flavors="r8 r4" -f data= -f rerun= -f src_ref="$SRC" \
      -f prep="$(prep_b "$A" "$PREV")" \
      -f refs="LR7_r8 /w/wrf_runs/in_LR7_r8 r8 $SETS run.parts=$A-$B;LR7_r4 /w/wrf_runs/in_LR7_r4 r4 $SETS run.parts=$A-$B" ;;
  c)
    [ $# = 3 ] || usage; src_ok; tag_ok "$2"
    for t in $3; do tag_ok "$t"; done
    fresh "$2"
    go $GH workflow run wrfref.yml -R $R -f tag="$2" -f flavors=r8 -f data=long72_data.tar -f refs= -f rerun= \
      -f src_ref="$SRC" -f prep="$(prep_c "$3")" ;;
  *) usage ;;
esac
