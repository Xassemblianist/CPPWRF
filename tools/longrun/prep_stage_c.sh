# SPDX-License-Identifier: GPL-3.0-or-later
# LONGRUN stage C (tools/longrun/README.md): the wrfref workflow's `prep` (bash -e in /w/wrf_runs) with no refs lines and
# data=long72_data.tar: the stage B dispatches' parts (TAGS: their wrfref tags, in any order) assembled by
# tools/longrun/assemble.py, which checks the manifests, the chain of wrfrst seeds, the complete schedule of parts,
# frames and wrfrst files, every overlap frame, the restart precision (8 / 4 bytes), real*8's first 72 h (25 frames)
# against the uninterrupted 72 h reference run_P4_72h_r8 and real*4's model fields against real*8's. Only when both
# pass are the results published as base_LR7R8 / base_LR7R4 (the reference directories: stage A's inputs, tables and
# namelist, one wrfout with the 57 frames, the wrfrst files every 12 h); otherwise the prep fails and this dispatch
# uploads no reference (the logs only).
set -euo pipefail
TAGS="@TAGS@" STAGEA=@STAGEA@
U=${LR_URL:-https://github.com/Xassemblianist/cppwrf-data/releases/download/wrfref}  # (LR_*: local tests)
W=${LR_W:-/w/wrf_runs} C=${LR_C:-/w/lrc} S=${LR_SRC:-/w/src}
get() {  # get URL FILE: 200, 404 or another HTTP code / curl failure
  case $1 in
    file://*) [ -e "${1#file://}" ] && cp "${1#file://}" "$2" && echo 200 || echo 404 ;;
    *) curl -sSL --retry 5 -o "$2" -w '%{http_code}' "$1" || echo " curl-failed" ;;
  esac
}
fetch() {  # fetch TAG DEST MEMBER...: members of TAG's refs tar, parts part000.. until the first 404 (else fail)
  local tag=$1 dest=$2 i code; shift 2
  mkdir -p "$dest" "$dest.dl"
  for i in $(seq -f %03g 0 199); do
    code=$(get "$U/$tag-refs.tar.part$i" "$dest.dl/p$i")
    case $code in 200) ;; 404) rm -f "$dest.dl/p$i"; break ;; *) echo "fetch $tag part$i: $code"; exit 1 ;; esac
  done
  [ -s "$dest.dl/p000" ] || { echo "fetch $tag: no refs tar"; exit 1; }
  cat "$dest.dl"/p* | tar xf - -C "$dest" "$@"
  rm -rf "$dest.dl"
}
[ "$(echo $TAGS | wc -w)" -ge 1 ] && [ "$(echo $TAGS | tr ' ' '\n' | sort | uniq -d)" = "" ] || { echo "TAGS: $TAGS"; exit 1; }
fetch $STAGEA $C/a base_LR7_r8 base_LR7_r4
for t in $TAGS; do fetch $t $C/$t run_LR7_r8 run_LR7_r4; done
REF72=${LR_DATA:-/w/data}/wrf_runs/run_P4_72h_r8/wrfout_d01_2026-10-12_00:00:00
test -f $REF72
python3 $S/tools/longrun/assemble.py $C/out/LR7R8 $C/a/base_LR7_r8 $(for t in $TAGS; do echo $C/$t/run_LR7_r8; done) \
  --check $REF72 --check-frames 25 --precision 8
python3 $S/tools/longrun/assemble.py $C/out/LR7R4 $C/a/base_LR7_r4 $(for t in $TAGS; do echo $C/$t/run_LR7_r4; done) \
  --precision 4 --same-vars-as $C/out/LR7R8/wrfout_d01_2026-10-12_00:00:00
mv $C/out/LR7R8 $W/base_LR7R8
mv $C/out/LR7R4 $W/base_LR7R4
rm -rf $C
du -sh $W/base_LR7R8 $W/base_LR7R4
