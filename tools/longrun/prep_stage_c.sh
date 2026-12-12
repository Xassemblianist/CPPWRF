# SPDX-License-Identifier: GPL-3.0-or-later
# LONGRUN stage C (tools/longrun/README.md): the wrfref workflow's `prep` (bash -e in /w/wrf_runs) with no refs lines and
# data=long72_data.tar: the stage B dispatches' parts (TAGS: their wrfref tags, in any order) assembled by
# tools/longrun/assemble.py into base_LR7R8 / base_LR7R4 (the uninterrupted run's directory: stage A's inputs,
# tables and namelist, one wrfout with the 57 frames, the wrfrst files every 12 h). Fails (PREP FAILED) unless every
# part boundary's overlap frame is identical to the resumed part's and run_LR7_r8's first 72 h are identical, frame
# by frame and variable by variable, to the uninterrupted 72 h reference run_P4_72h_r8.
set -euo pipefail
TAGS="@TAGS@" STAGEA=@STAGEA@
U=${LR_URL:-https://github.com/Xassemblianist/cppwrf-data/releases/download/wrfref}  # (LR_*: local tests)
W=${LR_W:-/w/wrf_runs} C=${LR_C:-/w/lrc} S=${LR_SRC:-/w/src}
fetch() {  # fetch TAG DEST MEMBER...
  local tag=$1 dest=$2; shift 2
  mkdir -p "$dest"
  curl -fsSIL --retry 5 -o /dev/null "$U/$tag-refs.tar.part000"
  for i in $(seq -f %03g 0 199); do curl -fsSL --retry 5 "$U/$tag-refs.tar.part$i" 2> /dev/null || break; done |
    tar xf - -C "$dest" "$@"
}
fetch $STAGEA $C/a base_LR7_r8 base_LR7_r4
for t in $TAGS; do fetch $t $C/$t run_LR7_r8 run_LR7_r4; done
REF72=${LR_DATA:-/w/data}/wrf_runs/run_P4_72h_r8/wrfout_d01_2026-10-12_00:00:00
test -f $REF72
st=0
python3 $S/tools/longrun/assemble.py $W/base_LR7R8 $C/a/base_LR7_r8 $(for t in $TAGS; do echo $C/$t/run_LR7_r8; done) \
  --check $REF72 || st=1
python3 $S/tools/longrun/assemble.py $W/base_LR7R4 $C/a/base_LR7_r4 $(for t in $TAGS; do echo $C/$t/run_LR7_r4; done) || st=1
rm -rf $C
du -sh $W/base_LR7R8 $W/base_LR7R4
exit $st
