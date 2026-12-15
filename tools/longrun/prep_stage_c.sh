# SPDX-License-Identifier: GPL-3.0-or-later
# LONGRUN stage C (tools/longrun/README.md): the wrfref workflow's `prep` (bash -e in /w/wrf_runs) with no refs lines and
# data=long72_data.tar: the stage B dispatches' parts (TAGS: their wrfref tags, in any order) assembled by
# tools/longrun/assemble.py, which checks the manifests (the week's schedule: 604800 s in 14 parts of 43200 s,
# history every 10800 s, wrfrst every 43200 s; tools commit SRC; wrf.exe and commit those of stage A's record; the
# libmvec_intel.so preload), the chain of wrfrst seeds, the parts, frames and wrfrst files, every overlap frame, the
# restart precision (8 / 4 bytes), real*8's first 72 h (25 frames) against the uninterrupted 72 h reference
# run_P4_72h_r8 and real*4's model fields against real*8's. Only when both pass are the results published as
# base_LR7R8 / base_LR7R4 (the reference directories: stage A's inputs, tables, the run's namelist, one wrfout with
# the 57 frames, the wrfrst files every 12 h, contents.json); otherwise the prep fails and this dispatch uploads no
# reference (the logs only). Refuses to start after a failed workflow setup, without the preload or when the CPPWRF
# checkout is not SRC or when the workflow is not the gated revision (wrfref-gate: 2). Nothing is fetched without
# the tag's completion inventory. UPTO (the early check, dispatch.sh e): the same checks on parts 0..UPTO only
# (assemble.py --upto; real*8's frames up to part UPTO's end against the 72 h run), and nothing is published.
set -euo pipefail
TAGS="@TAGS@" STAGEA=@STAGEA@ SRC=@SRC@ UPTO=@UPTO@
U=${LR_URL:-https://github.com/Xassemblianist/cppwrf-data/releases/download/wrfref}  # (LR_*: local tests)
W=${LR_W:-/w/wrf_runs} C=${LR_C:-/w/lrc} S=${LR_SRC:-/w/src} SETUP=${LR_SETUP:-/w/out/setup.out} CI=${LR_CI:-/w/ci}
[ ! -s "$SETUP" ] || { echo "workflow setup failed:"; cat "$SETUP"; exit 1; }
# the workflow revision that runs this prep: the one whose job stops before the references when the prep fails and
# whose assets step publishes nothing after a failure (cppwrf-data tools/LONGRUN; dispatch.sh --ref)
grep -qx '# wrfref-gate: 2' "$CI/.github/workflows/wrfref.yml" ||
  { echo "the wrfref workflow at $CI is not the gated one (wrfref-gate: 2): dispatched without --ref?"; exit 1; }
[ -n "${LD_PRELOAD:-}" ] && [ -f "$LD_PRELOAD" ] || { echo "LD_PRELOAD ${LD_PRELOAD:-unset}: missing"; exit 1; }
python3 $S/tools/longrun/lrcommon.py head $S $SRC
get() {  # get URL FILE: 200, 404 or another HTTP code / curl failure
  case $1 in
    file://*) [ -e "${1#file://}" ] && cp "${1#file://}" "$2" && echo 200 || echo 404 ;;
    *) curl -sSL --retry 5 -o "$2" -w '%{http_code}' "$1" || echo " curl-failed" ;;
  esac
}
fetch() {  # fetch TAG DEST MEMBER...: TAG's refs tar as its completion inventory TAG-refs_parts.txt lists it (the
  # wrfref workflow uploads it after every part: "NAME BYTES SHA256" per part, in order); each part's size and sha256
  # checked before tar -x. No inventory (a dispatch whose upload stopped part-way) or a listed part missing: fail
  local tag=$1 dest=$2 i name size sha code n=0; shift 2
  mkdir -p "$dest" "$dest.dl"
  code=$(get "$U/$tag-refs_parts.txt" "$dest.dl/parts.txt")
  [ "$code" = 200 ] || { echo "fetch $tag: no completion inventory $tag-refs_parts.txt ($code)"; exit 1; }
  while read -r name size sha; do
    i=$(printf %03d $n)
    [ "$name" = "$tag-refs.tar.part$i" ] && [[ $size =~ ^[0-9]+$ && $sha =~ ^[0-9a-f]{64}$ ]] ||
      { echo "fetch $tag: inventory line $((n + 1)) '$name $size $sha' (part$i expected)"; exit 1; }
    code=$(get "$U/$name" "$dest.dl/p$i")
    [ "$code" = 200 ] || { echo "fetch $tag part$i: $code"; exit 1; }
    [ "$(stat -c %s "$dest.dl/p$i")" = "$size" ] && [ "$(sha256sum < "$dest.dl/p$i" | cut -c1-64)" = "$sha" ] ||
      { echo "fetch $tag part$i: not the inventory's size and sha256"; exit 1; }
    n=$((n + 1))
  done < "$dest.dl/parts.txt"
  [ $n -gt 0 ] || { echo "fetch $tag: empty inventory"; exit 1; }
  cat "$dest.dl"/p[0-9]* | tar xf - -C "$dest" "$@"
  rm -rf "$dest.dl"
}
[ "$(echo $TAGS | wc -w)" -ge 1 ] && [ "$(echo $TAGS | tr ' ' '\n' | sort | uniq -d)" = "" ] || { echo "TAGS: $TAGS"; exit 1; }
fetch $STAGEA $C/a base_LR7_r8 base_LR7_r4
for t in $TAGS; do fetch $t $C/$t run_LR7_r8 run_LR7_r4; done
REF72=${LR_DATA:-/w/data}/wrf_runs/run_P4_72h_r8/wrfout_d01_2026-10-12_00:00:00
test -f $REF72
EXPECT="--expect-run 604800 --expect-segment 43200 --expect-history 10800 --expect-restart 43200"
EXPECT="$EXPECT --src $SRC --stage-a --require-preload"
case $UPTO in '') ;; *[!0-9]*) echo "UPTO=$UPTO: not a part number"; exit 1 ;; *) EXPECT="$EXPECT --upto $UPTO" ;; esac
python3 $S/tools/longrun/assemble.py $C/out/LR7R8 $C/a/base_LR7_r8 $(for t in $TAGS; do echo $C/$t/run_LR7_r8; done) \
  $EXPECT --check $REF72 --check-frames 25 --precision 8
python3 $S/tools/longrun/assemble.py $C/out/LR7R4 $C/a/base_LR7_r4 $(for t in $TAGS; do echo $C/$t/run_LR7_r4; done) \
  $EXPECT --precision 4 --same-vars-as $C/out/LR7R8/wrfout_d01_2026-10-12_00:00:00
if [ -n "$UPTO" ]; then  # the early check: nothing to publish (no base_* directory)
  rm -rf $C
  echo "EARLY CHECK OK: parts 0-$UPTO of both precisions (overlaps, wrfrst files, real*8 against the 72 h run)"
  exit 0
fi
# both or neither: the workflow tars every base_* directory there is
mv $C/out/LR7R8 $W/base_LR7R8 && mv $C/out/LR7R4 $W/base_LR7R4 || { rm -rf $W/base_LR7R8 $W/base_LR7R4; exit 1; }
rm -rf $C
du -sh $W/base_LR7R8 $W/base_LR7R4
