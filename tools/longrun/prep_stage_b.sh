# SPDX-License-Identifier: GPL-3.0-or-later
# LONGRUN stage B (tools/longrun/README.md): one dispatch of the chained WRF reference, the wrfref workflow's `prep`
# (bash -e in /w/wrf_runs, Debian 13 container). tools/longrun/dispatch.sh fills A (the first 12 h part of this
# dispatch), PREV (the wrfref tag of the dispatch that ran part A - 1; empty for A = 0) and SRC (the CPPWRF commit).
# Makes in_LR7_r8 and in_LR7_r4 (not base_*: they stay out of this dispatch's refs tar): stage A's base_LR7_FL
# (tables, namelist, wrfinput, wrfbdy, stage_a.json), checked against its contents.json, and, for A > 0, the previous
# dispatch's wrfrst_d01 at hour 12 * A, from which wrf_ref_run.py's run.parts=A-B resumes. PREV is accepted only with
# its longrun_manifest.json (written by wrf_ref_run.py when all its parts succeeded): its parts end at A - 1, its
# tools commit is SRC, its inputs are stage A's files (sha256) and the wrfrst file is the one it wrote (sha256).
# Refuses to start after a failed workflow setup (setup.out), without the libmvec_intel.so preload, when the
# CPPWRF checkout is not SRC or when the workflow is not the gated revision (wrfref-gate: 2). Stage A's stage_a.json
# must name this flavour, SRC, the wrf.exe this job runs and its preload (sha256). Nothing is fetched without the
# tag's completion inventory; in_LR7_r8 / in_LR7_r4 appear together, only when every check passed.
set -euo pipefail
A=@A@ PREV=@PREV@ STAGEA=@STAGEA@ SRC=@SRC@
U=${LR_URL:-https://github.com/Xassemblianist/cppwrf-data/releases/download/wrfref}  # (LR_*: local tests)
W=${LR_W:-/w/wrf_runs} S=${LR_SRC:-/w/src} SETUP=${LR_SETUP:-/w/out/setup.out} CI=${LR_CI:-/w/ci} WRF=${LR_WRF:-/w/wrf}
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
case $A in ''|*[!0-9]*) echo "A=$A: not a part number"; exit 1 ;; esac
if [ "$A" = 0 ]; then [ -z "$PREV" ] || { echo "A=0 with PREV=$PREV"; exit 1; }
else [ -n "$PREV" ] || { echo "A=$A without PREV"; exit 1; }; fi
# everything is checked in $W/sa first; in_LR7_r8 and in_LR7_r4 appear only at the end, together (a failure leaves
# neither, so no reference line can start)
rm -rf $W/sa $W/in_LR7_r8 $W/in_LR7_r4
fetch $STAGEA $W/sa base_LR7_r8 base_LR7_r4
for fl in r8 r4; do
  python3 $S/tools/longrun/lrcommon.py verify $W/sa/base_LR7_$fl
  # stage A's record against this job: its flavour, the tools commit, the wrf.exe this job runs and the preload
  python3 - "$W/sa/base_LR7_$fl/stage_a.json" $fl $SRC "$WRF/wrf_$fl.exe" "$LD_PRELOAD" "$S/tools/longrun" <<'EOF'
import json, os, sys
p, fl, src, exe, pre = sys.argv[1:6]
sys.path.insert(0, sys.argv[6])
from lrcommon import sha256
sa = json.load(open(p))
have = {"flavor": fl, "src": src, "wrf_exe": sha256(os.path.realpath(exe)), "preload": sha256(pre)}
bad = [f"{k} {sa.get(k)} (this job: {v})" for k, v in have.items() if sa.get(k) != v]
print(f"STAGE A {fl}: " + ("; ".join(bad) if bad else "flavour, tools commit, wrf.exe and preload those of its record"))
sys.exit(1 if bad else 0)
EOF
done
if [ "$A" -gt 0 ]; then
  t=$(date -ud "2026-10-12 00:00 UTC + $((12 * A)) hours" +%Y-%m-%d_%H:%M:%S)
  fetch $PREV $W/prev run_LR7_r8/wrfrst_d01_$t run_LR7_r8/longrun_manifest.json \
    run_LR7_r4/wrfrst_d01_$t run_LR7_r4/longrun_manifest.json
  for fl in r8 r4; do
    python3 - "$W/prev/run_LR7_$fl" "$W/sa/base_LR7_$fl" "wrfrst_d01_$t" "$A" "$SRC" "$S/tools/longrun" <<'EOF'
import json, os, sys
prev, base, rst, a, src = sys.argv[1], sys.argv[2], sys.argv[3], int(sys.argv[4]), sys.argv[5]
sys.path.insert(0, sys.argv[6])
from lrcommon import input_hashes, sha256
m = json.load(open(os.path.join(prev, "longrun_manifest.json")))
bad = ([] if m["parts"][1] == a - 1 else [f"PREV's parts {m['parts']} do not end at {a - 1}"]) \
    + ([] if m["src"] == src else [f"PREV's tools commit {m['src']} is not {src}"]) \
    + ([] if m["inputs"] == input_hashes(base) else ["PREV's inputs are not stage A's"]) \
    + ([] if m["outputs"].get(rst) == sha256(os.path.join(prev, rst)) else [f"{rst} is not the one PREV wrote"])
print(f"PREV {prev}: " + ("; ".join(bad) if bad else f"parts {m['parts']}, commit, inputs and {rst} verified"))
sys.exit(1 if bad else 0)
EOF
  done
  for fl in r8 r4; do mv $W/prev/run_LR7_$fl/wrfrst_d01_$t $W/sa/base_LR7_$fl/; done
  rm -rf $W/prev
fi
mv $W/sa/base_LR7_r8 $W/in_LR7_r8 && mv $W/sa/base_LR7_r4 $W/in_LR7_r4 || { rm -rf $W/in_LR7_r8 $W/in_LR7_r4; exit 1; }
rmdir $W/sa
ls -la $W/in_LR7_r8 $W/in_LR7_r4 | grep -E "wrfinput|wrfbdy|wrfrst|namelist"
