# SPDX-License-Identifier: GPL-3.0-or-later
# LONGRUN stage B (tools/longrun/README.md): one dispatch of the chained WRF reference, the wrfref workflow's `prep`
# (bash -e in /w/wrf_runs, Debian 13 container). tools/longrun/dispatch.sh fills A (the first 12 h part of this
# dispatch) and PREV (the wrfref tag of the dispatch that ran part A - 1; empty for A = 0). Makes in_LR7_r8 and
# in_LR7_r4 (not base_*: they stay out of this dispatch's refs tar): stage A's base_LR7_FL (tables, namelist,
# wrfinput, wrfbdy) and, for A > 0, the previous dispatch's wrfrst_d01 at hour 12 * A, from which wrf_ref_run.py's
# run.parts=A-B resumes. PREV is accepted only with its longrun_manifest.json (written by wrf_ref_run.py when all its
# parts succeeded): its parts end at A - 1, its inputs are stage A's files (sha256) and the wrfrst file is the one it
# wrote (sha256).
set -euo pipefail
A=@A@ PREV=@PREV@ STAGEA=@STAGEA@
U=${LR_URL:-https://github.com/Xassemblianist/cppwrf-data/releases/download/wrfref}  # (LR_*: local tests)
W=${LR_W:-/w/wrf_runs}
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
case $A in ''|*[!0-9]*) echo "A=$A: not a part number"; exit 1 ;; esac
if [ "$A" = 0 ]; then [ -z "$PREV" ] || { echo "A=0 with PREV=$PREV"; exit 1; }
else [ -n "$PREV" ] || { echo "A=$A without PREV"; exit 1; }; fi
fetch $STAGEA $W/sa base_LR7_r8 base_LR7_r4
for fl in r8 r4; do rm -rf $W/in_LR7_$fl; mv $W/sa/base_LR7_$fl $W/in_LR7_$fl; done
rmdir $W/sa
if [ "$A" -gt 0 ]; then
  t=$(date -ud "2026-10-12 00:00 UTC + $((12 * A)) hours" +%Y-%m-%d_%H:%M:%S)
  fetch $PREV $W/prev run_LR7_r8/wrfrst_d01_$t run_LR7_r8/longrun_manifest.json \
    run_LR7_r4/wrfrst_d01_$t run_LR7_r4/longrun_manifest.json
  for fl in r8 r4; do
    python3 - "$W/prev/run_LR7_$fl" "$W/in_LR7_$fl" "wrfrst_d01_$t" "$A" <<'EOF'
import hashlib, json, os, re, sys
prev, base, rst, a = sys.argv[1], sys.argv[2], sys.argv[3], int(sys.argv[4])
sha = lambda p: hashlib.sha256(open(p, "rb").read()).hexdigest()
m = json.load(open(os.path.join(prev, "longrun_manifest.json")))
inputs = {f: sha(os.path.join(base, f)) for f in sorted(os.listdir(base))
          if re.match(r"(wrfinput.*|wrfbdy.*|wrflowinp.*|wrffdda.*|namelist\.input)$", f)}
bad = ([] if m["parts"][1] == a - 1 else [f"PREV's parts {m['parts']} do not end at {a - 1}"]) \
    + ([] if m["inputs"] == inputs else ["PREV's inputs are not stage A's"]) \
    + ([] if m["outputs"].get(rst) == sha(os.path.join(prev, rst)) else [f"{rst} is not the one PREV wrote"])
print(f"PREV {prev}: " + ("; ".join(bad) if bad else f"parts {m['parts']}, inputs and {rst} verified"))
sys.exit(1 if bad else 0)
EOF
    mv $W/prev/run_LR7_$fl/wrfrst_d01_$t $W/in_LR7_$fl/
  done
  rm -rf $W/prev
fi
ls -la $W/in_LR7_r8 $W/in_LR7_r4 | grep -E "wrfinput|wrfbdy|wrfrst|namelist"
