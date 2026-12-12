# SPDX-License-Identifier: GPL-3.0-or-later
# LONGRUN stage B (tools/longrun/README.md): one dispatch of the chained WRF reference, the wrfref workflow's `prep`
# (bash -e in /w/wrf_runs, Debian 13 container). tools/longrun/dispatch.sh fills A (the first 12 h part of this
# dispatch) and PREV (the wrfref tag of the dispatch that ran part A - 1; empty for A = 0). Makes in_LR7_r8 and
# in_LR7_r4 (not base_*: they stay out of this dispatch's refs tar): stage A's base_LR7_FL (tables, namelist,
# wrfinput, wrfbdy) and, for A > 0, the previous dispatch's wrfrst_d01 at hour 12 * A, from which wrf_ref_run.py's
# run.parts=A-B resumes.
set -euo pipefail
A=@A@ PREV=@PREV@ STAGEA=@STAGEA@
U=${LR_URL:-https://github.com/Xassemblianist/cppwrf-data/releases/download/wrfref}  # (LR_*: local tests)
W=${LR_W:-/w/wrf_runs}
fetch() {  # fetch TAG MEMBER...: members of TAG's refs tar, its parts streamed (part000, part001, ... until a 404)
  local tag=$1; shift
  curl -fsSIL --retry 5 -o /dev/null "$U/$tag-refs.tar.part000"  # (a HEAD request: fails the prep if TAG has no refs tar)
  for i in $(seq -f %03g 0 199); do curl -fsSL --retry 5 "$U/$tag-refs.tar.part$i" 2> /dev/null || break; done |
    tar xf - -C $W "$@"
}
fetch $STAGEA base_LR7_r8 base_LR7_r4
for fl in r8 r4; do rm -rf $W/in_LR7_$fl; mv $W/base_LR7_$fl $W/in_LR7_$fl; done
if [ "$A" -gt 0 ]; then
  [ -n "$PREV" ]
  t=$(date -ud "2026-10-12 00:00 UTC + $((12 * A)) hours" +%Y-%m-%d_%H:%M:%S)
  fetch $PREV run_LR7_r8/wrfrst_d01_$t run_LR7_r4/wrfrst_d01_$t
  for fl in r8 r4; do mv $W/run_LR7_$fl/wrfrst_d01_$t $W/in_LR7_$fl/; rm -rf $W/run_LR7_$fl; done
fi
ls -la $W/in_LR7_r8 $W/in_LR7_r4 | grep -E "wrfinput|wrfbdy|wrfrst|namelist"
