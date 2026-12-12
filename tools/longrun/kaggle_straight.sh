#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Fallback of tools/longrun/README.md: one UNINTERRUPTED WRF run of the week's configuration on a Kaggle CPU kernel
# (12 h session; GitHub's 345 min jobs need the 12 h parts), from the simulation start only (2026-10-12 00 UTC),
# e.g. the real*4 run's first 48 h (no straight real*4 reference exists).
#
#   bash kaggle_straight.sh FLAVOR HOURS [OUT]     (FLAVOR r8 | r4; OUT default /kaggle/working/LR7_FLAVOR_HOURSh)
#
# Takes stage A's assets (lr7a-refs.tar: base_LR7_FLAVOR = inputs, tables, namelist, and base_LRKAGGLE = wrf.exe of
# both builds with the Debian 13 libraries it was linked with, glibc 2.41's libm / libmvec included, and
# libmvec_intel.so) from the public wrfref release, and runs wrf.exe through that glibc's ld.so (the kernel's own
# Ubuntu glibc would change the bits), one process, OMP_NUM_THREADS=1, libmvec_intel.so preloaded as on the
# references' runners. Then: tools/longrun/compare_straight.py OUT/run/wrfout_d01_2026-10-12_00:00:00
# <stage C's base_LR7R4/wrfout_d01_2026-10-12_00:00:00> --frames $((HOURS / 3 + 1)) compares it with the chained
# reference frame by frame.
set -euo pipefail
FL=${1:?r8 or r4} H=${2:?hours} OUT=${3:-/kaggle/working/LR7_${1}_${2}h}
U=${LR_URL:-https://github.com/Xassemblianist/cppwrf-data/releases/download/wrfref} STAGEA=${STAGEA:-lr7a}
mkdir -p "$OUT" && cd "$OUT"
case $H in ''|*[!0-9]*) echo "HOURS=$H"; exit 2 ;; esac
mkdir -p dl
for i in $(seq -f %03g 0 199); do  # parts until the first 404; any other failure stops
  code=$(curl -sSL --retry 5 -o dl/p$i -w '%{http_code}' "$U/$STAGEA-refs.tar.part$i" || echo " curl-failed")
  case $code in 200) ;; 404) rm -f dl/p$i; break ;; *) echo "part$i: $code"; exit 1 ;; esac
done
[ -s dl/p000 ] || { echo "no $STAGEA refs tar"; exit 1; }
n=$(ls dl | wc -l)  # every part but the last is the workflow's 1900 MiB; completeness: contents.json below
for i in $(seq -f %03g 0 $((n - 2))); do [ "$(stat -c %s dl/p$i)" = 1992294400 ] || { echo "part$i short"; exit 1; }; done
cat dl/p* | tar xf - base_LR7_$FL base_LRKAGGLE
python3 - base_LR7_$FL <<'EOF'
import hashlib, json, os, sys
d = sys.argv[1]
want = json.load(open(os.path.join(d, "contents.json")))
have = {f: hashlib.sha256(open(os.path.join(d, f), "rb").read()).hexdigest() for f in os.listdir(d) if f != "contents.json"}
sys.exit(0 if have == want else f"{d} is not as its contents.json")
EOF
rm -rf dl
K=$PWD/base_LRKAGGLE R=$PWD/run
mkdir -p "$R"
cp base_LR7_$FL/* "$R/"
cd "$R"
python3 - "$H" <<'EOF'
import re, sys
nl = open("namelist.input").read()
for k, v in (("run_seconds", str(int(sys.argv[1]) * 3600)), ("restart", ".false."), ("restart_interval", "720")):
    nl = re.sub(rf"^(\s*{k}\s*=).*$", rf"\g<1> {v},", nl, flags=re.M)
open("namelist.input", "w").write(nl)
EOF
grep -E "run_seconds|restart|history_interval_s" namelist.input
lscpu | grep -E "Model name|Flags" | cut -c1-200 > cpu.txt
t0=$SECONDS
OMP_NUM_THREADS=1 MALLOC_PERTURB_=128 "$K/ld-linux-x86-64.so.2" --library-path "$K/lib" --preload "$K/lib/libmvec_intel.so" \
  "$K/wrf_$FL.exe" > wrf.log 2>&1 && rc=0 || rc=$?
echo "wall $((SECONDS - t0)) s, exit status $rc"
[ $rc = 0 ] && grep -q "SUCCESS COMPLETE WRF" wrf.log && echo "WRF SUCCESS" || { tail -20 wrf.log; exit 1; }
md5sum wrfout_d01_* wrfrst_d01_* > md5.txt
