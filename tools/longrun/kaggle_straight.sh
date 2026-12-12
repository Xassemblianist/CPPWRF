#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Fallback of tools/longrun/README.md: one UNINTERRUPTED WRF run of the week's configuration on a Kaggle CPU kernel
# (12 h session; GitHub's 345 min jobs need the 12 h parts), e.g. the real*4 run's first 48 h (no straight real*4
# reference exists) or a window around a part boundary whose overlap check failed.
#
#   bash kaggle_straight.sh FLAVOR HOURS [OUT]     (FLAVOR r8 | r4; OUT default /kaggle/working/LR7_FLAVOR_HOURSh)
#
# Takes stage A's assets (lr7a-refs.tar: base_LR7_FLAVOR = inputs, tables, namelist, and base_LRKAGGLE = wrf.exe of
# both builds with the Debian 13 libraries it was linked with, glibc 2.41's libm / libmvec included, and
# libmvec_intel.so) from the public wrfref release, and runs wrf.exe through that glibc's ld.so (the kernel's own
# Ubuntu glibc would change the bits), one process, OMP_NUM_THREADS=1, libmvec_intel.so preloaded as on the
# references' runners. Then: tools/longrun/assemble.py OUT_ASM BASE OUT --check <stage C's merged wrfout> (or the
# other way round) compares it with the chained reference frame by frame.
set -euo pipefail
FL=${1:?r8 or r4} H=${2:?hours} OUT=${3:-/kaggle/working/LR7_${1}_${2}h}
U=${LR_URL:-https://github.com/Xassemblianist/cppwrf-data/releases/download/wrfref} STAGEA=${STAGEA:-lr7a}
mkdir -p "$OUT" && cd "$OUT"
for i in $(seq -f %03g 0 199); do curl -fsSL --retry 5 "$U/$STAGEA-refs.tar.part$i" 2> /dev/null || break; done |
  tar xf - base_LR7_$FL base_LRKAGGLE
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
  "$K/wrf_$FL.exe" > wrf.log 2>&1 || true
echo "wall $((SECONDS - t0)) s"
grep -q "SUCCESS COMPLETE WRF" wrf.log && echo "WRF SUCCESS" || { tail -20 wrf.log; exit 1; }
md5sum wrfout_d01_* wrfrst_d01_* > md5.txt
