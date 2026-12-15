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
# the parts as stage A's completion inventory lists them (the wrfref workflow uploads it last), size and sha256 each
curl -fsSL --retry 5 -o dl/parts.txt "$U/$STAGEA-refs_parts.txt" || { echo "no completion inventory $STAGEA-refs_parts.txt"; exit 1; }
n=0
while read -r name size sha; do
  i=$(printf %03d $n)
  [ "$name" = "$STAGEA-refs.tar.part$i" ] && [[ $size =~ ^[0-9]+$ && $sha =~ ^[0-9a-f]{64}$ ]] || { echo "inventory line '$name'"; exit 1; }
  curl -fsSL --retry 5 -o dl/p$i "$U/$name" || { echo "part$i: download failed"; exit 1; }
  [ "$(stat -c %s dl/p$i)" = "$size" ] && [ "$(sha256sum < dl/p$i | cut -c1-64)" = "$sha" ] || { echo "part$i: not the inventory's"; exit 1; }
  n=$((n + 1))
done < dl/parts.txt
[ $n -gt 0 ] || { echo "empty inventory"; exit 1; }
cat dl/p[0-9]* | tar xf - base_LR7_$FL base_LRKAGGLE
# both directories exactly as their contents.json (every file below them: base_LRKAGGLE/lib's libraries too, no
# link), and the bundle's wrf.exe and libmvec_intel.so those of stage A's record (stage_a.json) for this flavour
python3 - base_LR7_$FL base_LRKAGGLE "$FL" <<'EOF'
import hashlib, json, os, sys
def sha(p):
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for b in iter(lambda: f.read(1 << 22), b""):
            h.update(b)
    return h.hexdigest()
bad = []
for d in sys.argv[1:3]:
    want = json.load(open(os.path.join(d, "contents.json")))
    have = {}
    for root, _, fs in os.walk(d):
        for f in fs:
            p = os.path.join(root, f)
            r = os.path.relpath(p, d)
            if r != "contents.json":
                have[r] = "link" if os.path.islink(p) or not os.path.isfile(p) else sha(p)
    bad += [f"{d}: {r}" for r in sorted(set(want) | set(have)) if want.get(r) != have.get(r)]
sa = json.load(open(os.path.join(sys.argv[1], "stage_a.json")))
k = sys.argv[2]
for f, key in ((f"wrf_{sys.argv[3]}.exe", "wrf_exe"), ("lib/libmvec_intel.so", "preload")):
    if sha(os.path.join(k, f)) != sa.get(key):
        bad.append(f"{k}/{f}: not stage A's {key}")
if sa.get("flavor") != sys.argv[3]:
    bad.append(f"stage_a.json: flavour {sa.get('flavor')}")
print("\n".join(bad) if bad else "bundle and inputs as stage A recorded them")
sys.exit(1 if bad else 0)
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
{ LC_ALL=C lscpu | grep -E "Model name|Flags" | cut -c1-200; } > cpu.txt || true
t0=$SECONDS
OMP_NUM_THREADS=1 MALLOC_PERTURB_=128 "$K/ld-linux-x86-64.so.2" --library-path "$K/lib" --preload "$K/lib/libmvec_intel.so" \
  "$K/wrf_$FL.exe" > wrf.log 2>&1 && rc=0 || rc=$?
echo "wall $((SECONDS - t0)) s, exit status $rc"
[ $rc = 0 ] && grep -q "SUCCESS COMPLETE WRF" wrf.log && echo "WRF SUCCESS" || { tail -20 wrf.log; exit 1; }
md5sum wrfout_d01_* wrfrst_d01_* > md5.txt
