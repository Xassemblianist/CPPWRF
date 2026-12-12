#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Local data tars into a data release of Xassemblianist/cppwrf-data (e.g. the long runs' long_data.tar,
# long72_data.tar, long72n3_data.tar, gfs72_met.tar, kept until now only outside the releases):
#
#   SCAN_WORDS=user,host,mailname tools/longrun/stage_local_tars.sh SRC_DIR WORK_DIR SCAN_TAR_PY TAR... [--upload]
#
# For each SRC_DIR/TAR: (1) repacked into WORK_DIR/TAR with owner and group root (0/0; members, modes and times as
# they are), (2) scanned by SCAN_TAR_PY (cppwrf-data's upload/scan_tar.py) for /home/ and the SCAN_WORDS: any hit, a
# link outside the tar or an owner other than root stops the script, (3) split into the releases' 512 MiB parts
# TAR.partNNN with their sha256. Without --upload it stops there (WORK_DIR/meta/*.new: the rows it would add).
# --upload: (4) stops if the release (DATA_TAG, default data-v3) already has an asset or a TARS.txt row of a TAR,
# uploads the parts and checks their sizes in one asset listing, (5) inside flock ~/cppwrf_scratch/locks/DATA_TAG.lock:
# downloads the LIVE SHA256SUMS, TARS.txt and INDEX.tsv.gz, adds only these tars' rows, uploads the three, downloads
# them again and checks that every earlier row and every new row is there (the data-release metadata rule).
# CPU / disk: run it through ~/cppwrf_scratch/bin/gate; WORK_DIR needs about twice the tars' size (on /data).
set -euo pipefail
UPLOAD=0; args=()
for x in "$@"; do [ "$x" = --upload ] && UPLOAD=1 || args+=("$x"); done
set -- "${args[@]}"
[ $# -ge 4 ] || { sed -n '3,17p' "$0"; exit 2; }
SRC=$1 WORK=$2 SCAN=$3; shift 3
R=${DATA_REPO:-Xassemblianist/cppwrf-data} TAG=${DATA_TAG:-data-v3}
LOCK=${LOCK_DIR:-$HOME/cppwrf_scratch/locks}/$TAG.lock
PART=536870912
: "${SCAN_WORDS:?set SCAN_WORDS (the user, host and e-mail names to scan for)}"
export SCAN_WORDS
mkdir -p "$WORK/meta" "$WORK/parts"
: > "$WORK/meta/SHA256SUMS.new"; : > "$WORK/meta/TARS.txt.new"; : > "$WORK/meta/INDEX.tsv.new"
for t in "$@"; do
  echo "[stage] $t: repack"
  python3 - "$SRC/$t" "$WORK/$t" <<'EOF'
import sys, tarfile
with tarfile.open(sys.argv[1], "r:") as a, tarfile.open(sys.argv[2], "w:", format=a.format) as b:
    for m in a:
        m.uid = m.gid = 0
        m.uname = m.gname = "root"
        b.addfile(m, a.extractfile(m) if m.isfile() else None)
EOF
  echo "[stage] $t: scan"
  python3 "$SCAN" "$WORK/meta/${t%.tar}.scan.txt" < "$WORK/$t"
  sum=$(tail -1 "$WORK/meta/${t%.tar}.scan.txt")
  echo "  $sum"
  echo "$sum" | grep -qE 'hits_text=0 hits_binary=0 hits_netcdf=0 hits_symlink=0 hits_name=0 unames=root:root$' ||
    { echo "[stage] $t: scan hits or owners (meta/${t%.tar}.scan.txt)"; exit 1; }
  if awk -F'\t' '$1 == "2" && ($4 ~ /^\// || $4 ~ /(^|\/)\.\.(\/|$)/)' "$WORK/meta/${t%.tar}.scan.names" | grep -q .; then
    echo "[stage] $t: links leaving the tar"; exit 1
  fi
  size=$(stat -c %s "$WORK/$t") sha=$(sha256sum "$WORK/$t" | cut -d' ' -f1)
  rm -f "$WORK/parts/$t.part"*
  split -b $PART -d -a 3 "$WORK/$t" "$WORK/parts/$t.part"
  rm "$WORK/$t"
  n=0
  for p in "$WORK/parts/$t.part"*; do
    echo "$(sha256sum "$p" | cut -d' ' -f1)  $(basename "$p")" >> "$WORK/meta/SHA256SUMS.new"; n=$((n + 1))
  done
  echo "$t $size $sha $n" >> "$WORK/meta/TARS.txt.new"
  awk -F'\t' -v t="$t" 'BEGIN {OFS = "\t"} $1 != "5" {print t, $1, $3, $4}' "$WORK/meta/${t%.tar}.scan.names" \
    >> "$WORK/meta/INDEX.tsv.new"
  echo "[stage] $t: $size bytes, $n parts, sha256 $sha"
done
[ $UPLOAD = 1 ] || { echo "[stage] prepared in $WORK (no --upload)"; exit 0; }
names=$(gh release view "$TAG" -R "$R" --json assets --jq '.assets[].name')
for t in "$@"; do
  ! grep -q "^$t\.part" <<< "$names" || { echo "[stage] $TAG already has $t parts"; exit 1; }
done
for p in "$WORK/parts/"*; do
  for try in 1 2 3; do gh release upload "$TAG" "$p" -R "$R" && break; sleep $((60 * try)); done
done
gh release view "$TAG" -R "$R" --json assets --jq '.assets[] | "\(.name) \(.size)"' > "$WORK/meta/assets.txt"
for p in "$WORK/parts/"*; do
  grep -qx "$(basename "$p") $(stat -c %s "$p")" "$WORK/meta/assets.txt" || { echo "[stage] $(basename "$p"): not uploaded"; exit 1; }
done
L=$WORK/meta/live
(
  flock -x 9
  rm -rf "$L"; mkdir -p "$L/old" "$L/check"
  gh release download "$TAG" -R "$R" -p SHA256SUMS -p TARS.txt -p INDEX.tsv.gz -D "$L/old"
  for t in "$@"; do ! grep -q "^$t " "$L/old/TARS.txt" || { echo "[stage] live TARS.txt lists $t"; exit 1; }; done
  mkdir -p "$L/new"
  cat "$L/old/SHA256SUMS" "$WORK/meta/SHA256SUMS.new" > "$L/new/SHA256SUMS"
  cat "$L/old/TARS.txt" "$WORK/meta/TARS.txt.new" > "$L/new/TARS.txt"
  { zcat "$L/old/INDEX.tsv.gz"; cat "$WORK/meta/INDEX.tsv.new"; } | gzip -9 > "$L/new/INDEX.tsv.gz"
  gh release upload "$TAG" "$L/new/SHA256SUMS" "$L/new/TARS.txt" "$L/new/INDEX.tsv.gz" -R "$R" --clobber
  gh release download "$TAG" -R "$R" -p SHA256SUMS -p TARS.txt -p INDEX.tsv.gz -D "$L/check"
  for f in SHA256SUMS TARS.txt; do
    for src in "$L/old/$f" "$WORK/meta/$f.new"; do
      [ -z "$(sort -u "$src" | comm -23 - <(sort -u "$L/check/$f"))" ] || { echo "[stage] $f lost rows of $src"; exit 1; }
    done
  done
  [ -z "$({ zcat "$L/old/INDEX.tsv.gz"; cat "$WORK/meta/INDEX.tsv.new"; } | sort -u | comm -23 - <(zcat "$L/check/INDEX.tsv.gz" | sort -u))" ] ||
    { echo "[stage] INDEX.tsv.gz lost rows"; exit 1; }
  echo "[stage] metadata of $TAG: $(wc -l < "$L/check/TARS.txt") tars, $(wc -l < "$L/check/SHA256SUMS") parts"
) 9> "$LOCK"
rm -rf "$WORK/parts"
echo "[stage] done: $*"
