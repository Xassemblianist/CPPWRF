#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Local data tars into a data release of Xassemblianist/cppwrf-data (e.g. the long runs' long_data.tar,
# long72_data.tar, long72n3_data.tar, gfs72_met.tar, kept until now only outside the releases):
#
#   SCAN_WORDS=user,host,mailname tools/longrun/stage_local_tars.sh SRC_DIR WORK_DIR SCAN_TAR_PY TAR... [--upload]
#
# For each SRC_DIR/TAR: (1) repacked into WORK_DIR/TAR with owner and group root (0/0; members, modes and times as
# they are; the source's PAX records dropped; a member with an absolute or '..' path, a special or sparse file, a hard
# link to no earlier member or a symlink leaving the tar stops the script), (2) scanned by SCAN_TAR_PY (cppwrf-data's upload/scan_tar.py) for /home/ and the SCAN_WORDS: any hit, a
# link outside the tar or an owner other than root stops the script, (3) split into the releases' 512 MiB parts
# TAR.partNNN with their sha256. Without --upload it stops there (WORK_DIR/meta/*.new: the rows it would add).
# WORK_DIR must be new (or empty): only the parts this run made and scanned (WORK_DIR/meta/parts.txt) are uploaded.
# --upload: (4) inside flock ~/cppwrf_scratch/locks/DATA_TAG.lock (DATA_TAG default data-v3), before any upload:
# downloads the LIVE SHA256SUMS, TARS.txt and INDEX.tsv.gz (kept in WORK_DIR/meta/live/old, the restore copy) and
# stops if the release has an asset of a new part, or a metadata row of a new tar or part; (5) uploads the parts
# (3 tries each, else stops) and checks every part's size and sha256 in the release's asset listing; (6) uploads
# the three metadata files (old rows + only these rows), downloads them again and checks they are byte for byte the
# ones uploaded; on a failure in (6) it prints the command that restores the old ones.
# CPU / disk: run it through ~/cppwrf_scratch/bin/gate; WORK_DIR needs about twice the tars' size (on /data).
# (GH: the gh command, LOCK_DIR, DATA_REPO: tests/tools/test_longrun.py)
set -euo pipefail
UPLOAD=0; args=()
for x in "$@"; do [ "$x" = --upload ] && UPLOAD=1 || args+=("$x"); done
set -- "${args[@]}"
[ $# -ge 4 ] || { sed -n '3,20p' "$0"; exit 2; }
SRC=$1 WORK=$2 SCAN=$3; shift 3
R=${DATA_REPO:-Xassemblianist/cppwrf-data} TAG=${DATA_TAG:-data-v3}
LOCK=${LOCK_DIR:-$HOME/cppwrf_scratch/locks}/$TAG.lock
PART=536870912
: "${SCAN_WORDS:?set SCAN_WORDS (the user, host and e-mail names to scan for)}"
export SCAN_WORDS
GH=${GH:-gh}
[ ! -e "$WORK" ] || [ -z "$(ls -A "$WORK")" ] || { echo "[stage] $WORK is not new or empty"; exit 1; }
mkdir -p "$WORK/meta" "$WORK/parts"
: > "$WORK/meta/parts.txt"
: > "$WORK/meta/SHA256SUMS.new"; : > "$WORK/meta/TARS.txt.new"; : > "$WORK/meta/INDEX.tsv.new"
for t in "$@"; do
  echo "[stage] $t: repack"
  python3 - "$SRC/$t" "$WORK/$t" <<'EOF'
import posixpath, sys, tarfile
def safe(n):  # a relative path inside the tar
    return n and not n.startswith("/") and ".." not in n.split("/")
seen = set()
with tarfile.open(sys.argv[1], "r:") as a, tarfile.open(sys.argv[2], "w:", format=a.format) as b:
    for m in a:
        bad = ([] if safe(m.name) else ["path"]) + ([] if m.isfile() or m.isdir() or m.issym() or m.islnk() else ["type"])
        bad += ["sparse"] if m.issparse() else []
        if m.islnk() and (not safe(m.linkname) or m.linkname.rstrip("/") not in seen):
            bad.append(f"hard link to {m.linkname!r} (not an earlier member)")
        if m.issym() and (m.linkname.startswith("/") or not safe(posixpath.normpath(posixpath.join(posixpath.dirname(m.name), m.linkname)))):
            bad.append(f"symlink to {m.linkname!r} (outside the tar)")
        if bad:
            sys.exit(f"[stage] {sys.argv[1]}: member {m.name!r}: {', '.join(bad)}")
        seen.add(m.name.rstrip("/"))
        m.uid = m.gid = 0
        m.uname = m.gname = "root"
        m.pax_headers = {}  # no source PAX records (owner names, xattrs, comments): tarfile writes only what it needs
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
  split -b $PART -d -a 3 "$WORK/$t" "$WORK/parts/$t.part"
  rm "$WORK/$t"
  n=0
  for p in "$WORK/parts/$t.part"*; do
    echo "$(sha256sum "$p" | cut -d' ' -f1)  $(basename "$p")" >> "$WORK/meta/SHA256SUMS.new"; n=$((n + 1))
    echo "$(basename "$p")" >> "$WORK/meta/parts.txt"
  done
  echo "$t $size $sha $n" >> "$WORK/meta/TARS.txt.new"
  awk -F'\t' -v t="$t" 'BEGIN {OFS = "\t"} $1 != "5" {print t, $1, $3, $4}' "$WORK/meta/${t%.tar}.scan.names" \
    >> "$WORK/meta/INDEX.tsv.new"
  echo "[stage] $t: $size bytes, $n parts, sha256 $sha"
done
[ $UPLOAD = 1 ] || { echo "[stage] prepared in $WORK (no --upload)"; exit 0; }
assets() {  # name size sha256 of every asset of the release
  local id; id=$($GH api "repos/$R/releases/tags/$TAG" --jq .id)
  $GH api --paginate "repos/$R/releases/$id/assets?per_page=100" --jq '.[] | "\(.name) \(.size) \(.digest)"'
}
L=$WORK/meta/live
(
  flock -x 9
  rm -rf "$L"; mkdir -p "$L/old" "$L/new" "$L/check"
  $GH release download "$TAG" -R "$R" -p SHA256SUMS -p TARS.txt -p INDEX.tsv.gz -D "$L/old"
  assets > "$WORK/meta/assets_before.txt"
  bad=$(
    awk 'NR == FNR {new[$1]; next} $1 in new {print "asset " $1}' "$WORK/meta/parts.txt" "$WORK/meta/assets_before.txt"
    awk 'NR == FNR {new[$1]; next} $1 in new {print "TARS.txt " $1}' "$WORK/meta/TARS.txt.new" "$L/old/TARS.txt"
    awk 'NR == FNR {new[$2]; next} $2 in new {print "SHA256SUMS " $2}' "$WORK/meta/SHA256SUMS.new" "$L/old/SHA256SUMS"
    cut -f1 "$WORK/meta/TARS.txt.new" | cut -d' ' -f1 | sort -u > "$L/newtars"
    zcat "$L/old/INDEX.tsv.gz" | cut -f1 | sort -u | comm -12 - "$L/newtars" | sed 's/^/INDEX.tsv.gz /')
  [ -z "$bad" ] || { echo "[stage] $TAG already has: $(echo $bad | head -c 400)"; exit 1; }
  dup=$(  # a key twice among the new rows (e.g. the same tar named twice; the old rows' keys are checked above)
    awk '{print "TARS.txt " $1}' "$WORK/meta/TARS.txt.new" | sort | uniq -d
    awk '{print "SHA256SUMS " $2}' "$WORK/meta/SHA256SUMS.new" | sort | uniq -d
    cut -f1,3 "$WORK/meta/INDEX.tsv.new" | sort | uniq -d | sed 's/^/INDEX.tsv.gz /')
  [ -z "$dup" ] || { echo "[stage] duplicate keys: $(echo $dup | head -c 400)"; exit 1; }
  while read -r p; do
    ok=0
    for try in 1 2 3; do $GH release upload "$TAG" "$WORK/parts/$p" -R "$R" && { ok=1; break; }; sleep $((${STAGE_RETRY_SLEEP:-60} * try)); done
    [ $ok = 1 ] || { echo "[stage] $p: upload failed 3 times (uploaded parts stay; no metadata changed)"; exit 1; }
  done < "$WORK/meta/parts.txt"
  assets > "$WORK/meta/assets.txt"
  while read -r p; do
    want="$p $(stat -c %s "$WORK/parts/$p") sha256:$(grep "  $p\$" "$WORK/meta/SHA256SUMS.new" | cut -d' ' -f1)"
    grep -qxF "$want" "$WORK/meta/assets.txt" || { echo "[stage] $p: not in $TAG with its size and sha256"; exit 1; }
  done < "$WORK/meta/parts.txt"
  cat "$L/old/SHA256SUMS" "$WORK/meta/SHA256SUMS.new" > "$L/new/SHA256SUMS"
  cat "$L/old/TARS.txt" "$WORK/meta/TARS.txt.new" > "$L/new/TARS.txt"
  { zcat "$L/old/INDEX.tsv.gz"; cat "$WORK/meta/INDEX.tsv.new"; } | gzip -9n > "$L/new/INDEX.tsv.gz"
  restore="$GH release upload $TAG $L/old/SHA256SUMS $L/old/TARS.txt $L/old/INDEX.tsv.gz -R $R --clobber"
  $GH release upload "$TAG" "$L/new/SHA256SUMS" "$L/new/TARS.txt" "$L/new/INDEX.tsv.gz" -R "$R" --clobber ||
    { echo "[stage] metadata upload failed; to restore the old metadata (under the lock): $restore"; exit 1; }
  $GH release download "$TAG" -R "$R" -p SHA256SUMS -p TARS.txt -p INDEX.tsv.gz -D "$L/check" ||
    { echo "[stage] the uploaded metadata cannot be downloaded to check; to restore the old one: $restore"; exit 1; }
  for f in SHA256SUMS TARS.txt INDEX.tsv.gz; do
    cmp -s "$L/new/$f" "$L/check/$f" ||
      { echo "[stage] live $f is not the one uploaded (another writer?); old copy: $restore"; exit 1; }
  done
  echo "[stage] metadata of $TAG: $(wc -l < "$L/check/TARS.txt") tars, $(wc -l < "$L/check/SHA256SUMS") parts"
) 9> "$LOCK"
rm -rf "$WORK/parts"
echo "[stage] done: $*"
