#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# The Colab side of tools/colab/colab_suite.sh and colab_wrfref.sh (root, under nohup; /content/cpu/done marks the
# end): a job in a Debian 13 chroot, so that gcc, gfortran, glibc (libmvec), NetCDF and Python are those of the GCP VMs
# that made the references (the Debian 13 packages of tools/gcp/remote_suite.sh; the runtime's own Ubuntu is not used).
#
#   remote_chroot_job.sh BUCKET DATA ARG...
#
# /content/cpu holds src.tar.gz (git archive), in/ (in/body.sh, the job, and its input files), rclone.conf (the Drive
# remote cppwrf-drive, tools/colab/drive_sync.sh), gcs.tok (a read-only token for the bucket,
# tools/colab/gcs_token.py, renewed by the caller; BUCKET "-": no bucket, no token) and drive_results (a Drive folder
# for the results, or "-"; read and deleted at the start). Per session (cached for the next run of a --keep session):
# the chroot /content/deb13 and the data tars in /content/tars. A tar comes from Drive (cppwrf-drive:cppwrf-data), else
# from the bucket (and is then put on Drive for the next runs), else from the public GitHub release
# Xassemblianist/cppwrf-data (DATA_TAG default data-v1, then DATA_EXTRA_TAGS default data-v3; first release listing a
# tar wins; 512 MiB parts and .links, each checked against its SHA256SUMS). The tars are unpacked into /opt/job/data in DATA's order
# (a later one replaces an earlier one's files), in/ is copied to /opt/job, and `bash /opt/job/body.sh /opt/job ARG...`
# runs in the chroot, as the GCP VMs' jobs in /opt/job. Logs: /content/cpu/job.log, versions.txt (packages, CPU,
# RAM, disk), mem.log (used RAM and the largest processes every minute), data.txt ("TAR name bytes seconds source",
# "DATA_TOTAL seconds" from the first fetch to the last tar unpacked),
# setup.out (not Intel, a missing tar, a failed setup; the job's own setup.out is appended); the job's *.log, *.out
# and *.txt and these in /content/cpu/results.tar.gz; the job's /opt/job/fetch/ (large results) moves to
# /content/cpu/fetch/, the files of /opt/job/drive/ go to the Drive folder (data.txt: "DRIVE name bytes"); with
# drive_results, results.tar.gz and the files of fetch/ also go to that Drive folder (data.txt: "RESULTS name bytes").
# gcs.tok is deleted when the data are in place, rclone.conf at the end.
B=$1 DATA=$2; shift 2
[ "$B" = - ] && B=
CR=$(cd "$(dirname "$0")/.." && pwd)  # /content, or /content/cppwrf_<session> on an attached runtime
C=$CR/cpu R=$CR/deb13 T=$CR/tars
J=$R/opt/job
DATA_REPO=${DATA_REPO:-Xassemblianist/cppwrf-data}
DATA_TAG=${DATA_TAG:-data-v1}
DATA_EXTRA_TAGS=${DATA_EXTRA_TAGS-data-v3}
DATA_URL_BASE=${DATA_URL_BASE:-https://github.com/$DATA_REPO/releases/download}
GH=$DATA_URL_BASE/$DATA_TAG
cd $C || exit 1
exec > $C/job.log 2>&1
rm -rf $C/done $C/data_done $C/results.tar.gz $C/fetch $C/res $C/SHA256SUMS $C/ASSETS
DRES=$(cat $C/drive_results 2> /dev/null); rm -f $C/drive_results
[ "$DRES" = - ] && DRES=
: > $C/setup.out; : > $C/data.txt
finish() {
  rm -f $C/gcs.tok
  df -h / | awk 'NR == 2 {print "disk at the end", $2, "used", $3, "free", $4}' >> $C/versions.txt
  # a streamed runtime whose disk is full: the job's inputs go before its results are packed (only then: a data-only
  # job, such as the merge train's GPU proof, leaves the data for the host side)
  [ "${STREAM:-0}" = 1 ] && [ "$(df -BG --output=avail / | tail -1 | tr -dc 0-9)" -lt 5 ] && rm -rf $J/data
  mkdir -p $C/res
  ( cd $J 2> /dev/null && cp -f ./*.log ./*.out ./*.txt $C/res/ 2> /dev/null )
  cat $C/res/setup.out >> $C/setup.out 2> /dev/null; rm -f $C/res/setup.out
  [ -d $J/fetch ] && mv $J/fetch $C/fetch
  # the results on Drive too (the caller's fallback to tools/colab/colab_api.py download): the large files first, so that their RESULTS
  # lines and drive_results.log are in results.tar.gz; results.tar.gz itself last
  todrive() {
    rclone --config $C/rclone.conf copyto "$1" "cppwrf-drive:$DRES/$(basename "$1")" --drive-chunk-size 256M \
      >> $C/drive_results.log 2>&1 && echo "RESULTS $(basename "$1") $(stat -c %s "$1")" >> $C/data.txt ||
      echo "RESULTS_FAILED $(basename "$1")" >> $C/data.txt
  }
  if [ -n "$DRES" ] && [ -f $C/rclone.conf ]; then
    for f in $C/fetch/*; do [ -f "$f" ] && todrive "$f"; done
  fi
  cp -f $C/*.log $C/*.out $C/*.txt $C/res/ 2> /dev/null
  tar czf $C/results.tar.gz -C $C/res .
  [ -n "$DRES" ] && [ -f $C/rclone.conf ] && todrive $C/results.tar.gz
  rm -f $C/rclone.conf
  date > $C/done
}
trap finish EXIT
set -x
# the CPU: the references are Intel-made; glibc's vector log / log10 (rcpps) differ on AMD unless the build has
# CPPWRF_PORTABLE_LIBMVEC (default ON). CPPWRF_ANY_CPU=1 (colab_suite.sh --any-cpu, colab_mvec.sh) runs on any CPU.
[ "${CPPWRF_ANY_CPU:-0}" = 1 ] || grep -q GenuineIntel /proc/cpuinfo ||
  { echo "NOT_INTEL $(grep -m1 'model name' /proc/cpuinfo)" >> $C/setup.out; exit 1; }
export DEBIAN_FRONTEND=noninteractive
command -v rclone > /dev/null && command -v debootstrap > /dev/null ||
  { apt-get -qq update && apt-get -qq install -y debootstrap rclone > /dev/null; } || { echo "SETUP_FAILED apt" >> $C/setup.out; exit 1; }
mnt() { for d in proc sys dev dev/pts; do mountpoint -q $R/$d || mount --bind /$d $R/$d; done; }
if [ ! -f $R/.ready ]; then  # once per session
  for d in dev/pts dev sys proc; do umount $R/$d 2> /dev/null; done
  rm -rf $R
  debootstrap trixie $R http://deb.debian.org/debian > $C/debootstrap.log 2>&1 || { echo "SETUP_FAILED debootstrap" >> $C/setup.out; exit 1; }
  mnt
  cp /etc/resolv.conf $R/etc/resolv.conf
  chroot $R env -i PATH=/usr/sbin:/usr/bin:/sbin:/bin DEBIAN_FRONTEND=noninteractive bash -c 'apt-get -qq update &&
    apt-get -qq install -y build-essential cmake gfortran libnetcdf-dev libnetcdff-dev python3-netcdf4 python3-numpy > /dev/null' \
    > $C/packages.log 2>&1 || { echo "SETUP_FAILED packages (packages.log)" >> $C/setup.out; exit 1; }
  touch $R/.ready
fi
mnt
chroot $R dpkg-query -W -f='${Package} ${Version}\n' libc6 libgcc-s1 gcc-14 g++-14 gfortran-14 cmake libnetcdf22 libnetcdff7 \
  python3.13 python3-numpy python3-netcdf4 > $C/versions.txt 2>&1
lscpu | grep -E '^(Vendor ID|Model name|Model|Stepping|CPU\(s\)):' >> $C/versions.txt
free -g | awk 'NR == 2 {print "RAM", $2, "GB"}' >> $C/versions.txt
rm -rf $J; mkdir -p $J/src $J/data $T
tar xzf $C/src.tar.gz -C $J/src || { echo "SRC_FAILED" >> $C/setup.out; exit 1; }
cp -r $C/in/. $J/
# the tars: three fetched at a time (Drive, else the bucket), unpacked one by one in the list's order
gcs() {  # an expired token (it lives as long as the workstation's gcloud token, 5 to 60 min): the caller sends a
  local i  # new one every 5 min, so retry for 20 min. No bucket: fails at once
  [ -n "$B" ] || return 1
  for i in $(seq 20); do
    gcloud storage --access-token-file=$C/gcs.tok cp "gs://$B/$1" "$T/$1" > "$C/try_$1.log" 2>&1; local r=$?
    cat "$C/try_$1.log" >> "$C/fetch_$1.log"; [ $r = 0 ] && return 0
    grep -q "HTTPError 401" "$C/try_$1.log" || return 1
    rm -f "$T/$1"; sleep 60
  done
  return 1
}
gh_load_sums() {  # merged SHA256SUMS + ASSETS (asset base-url) across DATA_TAG then DATA_EXTRA_TAGS (first release wins)
  [ -s "$C/SHA256SUMS" ] && [ -s "$C/ASSETS" ] && return 0
  local s=$C/SHA256SUMS.$BASHPID a=$C/ASSETS.$BASHPID x xu seen=" $DATA_TAG "
  curl -sSfL --retry 5 -o "$s.raw" "$GH/SHA256SUMS" 2>> "$C/gh.log" || { rm -f "$s.raw"; return 1; }
  awk 'NF == 2 { f = $2; sub(/^\*/, "", f); print tolower($1) "  " f }' "$s.raw" > "$s"
  awk -v u="$GH" '{ print $2, u }' "$s" > "$a"
  rm -f "$s.raw"
  if ! grep -qE '  LAYOUT$' "$s" && [ -n "$DATA_EXTRA_TAGS" ]; then
    for x in ${DATA_EXTRA_TAGS//,/ }; do
      [ -n "$x" ] || continue
      case $seen in *" $x "*) continue ;; esac
      seen="$seen$x "
      xu=$DATA_URL_BASE/$x
      if curl -sSfL --retry 3 --connect-timeout 30 -o "$s.$x" "$xu/SHA256SUMS" 2>> "$C/gh.log"; then
        awk 'NR == FNR { f = $1; sub(/\.part[0-9a-zA-Z]+$/, "", f); have[f] = 1; next }
             NF == 2 { n = $2; sub(/^\*/, "", n); f = n; sub(/\.part[0-9a-zA-Z]+$/, "", f);
                       base = f; sub(/\.links$/, "", base);
                       if (!(f in have) && !(f ~ /\.links$/ && (base in have))) print tolower($1) "  " n }' \
          "$a" "$s.$x" > "$s.$x.new"
        awk -v u="$xu" '{ print $2, u }' "$s.$x.new" >> "$a"
        cat "$s.$x.new" >> "$s"
        echo "RELEASE $x $(wc -l < "$s.$x.new") assets" >> "$C/gh.log"
        rm -f "$s.$x" "$s.$x.new"
      else
        echo "RELEASE $x absent" >> "$C/gh.log"
        rm -f "$s.$x"
      fi
    done
  fi
  mv -f "$a" "$C/ASSETS" && mv -f "$s" "$C/SHA256SUMS"
}
gh_parts() {  # SHA256SUMS lines for TAR (or TAR.links): the whole file if listed, else its .part* pieces in order
  awk -v t="$1" '
    $2 == t { w = $0; next }
    index($2, t ".part") == 1 && substr($2, length(t) + 6) ~ /^[0-9a-zA-Z]+$/ { p = p $0 "\n" }
    END { if (w) print w; else printf "%s", p }
  ' "$C/SHA256SUMS" 2> /dev/null | LC_ALL=C sort -k2,2
}
gh_url() {  # release base URL of asset $1
  local u
  u=$(awk -v n="$1" '$1 == n { print $2; exit }' "$C/ASSETS" 2> /dev/null)
  echo "${u:-$GH}"
}
gh_has() {  # TAR is in the GitHub releases (their merged SHA256SUMS lists TAR whole or its .part* pieces)
  gh_load_sums || return 1
  [ -n "$(gh_parts "$1")" ]
}
gh_cat() {  # TAR from its GitHub release to stdout: whole or .part* pieces downloaded one by one into $T/parts, checked, concatenated
  local t=$1 sum p i ok base sleep_s=${GH_RETRY_SLEEP:-20}
  mkdir -p "$T/parts"
  gh_parts "$t" | while read -r sum p; do
    base=$(gh_url "$p")
    ok=0
    for i in 1 2 3 4 5; do
      curl -sSfL --retry 5 -o "$T/parts/$p" "$base/$p" 2>> "$C/fetch_$t.log" &&
        [ "$(sha256sum "$T/parts/$p" | cut -c1-64)" = "$sum" ] && { ok=1; break; }
      echo "retry $p $i" >> "$C/fetch_$t.log"; rm -f "$T/parts/$p"; [ "$i" -lt 5 ] && sleep "$sleep_s"
    done
    [ $ok = 1 ] || { echo "PART_FAILED $p" >> "$C/fetch_$t.log"; rm -f "$T/parts/$p"; exit 1; }
    cat "$T/parts/$p"; rm -f "$T/parts/$p"
  done
}
fetch() {
  local t=$1 t0=$SECONDS src=cache
  if [ ! -f "$T/$t.ok" ]; then
    rm -f "$T/$t"
    if rclone --config $C/rclone.conf copyto "cppwrf-drive:cppwrf-data/$t" "$T/$t" > "$C/fetch_$t.log" 2>&1 && [ -s "$T/$t" ]; then src=drive
    elif rm -f "$T/$t"; gcs "$t"; then
      src=bucket  # for the next runs: on Drive too, while the job runs (rclone.conf is deleted after it)
      touch "$T/$t.todrive"
    elif rm -f "$T/$t"; gh_has "$t" && ( set -o pipefail; gh_cat "$t" > "$T/$t" ) && [ -s "$T/$t" ]; then src=github
    else rm -f "$T/$t"; touch "$T/$t.failed"; return; fi
    touch "$T/$t.ok"
  fi
  echo "TAR $t $(stat -c %s "$T/$t") $((SECONDS - t0)) $src" >> $C/data.txt
}
rm -f $T/*.failed
DT0=$SECONDS
# a runtime whose disk cannot hold the tars next to their unpacked files (the full suite needs about 2 x 100 GB; some
# G4 runtimes have 113 GB): each tar streams from Drive straight into tar x, in DATA's order, and is not kept (a tar
# cached by an earlier --keep run is unpacked from its file; one that is not on Drive is fetched, unpacked and deleted)
DISK_GB=$(df -BG --output=size / | tail -1 | tr -dc 0-9)
if [ "${CPPWRF_COLAB_STREAM:-auto}" = 1 ] || { [ "${CPPWRF_COLAB_STREAM:-auto}" = auto ] && [ "$DISK_GB" -lt 200 ]; }; then
  STREAM=1
  echo "STREAM disk ${DISK_GB} GB: tars streamed from Drive, not kept" >> $C/data.txt
  for t in ${DATA//,/ }; do
    t0=$SECONDS
    if [ -f "$T/$t.ok" ]; then
      tar xf "$T/$t" -C $J/data && echo "TAR $t $(stat -c %s "$T/$t") $((SECONDS - t0)) cache" >> $C/data.txt ||
        echo "DATA_FAILED $t (unpack)" >> $C/setup.out
      continue
    fi
    ok=0
    for i in 1 2 3; do
      if rclone --config $C/rclone.conf cat "cppwrf-drive:cppwrf-data/$t" 2>> "$C/fetch_$t.log" | tar xf - -C $J/data &&
         [ "${PIPESTATUS[0]}" = 0 ]; then ok=1; break; fi
      sleep 30
    done
    if [ $ok = 1 ]; then echo "TAR $t 0 $((SECONDS - t0)) stream" >> $C/data.txt; continue; fi
    if gh_has "$t"; then  # the GitHub release's parts streamed into tar x (the bucket's path keeps the tar on disk)
      if ( set -o pipefail; gh_cat "$t" | tar xf - -C $J/data ); then echo "TAR $t 0 $((SECONDS - t0)) github-stream" >> $C/data.txt
      else echo "DATA_FAILED $t (github)" >> $C/setup.out; fi
      continue
    fi
    fetch "$t"  # not on Drive: the bucket (else the GitHub release), then unpack and delete
    if [ -e "$T/$t.ok" ]; then
      tar xf "$T/$t" -C $J/data || echo "DATA_FAILED $t (unpack)" >> $C/setup.out
      [ -e "$T/$t.todrive" ] || rm -f "$T/$t" "$T/$t.ok"
    else echo "DATA_FAILED $t" >> $C/setup.out; fi
  done
else
for t in ${DATA//,/ }; do
  while [ "$(jobs -rp | wc -l)" -ge 3 ]; do sleep 5; done
  fetch "$t" &
done
for t in ${DATA//,/ }; do
  while [ ! -e "$T/$t.ok" ] && [ ! -e "$T/$t.failed" ]; do sleep 5; done
  if [ -e "$T/$t.ok" ]; then tar xf "$T/$t" -C $J/data || echo "DATA_FAILED $t (unpack)" >> $C/setup.out
  else echo "DATA_FAILED $t" >> $C/setup.out; fi
done
fi
wait
if [ -s "$C/SHA256SUMS" ]; then
  for t in ${DATA//,/ }; do
    [ -n "$(gh_parts "$t.links")" ] || continue
    if ( set -o pipefail; gh_cat "$t.links" | tar xf - -C "$J/data" ); then echo "LINKS $t.links" >> "$C/data.txt"
    else echo "DATA_FAILED $t.links" >> "$C/setup.out"; fi
  done
fi
echo "DATA_TOTAL $((SECONDS - DT0)) s for $(echo ${DATA//,/ } | wc -w) tars (fetched and unpacked)" >> $C/data.txt
rm -f $C/gcs.tok
# the tars that did not arrive, for the job (tools/colab/wrfref_body.sh then runs nothing on partial data)
grep '^DATA_FAILED' $C/setup.out > $J/data_failed 2> /dev/null || rm -f $J/data_failed
touch $C/data_done
for f in $T/*.todrive; do  # the tars that came from the bucket, to Drive next to the job
  [ -e "$f" ] || continue
  t=$(basename "$f" .todrive)
  rclone --config $C/rclone.conf copyto "$T/$t" "cppwrf-drive:cppwrf-data/$t" --drive-chunk-size 256M >> "$C/fetch_$t.log" 2>&1 &&
    { rm -f "$f"; echo "DRIVE $t $(stat -c %s "$T/$t")" >> $C/data.txt; } || echo "DRIVE_COPY_FAILED $t" >> "$C/fetch_$t.log"
done > /dev/null 2>&1 &
TODRIVE=$!
df -h / | awk 'NR == 2 {print "disk", $2, "used", $3}' >> $C/versions.txt
# memory every minute (the runtime has no swap: the kernel kills the largest process when RAM runs out)
(set +x; while sleep 60; do echo "$(date +%H:%M) $(free -m | awk 'NR == 2 {print $3 "/" $2 " MB"}')" \
   "$(ps -eo rss,comm --sort=-rss | awk 'NR > 1 && NR < 5 {printf "%s %d MB, ", $2, $1 / 1024}')"; done) > $C/mem.log 2>&1 &
MEM=$!
chroot $R env -i PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin HOME=/root \
  bash /opt/job/body.sh /opt/job "$@" > $C/body.log 2>&1
kill $MEM
wait $TODRIVE
for f in $J/drive/*; do  # the job's tars for the next runs (wrfref_body.sh STAGE)
  [ -f "$f" ] || continue
  if rclone --config $C/rclone.conf copyto "$f" "cppwrf-drive:cppwrf-data/$(basename "$f")" --drive-chunk-size 256M >> $C/drive.log 2>&1
  then echo "DRIVE $(basename "$f") $(stat -c %s "$f")" >> $C/data.txt; else echo "DRIVE_FAILED $(basename "$f") (drive.log)" >> $C/setup.out; fi
done
