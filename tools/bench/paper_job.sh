#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# The Colab side of tools/bench/colab_paper.sh (root, under nohup): the Debian 13 chroot, the data, the GPU side and
# the chroot job of the paper benchmark (tools/bench/PROTOCOL.md). No cloud bucket: the data tars stream from the
# Drive remote cppwrf-drive (folder cppwrf-data) into tar x, a tar not on Drive comes from the public GitHub releases
# Xassemblianist/cppwrf-data (DATA_TAG default data-v1, then DATA_EXTRA_TAGS default data-v3; first release listing a
# tar wins; whole file or 512 MiB parts and .links, each checked against its SHA256SUMS).
#
#   paper_job.sh SET CASES STAMP DATA [PAPER_RUN_OPTION ...]
#
# /content/in: src.tar.gz (git archive), commit.txt, wps.tar.gz (when needed), rclone.conf (only the cppwrf-drive section),
# save_lday (present: PAPER_SAVE_LDAY=1). DATA: the tars, comma-separated, unpacked into /opt/job/data in order.
# Steps: debootstrap trixie into /content/deb13 with build-essential, cmake, gfortran, NetCDF, python3-netcdf4 and
# numpy (once per session, as tools/colab/remote_chroot_job.sh); /opt/job = src/, data/, commit.txt, wps.tar.gz;
# tools/bench/paper_gpu.sh STAMP on the runtime; tools/bench/paper_body.sh in the chroot. At the end (also when a
# step fails): /content/paper_job/paper.tar.gz (the benchmark's results) and results.tar.gz (this job's logs), both
# also copied to Drive (cppwrf-drive:cppwrf-g4results/paper_STAMP/), the job's drive/ tars (paper_lday_data.tar) to
# cppwrf-drive:cppwrf-data, rclone.conf deleted, then /content/paper_job/done. Progress: /content/paper_job/job.log,
# /content/deb13/opt/paper/out/paper.log.
case "${1:-}" in full|gpu) ;; *) sed -n '3,18p' "$0"; exit 2 ;; esac
SET=$1 CASES=$2 STAMP=$3 DATA=$4; shift 4
I=/content/in C=/content/paper_job R=/content/deb13
J=$R/opt/job
DATA_REPO=${DATA_REPO:-Xassemblianist/cppwrf-data}
DATA_TAG=${DATA_TAG:-data-v1}
DATA_EXTRA_TAGS=${DATA_EXTRA_TAGS-data-v3}
DATA_URL_BASE=${DATA_URL_BASE:-https://github.com/$DATA_REPO/releases/download}
GH=$DATA_URL_BASE/$DATA_TAG
rm -rf $C; mkdir -p $C/parts
exec > $C/job.log 2>&1
RC="--config $I/rclone.conf"
pack_res() {
  rm -rf $C/res && mkdir -p $C/res
  cp -f $C/*.log $C/*.txt $C/res/ 2> /dev/null
  tar czf $C/results.tar.gz -C $C/res .
}
finish() {
  [ -f $J/fetch/paper.tar.gz ] && cp $J/fetch/paper.tar.gz $C/
  for f in $J/drive/*; do
    [ -f "$f" ] || continue
    rclone $RC copyto "$f" "cppwrf-drive:cppwrf-data/$(basename "$f")" --drive-chunk-size 256M >> $C/drive.log 2>&1 &&
      echo "DRIVE $(basename "$f") $(stat -c %s "$f")" >> $C/data.txt || echo "DRIVE_FAILED $(basename "$f")" >> $C/setup.txt
  done
  [ -f $C/paper.tar.gz ] && { rclone $RC copyto $C/paper.tar.gz "cppwrf-drive:cppwrf-g4results/paper_$STAMP/paper.tar.gz" >> $C/drive.log 2>&1 ||
    echo "DRIVE_FAILED paper.tar.gz" >> $C/setup.txt; }
  pack_res
  if [ -f $C/results.tar.gz ]; then
    rclone $RC copyto $C/results.tar.gz "cppwrf-drive:cppwrf-g4results/paper_$STAMP/results.tar.gz" >> $C/drive.log 2>&1 || {
      echo "DRIVE_FAILED results.tar.gz" >> $C/setup.txt
      pack_res
    }
  fi
  rm -f $I/rclone.conf
  date > $C/done
}
trap finish EXIT
: > $C/setup.txt; : > $C/data.txt
set -x
export DEBIAN_FRONTEND=noninteractive
command -v rclone > /dev/null && command -v debootstrap > /dev/null ||
  { apt-get -qq update && apt-get -qq install -y debootstrap rclone > /dev/null; } || { echo "SETUP_FAILED apt" >> $C/setup.txt; exit 1; }
mnt() { for d in proc sys dev dev/pts; do mountpoint -q $R/$d || mount --bind /$d $R/$d; done; }
if [ ! -f $R/.ready ]; then  # once per session (a --keep session reuses it)
  for d in dev/pts dev sys proc; do umount $R/$d 2> /dev/null; done
  rm -rf $R
  debootstrap trixie $R http://deb.debian.org/debian > $C/debootstrap.log 2>&1 || { echo "SETUP_FAILED debootstrap" >> $C/setup.txt; exit 1; }
  mnt
  cp /etc/resolv.conf $R/etc/resolv.conf
  chroot $R env -i PATH=/usr/sbin:/usr/bin:/sbin:/bin DEBIAN_FRONTEND=noninteractive bash -c 'apt-get -qq update &&
    apt-get -qq install -y build-essential cmake gfortran libnetcdf-dev libnetcdff-dev python3-netcdf4 python3-numpy > /dev/null' \
    > $C/packages.log 2>&1 || { echo "SETUP_FAILED packages (packages.log)" >> $C/setup.txt; exit 1; }
  touch $R/.ready
fi
mnt
chroot $R dpkg-query -W -f='${Package} ${Version}\n' libc6 gcc-14 gfortran-14 cmake libnetcdf22 python3-numpy \
  python3-netcdf4 > $C/versions.txt 2>&1
dpkg-query -W -f='${Package} ${Version}\n' > $C/host_packages.txt 2>&1  # the runtime's own (the CUDA side)
{ cat /etc/os-release; uname -a; nvidia-smi 2>&1 | head -12; nvcc --version 2>&1 | tail -2; } > $C/host.txt 2>&1
rm -rf $J; mkdir -p $J/src $J/data
tar xzf $I/src.tar.gz -C $J/src || { echo "SRC_FAILED" >> $C/setup.txt; exit 1; }
cp $I/commit.txt $J/
if [ -f $I/wps.tar.gz ]; then cp $I/wps.tar.gz $J/; fi
# the GPU side builds while the data come and the chroot job builds (it waits for /opt/paper/body_started = STAMP)
nohup bash $J/src/tools/bench/paper_gpu.sh $STAMP > /dev/null 2>&1 &
drive_tar() {  # TAR: rclone cat | tar x, three tries
  local t=$1 i
  for i in 1 2 3; do
    rclone $RC cat "cppwrf-drive:cppwrf-data/$t" 2>> $C/fetch_$t.log | tee >(sha256sum | cut -c1-64 > $C/sha_$t) |
      tar xf - -C $J/data 2>> $C/fetch_$t.log && [ "${PIPESTATUS[0]}" = 0 ] && return 0
    sleep 30
  done
  return 1
}
gh_load_sums() {  # merged SHA256SUMS + ASSETS (asset base-url) across DATA_TAG then DATA_EXTRA_TAGS (first release wins)
  [ -s "$C/SHA256SUMS" ] && [ -s "$C/ASSETS" ] && return 0
  local x xu seen=" $DATA_TAG "
  rm -f "$C/SHA256SUMS" "$C/ASSETS"
  curl -sSfL --retry 5 -o "$C/SHA256SUMS.raw" "$GH/SHA256SUMS" || { rm -f "$C/SHA256SUMS.raw"; return 1; }
  awk 'NF == 2 { a = $2; sub(/^\*/, "", a); print tolower($1) "  " a }' "$C/SHA256SUMS.raw" > "$C/SHA256SUMS"
  awk -v u="$GH" '{ print $2, u }' "$C/SHA256SUMS" > "$C/ASSETS"
  rm -f "$C/SHA256SUMS.raw"
  if ! grep -qE '  LAYOUT$' "$C/SHA256SUMS" && [ -n "$DATA_EXTRA_TAGS" ]; then
    for x in ${DATA_EXTRA_TAGS//,/ }; do
      [ -n "$x" ] || continue
      case $seen in *" $x "*) continue ;; esac
      seen="$seen$x "
      xu=$DATA_URL_BASE/$x
      if curl -sSfL --retry 3 --connect-timeout 30 -o "$C/SHA256SUMS.$x" "$xu/SHA256SUMS" 2> /dev/null; then
        awk 'NR == FNR { f = $1; sub(/\.part[0-9a-zA-Z]+$/, "", f); have[f] = 1; next }
             NF == 2 { a = $2; sub(/^\*/, "", a); f = a; sub(/\.part[0-9a-zA-Z]+$/, "", f);
                       base = f; sub(/\.links$/, "", base);
                       if (!(f in have) && !(f ~ /\.links$/ && (base in have))) print tolower($1) "  " a }' \
          "$C/ASSETS" "$C/SHA256SUMS.$x" > "$C/SHA256SUMS.$x.new"
        awk -v u="$xu" '{ print $2, u }' "$C/SHA256SUMS.$x.new" >> "$C/ASSETS"
        cat "$C/SHA256SUMS.$x.new" >> "$C/SHA256SUMS"
        echo "RELEASE $x $(wc -l < "$C/SHA256SUMS.$x.new") assets" >> "$C/data.txt"
        rm -f "$C/SHA256SUMS.$x" "$C/SHA256SUMS.$x.new"
      else
        echo "RELEASE $x absent" >> "$C/data.txt"
        rm -f "$C/SHA256SUMS.$x"
      fi
    done
  fi
}
gh_parts() {  # SHA256SUMS lines for TAR (or TAR.links): whole file if listed, else .part* pieces in order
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
gh_tar() {  # TAR: whole file or its release parts (SHA256SUMS) downloaded one by one, checked, streamed into tar x
  local t=$1 sleep_s=${GH_RETRY_SLEEP:-20} rc
  gh_load_sums || return 1
  gh_parts "$t" > "$C/parts/$t.lst"
  [ -s "$C/parts/$t.lst" ] || { rm -f "$C/parts/$t.lst"; return 1; }
  ( set -o pipefail
    while read -r sum p; do
      base=$(gh_url "$p")
      ok=0
      for i in 1 2 3 4 5; do
        curl -sSfL --retry 5 -o "$C/parts/$p" "$base/$p" 2>> "$C/fetch_$t.log" &&
          [ "$(sha256sum "$C/parts/$p" | cut -c1-64)" = "$sum" ] && { ok=1; break; }
        echo "retry $p $i" >> "$C/fetch_$t.log"; rm -f "$C/parts/$p"; [ "$i" -lt 5 ] && sleep "$sleep_s"
      done
      [ $ok = 1 ] || { echo "PART_FAILED $p" >> "$C/fetch_$t.log"; rm -f "$C/parts/$p"; exit 1; }
      cat "$C/parts/$p"; rm -f "$C/parts/$p"
    done < "$C/parts/$t.lst" | tee >(sha256sum | cut -c1-64 > "$C/sha_$t") | tar xf - -C "$J/data" ) 2>> "$C/fetch_$t.log"
  rc=$?
  rm -f "$C/parts/$t.lst"
  return $rc
}
for t in ${DATA//,/ }; do
  t0=$SECONDS
  if rclone $RC lsf "cppwrf-drive:cppwrf-data/$t" 2> /dev/null | grep -qx "$t" && drive_tar $t; then src=drive
  elif gh_tar $t; then src=github
  else echo "DATA_FAILED $t" >> $C/setup.txt; continue; fi
  sleep 2  # the digest's process substitution ends after tar
  echo "TAR $t $src $((SECONDS - t0)) s sha256 $(cat $C/sha_$t 2> /dev/null)" >> $C/data.txt
done
if [ -s "$C/SHA256SUMS" ]; then
  for t in ${DATA//,/ }; do
    [ -n "$(gh_parts "$t.links")" ] || continue
    if gh_tar "$t.links"; then echo "LINKS $t.links" >> "$C/data.txt"
    else echo "DATA_FAILED $t.links" >> "$C/setup.txt"; fi
  done
fi
E=; [ -e $I/save_lday ] && E=PAPER_SAVE_LDAY=1
chroot $R env -i PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin HOME=/root $E \
  bash /opt/job/src/tools/bench/paper_body.sh /opt/job "$SET" "$CASES" "$STAMP" "$@" > $C/body.log 2>&1
cp $J/setup.out $C/body_setup.txt 2> /dev/null
cat $J/setup.out >> $C/setup.txt 2> /dev/null
exit 0
