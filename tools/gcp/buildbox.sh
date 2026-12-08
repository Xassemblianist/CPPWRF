#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# buildbox: build CPPWRF on an on-demand GCP spot VM instead of the workstation, products copied back.
#
#   buildbox.sh build SRC --out DIR CONFIG... [--arch "75;120"] [--target T]... [--cmake-args "..."] [--keep]
#                     [--vcpus N] [--machine TYPE] [--jobs N] [--with-libs] [--repo DIR]
#   buildbox.sh bake            build the VM image (family cppwrf-buildbox) from Debian 13 (tools/gcp/buildbox_vm.sh setup)
#   buildbox.sh status          slots, buildbox VMs, images, the last log lines
#   buildbox.sh reap            delete every buildbox-* VM (nothing may be building)
#   buildbox.sh install         copy the tool to ~/cppwrf_scratch/buildbox/tool (used by ~/cppwrf_scratch/bin/remote_build)
#
# SRC: a directory (a git worktree: its HEAD plus uncommitted and untracked, not ignored, changes) or a commit-ish of
# the repository (--repo, default ~/CPPWRF). CONFIG: cpu-fp64 cpu-fp32 cuda-dp cuda-id cuda-fast (cuda-* need --arch,
# a CMAKE_CUDA_ARCHITECTURES list such as "75;120"; nvcc 13.1.115). The CPU flags are the CI's (-DCPPWRF_NATIVE=OFF
# -march=skylake), so the binaries run on the workstation and on the CI runners; --cmake-args adds options.
# --target T limits the build (default: all targets). DIR (under /data/cppwrf) receives DIR/<config> for every config:
# the build tree's products only (executables, shared libraries, CMakeCache.txt, CTestTestfile.cmake, generated
# files; no object files and no static libraries unless --with-libs: internet egress is billed per GB), CUDA configs
# also libcudart.so.13 in DIR/<config>/cudart (LD_LIBRARY_PATH for a workstation with an older toolkit); at the
# same absolute paths as on the VM, so ctest works locally; a commit
# SRC also gets its source in DIR/src (git archive, local). The build logs land in DIR/logs.
#
# The VM: a spot c4 / n4 / c3 highcpu machine with about --vcpus (default 88) vCPUs, the cheapest zone first
# (tools/gcp/gcp_pick.py: current spot prices, machine availability, free quota; a zone that was preempted in the
# last 24 h or out of stock in the last 2 h goes to the end of the list; a stockout moves to the next zone), from the
# cppwrf-buildbox image (Debian 13, gcc 14, CMake, Ninja, NetCDF, Open MPI, CUDA 13.1.115), a 60 GB boot disk
# (auto-delete), no other disk. Builds of all configs run at once with ninja -j<vCPUs> -l<vCPUs> and ccache.
# Source: the VM clones the public repository (free ingress); only commits that origin/main lacks travel, as a git
# bundle, with the worktree's patch and untracked files.
#
# Cost guards: the VM deletes itself after 20 idle minutes (systemd timer in the image: no build or transfer
# running; Compute API delete through its service account), has an 8 h maximum run time (then deleted), is spot with
# termination action DELETE (a preemption deletes it), and this script deletes it when the build ends unless --keep
# (then the idle timer deletes it). Every create / delete / preemption is logged to ~/cppwrf_scratch/buildbox/LOG.md.
#
# Concurrency: at most 2 VMs (slots 0 and 1, buildbox-0 / buildbox-1), one build per VM at a time: a caller takes a
# free slot (a flock in ~/cppwrf_scratch/buildbox/state), preferring a slot whose VM is still up (kept with --keep,
# not yet idle-deleted: reused, no boot); a third caller waits until a slot is free.
#
# Other projects (--profile FILE, or BUILDBOX_PROFILE): FILE is a bash file sourced by build that defines
#   PROFILE_NAME, PROFILE_CONFIGS (the config names), PROFILE_REPO (default --repo), PROFILE_REPO_URL (public clone
#   URL), PROFILE_BASE_ARGS (CMake options of every config) and the functions
#   profile_config_args CONFIG ARCH      -> the config's own CMake options (stdout)
#   profile_config_targets CONFIG TARGETS -> the ninja targets of the config (TARGETS: the --target list; empty: all)
#   profile_needs_arch CONFIG            -> status 0 when the config needs --arch
# The job then carries every config's options and targets to the VM; without --profile nothing changes (CPPWRF).
set -uo pipefail
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
# GCP settings (no defaults): BUILDBOX_PROJECT (required by build, bake, status, reap), BUILDBOX_ACCOUNT (optional:
# the gcloud account; unset, gcloud's active account is used).
case ${1:-} in build|bake|status|reap) : "${BUILDBOX_PROJECT:?set BUILDBOX_PROJECT (the GCP project of the build VMs)}" ;; esac
export CLOUDSDK_CORE_PROJECT=${BUILDBOX_PROJECT:-}
[ -n "${BUILDBOX_ACCOUNT:-}" ] && export CLOUDSDK_CORE_ACCOUNT=$BUILDBOX_ACCOUNT
P=$CLOUDSDK_CORE_PROJECT
BBDIR=${BUILDBOX_DIR:-$HOME/cppwrf_scratch/buildbox}
STATE=$BBDIR/state LOG=$BBDIR/LOG.md
FAMILY=cppwrf-buildbox SLOTS=2 IDLE_MIN=20 DISK_GB=60 MAX_RUN=8h
REPO_URL=${BUILDBOX_REPO_URL:-https://github.com/Xassemblianist/CPPWRF}
EGRESS_USD_GB=0.12   # premium tier internet egress (worldwide destinations, first TB)
DISK_USD_GB_MONTH=0.10
mkdir -p "$STATE"
[ -f "$LOG" ] || printf '# buildbox VM log\n\n| time (local) | event | VM | machine | zone | note |\n|---|---|---|---|---|---|\n' > "$LOG"

now() { date +%s; }
say() { echo "[buildbox] $*" >&2; }
logev() { echo "| $(date '+%F %T %z') | $1 | $2 | $3 | $4 | ${5:-} |" >> "$LOG"; }
gssh() { local n=$1 z=$2; shift 2
  gcloud compute ssh "$n" --zone "$z" --quiet --verbosity=error --ssh-flag="-o ServerAliveInterval=20" --ssh-flag="-o ServerAliveCountMax=6" \
    --ssh-flag="-o ConnectTimeout=20" --ssh-flag="-o LogLevel=ERROR" --command "$*" 2> >(grep -v '^Using private SSH key' >&2); }
vm_status() { gcloud compute instances describe "$1" --zone "$2" --format='value(status)' 2> /dev/null; }
hourly() {  # machine zone -> full USD/h: spot vCPU + RAM (gcp_pick.py's price table) + boot disk
  python3 -c '
import sys; sys.path.insert(0, sys.argv[1]); import gcp_pick as g
m, z, d, gm = sys.argv[2], sys.argv[3], float(sys.argv[4]), float(sys.argv[5])
fam, v = m.split("-")[0], int(m.rsplit("-", 1)[1])
p = g.spot_prices().get((g.FAMILIES[fam][3], z.rsplit("-", 1)[0]), {})
print("%.4f" % (v * (p.get("Core", 0) + g.FAMILIES[fam][2] * p.get("Ram", 0)) + d * gm / 730))' "$HERE" "$1" "$2" $DISK_GB $DISK_USD_GB_MONTH
}

delete_vm() {  # name zone machine note
  if gcloud compute instances delete "$1" --zone "$2" --quiet > /dev/null 2>&1; then
    logev delete "$1" "$3" "$2" "${4:-}"; say "deleted $1 ($2)"
  elif [ -z "$(vm_status "$1" "$2")" ]; then
    logev gone "$1" "$3" "$2" "already deleted (idle timer, preemption or run limit) ${4:-}"
  else
    say "WARNING: could not delete $1 ($2)"; logev delete-FAILED "$1" "$3" "$2" "${4:-}"; return 1
  fi
}

candidates() {  # vcpus machine -> "machine zone disktype" lines, cheapest first, recent trouble last
  local need=$1 m=$2 rows bad
  rows=$(python3 "$HERE/gcp_pick.py" --project "$P" --vcpus "$need" --hours 1 --families c4,n4,c3 \
         ${m:+--machine "$m"} --top 20 2> "$STATE/pick.log") || { say "gcp_pick failed: $(tail -1 "$STATE/pick.log")"; return 1; }
  bad=$(awk -v t="$(now)" '($1 == "preempt" && t - $2 < 86400) || ($1 == "stockout" && t - $2 < 7200) {print $3 " " $4}' \
        "$STATE/trouble" 2> /dev/null | sort -u)
  awk -v bad="$bad" 'BEGIN { n = split(bad, b, "\n"); for (i = 1; i <= n; i++) B[b[i]] = 1 }
       { k = $1 " " $2; if (k in B) late = late $1 " " $2 " " $3 "\n"; else print $1, $2, $3 } END { printf "%s", late }' <<< "$rows"
}

create_vm() {  # name vcpus machine -> sets VM_ZONE VM_MACHINE
  local name=$1 cand m z d out
  cand=$(candidates "$2" "$3") || return 1
  while read -r m z d; do
    [ -n "$m" ] || continue
    say "creating $name: $m spot in $z ..."
    out=$(gcloud compute instances create "$name" --zone "$z" --machine-type "$m" --provisioning-model=SPOT \
      --instance-termination-action=DELETE --max-run-duration=$MAX_RUN --image-family=$FAMILY --image-project="$P" \
      --boot-disk-size=${DISK_GB}GB --boot-disk-type="$d" --boot-disk-auto-delete --scopes=cloud-platform \
      --metadata=buildbox-idle-min=$IDLE_MIN --labels=purpose=buildbox 2>&1)
    if [ $? = 0 ]; then VM_ZONE=$z VM_MACHINE=$m; logev create "$name" "$m" "$z" "spot, ${DISK_GB} GB boot disk, \$$(hourly "$m" "$z")/h"; return 0; fi
    say "  failed: $(echo "$out" | grep -m1 -oE '(ZONE_RESOURCE_POOL_EXHAUSTED[A-Z_]*|QUOTA[A-Z_]*|Quota [^.]*|does not have enough resources|[A-Za-z ]*not (found|supported)[^.]*)' || echo "$out" | tail -1)"
    case $out in *EXHAUSTED*|*"enough resources"*|*stockout*|*QUOTA*|*Quota*) echo "stockout $(now) $m $z" >> "$STATE/trouble" ;; esac
    gcloud compute instances delete "$name" --zone "$z" --quiet > /dev/null 2>&1 || true
  done <<< "$cand"
  say "no zone could create the VM"; return 1
}

wait_ssh() {  # name zone: up to 4 min
  local i
  for i in $(seq 1 24); do
    gssh "$1" "$2" 'test -x /usr/local/bin/buildbox_vm' > /dev/null 2>&1 && return 0
    [ "$(vm_status "$1" "$2")" = RUNNING ] || [ "$i" -lt 3 ] || return 1
    sleep 10
  done
  return 1
}

take_slot() {  # sets SLOT, holds fd 9; prefers a slot whose VM is up
  local s f order=""
  for s in $(seq 0 $((SLOTS - 1))); do
    if [ -f "$STATE/slot$s.vm" ]; then order="$s $order"; else order="$order $s"; fi
  done
  while :; do
    for s in $order; do
      exec 9> "$STATE/slot$s.lock"
      if flock -n 9; then SLOT=$s; return 0; fi
      exec 9>&-
    done
    [ -n "${waited:-}" ] || { say "both VM slots busy, waiting ..."; waited=1; }
    sleep 15
  done
}

cmd_build() {
  local src="" out="" configs=() arch="" targets="" cargs="" keep=0 vcpus=88 machine="" jobs="" repo="" withlibs=0
  local profile=${BUILDBOX_PROFILE:-} a
  # --profile first (it defines the config names the loop below accepts)
  for a in "$@"; do [ "${prev:-}" = --profile ] && profile=$a; local prev=$a; done
  local known="cpu-fp64 cpu-fp32 cuda-dp cuda-id cuda-fast"
  if [ -n "$profile" ]; then
    [ -f "$profile" ] || { say "no profile $profile"; return 2; }
    # shellcheck disable=SC1090
    . "$profile" || { say "profile $profile failed"; return 2; }
    known=$PROFILE_CONFIGS; REPO_URL=$PROFILE_REPO_URL
  fi
  while [ $# -gt 0 ]; do
    case $1 in
      --out) out=$2; shift ;; --arch) arch=$2; shift ;; --target) targets="$targets $2"; shift ;;
      --cmake-args) cargs=$2; shift ;; --keep) keep=1 ;; --vcpus) vcpus=$2; shift ;; --machine) machine=$2; shift ;;
      --jobs) jobs=$2; shift ;; --repo) repo=$2; shift ;; --with-libs) withlibs=1 ;; --profile) shift ;;
      -*) say "unknown option $1"; return 2 ;;
      *) if [[ " $known " == *" $1 "* ]]; then configs+=("$1")
         else [ -z "$src" ] || { say "unknown argument $1 (configs: $known)"; return 2; }; src=$1; fi ;;
    esac; shift
  done
  [ -n "$repo" ] || repo=${PROFILE_REPO:-$HOME/CPPWRF}
  [ -n "$src" ] && [ -n "$out" ] && [ ${#configs[@]} -gt 0 ] || { say "usage: buildbox.sh build SRC --out DIR CONFIG... (configs: $known)"; return 2; }
  if [ -n "$profile" ]; then
    for c in "${configs[@]}"; do
      ! profile_needs_arch "$c" || [ -n "$arch" ] || { say "$c needs --arch (e.g. \"80\" or \"75;80;89;90;120\")"; return 2; }
    done
  else
    case " ${configs[*]}" in *" cuda-"*) [ -n "$arch" ] || { say "cuda configs need --arch (e.g. \"75;120\")"; return 2; } ;; esac
  fi
  out=$(realpath -m "$out")
  case $out/ in /data/cppwrf/?*) ;; *) say "--out must be under /data/cppwrf"; return 2 ;; esac
  for c in "${configs[@]}"; do
    [ ! -e "$out/$c" ] || [ -f "$out/$c/CMakeCache.txt" ] || [ -z "$(ls -A "$out/$c")" ] \
      || { say "$out/$c exists and is not a build directory"; return 2; }
  done
  local T0 job tmp sha srcpath mode bundle=0 patch=0 untracked=0
  T0=$(now); job=$(date +%Y%m%d-%H%M%S)-$$
  tmp=$BBDIR/jobs/$job; mkdir -p "$tmp/up" "$out"
  # ---- the source package
  if [ -d "$src" ]; then
    mode=dir; srcpath=$(realpath "$src"); repo=$srcpath
    sha=$(git -C "$srcpath" rev-parse HEAD) || return 2
    git -C "$srcpath" diff --binary HEAD > "$tmp/up/worktree.patch"; [ -s "$tmp/up/worktree.patch" ] && patch=1 || rm "$tmp/up/worktree.patch"
    git -C "$srcpath" ls-files -o --exclude-standard -z > "$tmp/untracked.lst"
    if [ -s "$tmp/untracked.lst" ]; then
      tar -C "$srcpath" --null -T "$tmp/untracked.lst" -cf "$tmp/up/untracked.tar"; untracked=1
      say "untracked files: $(tr -cd '\0' < "$tmp/untracked.lst" | wc -c) ($(du -h "$tmp/up/untracked.tar" | cut -f1))"
    fi
  else
    mode=commit; sha=$(git -C "$repo" rev-parse --verify "$src^{commit}") || { say "no commit $src in $repo"; return 2; }
    srcpath=$out/src
  fi
  if ! git -C "$repo" merge-base --is-ancestor "$sha" origin/main 2> /dev/null; then
    git -C "$repo" update-ref "refs/buildbox/$job" "$sha"
    git -C "$repo" bundle create -q "$tmp/up/src.bundle" "refs/buildbox/$job" --not origin/main 2> /dev/null && bundle=1
    git -C "$repo" update-ref -d "refs/buildbox/$job"
    [ $bundle = 1 ] || { say "git bundle failed"; return 2; }
  fi
  cat > "$tmp/up/job.env" << EOF
SHA=$sha
SRC='$srcpath'
OUT='$out'
CONFIGS='${configs[*]}'
ARCH='$arch'
TARGETS='$targets'
CMAKE_ARGS='$cargs'
REPO_URL=$REPO_URL
HAVE_BUNDLE=$bundle
HAVE_PATCH=$patch
HAVE_UNTRACKED=$untracked
WITH_LIBS=$withlibs
EOF
  if [ -n "$profile" ]; then  # a profile's options and targets per config (the VM's CPPWRF table otherwise)
    { printf 'PROFILE=%q\nBASE_ARGS=%q\n' "$PROFILE_NAME" "$PROFILE_BASE_ARGS"
      for c in "${configs[@]}"; do
        printf 'CARGS_%s=%q\nTGT_%s=%q\n' "${c//[^A-Za-z0-9]/_}" "$(profile_config_args "$c" "$arch")" \
          "${c//[^A-Za-z0-9]/_}" "$(profile_config_targets "$c" "$targets")"
      done; } >> "$tmp/up/job.env"
  fi
  cp "$HERE/buildbox_vm.sh" "$tmp/up/"
  tar -C "$tmp/up" -cf - . | zstd -q -T0 -10 > "$tmp/up.tar.zst"
  local upb; upb=$(stat -c %s "$tmp/up.tar.zst")
  say "job $job: ${profile:+${PROFILE_NAME} }${sha:0:10} ($mode$([ $patch$untracked = 00 ] || echo ', worktree changes')$([ $bundle = 1 ] && echo ', bundle')) -> $out: ${configs[*]}${arch:+ arch $arch}; upload $((upb / 1024)) KiB"
  if [ $mode = commit ]; then rm -rf "$out/src"; mkdir -p "$out/src"; git -C "$repo" archive "$sha" | tar -xf - -C "$out/src"; fi
  # ---- a VM
  local Tslot Tvm Tup Tbuild Tdown attempt name zone mach created reused rc=1 vmsec=0 dl=0
  take_slot; Tslot=$(now); name=buildbox-$SLOT
  trap 'say "interrupted"; [ "$keep" = 1 ] || [ -z "${zone:-}" ] || delete_vm "$name" "$zone" "$mach" "job $job interrupted"; rm -f "$STATE/slot$SLOT.vm"; exit 130' INT TERM
  for attempt in 1 2 3; do
    reused=0 zone="" mach=""
    if [ -f "$STATE/slot$SLOT.vm" ]; then
      read -r _ zone mach created < "$STATE/slot$SLOT.vm"
      if [ "$(vm_status "$name" "$zone")" = RUNNING ] && wait_ssh "$name" "$zone"; then reused=1
      else
        [ -n "$(vm_status "$name" "$zone")" ] && delete_vm "$name" "$zone" "$mach" "stale (not usable)" \
          || logev gone "$name" "$mach" "$zone" "found deleted (idle timer / preemption / run limit)"
        rm -f "$STATE/slot$SLOT.vm"; zone=""
      fi
    fi
    if [ $reused = 0 ]; then
      create_vm "$name" "$vcpus" "$machine" || { rm -rf "$tmp"; return 1; }
      zone=$VM_ZONE mach=$VM_MACHINE created=$(now)
      echo "$name $zone $mach $created" > "$STATE/slot$SLOT.vm"
      wait_ssh "$name" "$zone" || { say "VM not reachable"; delete_vm "$name" "$zone" "$mach" "not reachable"; rm -f "$STATE/slot$SLOT.vm"; continue; }
    fi
    Tvm=$(now); say "VM $name ($mach, $zone) $([ $reused = 1 ] && echo reused || echo ready) after $((Tvm - Tslot)) s"
    local nj=${jobs:-$(gssh "$name" "$zone" nproc 2> /dev/null)}
    # ---- upload, build (detached on the VM), follow, download
    if ! gssh "$name" "$zone" "bash -c 'mkdir -p ~/bb/$job && zstd -dc | tar -xf - -C ~/bb/$job && echo JOBS=${nj:-$vcpus} >> ~/bb/$job/job.env && chmod +x ~/bb/$job/buildbox_vm.sh && sudo install -m 755 ~/bb/$job/buildbox_vm.sh /usr/local/bin/buildbox_vm'" < "$tmp/up.tar.zst"; then
      say "upload failed"; preempted "$name" "$zone" "$mach" && continue; break
    fi
    Tup=$(now)
    gssh "$name" "$zone" "setsid nohup ~/bb/$job/buildbox_vm.sh build $job > /dev/null 2>&1 < /dev/null &" || { preempted "$name" "$zone" "$mach" && continue; break; }
    local w=0
    while :; do
      gssh "$name" "$zone" "~/bb/$job/buildbox_vm.sh wait $job" < /dev/null | sed -u -n -e 's/^\[vm\] /[buildbox] vm: /p; t' -e '/^\[[A-Za-z0-9_-]*\] /p' >&2
      w=${PIPESTATUS[0]}
      [ "$w" = 255 ] || break
      [ "$(vm_status "$name" "$zone")" = RUNNING ] || break
      say "ssh dropped, reconnecting ..."; sleep 5
    done
    if [ "$w" = 255 ]; then preempted "$name" "$zone" "$mach" && continue; break; fi
    rc=$w; Tbuild=$(now)
    for c in "${configs[@]}"; do [ ! -d "$out/$c" ] || rm -rf "${out:?}/$c"; done
    rm -rf "$out/logs"
    if gssh "$name" "$zone" "~/bb/$job/buildbox_vm.sh send $job" < /dev/null > "$tmp/products.tar.zst" \
       && dl=$(stat -c %s "$tmp/products.tar.zst") && zstd -dc "$tmp/products.tar.zst" | tar -xf - -C "$out"; then :
    else say "download failed"; rc=1; fi
    Tdown=$(now)
    gssh "$name" "$zone" "rm -rf ~/bb/$job" < /dev/null > /dev/null 2>&1 || true
    break
  done
  trap - INT TERM
  # ---- the VM: delete (default) or keep for the idle timer
  local price=0; [ -z "$zone" ] || price=$(hourly "$mach" "$zone")
  if [ -z "$zone" ]; then :
  elif [ $keep = 1 ]; then say "VM $name kept (deletes itself after $IDLE_MIN idle minutes)"
  else delete_vm "$name" "$zone" "$mach" "job $job done (rc $rc)"; rm -f "$STATE/slot$SLOT.vm"; fi
  local Tend; Tend=$(now)
  vmsec=$(( Tend - (reused == 1 ? Tslot : ${created:-Tend}) ))
  rm -rf "$tmp"
  [ -f "$out/logs/build.log" ] && grep '^\[vm\] TIME' "$out/logs/build.log" | sed 's/^\[vm\] TIME /[buildbox] time on the VM: /' >&2
  LC_ALL=C awk -v ws=$((Tslot - T0)) -v vm=$((${Tvm:-Tslot} - Tslot)) -v up=$((${Tup:-Tvm} - ${Tvm:-Tslot})) \
      -v b=$((${Tbuild:-Tup} - ${Tup:-Tvm})) -v dn=$((${Tdown:-Tbuild} - ${Tbuild:-Tup})) -v tot=$((Tend - T0)) \
      -v vs=$vmsec -v pr="$price" -v up_b="$upb" -v dl_b="$dl" -v eg=$EGRESS_USD_GB -v m="$mach" -v z="$zone" -v rc=$rc 'BEGIN {
    printf "[buildbox] wall: slot wait %d s, VM %d s, upload %d s, build %d s, download %d s, total %d s (%.1f min)\n", ws, vm, up, b, dn, tot, tot / 60
    printf "[buildbox] cost: %s %s $%.4f/h full spot price (vCPU+RAM+disk) x %d s VM time = $%.3f; egress %.3f GB = $%.3f; upload %.1f MB (ingress, free); total $%.3f\n", m, z, pr, vs, pr * vs / 3600, dl_b / 1e9, dl_b / 1e9 * eg, up_b / 1e6, pr * vs / 3600 + dl_b / 1e9 * eg
    printf "[buildbox] result: %s\n", rc == 0 ? "BUILD OK" : "BUILD FAILED (logs in OUT/logs)" }' >&2
  echo "| $(date '+%F %T %z') | build | $name | $mach | $zone | job $job ${profile:+${PROFILE_NAME} }${sha:0:10} ${configs[*]} ${arch:+arch $arch} rc $rc, total $((Tend - T0)) s, VM $vmsec s, egress $((dl / 1000000)) MB |" >> "$LOG"
  return "$rc"
}

preempted() {  # name zone machine: the VM went away during a job? (then the caller retries)
  local st; st=$(vm_status "$1" "$2")
  [ "$st" = RUNNING ] && return 1
  echo "preempt $(now) $3 $2" >> "$STATE/trouble"
  logev preempted "$1" "$3" "$2" "status '${st:-deleted}' during a job; retrying"
  [ -z "$st" ] || delete_vm "$1" "$2" "$3" "after preemption"
  rm -f "$STATE/slot$SLOT.vm"; say "VM $1 lost (spot preemption?), retrying on another zone"
  return 0
}

cmd_bake() {
  local name=buildbox-bake z=${1:-europe-west1-b} m=n4-highcpu-16 img
  img=$FAMILY-$(date +%Y%m%d-%H%M)
  say "baking $img on $name ($m, $z)"
  gcloud compute instances create $name --zone "$z" --machine-type $m --provisioning-model=SPOT \
    --instance-termination-action=DELETE --max-run-duration=2h --image-family=debian-13 --image-project=debian-cloud \
    --boot-disk-size=30GB --boot-disk-type=hyperdisk-balanced --boot-disk-auto-delete > /dev/null || return 1
  logev create $name $m "$z" "image bake"
  local i; for i in $(seq 1 30); do gssh $name "$z" true > /dev/null 2>&1 && break; sleep 10; done
  gcloud compute scp --zone "$z" --quiet "$HERE/buildbox_vm.sh" $name:/tmp/buildbox_vm.sh > /dev/null \
    && gssh $name "$z" "sudo bash /tmp/buildbox_vm.sh setup && sudo rm -f /var/lib/buildbox/last && sudo sync" \
    && gcloud compute instances stop $name --zone "$z" --quiet > /dev/null \
    && gcloud compute images create "$img" --family $FAMILY --source-disk $name --source-disk-zone "$z" \
         --storage-location eu > /dev/null
  local r=$?
  delete_vm $name "$z" $m "image bake (rc $r)"
  [ $r = 0 ] && say "image $img ready (family $FAMILY)"
  return $r
}

cmd_status() {
  local s n z m
  for s in $(seq 0 $((SLOTS - 1))); do
    # a kept VM the idle timer (or a preemption / the run limit) deleted: log it, free the slot record
    if [ -f "$STATE/slot$s.vm" ] && read -r n z m _ < "$STATE/slot$s.vm" && [ -z "$(vm_status "$n" "$z")" ] \
       && (exec 8> "$STATE/slot$s.lock"; flock -n 8); then
      logev gone "$n" "$m" "$z" "deleted by itself (idle timer) or by preemption / run limit"; rm -f "$STATE/slot$s.vm"
    fi
    printf 'slot %s: %s, %s\n' "$s" "$( (exec 8> "$STATE/slot$s.lock"; flock -n 8 && echo free || echo BUSY) )" \
      "$(cat "$STATE/slot$s.vm" 2> /dev/null || echo 'no VM')"
  done
  gcloud compute instances list --filter='name~^buildbox' --format='table(name,zone.basename(),machineType.basename(),status,creationTimestamp)'
  gcloud compute images list --no-standard-images --filter="family=$FAMILY" --format='table(name,creationTimestamp,diskSizeGb)'
  tail -5 "$LOG"
}

cmd_reap() {
  local n z
  gcloud compute instances list --filter='name~^buildbox' --format='value(name,zone.basename(),machineType.basename())' |
    while read -r n z m; do delete_vm "$n" "$z" "$m" "reap"; done
  rm -f "$STATE"/slot*.vm
}

case ${1:-} in
  build) shift; cmd_build "$@" ;;
  bake) shift; cmd_bake "$@" ;;
  status) cmd_status ;;
  reap) cmd_reap ;;
  install) mkdir -p "$BBDIR/tool"; cp "$HERE/buildbox.sh" "$HERE/buildbox_vm.sh" "$HERE/gcp_pick.py" "$BBDIR/tool/"; say "installed in $BBDIR/tool" ;;
  *) sed -n '3,12p' "$0" | sed 's/^# \{0,1\}//'; exit 2 ;;
esac
