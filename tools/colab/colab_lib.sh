# SPDX-License-Identifier: GPL-3.0-or-later
# The workstation side of a job in the Debian 13 chroot of a Colab runtime with an Intel CPU
# (tools/colab/remote_chroot_job.sh), sourced by tools/colab/colab_suite.sh and colab_wrfref.sh. They set REPO, BK
# (the bucket; empty: no bucket, the tars come from Drive, else from the GitHub releases cppwrf-data data-v1 / data-v3), OUT
# (local results; OUT/src.tar.gz is the source to send), TAG (log prefix), S (session; empty: a new one), KEEP (1:
# leave the session running) and optionally DRIVE_RESULTS (a folder of the Drive remote, e.g.
# cppwrf-g4results/wrfref_<date>: the runtime also puts results.tar.gz and the job's fetch/ files there, and
# cj_results / cj_fetch read them from there when `tools/colab/colab_api.py download` fails), then call:
#   cj_start GPU          new GPU runtime (or S) through colab_guard_new (one request, no retry; refused at 2 runtimes
#                         or by the block lock; no CPU runtimes), deleted on exit; fails unless the CPU is
#                         Intel or ANY_CPU=1 (then the job runs with CPPWRF_ANY_CPU=1); sets NPROC.
#                         ATTACH=1 (ATTACH_RT=RUNTIME optional): no request, colab_guard_attach on a runtime the owner
#                         opened in the browser instead (GPU is then only the session's name); the job's files are
#                         below CJ_ROOT=/content/cppwrf_<session> there, removed on exit; the runtime is never deleted
#   cj_send FILE NAME     local FILE -> /content/cpu/NAME (in/NAME: an input of the job, copied to /opt/job)
#   cj_launch BODY DATA ARG...   the job: `bash BODY /opt/job ARG...` in the chroot after DATA's tars are unpacked
#   cj_wait HOURS LOG     poll every 5 min (LOG: the job's log under /opt/job shown with the progress), a new bucket
#                         token each time while the data are fetched (it expires with the workstation's gcloud token,
#                         5 to 60 min; the runtime retries a 401 for 20 min); fails when the job died or took longer
#   cj_results            OUT gets the job's logs (results.tar.gz), prints versions.txt and data.txt
#   cj_fetch NAME DEST    the job's large result /content/cpu/fetch/NAME -> DEST (colab_api.py download, else DRIVE_RESULTS)
#   cj_salvage            after a failed cj_wait: the logs so far (runtime and job) -> OUT/partial/, before the stop
# Download errors go to OUT/download.log; a partial file of a failed download is deleted.
# The runtime gets only the rclone section of the Drive remote cppwrf-drive and, with a bucket, read-only bucket tokens
# (tools/colab/gcs_token.py); the token is deleted when the data are in place, both at the end and on exit.

# every runtime request goes through tools/colab/colab_guard.sh (one request, 2 runtimes at most, block lock, delete on exit)
. "$(dirname "${BASH_SOURCE[0]}")/colab_guard.sh"

CJ_ROOT=/content  # the job's base on the runtime: /content/cppwrf_<session> on an attached one (cj_start)
# python on stdin; its /content/cpu, /content/deb13, /content/tars become CJ_ROOT's
rx() {
  sed "s%/content/\(cpu\|deb13\|tars\)%$CJ_ROOT/\1%g" |
    timeout "$(( $1 + 120 ))" $COLAB_API exec -s "$S" --timeout "$1" 2>/dev/null | grep -v '^\[colab\]'
}

cj_cleanup() {
  rm -f "$OUT/gcs.tok" "$OUT/rclone.conf"
  [ -z "${ATTACH:-}" ] || [ "${COLAB_GUARD_ATTACHED:-0}" = 1 ] || return 0  # no attach happened: nothing of ours remote
  echo 'import subprocess; subprocess.run("rm -f /content/cpu/gcs.tok* /content/cpu/rclone.conf", shell=True)' | rx 60 > /dev/null || true
  if [ "$KEEP" = 1 ]; then echo "[$TAG] --keep: session $S left running ($COLAB_API stop -s $S)"
  else timeout 300 $COLAB_API stop -s "$S" || echo "[$TAG] WARNING: could not stop $S, check: $COLAB_API sessions"; fi
}

cj_start() {
  local gpu=$1 cpu
  rclone listremotes | grep -x "cppwrf-drive:" > /dev/null || { echo "[$TAG] no rclone remote cppwrf-drive (tools/colab/drive_sync.sh)"; return 1; }
  trap cj_cleanup EXIT
  if [ -n "${ATTACH:-}" ]; then
    S=${S:-cppwrf-cpu-attach-$(date +%Y%m%d_%H%M%S)}
    echo "[$TAG] session $S on a runtime the owner opened${ATTACH_RT:+ ($ATTACH_RT)}"
    colab_guard_attach "$S" "${ATTACH_RT:-}" || return 1
    CJ_ROOT=$COLAB_GUARD_ROOT
    [ -n "$CJ_ROOT" ] || { echo "[$TAG] attach gave no directory"; return 1; }
  elif [ -z "$S" ]; then
    S=cppwrf-cpu-$(echo "$gpu" | tr A-Z a-z)-$(date +%Y%m%d_%H%M%S)
    echo "[$TAG] new session $S ($gpu)"
    colab_guard_new "$S" --gpu "$gpu" ${FALLBACK:+--fallback "$FALLBACK"} || return 1
  fi
  cpu=$(echo 'print(open("/proc/cpuinfo").read().split("model name")[1].split("\n")[0].strip(" \t:"), "|", __import__("os").cpu_count())' | rx 60 | grep . || true)
  echo "[$TAG] CPU: $cpu"
  case $cpu in *Intel*) ;; *) [ "${ANY_CPU:-0}" = 1 ] || { echo "[$TAG] not an Intel runtime: the references cannot be reproduced here"; return 1; } ;; esac
  NPROC=${cpu##*| }
  if [ -n "${MIN_DISK_GB:-}" ]; then  # a job that needs a large disk (the full suite: about 140 GB of 236)
    local disk
    disk=$(echo 'import shutil; print("DISK", shutil.disk_usage("/").total // 2**30)' | rx 60 | sed -n 's/^DISK //p')
    echo "[$TAG] disk ${disk:-?} GB"
    [ "${disk:-0}" -ge "$MIN_DISK_GB" ] || { echo "[$TAG] SMALL_DISK: ${disk:-?} GB < $MIN_DISK_GB GB"; return 1; }
  fi
  echo 'import os; os.makedirs("/content/cpu/in", exist_ok=True); print("OK")' | rx 60 | grep OK > /dev/null || { echo "[$TAG] session not answering"; return 1; }
}

cj_send() {  # the contents API takes files up to ~100 MB (the source and the inputs are a few MB)
  timeout 900 $COLAB_API upload -s "$S" "$1" "$CJ_ROOT/cpu/$2" 2>&1 | grep Uploaded > /dev/null || { echo "[$TAG] upload of $1 failed"; return 1; }
}

cj_token() {  # a new read-only bucket token (at most 1 h); nothing without a bucket
  [ -n "$BK" ] || return 0
  (umask 077; python3 "$REPO/tools/colab/gcs_token.py" "$BK" > "$OUT/gcs.tok") && cj_send "$OUT/gcs.tok" gcs.tok.new &&
    echo 'import os; os.replace("/content/cpu/gcs.tok.new", "/content/cpu/gcs.tok"); print("TOKEN")' | rx 60 | grep TOKEN > /dev/null
  local r=$?; rm -f "$OUT/gcs.tok"; return $r
}

cj_launch() {
  local body=$1 data=$2 t0=$SECONDS a args=; shift 2
  (umask 077; rclone config show cppwrf-drive > "$OUT/rclone.conf")
  cj_send "$OUT/src.tar.gz" src.tar.gz && cj_send "$body" in/body.sh &&
    cj_send "$REPO/tools/colab/remote_chroot_job.sh" remote_chroot_job.sh && cj_send "$OUT/rclone.conf" rclone.conf || return 1
  rm -f "$OUT/rclone.conf"
  # the Drive folder for the results (remote_chroot_job.sh reads and deletes drive_results; "-": none)
  echo "${DRIVE_RESULTS:--}" > "$OUT/drive_results"; cj_send "$OUT/drive_results" drive_results || return 1
  cj_token || { echo "[$TAG] token upload failed"; return 1; }
  echo "[$TAG] uploaded $(( $(stat -c %s "$OUT/src.tar.gz") / 1024 )) KiB of source and tools in $((SECONDS - t0)) s"
  for a in "${BK:--}" "$data" "$@"; do args="$args '${a//\'/}'"; done
  local env=; [ "${ANY_CPU:-0}" = 1 ] && env="CPPWRF_ANY_CPU=1 "
  [ -z "${DATA_REPO:-}" ] || env="${env}DATA_REPO='${DATA_REPO//\'/}' "
  [ -z "${DATA_TAG:-}" ] || env="${env}DATA_TAG='${DATA_TAG//\'/}' "
  [ -z "${DATA_EXTRA_TAGS+x}" ] || env="${env}DATA_EXTRA_TAGS='${DATA_EXTRA_TAGS//\'/}' "
  [ -z "${DATA_URL_BASE:-}" ] || env="${env}DATA_URL_BASE='${DATA_URL_BASE//\'/}' "
  echo "import subprocess; subprocess.Popen(\"chmod 600 /content/cpu/rclone.conf /content/cpu/gcs.tok; ${env}nohup bash /content/cpu/remote_chroot_job.sh$args > /dev/null 2>&1 &\", shell=True); print('started')" |
    rx 60 | grep started > /dev/null || { echo "[$TAG] the job did not start"; return 1; }
}

cj_wait() {
  local hours=$1 log=$2 miss=0 end=$((SECONDS + $1 * 3600)) st=
  while :; do
    sleep 300
    st=$(rx 60 <<EOF || true
import os, subprocess
C = "/content/cpu"
alive = subprocess.run(["pgrep", "-f", "remote_chroot_job.sh"], capture_output=True).returncode == 0
print("JOB-DONE" if os.path.exists(C + "/done") else "JOB-RUNNING" if alive else "JOB-DIED")
print("DATA-DONE" if os.path.exists(C + "/data_done") else "DATA-RUNNING")
for p in (C + "/data.txt", "/content/deb13/opt/job/$log"):
    if os.path.exists(p):
        ls = open(p).read().splitlines()
        print(os.path.basename(p), len(ls), "lines;", ls[-1][:150] if ls else "")
EOF
)
    echo "[$TAG] $(date +%H:%M) $(echo "$st" | tr '\n' ' ')"
    case $st in *JOB-DONE*) return 0 ;; *JOB-DIED*) echo "[$TAG] the job ended without its done file (killed?)"; return 1 ;; esac
    case $st in *JOB-RUNNING*) miss=0 ;; *) miss=$((miss + 1)); [ $miss -lt 5 ] || { echo "[$TAG] session not answering, giving up"; return 1; } ;; esac
    case $st in *DATA-RUNNING*) cj_token || echo "[$TAG] token renewal failed" ;; esac
    [ $SECONDS -lt $end ] || { echo "[$TAG] the job did not end within $hours h"; return 1; }
  done
}

cj_get() {  # REMOTE DEST DRIVE_NAME TIMEOUT: colab_api.py download, else the Drive copy (DRIVE_RESULTS); errors in download.log
  echo "== $(date +%H:%M) $1" >> "$OUT/download.log"
  timeout "$4" $COLAB_API download -s "$S" "$1" "$2" >> "$OUT/download.log" 2>&1 && return 0
  rm -f "$2"
  [ -n "${DRIVE_RESULTS:-}" ] || return 1
  timeout "$4" rclone copyto "cppwrf-drive:$DRIVE_RESULTS/$3" "$2" >> "$OUT/download.log" 2>&1 &&
    { echo "[$TAG] $3 from Drive ($DRIVE_RESULTS)"; return 0; }
  rm -f "$2"; return 1
}

cj_results() {
  cj_get "$CJ_ROOT/cpu/results.tar.gz" "$OUT/results.tar.gz" results.tar.gz 1800 ||
    { echo "[$TAG] download failed ($OUT/download.log)"; return 1; }
  tar xzf "$OUT/results.tar.gz" -C "$OUT" && rm -f "$OUT/results.tar.gz" "$OUT/src.tar.gz"
  echo "[$TAG] results in $OUT"; cat "$OUT/versions.txt" 2>/dev/null || true
  awk '$1 == "TAR" {printf "[%s] data %s: %.0f MB in %d s from %s\n", tag, $2, $3 / 1e6, $4, $5}
       $1 == "DRIVE" {printf "[%s] to Drive: %s (%.0f MB)\n", tag, $2, $3 / 1e6}
       $1 == "DATA_TOTAL" {printf "[%s] data: %s\n", tag, substr($0, 12)}' tag="$TAG" "$OUT/data.txt" 2>/dev/null || true
}

cj_fetch() {  # NAME DEST: /content/cpu/fetch/NAME by colab_api.py download, else from DRIVE_RESULTS
  cj_get "$CJ_ROOT/cpu/fetch/$1" "$2" "$1" 7200
}

cj_salvage() {  # the logs of a job that did not finish (or of a session that stopped answering), into OUT/partial
  rx 300 <<'EOF' | grep -q SALVAGED || { echo "[$TAG] no logs salvaged"; return 1; }
import glob, os, tarfile
with tarfile.open("/content/cpu/partial.tar.gz", "w:gz") as t:
    for d, pre in (("/content/cpu", ""), ("/content/deb13/opt/job", "job_")):
        for p in glob.glob(d + "/*.log") + glob.glob(d + "/*.out") + glob.glob(d + "/*.txt"):
            t.add(p, arcname=pre + os.path.basename(p))
print("SALVAGED")
EOF
  mkdir -p "$OUT/partial"
  timeout 900 $COLAB_API download -s "$S" "$CJ_ROOT/cpu/partial.tar.gz" "$OUT/partial.tar.gz" >> "$OUT/download.log" 2>&1 &&
    tar xzf "$OUT/partial.tar.gz" -C "$OUT/partial" && rm -f "$OUT/partial.tar.gz" &&
    echo "[$TAG] the logs so far in $OUT/partial"
}
