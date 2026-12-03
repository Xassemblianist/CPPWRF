#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# The CPU suite of a commit on GitLab.com hosted runners (.gitlab-ci.yml, tools/ci/gitlab_gen.py): the same image,
# plan.py, job.sh and gate as tools/ci/ci_submit.sh's GitHub Actions run, in jobs sized for GitLab's hosted runners.
#
#   tools/ci/gitlab_submit.sh [COMMIT] [--cases NAME,... | --affected BASE] [--full] [--shards PATTERNS]
#       [--kinds K,...] [--suite-jobs N] [--target-min M] [--max-gib G] [--speed S] [--files-jobs N] [--diff-jobs N]
#       [--data TAR,...] [--slow] [--data-tag TAG] [--ci-ref REF] [--runner TAG] [--no-ccache]
#       [--config-branch BRANCH] [--dry-run]
#   tools/ci/gitlab_submit.sh --status PIPELINE_ID [--out DIR]
#
# COMMIT: default HEAD; one that origin/main lacks travels as a git bundle in cppwrf-data's `jobs` release (as
# ci_submit.sh does; --status deletes it once the pipeline has ended). --cases / --affected / --data / --slow /
# --data-tag as ci_submit.sh. --kinds: suite,checks (default) plus files, idealfiles, diff; checks always runs;
# --full = all kinds (ci_submit.sh's full suite: without --cases it is judged as the full suite). --shards: matrix jobs
# to keep (names or patterns: suite-0*,files-*). --suite-jobs 0 (default): the fewest suite jobs whose estimates fit
# --target-min (default 120 min; a hosted runner stops a job after 180). --speed S: the recorded case times
# (GitHub's 4-vCPU runners) are divided by S when planning (default 1). --runner: the hosted runner tag of the build
# and work jobs (default saas-linux-2xlarge-amd64). --config-branch: the branch of the GitLab project whose
# .gitlab-ci.yml runs (default main). --dry-run prints the request and sends nothing.
# The run is triggered and the script returns (no waiting); --status PIPELINE_ID prints the job states of the
# pipeline and its child pipeline once and, when the gate job has ended, downloads its results to --out (default
# ~/cppwrf_scratch/gitlab/PIPELINE_ID) and prints tools/gcp/suite_status.sh's summary (exit 0 only for status 0;
# exit 3 while the gate has not ended).
#
# Environment (no token is stored or echoed by this script; tokens go to curl on stdin or a file descriptor):
#   GITLAB_TRIGGER_TOKEN  a pipeline trigger token of the project (Settings > CI/CD > Pipeline trigger tokens);
#                         starts pipelines only (source "trigger")
#   GITLAB_TOKEN          a personal / project access token with the api scope: used to start the pipeline when
#                         GITLAB_TRIGGER_TOKEN is not set (source "api"), and for --status (read_api is enough;
#                         without it --status reads the public project anonymously)
#   GITLAB_PROJECT        default cppwrf/cppwrf; GITLAB_URL default https://gitlab.com
# Needs curl, python3 and, for bundles and long case lists, gh.
set -euo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
CI=${CPPWRF_CI_REPO:-Xassemblianist/cppwrf-data}
GL=${GITLAB_URL:-https://gitlab.com}
PROJ=${GITLAB_PROJECT:-cppwrf/cppwrf}
API="$GL/api/v4/projects/${PROJ//\//%2F}"
STATE=${CPPWRF_SCRATCH:-$HOME/cppwrf_scratch}/gitlab
say() { echo "[gitlab_submit] $*"; }
py() { python3 -I -c "$@"; }
get() {  # PATH: GET with GITLAB_TOKEN in a header read from a file descriptor, else anonymously
  if [ -n "${GITLAB_TOKEN:-}" ]; then
    curl -fsS --retry 3 -H @<(printf 'PRIVATE-TOKEN: %s\n' "$GITLAB_TOKEN") "$API$1"
  else
    curl -fsS --retry 3 "$API$1"
  fi
}

if [ "${1:-}" = --status ]; then
  PID=${2:?pipeline id}; OUT=$STATE/$PID
  [ "${3:-}" = --out ] && OUT=${4:?dir}
  p=$(get "/pipelines/$PID")
  pst=$(echo "$p" | py 'import json,sys; p=json.load(sys.stdin); print(p["status"])')
  echo "$p" | py 'import json,sys; p=json.load(sys.stdin); print("pipeline", p["id"], p["status"], p["ref"], p.get("created_at"), p.get("web_url"))'
  jobs_of() {  # PIPELINE: every job (pages of 100)
    local pg=1 all='[]' part
    while :; do
      part=$(get "/pipelines/$1/jobs?per_page=100&page=$pg")
      all=$(printf '%s\n%s\n' "$all" "$part" | py 'import json,sys; a,b=[json.loads(x) for x in sys.stdin.read().split("\n",1)]; print(json.dumps(a+b))')
      [ "$(echo "$part" | py 'import json,sys; print(len(json.load(sys.stdin)))')" -lt 100 ] && break
      pg=$((pg + 1))
    done
    echo "$all"
  }
  summarize() {  # NAME JSON
    echo "$2" | WN="$1" py '
import json, os, sys, collections
j = json.load(sys.stdin)
c = collections.Counter(x["status"] for x in j)
print("pipeline", os.environ["WN"], "|", ", ".join(f"{v} {k}" for k, v in sorted(c.items())))
for x in j:
    if x["status"] in ("failed", "canceled"):
        print("  ", x["name"], x["status"], x.get("failure_reason") or "", round(x.get("duration") or 0), "s")'
  }
  summarize parent "$(jobs_of "$PID")"
  child=$(get "/pipelines/$PID/bridges" | py 'import json,sys; b=[x for x in json.load(sys.stdin) if x.get("downstream_pipeline")]; print(b[0]["downstream_pipeline"]["id"] if b else "")')
  gid= gst=
  if [ -n "$child" ]; then
    cj=$(jobs_of "$child")
    summarize "child $child" "$cj"
    read -r gid gst < <(echo "$cj" | py 'import json,sys; g=[x for x in json.load(sys.stdin) if x["name"] == "gate"]; print(g[0]["id"], g[0]["status"]) if g else print("", "")') || true
  fi
  case $pst in success|failed|canceled|skipped)
    if [ -f "$STATE/$PID.assets" ]; then  # the bundle / case list of this run
      while read -r a; do gh release delete-asset jobs "$a" -R "$CI" -y > /dev/null 2>&1 || true; done < "$STATE/$PID.assets"
      rm -f "$STATE/$PID.assets"
    fi ;;
  esac
  case ${gst:-} in success|failed) ;; *) say "gate: ${gst:-not started}"; exit 3 ;; esac
  mkdir -p "$OUT"
  get "/jobs/$gid/artifacts/results.tgz" > "$OUT/results.tgz" || { say "no results.tgz artifact on the gate job ($gid)"; exit 1; }
  tar xzf "$OUT/results.tgz" -C "$OUT" && rm -f "$OUT/results.tgz"
  say "results in $OUT/results"
  cat "$OUT/results/gitlab.txt" "$OUT/results/jobs.txt" "$OUT/results/summary.txt" 2> /dev/null
  grep -qx 'status 0' "$OUT/results/summary.txt"
  exit
fi

COMMIT=HEAD CASES= AFFECTED= SHARDS= KINDS=suite,checks NJ=0 TMIN=120 GIB=100 SPEED=1 FJ=2 DJ=1 DATA= SLOW=false
DTAG=data-v1 CIREF=main CCACHE=true BRANCH=main RUNNER=saas-linux-2xlarge-amd64 DRY=0 SLOWFLAG=
while [ $# -gt 0 ]; do
  case $1 in
    --cases) CASES=$2; shift 2 ;; --affected) AFFECTED=$2; shift 2 ;; --shards) SHARDS=$2; shift 2 ;;
    --kinds) KINDS=$2; shift 2 ;; --full) KINDS=suite,checks,files,idealfiles,diff; shift ;;
    --suite-jobs) NJ=$2; shift 2 ;; --target-min) TMIN=$2; shift 2 ;; --max-gib) GIB=$2; shift 2 ;;
    --speed) SPEED=$2; shift 2 ;; --files-jobs) FJ=$2; shift 2 ;; --diff-jobs) DJ=$2; shift 2 ;;
    --data) DATA=$2; shift 2 ;; --slow) SLOW=true; SLOWFLAG=--slow; shift ;; --data-tag) DTAG=$2; shift 2 ;;
    --ci-ref) CIREF=$2; shift 2 ;; --no-ccache) CCACHE=false; shift ;; --config-branch) BRANCH=$2; shift 2 ;;
    --runner) RUNNER=$2; shift 2 ;; --dry-run) DRY=1; shift ;;
    -*) sed -n '3,37p' "$0"; exit 2 ;;
    *) COMMIT=$1; shift ;;
  esac
done
SHA=$(git -C "$REPO" rev-parse --verify "$COMMIT^{commit}")
if [ -n "$AFFECTED" ]; then  # development feedback: the cases BASE..COMMIT affects (tools/ci/affected_cases.py)
  [ -z "$CASES" ] || { say "--affected and --cases exclude each other"; exit 2; }
  CASES=$(python3 "$REPO/tools/ci/affected_cases.py" "$AFFECTED" "$SHA" $SLOWFLAG) || { say "affected_cases.py failed"; exit 2; }
  [ -n "$CASES" ] || { say "--affected $AFFECTED: no suite case affected; nothing submitted"; exit 0; }
  say "--affected $AFFECTED: $(tr ',' '\n' <<< "$CASES" | wc -l) cases (a development run; merges need the full suite)"
fi
if [ $DRY = 0 ] && [ -z "${GITLAB_TRIGGER_TOKEN:-}" ] && [ -z "${GITLAB_TOKEN:-}" ]; then
  say "set GITLAB_TRIGGER_TOKEN (or GITLAB_TOKEN with the api scope)" >&2; exit 2
fi
git -C "$REPO" fetch -q origin main 2> /dev/null || say "note: git fetch origin failed; origin/main as known locally"
BASE=$(git -C "$REPO" rev-parse origin/main)
TAG="gl-$(date +%Y%m%d-%H%M%S)-${SHA:0:8}"
ASSETS=() BUNDLE= CASES_ASSET=
mkdir -p "${CPPWRF_SCRATCH:-$HOME/cppwrf_scratch}"
TMPD=$(mktemp -d "${CPPWRF_SCRATCH:-$HOME/cppwrf_scratch}/gl_submit.XXXXXX")
trap 'rm -rf "$TMPD"' EXIT
upload() {  # FILE: an asset of the jobs release (public: the GitLab jobs download it without credentials)
  [ $DRY = 1 ] && { say "(dry run) would upload $(basename "$1") to $CI jobs"; return; }
  gh release view jobs -R "$CI" > /dev/null 2>&1 ||
    gh release create jobs -R "$CI" --title jobs --notes "git bundles of the commits under test (deleted after each run)" > /dev/null
  gh release upload jobs "$1" -R "$CI" > /dev/null
}
if ! git -C "$REPO" merge-base --is-ancestor "$SHA" "$BASE"; then  # ci_submit.sh's bundle (v2, thin, no ref touched)
  BUNDLE=$TAG.bundle
  { echo "# v2 git bundle"
    git -C "$REPO" rev-list --boundary "$SHA" "^$BASE" | sed -n 's/^-\(.*\)/-\1/p'
    echo "$SHA refs/heads/ci"; echo
    printf '%s\n^%s\n' "$SHA" "$BASE" | git -C "$REPO" pack-objects --revs --thin --stdout --delta-base-offset -q
  } > "$TMPD/$BUNDLE"
  git -C "$REPO" bundle verify -q "$TMPD/$BUNDLE" > /dev/null 2>&1 || { say "the bundle does not verify"; exit 1; }
  upload "$TMPD/$BUNDLE"; ASSETS+=("$BUNDLE")
  say "bundle $BUNDLE ($(stat -c %s "$TMPD/$BUNDLE") bytes)"
fi
if [ ${#CASES} -gt 900 ]; then  # keep the input value short (an interpolation block is limited to 1 KB)
  CASES_ASSET=$TAG.cases; tr ',' '\n' <<< "$CASES" > "$TMPD/$CASES_ASSET"
  upload "$TMPD/$CASES_ASSET"; ASSETS+=("$CASES_ASSET"); CASES=
fi
# the request body; the token (trigger route) is read from the environment inside python and sent on curl's stdin
body() {
  BRANCH=$BRANCH SHA=$SHA BUNDLE=$BUNDLE CASES=$CASES CASES_ASSET=$CASES_ASSET SHARDS=$SHARDS KINDS=$KINDS NJ=$NJ \
  TMIN=$TMIN GIB=$GIB SPEED=$SPEED FJ=$FJ DJ=$DJ DATA=$DATA SLOW=$SLOW DTAG=$DTAG CIREF=$CIREF CCACHE=$CCACHE \
  RUNNER=$RUNNER TAG=$TAG WITHTOKEN=$1 py '
import json, os
e = os.environ
i = {"ref": e["SHA"], "bundle": e["BUNDLE"], "cases": e["CASES"], "cases_asset": e["CASES_ASSET"],
     "shards": e["SHARDS"], "kinds": e["KINDS"], "suite_jobs": int(e["NJ"]), "target_min": int(e["TMIN"]),
     "max_gib": int(e["GIB"]), "speed": e["SPEED"], "files_jobs": int(e["FJ"]), "diff_jobs": int(e["DJ"]),
     "data": e["DATA"], "slow": e["SLOW"] == "true", "data_tag": e["DTAG"], "ci_ref": e["CIREF"],
     "ccache": e["CCACHE"] == "true", "runner": e["RUNNER"], "tag": e["TAG"]}
b = {"ref": e["BRANCH"], "inputs": i}
if e["WITHTOKEN"] == "1":
    b["token"] = e["GITLAB_TRIGGER_TOKEN"]
print(json.dumps(b))'
}
if [ -n "${GITLAB_TRIGGER_TOKEN:-}" ]; then EP=/trigger/pipeline; else EP=/pipeline; fi
if [ $DRY = 1 ]; then
  say "(dry run) POST $API$EP"; body 0 | py 'import json,sys; print(json.dumps(json.load(sys.stdin), indent=1))'; exit 0
fi
if [ -n "${GITLAB_TRIGGER_TOKEN:-}" ]; then
  R=$(body 1 | curl -fsS -X POST -H 'Content-Type: application/json' --data-binary @- "$API$EP") ||
    { say "trigger failed (assets left: ${ASSETS[*]:-none})"; exit 1; }
else
  R=$(body 0 | curl -fsS -X POST -H @<(printf 'PRIVATE-TOKEN: %s\n' "$GITLAB_TOKEN") \
        -H 'Content-Type: application/json' --data-binary @- "$API$EP") ||
    { say "pipeline creation failed (assets left: ${ASSETS[*]:-none})"; exit 1; }
fi
PID=$(echo "$R" | py 'import json,sys; print(json.load(sys.stdin)["id"])')
URL=$(echo "$R" | py 'import json,sys; print(json.load(sys.stdin).get("web_url", ""))')
mkdir -p "$STATE"
[ ${#ASSETS[@]} = 0 ] || printf '%s\n' "${ASSETS[@]}" > "$STATE/$PID.assets"
echo "$TAG $SHA $PID" >> "$STATE/runs.txt"
say "commit ${SHA:0:8}, pipeline $PID $URL; tools/ci/gitlab_submit.sh --status $PID"
