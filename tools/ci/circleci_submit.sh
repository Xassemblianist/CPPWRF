#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# The CPU suite of a commit on CircleCI (.circleci/config.yml, tools/ci/circleci_gen.py): the same container, plan.py,
# job.sh and gate as tools/ci/ci_submit.sh's GitHub Actions run, in jobs sized for CircleCI's Free plan.
#
#   tools/ci/circleci_submit.sh [COMMIT] [--cases NAME,... | --affected BASE] [--shards PATTERNS] [--kinds K,...]
#       [--suite-jobs N] [--target-min M] [--max-gib G] [--files-jobs N] [--diff-jobs N] [--data TAR,...] [--slow]
#       [--data-tag TAG] [--ci-ref REF] [--no-ccache] [--config-branch BRANCH] [--dry-run]
#   tools/ci/circleci_submit.sh --status PIPELINE_ID [--out DIR]
#
# COMMIT: default HEAD; one that origin/main lacks travels as a git bundle in cppwrf-data's `jobs` release (as
# ci_submit.sh does; --status deletes it once the pipeline has ended). --cases / --affected / --data / --slow /
# --data-tag as ci_submit.sh. --kinds: suite,checks (default) plus files, idealfiles, diff; checks always runs.
# --shards: matrix jobs to keep (names or patterns: suite-0*,files-*). --suite-jobs 0 (default): the fewest suite jobs
# whose estimates fit --target-min (default 35 min; a Free plan job stops after 60). --config-branch: the branch whose
# .circleci/config.yml runs (default main). --dry-run prints the request and sends nothing.
# The run is triggered and the script returns (no waiting); --status PIPELINE_ID prints its workflows' job states once
# and, when the gate job has ended, downloads its results to --out (default ~/cppwrf_scratch/circleci/PIPELINE_ID) and
# prints tools/gcp/suite_status.sh's summary (exit 0 only for status 0).
#
# Environment: CIRCLE_TOKEN (a CircleCI personal API token; never stored by this script), CIRCLECI_PROJECT_SLUG
# (Project Settings > Overview; default gh/Xassemblianist/CPPWRF), CIRCLECI_DEFINITION_ID (Project Settings >
# Pipelines: the pipeline's ID; required for projects connected through the CircleCI GitHub App, whose slug looks like
# circleci/<org id>/<project id>). Needs curl, python3 and, for bundles and long case lists, gh.
set -euo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
CI=${CPPWRF_CI_REPO:-Xassemblianist/cppwrf-data}
API=https://circleci.com/api/v2
SLUG=${CIRCLECI_PROJECT_SLUG:-gh/Xassemblianist/CPPWRF}
STATE=${CPPWRF_SCRATCH:-$HOME/cppwrf_scratch}/circleci
say() { echo "[circleci_submit] $*"; }
api() {  # METHOD PATH [JSON]: the token goes in a header read from a file descriptor (not on the command line)
  [ -n "${CIRCLE_TOKEN:-}" ] || { say "CIRCLE_TOKEN is not set" >&2; exit 2; }
  local a=(-fsS --retry 3 -X "$1" -H @<(printf 'Circle-Token: %s\n' "$CIRCLE_TOKEN") -H 'Content-Type: application/json')
  [ $# -ge 3 ] && a+=(--data-binary "$3")
  curl "${a[@]}" "$API$2"
}
py() { python3 -I -c "$@"; }

if [ "${1:-}" = --status ]; then
  PID=${2:?pipeline id}; OUT=$STATE/$PID
  [ "${3:-}" = --out ] && OUT=${4:?dir}
  p=$(api GET "/pipeline/$PID")
  echo "$p" | py 'import json,sys; p=json.load(sys.stdin); print("pipeline", p["number"], p["state"], p["created_at"], (p.get("errors") or ""))'
  wfs=$(api GET "/pipeline/$PID/workflow")
  ended=1 gate=
  while read -r wid wname wst; do
    [ -n "$wid" ] || continue
    jobs=$(api GET "/workflow/$wid/job")
    echo "$jobs" | WN="$wname" WS="$wst" py '
import json, os, sys, collections
j = json.load(sys.stdin)["items"]
c = collections.Counter(x["status"] for x in j)
print("workflow", os.environ["WN"], os.environ["WS"], "|", ", ".join(f"{v} {k}" for k, v in sorted(c.items())))
for x in j:
    if x["status"] in ("failed", "infrastructure_fail", "timedout", "canceled"):
        print("  ", x["name"], x["status"])'
    case $wst in running|on_hold|failing) ended=0 ;; esac
    if [ "$wname" = suite ]; then
      gate=$(echo "$jobs" | py 'import json,sys; [print(x.get("job_number", ""), x["status"]) for x in json.load(sys.stdin)["items"] if x["name"] == "gate"]')
    fi
  done < <(echo "$wfs" | py 'import json,sys; [print(w["id"], w["name"], w["status"]) for w in json.load(sys.stdin)["items"]]')
  [ -n "$wfs" ] && [ "$(echo "$wfs" | py 'import json,sys; print(len(json.load(sys.stdin)["items"]))')" -gt 0 ] || ended=0
  if [ $ended = 1 ] && [ -f "$STATE/$PID.assets" ]; then  # the bundle / case list of this run
    while read -r a; do gh release delete-asset jobs "$a" -R "$CI" -y > /dev/null 2>&1 || true; done < "$STATE/$PID.assets"
    rm -f "$STATE/$PID.assets"
  fi
  read -r gnum gst <<< "${gate:-}"
  case ${gst:-} in success|failed) ;; *) say "gate: ${gst:-not started}"; exit 3 ;; esac
  url=$(api GET "/project/$SLUG/$gnum/artifacts" | py 'import json,sys; print(next((a["url"] for a in json.load(sys.stdin)["items"] if a["path"] == "results.tgz"), ""))')
  [ -n "$url" ] || { say "no results.tgz artifact on the gate job ($gnum)"; exit 1; }
  mkdir -p "$OUT"
  curl -fsSL --retry 3 -H @<(printf 'Circle-Token: %s\n' "$CIRCLE_TOKEN") -o "$OUT/results.tgz" "$url"
  tar xzf "$OUT/results.tgz" -C "$OUT" && rm -f "$OUT/results.tgz"
  say "results in $OUT/results"
  cat "$OUT/results/circleci.txt" "$OUT/results/jobs.txt" "$OUT/results/summary.txt" 2> /dev/null
  grep -qx 'status 0' "$OUT/results/summary.txt"
  exit
fi

COMMIT=HEAD CASES= AFFECTED= SHARDS= KINDS=suite,checks NJ=0 TMIN=35 GIB=60 FJ=4 DJ=4 DATA= SLOW=false DTAG=data-v1
CIREF=main CCACHE=true BRANCH=main DRY=0 SLOWFLAG=
while [ $# -gt 0 ]; do
  case $1 in
    --cases) CASES=$2; shift 2 ;; --affected) AFFECTED=$2; shift 2 ;; --shards) SHARDS=$2; shift 2 ;;
    --kinds) KINDS=$2; shift 2 ;; --suite-jobs) NJ=$2; shift 2 ;; --target-min) TMIN=$2; shift 2 ;;
    --max-gib) GIB=$2; shift 2 ;; --files-jobs) FJ=$2; shift 2 ;; --diff-jobs) DJ=$2; shift 2 ;;
    --data) DATA=$2; shift 2 ;; --slow) SLOW=true; SLOWFLAG=--slow; shift ;; --data-tag) DTAG=$2; shift 2 ;;
    --ci-ref) CIREF=$2; shift 2 ;; --no-ccache) CCACHE=false; shift ;; --config-branch) BRANCH=$2; shift 2 ;;
    --dry-run) DRY=1; shift ;;
    -*) sed -n '3,30p' "$0"; exit 2 ;;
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
git -C "$REPO" fetch -q origin main 2> /dev/null || say "note: git fetch origin failed; origin/main as known locally"
BASE=$(git -C "$REPO" rev-parse origin/main)
TAG="cc-$(date +%Y%m%d-%H%M%S)-${SHA:0:8}"
ASSETS=() BUNDLE= CASES_ASSET=
TMPD=$(mktemp -d "${CPPWRF_SCRATCH:-$HOME/cppwrf_scratch}/cc_submit.XXXXXX")
trap 'rm -rf "$TMPD"' EXIT
upload() {  # FILE: an asset of the jobs release (public: the CircleCI jobs download it without credentials)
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
if [ ${#CASES} -gt 500 ]; then  # pipeline parameters hold at most 512 characters
  CASES_ASSET=$TAG.cases; tr ',' '\n' <<< "$CASES" > "$TMPD/$CASES_ASSET"
  upload "$TMPD/$CASES_ASSET"; ASSETS+=("$CASES_ASSET"); CASES=
fi
BODY=$(BRANCH=$BRANCH DEF=${CIRCLECI_DEFINITION_ID:-} SHA=$SHA BUNDLE=$BUNDLE CASES=$CASES CASES_ASSET=$CASES_ASSET \
  SHARDS=$SHARDS KINDS=$KINDS NJ=$NJ TMIN=$TMIN GIB=$GIB FJ=$FJ DJ=$DJ DATA=$DATA SLOW=$SLOW DTAG=$DTAG CIREF=$CIREF \
  CCACHE=$CCACHE TAG=$TAG py '
import json, os
e = os.environ
p = {"run": True, "ref": e["SHA"], "bundle": e["BUNDLE"], "cases": e["CASES"], "cases_asset": e["CASES_ASSET"],
     "shards": e["SHARDS"], "kinds": e["KINDS"], "suite_jobs": int(e["NJ"]), "target_min": int(e["TMIN"]),
     "max_gib": int(e["GIB"]), "files_jobs": int(e["FJ"]), "diff_jobs": int(e["DJ"]), "data": e["DATA"],
     "slow": e["SLOW"] == "true", "data_tag": e["DTAG"], "ci_ref": e["CIREF"], "ccache": e["CCACHE"] == "true",
     "tag": e["TAG"]}
if e["DEF"]:  # GitHub App projects: the pipeline definition, the config and checkout branch
    b = {"definition_id": e["DEF"], "config": {"branch": e["BRANCH"]}, "checkout": {"branch": e["BRANCH"]}, "parameters": p}
else:         # GitHub OAuth projects (slug gh/ORG/REPO)
    b = {"branch": e["BRANCH"], "parameters": p}
print(json.dumps(b))')
if [ -n "${CIRCLECI_DEFINITION_ID:-}" ]; then EP="/project/$SLUG/pipeline/run"; else EP="/project/$SLUG/pipeline"; fi
if [ $DRY = 1 ]; then say "(dry run) POST $API$EP"; echo "$BODY" | py 'import json,sys; print(json.dumps(json.load(sys.stdin), indent=1))'; exit 0; fi
R=$(api POST "$EP" "$BODY") || { say "trigger failed (assets left: ${ASSETS[*]:-none})"; exit 1; }
PID=$(echo "$R" | py 'import json,sys; print(json.load(sys.stdin)["id"])')
NUM=$(echo "$R" | py 'import json,sys; print(json.load(sys.stdin).get("number", ""))')
mkdir -p "$STATE"
[ ${#ASSETS[@]} = 0 ] || printf '%s\n' "${ASSETS[@]}" > "$STATE/$PID.assets"
echo "$TAG $SHA $PID $NUM" >> "$STATE/runs.txt"
say "commit ${SHA:0:8}, pipeline $NUM ($PID); tools/ci/circleci_submit.sh --status $PID"
