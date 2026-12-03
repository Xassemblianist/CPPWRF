#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""The plan job of the GitLab CI pipeline (.gitlab-ci.yml): plans a CPU suite run with the cppwrf-data workflow's own
plan.py (through circleci_gen.plan_jobs, the same filtering by KINDS / SHARDS) and writes a child pipeline with one
GitLab job per matrix entry, each running the cppwrf-data ci/job.sh of that entry directly in the Debian 13 image
(pinned by digest), then gate.py and tools/gcp/suite_status.sh on the merged logs.

  gitlab_gen.py HOME [--dry-run]

HOME holds `ci` (a clone of Xassemblianist/cppwrf-data at the requested commit) and `src` (the CPPWRF commit under
test). The run's settings come from the environment (the pipeline inputs of .gitlab-ci.yml):
  REF BUNDLE CASES CASES_ASSET SHARDS KINDS SUITE_JOBS TARGET_MIN MAX_GIB MBPS SPEED FILES_JOBS DIFF_JOBS DATA SLOW
  DATA_TAG CCACHE RUNNER TAG
Writes HOME/child.yml (the child pipeline; JSON is YAML) and HOME/plan/ (the filtered plan). --dry-run only adds a
summary of the jobs (the plan job does nothing else either: GitLab starts the child pipeline from the artifact).

Sizing (GitLab.com hosted runners): a job runs at most 3 hours on any hosted runner; saas-linux-xlarge-amd64 and
-2xlarge-amd64 have a 200 GB disk (16 / 32 vCPU). In a public project of the GitLab for Open Source program every
hosted Linux runner is billed at cost factor 0.5 (the lower of the runner's factor and 0.5), so the largest runner
(RUNNER, default saas-linux-2xlarge-amd64) costs the same per minute as the smallest. TARGET_MIN (default 120) bounds
the longest suite job's estimate (case times recorded on GitHub's 4-vCPU runners divided by SPEED, plus its data at
MBPS); MAX_GIB (default 100) bounds its data (a files job adds parts at its peak). The differential / ctest job
fits one job (DIFF_JOBS default 1).
"""
import json
import os
import sys
import time
import urllib.request

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import circleci_gen as cg  # noqa: E402  (plan_jobs, env, DATA_REPO, SRC_REPO)

LIGHT = "saas-linux-small-amd64"  # gate (bash, gate.py): runs on the smallest runner
RUNNERS = ("saas-linux-small-amd64", "saas-linux-medium-amd64", "saas-linux-large-amd64", "saas-linux-xlarge-amd64",
           "saas-linux-2xlarge-amd64")
MAX_YAML = 1_800_000  # GitLab.com: a CI configuration file of at most 2 MB


def debian_digest():
    """debian:13 pinned by its manifest list digest (what `docker inspect` gives as RepoDigests[0])"""
    for i in range(5):
        try:
            t = json.load(urllib.request.urlopen("https://auth.docker.io/token?service=registry.docker.io"
                                                 "&scope=repository:library/debian:pull", timeout=60))["token"]
            r = urllib.request.Request(
                "https://registry-1.docker.io/v2/library/debian/manifests/13", method="HEAD",
                headers={"Authorization": f"Bearer {t}",
                         "Accept": "application/vnd.oci.image.index.v1+json, "
                                   "application/vnd.docker.distribution.manifest.list.v2+json"})
            with urllib.request.urlopen(r, timeout=60) as x:
                d = x.headers["Docker-Content-Digest"]
                if d and d.startswith("sha256:"):
                    return f"debian@{d}"
        except Exception:  # noqa: BLE001
            pass
        time.sleep(5 * (i + 1))
    sys.exit("gitlab_gen: cannot resolve the digest of debian:13")


# ------------------------------------------------------------------------------------------------ the job scripts
# All jobs: GIT_STRATEGY none (the code under test comes from GitHub, as in suite.yml); /w (job.sh's workspace) is a
# link to $CI_PROJECT_DIR/w so that artifacts and caches (paths inside the project directory) reach it.
BUILD = r"""set -euo pipefail
P=$CI_PROJECT_DIR
apt-get -qq update > /dev/null && apt-get -qq install -y git curl ca-certificates > /dev/null
mkdir -p "$P/w/.ccache" "$P/ws/ci" "$P/logs/logs-build" && ln -sfn "$P/w" /w && cd /w
git clone -q https://github.com/{data_repo} ci && git -C ci checkout -q --detach {ci_sha}
git clone -q https://github.com/{src_repo} srcgit
if [ -n "{bundle}" ]; then
  curl -fsSL --retry 5 -o job.bundle "https://github.com/{data_repo}/releases/download/jobs/{bundle}"
  git -C srcgit bundle verify ../job.bundle
  git -C srcgit fetch -q ../job.bundle "refs/heads/ci:refs/heads/ci-under-test"
fi
git -C srcgit checkout -q --detach {sha}
git -C srcgit log -1 --format='%H %s'
git -C srcgit archive --format=tar.gz -o /w/src.tar.gz HEAD
rm -rf srcgit job.bundle; mkdir -p src && tar xzf src.tar.gz -C src
cp src.tar.gz "$P/ws/"; cp -r ci/ci "$P/ws/ci/"; echo "{image}" > "$P/ws/image.txt"
set +e
bash /w/ci/ci/job.sh build
st=$?
L=$P/logs/logs-build
cp out/*.log out/*.out out/*.txt "$L/" 2> /dev/null; echo $st > "$L/status.txt"
cat out/setup.out out/versions.txt; tail -3 out/cmake.log; tail -3 out/cmake_sp.log 2> /dev/null
mkdir -p "$P/ws/out" "$P/ws/build/src/init_real"
cp out/versions.txt "$P/ws/out/" 2> /dev/null
cp build/cppwrf "$P/ws/build/" 2> /dev/null
[ -f build/src/init_real/cppwrf_real ] && cp build/src/init_real/cppwrf_real "$P/ws/build/src/init_real/"
[ -f build_sp/cppwrf ] && mkdir -p "$P/ws/build_sp" && cp build_sp/cppwrf "$P/ws/build_sp/"
exit $st
"""

WORK = r"""set +e
P=$CI_PROJECT_DIR
mkdir -p "$P/w" && ln -sfn "$P/w" /w && cd /w
cp -r "$P/ws/ci" "$P/ws/build" . && { [ ! -d "$P/ws/build_sp" ] || cp -r "$P/ws/build_sp" .; }
mkdir -p src && tar xzf "$P/ws/src.tar.gz" -C src
chmod +x build/cppwrf; [ ! -f build_sp/cppwrf ] || chmod +x build_sp/cppwrf
[ ! -f build/src/init_real/cppwrf_real ] || chmod +x build/src/init_real/cppwrf_real
rm -rf "$P/ws"; df -h /w/
bash /w/ci/ci/job.sh "$KIND" "${CASES:--}" "$TARS"
st=$?
L=$P/logs/logs-$SHARD; mkdir -p "$L"
cp out/*.log out/*.out out/*.txt "$L/" 2> /dev/null; echo $st > "$L/status.txt"
cat out/setup.out 2> /dev/null; cat out/versions.txt out/data.txt 2> /dev/null
grep -hE "^(SUITE|PASS|FAIL|SKIP|exit)" out/*.log 2> /dev/null | tail -60
df -h /w/
rm -rf /w/data /w/scratch /w/parts /w/wrfb  # nothing of it is kept; less for the runner to scan
exit $st
"""

GATE = r"""set +e
P=$CI_PROJECT_DIR; cd "$P"
echo '{plan_b64}' | base64 -d | tar xzf -
mkdir -p logs results src
[ -f ws/src.tar.gz ] && tar xzf ws/src.tar.gz -C src
[ -f ws/ci/ci/gate.py ] || {{ echo "gate: the build job left no artifacts (its source step failed)"; exit 1; }}
python3 ws/ci/ci/gate.py logs plan results
cp plan/* results/
cp logs/logs-build/cmake.log results/ 2> /dev/null || echo "build: no cmake.log" >> results/setup.out
sed 's/^/build: /' logs/logs-build/setup.out >> results/setup.out 2> /dev/null
for d in logs/logs-*; do
  [ -d "$d" ] || continue
  n=${{d#logs/logs-}}; mkdir -p "results/jobs/$n"; cp "$d"/* "results/jobs/$n/" 2> /dev/null
  s=$(cat "$d/status.txt" 2> /dev/null || echo none)
  [ "$s" = 0 ] || echo "$n: job status $s" >> results/setup.out
done
[ -f logs/logs-build/status.txt ] || echo "build: did not finish" >> results/setup.out
bash src/tools/gcp/suite_status.sh results "{cases}" "{files}" | tee results/summary.txt
st=${{PIPESTATUS[0]}}
echo "status $st" >> results/summary.txt
tar czf results.tgz results
exit $st
"""


def config(p, bundle, image, runner, ccache):
    sha, ci_sha, keep = p["sha"], p["ci_sha"], p["keep"]
    week = time.strftime("%G-%V")
    fill = dict(data_repo=cg.DATA_REPO, src_repo=cg.SRC_REPO, ci_sha=ci_sha, sha=sha, bundle=bundle, image=image)
    heavy = {"image": image, "tags": [runner], "timeout": "3h"}
    build = dict(heavy, stage="build", timeout="2h", script=[BUILD.format(**fill)],
                 artifacts={"when": "always", "expire_in": "2 days", "paths": ["ws/", "logs/logs-build/"]})
    if ccache:  # one ccache per ISO week (the build saves it back; later weeks start from the newest one)
        build["cache"] = [{"key": f"ccache-cpu-{week}", "fallback_keys": ["ccache-cpu"], "paths": ["w/.ccache/"],
                           "when": "always"}]
    jobs = {"build": build}
    for j in keep:
        w = dict(heavy, stage="work", needs=[{"job": "build", "artifacts": True}],
                 variables={"KIND": j["kind"], "CASES": j["cases"], "TARS": j["tars"], "SHARD": j["name"]},
                 script=[WORK],
                 artifacts={"when": "always", "expire_in": "14 days", "paths": [f"logs/logs-{j['name']}/"]})
        if j["kind"] == "diff" and ccache:
            w["cache"] = [{"key": f"ccache-diff-{week}", "fallback_keys": ["ccache-diff"], "paths": ["w/.ccache/"],
                           "when": "always"}]
        if j["name"] in jobs:
            sys.exit(f"gitlab_gen: duplicate job name {j['name']}")
        jobs[j["name"]] = w
    # the gate: last stage, when: always, no `needs` (GitLab allows at most 50 needs per job): it receives the
    # artifacts of every job of the earlier stages (the build's ws/ and every job's logs/logs-NAME)
    jobs["gate"] = {"stage": "gate", "image": "python:3.13", "tags": [LIGHT], "timeout": "30m", "when": "always",
                    "script": [GATE.format(plan_b64=p["plan_b64"], cases=p["st_cases"], files=p["st_files"])],
                    "artifacts": {"when": "always", "expire_in": "30 days", "paths": ["results.tgz", "results/"]}}
    return dict({
        "workflow": {"rules": [{"if": '$CI_PIPELINE_SOURCE == "parent_pipeline"'}]},
        "stages": ["build", "work", "gate"],
        "variables": {"GIT_STRATEGY": "none", "DATA_REPO": cg.DATA_REPO, "DATA_TAG": p["tag"]},
    }, **jobs)


def main():
    home = sys.argv[1]
    dry = "--dry-run" in sys.argv
    runner = cg.env("RUNNER", RUNNERS[-1]) or RUNNERS[-1]
    if runner not in RUNNERS:
        sys.exit(f"gitlab_gen: unknown runner {runner} (known: {', '.join(RUNNERS)})")
    for k, v in (("FILES_JOBS", "2"), ("DIFF_JOBS", "1")):  # the defaults of .gitlab-ci.yml (circleci_gen: 4, 4)
        os.environ[k] = os.environ.get(k, "").strip() or v
    p = cg.plan_jobs(home, prog="gitlab_gen", target_default="120", max_gib_default="100", warn_min=170,
                     limit="GitLab.com's hosted runners stop a job after 3 hours", info_name="gitlab.txt")
    image = debian_digest()
    with open(os.path.join(home, "plan", "gitlab.txt"), "a") as f:
        f.write(f"image {image}\nrunner {runner}\nspeed {cg.env('SPEED', '1')}\n")
    p["plan_b64"] = cg.plan_tar_b64(os.path.join(home, "plan"))
    cfg = config(p, cg.env("BUNDLE"), image, runner, cg.env("CCACHE", "true") == "true")
    out = os.path.join(home, "child.yml")
    with open(out, "w") as f:
        json.dump(cfg, f, indent=1)
    size = os.path.getsize(out)
    print(f"{out}: {size} bytes, {len(p['keep'])} work jobs on {runner}, image {image}")
    if size > MAX_YAML:
        sys.exit(f"gitlab_gen: the child configuration is {size} bytes (GitLab.com reads at most 2 MB); "
                 "use fewer jobs (SHARDS) or a larger TARGET_MIN")
    if dry:
        st = {k: v for k, v in cfg.items() if k not in ("workflow", "stages", "variables")}
        print(f"dry run: {len(st)} jobs ({', '.join(list(st)[:6])}{' ...' if len(st) > 6 else ''})")


if __name__ == "__main__":
    main()
