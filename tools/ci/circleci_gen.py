#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""The setup step of the CircleCI pipeline (.circleci/config.yml): plans a CPU suite run with the cppwrf-data
workflow's own plan.py (the job matrix of suite.yml) and continues the pipeline with one CircleCI job per matrix entry,
each running the cppwrf-data ci/job.sh of that entry in the same Debian 13 container, then gate.py and
tools/gcp/suite_status.sh on the merged logs.

  circleci_gen.py HOME [--dry-run]

HOME holds `ci` (a clone of Xassemblianist/cppwrf-data at the requested commit) and `src` (the CPPWRF commit under
test). The run's settings come from the environment (the pipeline parameters of .circleci/config.yml):
  REF BUNDLE CASES CASES_ASSET SHARDS KINDS SUITE_JOBS TARGET_MIN MAX_GIB MBPS FILES_JOBS DIFF_JOBS DATA SLOW DATA_TAG
  CCACHE TAG (and SPEED, default 1: the recorded case times are divided by it; gitlab_gen.py uses this too)
Writes HOME/continue.json (the continuation configuration; JSON is YAML) and HOME/plan/ (the filtered plan) and, unless
--dry-run, posts the configuration to the continue-a-pipeline endpoint with CIRCLE_CONTINUATION_KEY.

Differences from GitHub Actions, all forced by CircleCI's Free plan (a job runs at most 1 hour; 4 vCPU / 15 GB
machines with a 150 GB disk): the number of suite jobs is chosen so that each job's estimate (recorded case times plus
its data at MBPS) stays under TARGET_MIN minutes (SUITE_JOBS 0) and each job's data under MAX_GIB; the differential
and ctest job (kind diff) only runs when KINDS names it. KINDS: the job kinds to run (suite, checks, files,
idealfiles, diff; checks always runs: suite_status.sh needs the translator tests and the self-test). SHARDS: matrix job
names or shell patterns (suite-0*, files-*) to keep, comma-separated; empty keeps all of KINDS.
"""
import base64
import fnmatch
import gzip
import io
import json
import math
import os
import subprocess
import sys
import tarfile
import time
import urllib.request

DATA_REPO = "Xassemblianist/cppwrf-data"
# the tar releases after DATA_TAG (a GitHub release holds at most 1000 assets: data-v1 is full): a tar comes from the
# first release that has it (cppwrf-data's ci/fetch_data.sh, DATA_EXTRA_TAGS: the same default)
DATA_EXTRA_TAGS = "data-v3"
SRC_REPO = "Xassemblianist/CPPWRF"
IMAGE = "ubuntu-2404:current"  # CircleCI Linux VM image (docker preinstalled); the jobs run in debian:13 inside it
KINDS_ALL = ("suite", "checks", "files", "idealfiles", "diff")

# the pipeline parameters of .circleci/config.yml: a continuation configuration must declare every parameter the
# pipeline was triggered with (the values are not used here: the plan below is written into the jobs)
PARAMS = {
    "run": ("boolean", False), "ref": ("string", ""), "bundle": ("string", ""), "cases": ("string", ""),
    "cases_asset": ("string", ""), "shards": ("string", ""), "kinds": ("string", "suite,checks"),
    "suite_jobs": ("integer", 0), "target_min": ("integer", 35), "max_gib": ("integer", 60), "mbps": ("integer", 60),
    "files_jobs": ("integer", 4), "diff_jobs": ("integer", 4), "data": ("string", ""), "slow": ("boolean", False),
    "data_tag": ("string", "data-v1"), "ci_ref": ("string", "main"), "ccache": ("boolean", True), "tag": ("string", ""),
}


def env(k, d=""):
    return os.environ.get(k, d).strip()


def merge_release_meta(tars_text, index_bytes, extra_tags, fetch_=None):
    """TARS.txt and INDEX.tsv (uncompressed) of the first tar release, with the rows of the extra releases' tars that
    no earlier release has (a release that does not exist: left out). Returns (TARS.txt text, INDEX.tsv bytes)."""
    fetch_ = fetch_ or fetch
    have = {ln.split()[0] for ln in (tars_text or "").splitlines() if ln.split()}
    tars_out, index_out = tars_text or "", index_bytes or b""
    for tag in [t for t in extra_tags.replace(" ", "").split(",") if t]:
        base = f"https://github.com/{DATA_REPO}/releases/download/{tag}"
        t = fetch_(f"{base}/TARS.txt")
        if t is None:
            continue
        new = [ln for ln in t.splitlines() if ln.split() and ln.split()[0] not in have]
        names = {ln.split()[0] for ln in new}
        have |= names
        if new:
            tars_out += ("" if not tars_out or tars_out.endswith("\n") else "\n") + "\n".join(new) + "\n"
        idx = fetch_(f"{base}/INDEX.tsv.gz", binary=True)
        if idx and index_out:
            rows = [r for r in gzip.decompress(idx).split(b"\n") if r and r.split(b"\t")[0].decode() in names]
            if rows:
                index_out += (b"" if index_out.endswith(b"\n") else b"\n") + b"\n".join(rows) + b"\n"
    return tars_out, index_out


def fetch(url, binary=False):
    for i in range(5):
        try:
            with urllib.request.urlopen(url, timeout=120) as r:
                b = r.read()
                return b if binary else b.decode()
        except urllib.error.HTTPError as e:
            if e.code == 404:
                return None
        except Exception:  # noqa: BLE001
            pass
        time.sleep(5 * (i + 1))
    return None


def plan_tar_b64(plan_dir):
    """the plan directory as a base64 tar.gz (written into the gate job's script)"""
    buf = io.BytesIO()
    with tarfile.open(fileobj=buf, mode="w:gz") as t:
        t.add(plan_dir, arcname="plan")
    return base64.b64encode(buf.getvalue()).decode()


def plan_jobs(home, prog="circleci_gen", target_default="35", max_gib_default="60", warn_min=55,
              limit="CircleCI's Free plan stops a job after 1 hour", info_name="circleci.txt"):
    """plan.py with the run's settings (the environment), filtered by KINDS / SHARDS; shared with gitlab_gen.py"""
    ci, src = os.path.join(home, "ci"), os.path.join(home, "src")
    plan_py = os.path.join(ci, "ci", "plan.py")
    sha = subprocess.check_output(["git", "-C", src, "rev-parse", "HEAD"], text=True).strip()
    ci_sha = subprocess.check_output(["git", "-C", ci, "rev-parse", "HEAD"], text=True).strip()
    subject = subprocess.check_output(["git", "-C", src, "log", "-1", "--format=%H %s"], text=True).strip()
    tag = env("DATA_TAG", "data-v1")
    base = f"https://github.com/{DATA_REPO}/releases/download/{tag}"
    kinds = {k for k in env("KINDS", "suite,checks").replace(" ", "").split(",") if k} | {"checks"}
    bad = kinds - set(KINDS_ALL)
    if bad:
        sys.exit(f"{prog}: unknown kinds {sorted(bad)} (known: {', '.join(KINDS_ALL)})")
    cases = env("CASES")
    if env("CASES_ASSET"):  # a case list longer than a pipeline parameter (512 characters): a jobs release asset
        t = fetch(f"https://github.com/{DATA_REPO}/releases/download/jobs/{env('CASES_ASSET')}")
        if t is None:
            sys.exit(f"{prog}: no jobs asset {env('CASES_ASSET')}")
        cases = ",".join(x for x in t.replace(",", "\n").split() if x)

    # the plan step of suite.yml (its arguments, its data release metadata)
    os.makedirs(os.path.join(home, "meta"), exist_ok=True)
    tars_txt, index_tsv = os.path.join(home, "meta", "TARS.txt"), os.path.join(home, "meta", "INDEX.tsv")
    layout = fetch(f"{base}/LAYOUT") or ""
    idx = fetch(f"{base}/INDEX.tsv.gz", binary=True)
    tars_text, index_bytes = fetch(f"{base}/TARS.txt") or "", gzip.decompress(idx) if idx else b""
    if not layout.startswith("packs"):  # a tar release: the extra tar releases' tars too
        tars_text, index_bytes = merge_release_meta(tars_text, index_bytes, env("DATA_EXTRA_TAGS", DATA_EXTRA_TAGS))
    open(tars_txt, "w").write(tars_text)
    open(index_tsv, "wb").write(index_bytes)
    times_txt = os.path.join(ci, "ci", "times.txt")
    speed = float(env("SPEED", "1") or 1)
    if speed != 1 and os.path.exists(times_txt):  # runners faster than GitHub's 4 vCPU: the recorded times / SPEED
        scaled = os.path.join(home, "meta", "times.txt")
        with open(scaled, "w") as f:
            for line in open(times_txt):
                x = line.split()
                f.write(f"{x[0]} {float(x[1]) / speed:.1f}\n" if len(x) == 2 else line)
        times_txt = scaled
    args = ["--tars", tars_txt, "--times", times_txt]
    if os.path.getsize(index_tsv):
        args += ["--index", index_tsv]
    if layout.startswith("packs"):
        args += ["--layout", "packs"]
        for line in layout.splitlines()[1:]:
            f = line.split()
            if len(f) == 2:
                args += [f"--{f[0]}", f[1]]
    if "diff" in kinds:
        args += ["--diff-jobs", str(int(env("DIFF_JOBS", "4")))]
    if cases:
        args += ["--cases", cases]
    full = bool(kinds & {"files", "idealfiles", "diff"})
    if full:
        args += ["--full", "--files-jobs", str(int(env("FILES_JOBS", "4")))]
    if env("DATA"):
        args += ["--data", env("DATA")]
    if env("SLOW") == "true":
        args += ["--slow"]
    args += ["--max-gib", str(int(env("MAX_GIB", max_gib_default))), "--mbps", str(int(env("MBPS", "60")))]
    plan_dir = os.path.join(home, "plan")

    def plan(n):
        r = subprocess.run([sys.executable, plan_py, src, plan_dir, "--suite-jobs", str(n)] + args,
                           capture_output=True, text=True)
        if r.returncode:
            sys.exit(f"{prog}: plan.py failed\n{r.stdout}{r.stderr}")
        m = json.load(open(os.path.join(plan_dir, "matrix.json")))["include"]
        worst = max([j.get("est", 0) for j in m if j["kind"] == "suite"] or [0]) / 60
        return worst, r.stderr

    target = float(env("TARGET_MIN", target_default))
    if int(env("SUITE_JOBS", "0")) > 0:
        n = int(env("SUITE_JOBS"))
    else:  # the fewest suite jobs whose longest estimate fits TARGET_MIN; else the N with the shortest longest job
        worst, _ = plan(1)
        ncases = sum(1 for x in open(os.path.join(plan_dir, "expected.txt")) if x.strip())
        tried, n = {}, max(1, math.ceil(worst / target))
        while True:
            n = min(n, max(1, ncases))
            tried[n], _ = plan(n)
            if tried[n] <= target or n >= ncases:
                break
            n = max(n + 1, int(n * 1.15))
        if tried[n] > target:
            n = min(tried, key=lambda k: (tried[k], k))
    worst, log = plan(n)
    print(f"suite jobs {n}: longest estimate {worst:.1f} min (target {target:g})")
    print(log, end="")
    if worst > warn_min:
        print(f"WARNING: a suite job's estimate is {worst:.1f} min; {limit}")

    # keep KINDS and SHARDS; the expected cases are those of the suite jobs kept
    m = json.load(open(os.path.join(plan_dir, "matrix.json")))["include"]
    pats = [p for p in env("SHARDS").replace(" ", "").split(",") if p]
    keep = [j for j in m if j["kind"] in kinds and
            (j["kind"] == "checks" or not pats or any(fnmatch.fnmatchcase(j["name"], p) for p in pats))]
    if not [j for j in keep if j["kind"] != "checks"]:
        sys.exit(f"{prog}: no job left after KINDS / SHARDS")
    expected = [c for j in keep if j["kind"] == "suite" for c in j["cases"].split(",") if c]
    whole = len(keep) == len(m)  # every job of the plan: suite_status.sh judges it as ci_submit.sh does
    json.dump({"include": keep}, open(os.path.join(plan_dir, "matrix.json"), "w"))
    open(os.path.join(plan_dir, "expected.txt"), "w").write("".join(c + "\n" for c in expected))
    open(os.path.join(plan_dir, "commit.txt"), "w").write(subject + "\n")
    open(os.path.join(plan_dir, info_name), "w").write(
        f"commit {sha}\ncppwrf-data {ci_sha}\ndata {tag}\nkinds {','.join(sorted(kinds))}\nshards {env('SHARDS')}\n"
        f"suite jobs {n} (planned), jobs {len(keep)} of {len(m)}\nplan.py {' '.join(args[4:])}\n")
    if whole and not cases and "diff" in kinds:
        st_cases, st_files = "", "0"  # the full suite (ci_submit.sh without --cases)
    else:
        st_cases = ",".join(expected)
        st_files = "1" if {"files", "idealfiles"} <= {j["kind"] for j in keep} else "0"
    plan_b64 = plan_tar_b64(plan_dir)
    for j in keep:
        print(f"  {j['name']:12s} {j['kind']:10s} {j.get('est', 0) / 60:5.1f} min  "
              f"{len(j['cases'].split(',')) if j['cases'] else 0:3d} cases  {j['tars']}")

    return dict(sha=sha, ci_sha=ci_sha, tag=tag, kinds=kinds, keep=keep, plan_b64=plan_b64, st_cases=st_cases,
                st_files=st_files, n=n)


def main():
    home = sys.argv[1]
    dry = "--dry-run" in sys.argv
    p = plan_jobs(home)
    sha, ci_sha, tag, keep = p["sha"], p["ci_sha"], p["tag"], p["keep"]
    plan_b64, st_cases, st_files = p["plan_b64"], p["st_cases"], p["st_files"]
    cfg = config(sha, ci_sha, env("BUNDLE"), tag, keep, plan_b64, st_cases, st_files, env("CCACHE", "true") == "true")
    out = os.path.join(home, "continue.json")
    json.dump(cfg, open(out, "w"), indent=1)
    print(f"{out}: {os.path.getsize(out)} bytes, {len(keep)} work jobs")
    if dry:
        return
    body = json.dumps({"continuation-key": os.environ["CIRCLE_CONTINUATION_KEY"],
                       "configuration": open(out).read()}).encode()
    req = urllib.request.Request("https://circleci.com/api/v2/pipeline/continue", data=body, method="POST",
                                 headers={"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(req, timeout=120) as r:
            print("continued:", r.status, r.read().decode()[:300])
    except urllib.error.HTTPError as e:
        sys.exit(f"circleci_gen: continue failed: {e.code} {e.read().decode()[:2000]}")


# ------------------------------------------------------------------------------------------------ the configuration
SOURCE = r"""set -euo pipefail
mkdir -p ~/w ~/ws/logs/logs-build ~/ws/ci && cd ~/w
git clone -q https://github.com/{data_repo} ci && git -C ci checkout -q --detach {ci_sha}
git clone -q https://github.com/{src_repo} srcgit
if [ -n "{bundle}" ]; then
  curl -fsSL --retry 5 -o job.bundle "https://github.com/{data_repo}/releases/download/jobs/{bundle}"
  git -C srcgit bundle verify ../job.bundle
  git -C srcgit fetch -q ../job.bundle "refs/heads/ci:refs/heads/ci-under-test"
fi
git -C srcgit checkout -q --detach {sha}
git -C srcgit log -1 --format='%H %s'
git -C srcgit archive --format=tar.gz -o "$HOME/w/src.tar.gz" HEAD
rm -rf srcgit job.bundle; mkdir -p src && tar xzf src.tar.gz -C src
cp src.tar.gz ~/ws/; cp -r ci/ci ~/ws/ci/
docker pull -q debian:13 > /dev/null
docker inspect --format '{{{{index .RepoDigests 0}}}}' debian:13 | tee ~/ws/image.txt
mkdir -p ~/w/.ccache
"""

BUILD = r"""set +e
cd ~/w
docker run --rm -v "$HOME/w:/w" "$(cat ~/ws/image.txt)" bash /w/ci/ci/job.sh build
st=$?
sudo chown -R "$(id -u):$(id -g)" ~/w
L=~/ws/logs/logs-build
cp out/*.log out/*.out out/*.txt "$L/" 2> /dev/null; echo $st > "$L/status.txt"
cat out/setup.out out/versions.txt; tail -3 out/cmake.log; tail -3 out/cmake_sp.log 2> /dev/null
mkdir -p ~/ws/out ~/ws/build/src/init_real
cp out/versions.txt ~/ws/out/ 2> /dev/null
cp build/cppwrf ~/ws/build/ 2> /dev/null
[ -f build/src/init_real/cppwrf_real ] && cp build/src/init_real/cppwrf_real ~/ws/build/src/init_real/
[ -f build_sp/cppwrf ] && mkdir -p ~/ws/build_sp && cp build_sp/cppwrf ~/ws/build_sp/
exit 0
"""

WORK = r"""set +e
mkdir -p ~/w && cd ~/w
cp -r ~/ws/ci ~/ws/build . && { [ ! -d ~/ws/build_sp ] || cp -r ~/ws/build_sp .; }
mkdir -p src && tar xzf ~/ws/src.tar.gz -C src
chmod +x build/cppwrf; [ ! -f build_sp/cppwrf ] || chmod +x build_sp/cppwrf
[ ! -f build/src/init_real/cppwrf_real ] || chmod +x build/src/init_real/cppwrf_real
docker image prune -af > /dev/null 2>&1; df -h "$HOME"
IMG=$(cat ~/ws/image.txt); docker pull -q "$IMG" > /dev/null
docker run --rm -v "$HOME/w:/w" -e DATA_REPO -e DATA_TAG "$IMG" bash /w/ci/ci/job.sh "$KIND" "${CASES:--}" "$TARS"
st=$?
sudo chown -R "$(id -u):$(id -g)" ~/w
L=~/wsout/logs/logs-$SHARD; mkdir -p "$L"
cp out/*.log out/*.out out/*.txt "$L/" 2> /dev/null; echo $st > "$L/status.txt"
cat out/setup.out 2> /dev/null; cat out/versions.txt out/data.txt 2> /dev/null
grep -hE "^(SUITE|PASS|FAIL|SKIP|exit)" out/*.log 2> /dev/null | tail -60
df -h "$HOME"
exit 0
"""

GATE = r"""set +e
cd ~
echo '{plan_b64}' | base64 -d | tar xzf -
mkdir -p ws/logs results src
[ -f ws/src.tar.gz ] && tar xzf ws/src.tar.gz -C src
[ -f ws/ci/ci/gate.py ] || {{ echo "gate: the build job left no workspace (its source step failed)"; exit 1; }}
python3 ws/ci/ci/gate.py ws/logs plan results
cp plan/* results/
cp ws/logs/logs-build/cmake.log results/ 2> /dev/null || echo "build: no cmake.log" >> results/setup.out
sed 's/^/build: /' ws/logs/logs-build/setup.out >> results/setup.out 2> /dev/null
for d in ws/logs/logs-*; do
  [ -d "$d" ] || continue
  n=${{d#ws/logs/logs-}}; mkdir -p "results/jobs/$n"; cp "$d"/* "results/jobs/$n/" 2> /dev/null
  s=$(cat "$d/status.txt" 2> /dev/null || echo none)
  [ "$s" = 0 ] || echo "$n: job status $s" >> results/setup.out
done
[ -f ws/logs/logs-build/status.txt ] || echo "build: did not finish" >> results/setup.out
bash src/tools/gcp/suite_status.sh results "{cases}" "{files}" | tee results/summary.txt
st=${{PIPESTATUS[0]}}
echo "status $st" >> results/summary.txt
tar czf results.tgz results
exit $st
"""


def config(sha, ci_sha, bundle, data_tag, jobs, plan_b64, st_cases, st_files, ccache):
    machine = {"machine": {"image": IMAGE}, "resource_class": "large"}
    week = time.strftime("%G-%V")
    fill = dict(data_repo=DATA_REPO, src_repo=SRC_REPO, ci_sha=ci_sha, sha=sha, bundle=bundle)
    build_steps = [{"run": {"name": "source, CI scripts, image", "command": SOURCE.format(**fill)}}]
    if ccache:  # one ccache per ISO week (keys are immutable: the week's first build saves it)
        build_steps.append({"restore_cache": {"keys": [f"ccache-cpu-{week}", "ccache-cpu-"]}})
    build_steps.append({"run": {"name": "build (Debian 13 container)", "no_output_timeout": "55m", "command": BUILD}})
    if ccache:
        build_steps.append({"save_cache": {"key": f"ccache-cpu-{week}", "paths": ["~/w/.ccache"]}})
    build_steps += [{"persist_to_workspace": {"root": "~/ws", "paths": ["."]}},
                    {"store_artifacts": {"path": "~/ws/logs/logs-build", "destination": "logs-build"}},
                    {"run": {"name": "status", "command": 'exit "$(cat ~/ws/logs/logs-build/status.txt 2> /dev/null || echo 1)"'}}]
    work_steps = [{"attach_workspace": {"at": "~/ws"}}]
    has_diff = any(j["kind"] == "diff" for j in jobs)
    if has_diff and ccache:
        work_steps.append({"when": {"condition": {"equal": ["diff", "<< parameters.kind >>"]},
                                    "steps": [{"restore_cache": {"keys": [f"ccache-diff-{week}", "ccache-diff-"]}}]}})
    work_steps.append({"run": {"name": "<< parameters.kind >> << parameters.shard >> (Debian 13 container)",
                               "no_output_timeout": "55m",
                               "environment": {"KIND": "<< parameters.kind >>", "CASES": "<< parameters.cases >>",
                                               "TARS": "<< parameters.tars >>", "SHARD": "<< parameters.shard >>",
                                               "DATA_REPO": DATA_REPO, "DATA_TAG": data_tag},
                               "command": WORK}})
    if has_diff and ccache:
        work_steps.append({"when": {"condition": {"equal": ["diff", "<< parameters.kind >>"]},
                                    "steps": [{"save_cache": {"key": f"ccache-diff-{week}", "paths": ["~/w/.ccache"]}}]}})
    work_steps += [{"persist_to_workspace": {"root": "~/wsout", "paths": ["logs"]}},
                   {"store_artifacts": {"path": "~/wsout/logs", "destination": "logs"}},
                   {"run": {"name": "status",
                            "command": 'exit "$(cat ~/wsout/logs/logs-<< parameters.shard >>/status.txt 2> /dev/null || echo 1)"'}}]
    gate_steps = [{"attach_workspace": {"at": "~/ws"}},
                  {"run": {"name": "gate", "command": GATE.format(plan_b64=plan_b64, cases=st_cases, files=st_files)}},
                  {"store_artifacts": {"path": "~/results.tgz", "destination": "results.tgz"}},
                  {"store_artifacts": {"path": "~/results", "destination": "results"}}]
    wf = [{"build": {}}]
    for j in jobs:
        wf.append({"work": {"name": j["name"], "shard": j["name"], "kind": j["kind"], "cases": j["cases"],
                            "tars": j["tars"], "requires": ["build"]}})
    wf.append({"gate": {"requires": [{"build": "terminal"}] + [{j["name"]: "terminal"} for j in jobs]}})
    return {
        "version": 2.1,
        "parameters": {k: {"type": t, "default": d} for k, (t, d) in PARAMS.items()},
        "jobs": {
            "build": dict(machine, steps=build_steps),
            "work": dict(machine, parameters={k: {"type": "string", "default": ""} for k in
                                              ("shard", "kind", "cases", "tars")}, steps=work_steps),
            "gate": {"docker": [{"image": "cimg/python:3.13"}], "resource_class": "small", "steps": gate_steps},
        },
        "workflows": {"suite": {"jobs": wf}},
    }


if __name__ == "__main__":
    main()
