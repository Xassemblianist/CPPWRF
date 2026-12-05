#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""The child pipeline of a CPPMPAS CPU suite run on GitLab (.gitlab-ci.yml): one test job per entry of the plan
(CPPMPAS ci/plan.py: plan/matrix.json, the jobs of .github/workflows/cpu_suite.yml), then the verdict job.

  gen.py PLAN_DIR OUT.yml

Settings from the environment (the build job's): PARENT_PIPELINE_ID, IMAGE_SHA256, COMMIT, LABELS, CASES,
MAX_PARALLEL, RUNNER, TAG.

At most MAX_PARALLEL (<= 10) test jobs run at once: GitLab has no max-parallel for a set of jobs, so the jobs are
dealt (longest estimate first) to MAX_PARALLEL lanes, and each job of a lane needs the one before it (`when: always`:
it runs whatever the earlier one's outcome). A job's timeout is the plan's timeout_min, at most 175 minutes (a hosted
runner stops a job at 180).
"""
import json
import os
import sys

MAX_LANES = 10
MAX_TIMEOUT_MIN = 175
DOCKER = "docker:27.5.1"
DIND = "docker:27.5.1-dind"
TOOLS = "bash coreutils curl git zstd tar gawk python3 su-exec findutils"


def main():
    plan, out = sys.argv[1], sys.argv[2]
    e = os.environ
    matrix = json.load(open(os.path.join(plan, "matrix.json")))["include"]
    lanes = max(1, min(MAX_LANES, int(e.get("MAX_PARALLEL") or MAX_LANES)))
    runner = e["RUNNER"]
    parent = e["PARENT_PIPELINE_ID"]
    order = sorted(matrix, key=lambda m: -m["estimate_s"])
    load = [0] * lanes
    last = [None] * lanes
    jobs = {}
    names = set()
    for m in order:
        name = f"test {m['name']}"
        if name in names:
            sys.exit(f"gen.py: duplicate job {name}")
        names.add(name)
        lane = min(range(lanes), key=lambda i: (load[i], i))
        load[lane] += m["estimate_s"]
        needs = [{"pipeline": parent, "job": "build", "artifacts": True}]
        if last[lane]:
            needs.append({"job": last[lane], "artifacts": False})
        last[lane] = name
        refs = " ".join(m[f"ref{i}"] for i in range(1, 7) if m.get(f"ref{i}"))
        jobs[name] = {
            "stage": "test", "image": DOCKER, "services": [DIND], "tags": [runner],
            "timeout": f"{min(MAX_TIMEOUT_MIN, int(m['timeout_min']))}m", "when": "always", "needs": needs,
            "variables": {"SHARD": m["name"], "TESTS": m["tests"], "KIND": "gpu" if m["gpu"] else "cpu",
                          "REFS": refs, "COUNT": str(m["count"])},
            "script": ["apk add -q --no-progress bash", "bash gl/test_job.sh"],
            "artifacts": {"when": "always", "expire_in": "30 days", "paths": [f"logs/{m['name']}/"]},
        }
    verdict = {
        "stage": "verdict", "image": "python:3.13", "tags": ["saas-linux-small-amd64"], "timeout": "20m",
        "when": "always", "script": ["bash gl/verdict.sh"],
        "artifacts": {"when": "always", "expire_in": "30 days", "paths": ["summary/"]},
    }
    cfg = {
        "workflow": {"rules": [{"if": '$CI_PIPELINE_SOURCE == "parent_pipeline"'}]},
        "stages": ["test", "verdict"],
        "variables": {
            "DOCKER_HOST": "tcp://docker:2375", "DOCKER_TLS_CERTDIR": "", "TOOLS": TOOLS,
            "PARENT_PIPELINE_ID": parent,
            "IMAGE_SHA256": e["IMAGE_SHA256"], "COMMIT": e["COMMIT"], "LABELS": e["LABELS"],
            "CASES": {"value": e.get("CASES", ""), "expand": False},
            "BUILD_JOB_ID": e["BUILD_JOB_ID"], "SHARDS": " ".join(m["name"] for m in matrix),
            "RUN_TAG": e.get("TAG", ""),
        },
        **jobs, "verdict": verdict,
    }
    with open(out, "w") as f:
        json.dump(cfg, f, indent=1)
    print(f"{out}: {len(jobs)} test jobs in {lanes} lanes on {runner}; "
          f"longest lane ~{max(load) / 60:.0f} min (estimates), {sum(load) / 60:.0f} job-minutes estimated")


if __name__ == "__main__":
    main()
