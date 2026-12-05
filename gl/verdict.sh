#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# The verdict job of the child pipeline: the "summary" job of CPPMPAS .github/workflows/cpu_suite.yml.
# The test jobs' logs/<job>/ come with the job (artifacts of the earlier stage); the plan and the source tree's ci/
# (summary.py) are files of the build job's artifacts in the parent pipeline (read with the job token). Then: the
# commit's ci/summary.py, this branch's gl/guard.py (the workflow's own check), and every test job of the plan must
# have ended with status 0. Writes summary/ (summary.md, summary.json with commit, labels, cases, passed; guard.txt).
# Variables: BUILD_JOB_ID COMMIT LABELS CASES SHARDS.
set -uo pipefail
P=$CI_PROJECT_DIR
cd "$P"
apt-get -qq update > /dev/null && apt-get -qq install -y zstd > /dev/null
mkdir -p summary plan src
st=0
fetch() {  # PATH in the build job's artifacts -> local file
  curl -fsSL --retry 5 -H "JOB-TOKEN: $CI_JOB_TOKEN" -o "$2" \
    "$CI_API_V4_URL/projects/$CI_PROJECT_ID/jobs/$BUILD_JOB_ID/artifacts/$1"
}
for f in matrix.json expected.tsv tests.json plan.txt commit.txt; do
  fetch "art/plan/$f" "plan/$f" || { echo "verdict: cannot read art/plan/$f of the build job" | tee -a summary/guard.txt; st=1; }
done
fetch art/src.tar.zst src.tar.zst && zstd -dc src.tar.zst | tar -xf - -C src ./ci ||
  { echo "verdict: cannot read the source tree of the build job" | tee -a summary/guard.txt; st=1; }
python3 src/ci/summary.py plan logs summary || st=1
rm -rf results && ln -s logs results
python3 gl/guard.py "$LABELS" "$CASES" > guard.txt
[ $? = 0 ] || st=1
cat guard.txt; cat guard.txt >> summary/guard.txt
for s in $SHARDS; do
  js=$(cat "logs/$s/status.txt" 2> /dev/null || echo "no status")
  [ "$js" = 0 ] || { echo "job $s: $js" | tee -a summary/guard.txt; st=1; }
done
cat summary/summary.md 2> /dev/null
ST=$st python3 - <<'EOF'
import json, os
p = "summary/summary.json"
try:
    s = json.load(open(p))
    if not isinstance(s, dict):
        raise ValueError
except Exception:  # noqa: BLE001
    s = {"passed": False, "problems": ["summary.json is not JSON"]}
e = os.environ
s.update(commit=e["COMMIT"], labels=e["LABELS"], cases=e["CASES"],
         passed=s.get("passed") is True and e["ST"] == "0", ci="gitlab", pipeline=e.get("CI_PIPELINE_ID", ""))
json.dump(s, open(p, "w"), indent=2)
print("passed:", s["passed"])
EOF
[ "$(python3 -c 'import json; print(json.load(open("summary/summary.json"))["passed"])')" = True ] || st=1
exit $st
