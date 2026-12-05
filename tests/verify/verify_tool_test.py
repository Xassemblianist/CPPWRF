#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""The refusal paths of tools/verify/verify_my_machine.py (docs/VERIFY.md): it must end with a non-zero status,
never VERIFIED, when the data is missing or altered, a case was skipped or gave no result, nothing or less than
expected was compared, or the comparison was not against WRF at tolerance 0. No build, no model run, no network:
the verdict function on suite logs, the data fetch on a release made of local files, and the command line.

  verify_tool_test.py [WORKDIR]
"""
import hashlib
import importlib.util
import json
import os
import shutil
import subprocess
import sys
import tempfile

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
TOOL = os.path.join(REPO, "tools", "verify", "verify_my_machine.py")
spec = importlib.util.spec_from_file_location("verify_my_machine", TOOL)
v = importlib.util.module_from_spec(spec)
spec.loader.exec_module(v)

bad = []


def check(what, cond):
    print(("ok    " if cond else "WRONG ") + what)
    if not cond:
        bad.append(what)


def refused(what, fn):
    try:
        fn()
    except v.Refuse as e:
        print(f"ok    {what}: refused ({str(e)[:70]})")
        return
    print(f"WRONG {what}: not refused")
    bad.append(what)


# ---- the curated list and the manifest of the source tree are consistent
cases = v.load_cases()
manifest = v.load_manifest()
names = [c["name"] for c in cases]
check("verify_cases.json has quick and standard cases of both precisions",
      {c["tier"] for c in cases} == {"quick", "standard"} and {c["build"] for c in cases} == {"cpu_dp", "cpu_sp"})
fs, ls = v.needed(manifest, names + [c["gpu"] for c in cases if c.get("gpu")])
check("every curated case (and GPU twin) has files in verify_data.tsv", len(fs) > 0)
check("manifest rows are sha256 / size / known tars",
      all(len(f["sha256"]) == 64 and f["size"] >= 0 and f["tar"] in manifest[2] and
          f["offset"] + f["size"] <= manifest[2][f["tar"]][0] for f in manifest[3]))
sys.path.insert(0, os.path.join(REPO, "tests", "verify"))
import wrf_suite  # noqa: E402
suite = {c[0]: c for c in wrf_suite.CASES}
check("every curated case is a tolerance-0 case of wrf_suite.py with its build",
      all(n in suite and suite[n][1] == c["build"] and all(x == 0.0 for x in suite[n][6].values())
          for n, c in zip(names, cases)))
check("every GPU twin is a case of wrf_suite.py of the matching CUDA build",
      all(c["gpu"] in suite and suite[c["gpu"]][1] == ("cuda_dp" if c["build"] == "cpu_dp" else "cuda_sp_id")
          for c in cases if c.get("gpu")))

# ---- the verdict
checks = v.select(cases)


def line(c, kind="PASS", frames=None, variables=None, files=None, tag="[vs WRF tol 0]"):
    e = c["expect"]
    fr, va, fi = (e["frames"] if frames is None else frames, e["variables"] if variables is None else variables,
                  e["files"] if files is None else files)
    if kind == "SKIP":
        return f"SKIP  {c['name']:22s} (reference missing: /x/wrfout_d01)"
    if kind == "FAIL":
        return f"FAIL  {c['name']:22s} t=60s exact: T: 12 of 1000 values differ, max |d| 1e-12  [vs WRF tol 0]  (5 s)"
    return (f"PASS  {c['name']:22s} t=60s exact: {fr}/{fr} WRF frames, {va}/{va} WRF variables (0 without Time) "
            f"in {fi} file pairs  {tag}  (5 s)")


def log(change=None):
    """A suite log with every case PASSing, but the cases of `change` ({index: line or None})."""
    rows = [line(c) for c in cases]
    for i, ln in (change or {}).items():
        rows[i] = ln
    return "\n".join([r for r in rows if r is not None] + ["SPLIT PASS vs WRF at tolerance 0: 0", "SUITE PASS 0 FAIL 0 SKIP 0"])


code, rows, problems = v.judge(checks, log(), 0)
check("all cases PASS at tolerance 0 with the expected counts: verified (0)", code == 0 and not problems and
      all(r[1] == "PASS" for r in rows) and len(rows) == len(cases))
check("a skipped case: refused (2)", v.judge(checks, log({0: line(cases[0], "SKIP")}), 1)[0] == 2)
check("a skipped case with the suite's status 0 (--allow-skip): refused (2)",
      v.judge(checks, log({0: line(cases[0], "SKIP")}), 0)[0] == 2)
check("a case without a result line: refused (2)", v.judge(checks, log({1: None}), 0)[0] == 2)
check("no result at all (empty log): refused (2)", v.judge(checks, "", 0)[0] == 2)
check("no result at all (suite crashed): refused (2)", v.judge(checks, "Traceback (most recent call last):", 1)[0] == 2)
check("zero compared variables: refused (2)", v.judge(checks, log({0: line(cases[0], variables=0)}), 0)[0] == 2)
check("zero compared frames: refused (2)", v.judge(checks, log({0: line(cases[0], frames=0)}), 0)[0] == 2)
big = max(range(len(cases)), key=lambda i: cases[i]["expect"]["variables"])
check("fewer variables than verify_cases.json expects: refused (2)",
      v.judge(checks, log({big: line(cases[big], variables=cases[big]["expect"]["variables"] - 1)}), 0)[0] == 2)
check("a PASS that compared CPPWRF with itself only: refused (2)",
      v.judge(checks, log({0: line(cases[0], tag="[self only]")}), 0)[0] == 2)
check("a PASS by relative L2: refused (2)", v.judge(checks, log({0: line(cases[0], tag="[vs WRF rel L2]")}), 0)[0] == 2)
check("a PASS line without counts: refused (2)",
      v.judge(checks, log({0: f"PASS  {cases[0]['name']} ok  [vs WRF tol 0]  (1 s)"}), 0)[0] == 2)
check("two result lines of one case: refused (2)",
      v.judge(checks, log() + "\n" + line(cases[0]), 0)[0] == 2)
check("every line PASS but the suite's status is not 0: refused (2)", v.judge(checks, log(), 1)[0] == 2)
code, rows, _ = v.judge(checks, log({2: line(cases[2], "FAIL")}), 1)
check("a case that differs from WRF: mismatch (1)", code == 1 and rows[2][1] == "FAIL")
check("a mismatch and a skip: mismatch (1), never verified",
      v.judge(checks, log({2: line(cases[2], "FAIL"), 0: line(cases[0], "SKIP")}), 1)[0] == 1)
refused("an empty selection", lambda: v.select(cases, names=["no_such_case"]))
refused("--gpu-only for a case without a GPU twin", lambda: v.select([c for c in cases if not c.get("gpu")], gpu_only=True))
check("--quick selects only the quick cases",
      [n for n, _, _, _ in v.select(cases, quick=True)] == [c["name"] for c in cases if c["tier"] == "quick"])

# ---- the data: a release made of local files (two parts of one tar)
work = os.path.abspath(sys.argv[1]) if len(sys.argv) > 1 else tempfile.mkdtemp(prefix="verify_tool_test.")
shutil.rmtree(work, ignore_errors=True)
rel = os.path.join(work, "release")
os.makedirs(rel)
blob = bytes((i * 7 + i // 251) % 256 for i in range(5000))
open(os.path.join(rel, "t.tar.part000"), "wb").write(blob[:3000])
open(os.path.join(rel, "t.tar.part001"), "wb").write(blob[3000:])


def row(path, off, size, case="c1", data=blob):
    return {"path": path, "size": size, "sha256": hashlib.sha256(data[off:off + size]).hexdigest(), "tar": "t.tar",
            "offset": off, "cases": [case]}


def man(files, links=()):
    return ("local/release", "test", {"t.tar": (5000, "0" * 64, [3000, 2000])}, files, list(links))


quiet = lambda *_: None  # noqa: E731
base = "file://" + rel
good = [row("wrf_runs/a/wrfout_d01", 100, 2000), row("wrf_runs/a/in", 2500, 1000), row("wrf_runs/b/in", 2500, 1000)]
link = [{"path": "wrf_runs/b/lnk", "target": "../a/wrfout_d01", "cases": ["c1"]}]
d = os.path.join(work, "d1")
n, size, down = v.fetch_data(man(good, link), ["c1"], d, quiet, base)
check("data from parts (a file across two parts, the same content once, a link)",
      n == 3 and down == 3000 and open(os.path.join(d, "wrf_runs/a/in"), "rb").read() == blob[2500:3500]
      and open(os.path.join(d, "wrf_runs/b/lnk"), "rb").read() == blob[100:2100])
n, size, down = v.fetch_data(man(good, link), ["c1"], d, quiet, base)
check("a second run downloads nothing and checks the files again", down == 0)
open(os.path.join(d, "wrf_runs/a/wrfout_d01"), "r+b").write(b"XX")
n, size, down = v.fetch_data(man(good, link), ["c1"], d, quiet, base)
check("a file altered on disk is fetched again", down == 2000 and
      open(os.path.join(d, "wrf_runs/a/wrfout_d01"), "rb").read() == blob[100:2100])
wrong = [dict(good[0], sha256="1" * 64)] + good[1:]
refused("data that differs from the recorded sha256", lambda: v.fetch_data(man(wrong), ["c1"], os.path.join(work, "d2"), quiet, base))
check("... and leaves no file behind", not os.path.exists(os.path.join(work, "d2", "wrf_runs/a/wrfout_d01")))
refused("a release without the data (missing part)",
        lambda: v.read_range("file://" + os.path.join(work, "nowhere"), "t.tar", [3000, 2000], 0, 10, quiet, tries=1))
refused("a case without any file in the manifest", lambda: v.fetch_data(man(good), ["c1", "c2"], os.path.join(work, "d3"), quiet, base))
refused("a link whose target is not among the data",
        lambda: v.fetch_data(man(good, [{"path": "wrf_runs/b/l2", "target": "../zz", "cases": ["c1"]}]), ["c1"],
                             os.path.join(work, "d4"), quiet, base))
refused("a manifest path outside the data directory",
        lambda: v.fetch_data(man([row("../escape", 0, 10)]), ["c1"], os.path.join(work, "d5"), quiet, base))
os.remove(os.path.join(rel, "t.tar.part001"))
short = lambda: v.read_range(base, "t.tar", [3000, 2000], 2500, 1000, quiet, tries=1)  # noqa: E731
refused("a release that lost a part", short)

# ---- the command line: refusals end with status 2 and say NOT VERIFIED
def cli(*args, env=None):
    r = subprocess.run([sys.executable, TOOL, *args], capture_output=True, text=True,
                       env=dict(os.environ, **(env or {})))
    return r.returncode, r.stdout + r.stderr


st, text = cli("--cases", "no_such_case", "--work", os.path.join(work, "w1"))
check("command line, unknown case: status 2, NOT VERIFIED", st == 2 and "RESULT: NOT VERIFIED" in text and "RESULT: VERIFIED" not in text)
check("... and the report file says so", "RESULT: NOT VERIFIED" in open(os.path.join(work, "w1", "cppwrf_verify_report.txt")).read())
empty = os.path.join(work, "empty")
os.makedirs(empty)
st, text = cli("--quick", "--work", os.path.join(work, "w2"), "--cpu-dp", sys.executable, "--cpu-sp", sys.executable,
               env={"CPPWRF_VERIFY_DATA_URL": "file://" + empty, "CPPWRF_VERIFY_TRIES": "1"})
check("command line, data missing (or prerequisites): status 2, NOT VERIFIED",
      st == 2 and "RESULT: NOT VERIFIED" in text and "RESULT: VERIFIED" not in text)
st, text = cli("--list")
check("--list prints the cases and sizes", st == 0 and all(n in text for n in names) and "MB to download" in text)
json.dump({"cases": [dict(cases[0], expect={"frames": 0, "variables": 1, "files": 1})]}, open(os.path.join(work, "c.json"), "w"))
refused("a curated case that expects nothing", lambda: v.load_cases(os.path.join(work, "c.json")))

if len(sys.argv) <= 1:
    shutil.rmtree(work, ignore_errors=True)
print(f"verify_tool_test: {'FAILED: ' + '; '.join(bad) if bad else 'all checks passed'}")
sys.exit(1 if bad else 0)
