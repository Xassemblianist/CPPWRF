#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""The refusal paths of tools/verify/verify_my_machine.py (docs/VERIFY.md): it must end with a non-zero status,
never VERIFIED, when the data is missing or altered, a case was skipped or gave no result, nothing or less than
expected was compared (a GPU twin too), a PASS line left out what its case does not list (global attributes not
compared, differences not counted), the comparison was not against WRF at tolerance 0, a binary is not the build it
runs as or not the source tree's commit (`cppwrf --version`), --cmake-arg would change a build's key, or a build's
CMakeCache.txt is not the build's. No build, no model run, no network: the verdict function on suite logs, the
identity checks on stand-in binaries, the data fetch on a release made of local files, and the command line.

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


def line(c, kind="PASS", frames=None, variables=None, files=None, tag="[vs WRF tol 0]", extra=""):
    e = c["expect"]
    fr, va, fi = (e["frames"] if frames is None else frames, e["variables"] if variables is None else variables,
                  e["files"] if files is None else files)
    if kind == "SKIP":
        return f"SKIP  {c['name']:22s} (reference missing: /x/wrfout_d01)"
    if kind == "FAIL":
        return f"FAIL  {c['name']:22s} t=60s exact: T: 12 of 1000 values differ, max |d| 1e-12  [vs WRF tol 0]  (5 s)"
    return (f"PASS  {c['name']:22s} t=60s exact: {fr}/{fr} WRF frames, {va}/{va} WRF variables (0 without Time) "
            f"in {fi} file pairs{extra}  {tag}  (5 s)")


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
# what a PASS line may leave out: only the variables verify_cases.json lists for the case (the drop-in restart's
# RQCBLTEN / RQIBLTEN), never "not compared"
di = next(i for i, c in enumerate(cases) if c.get("uncounted"))
ok_unc = f"; differences not counted: {', '.join(cases[di]['uncounted'])} (WRF leaves them uninitialised)"
check("the listed uncounted variables of a case: verified (0)", v.judge(checks, log({di: line(cases[di], extra=ok_unc)}), 0)[0] == 0)
check("an uncounted variable the case does not list: refused (2)",
      v.judge(checks, log({di: line(cases[di], extra=ok_unc.replace(" (WRF", ", T (WRF"))}), 0)[0] == 2)
check("uncounted variables in a case that lists none: refused (2)",
      v.judge(checks, log({0: line(cases[0], extra=ok_unc)}), 0)[0] == 2)
check("'VAR differences not counted' (a restart chain's CROPCAT): refused (2)",
      v.judge(checks, log({di: line(cases[di], extra="; CROPCAT differences not counted (NOAHMP_INIT on a restart)")}), 0)[0] == 2)
check("differences not counted without names: refused (2)",
      v.judge(checks, log({0: line(cases[0], extra="; differences not counted (why)")}), 0)[0] == 2)
check("global attributes not compared: refused (2)",
      v.judge(checks, log({0: line(cases[0], extra="; global attributes not compared in 1 of 1 streams")}), 0)[0] == 2)
check("no namelist.input beside the reference (global attributes not compared): refused (2)",
      v.judge(checks, log({0: line(cases[0], extra=" (no namelist.input next to the d01 reference: global attributes "
                                                    "not compared)")}), 0)[0] == 2)
# GPU twins: held to their CPU case's expect and uncounted (the same WRF files)
gchecks = v.select(cases, gpu=True)
twins = [i for i, (_, _, _, g) in enumerate(gchecks) if g]


def glog(change=None):
    rows = [line(dict(c, name=n)) for n, _, c, _ in gchecks]
    for i, ln in (change or {}).items():
        rows[i] = ln
    return "\n".join(rows + ["SUITE PASS 0 FAIL 0 SKIP 0"])


tw = max(twins, key=lambda i: gchecks[i][2]["expect"]["variables"])
twc = dict(gchecks[tw][2], name=gchecks[tw][0])
check("CPU cases and GPU twins with the expected counts: verified (0)", v.judge(gchecks, glog(), 0)[0] == 0 and len(twins) > 0)
check("a GPU twin that compared fewer variables than its CPU case expects: refused (2)",
      v.judge(gchecks, glog({tw: line(twc, variables=1)}), 0)[0] == 2)
check("a GPU twin with fewer frames than its CPU case expects: refused (2)",
      v.judge(gchecks, glog({tw: line(twc, frames=twc["expect"]["frames"] - 1)}), 0)[0] == 2)
check("a GPU twin with uncounted variables its case does not list: refused (2)",
      v.judge(gchecks, glog({tw: line(twc, extra="; differences not counted: QV (why)")}), 0)[0] == 2)
refused("an empty selection", lambda: v.select(cases, names=["no_such_case"]))
refused("--gpu-only for a case without a GPU twin", lambda: v.select([c for c in cases if not c.get("gpu")], gpu_only=True))
check("--quick selects only the quick cases",
      [n for n, _, _, _ in v.select(cases, quick=True)] == [c["name"] for c in cases if c["tier"] == "quick"])

work = os.path.abspath(sys.argv[1]) if len(sys.argv) > 1 else tempfile.mkdtemp(prefix="verify_tool_test.")
shutil.rmtree(work, ignore_errors=True)
os.makedirs(os.path.join(work, "bin"))


def fake(name, text, rc=0):
    """A stand-in binary that prints `text` for any argument and exits with rc."""
    p = os.path.join(work, "bin", name)
    with open(p, "w") as f:
        f.write(f"#!/bin/sh\ncase \"$1\" in\n{text}\nesac\nexit {rc}\n")
    os.chmod(p, 0o755)
    return p


def ver(backend, prec, build=None, commit="abc123"):
    return fake(f"cppwrf_{backend}_{prec}_{build}_{commit}",
                f"*) echo 'cppwrf 1.8.0 commit {commit} backend {backend} precision {prec}" +
                (f" build {build}" if build else "") + "';;")


# ---- the binaries: what `cppwrf --version` says against the build key (H = the source tree's commit)
H = "abc123"
cpu64, cpu32 = ver("cpu", "float64", "cpu_dp"), ver("cpu", "float32", "cpu_sp")
check("a CPU FP64 binary of the tree's commit as cpu_dp: accepted", v.identify("cpu_dp", cpu64, H, False)[1] == "")
check("a CPU FP64 binary of a version without the build field as cpu_dp: accepted",
      v.identify("cpu_dp", ver("cpu", "float64"), H, False)[1] == "")
refused("a CPU FP64 binary given as --cuda-dp", lambda: v.identify("cuda_dp", cpu64, H, False))
refused("a CPU FP32 binary given as --cuda-sp-id", lambda: v.identify("cuda_sp_id", cpu32, H, False))
refused("a CPU FP32 binary given as --cpu-dp", lambda: v.identify("cpu_dp", cpu32, H, False))
refused("a CPU FP64 binary given as --cpu-sp", lambda: v.identify("cpu_sp", cpu64, H, False))
old64 = ver("cpu", "float64")  # a binary of a version whose --version has no build field
refused("a CPU FP64 binary without the build field given as --cuda-dp", lambda: v.identify("cuda_dp", old64, H, False))
refused("a CPU FP64 binary without the build field given as --cpu-sp", lambda: v.identify("cpu_sp", old64, H, False))
refused("the fast CUDA FP32 build given as --cuda-sp-id",
        lambda: v.identify("cuda_sp_id", ver("cuda", "float32", "cuda_fast"), H, False))
refused("a CUDA FP32 binary that does not say which FP32 build it is, as --cuda-sp-id",
        lambda: v.identify("cuda_sp_id", ver("cuda", "float32"), H, False))
check("the CUDA FP32 identity build as --cuda-sp-id: accepted",
      v.identify("cuda_sp_id", ver("cuda", "float32", "cuda_sp_id"), H, False)[1] == "")
refused("a binary whose build field is another key", lambda: v.identify("cpu_dp", ver("cpu", "float64", "cpu_sp"), H, False))
refused("a given binary of another commit", lambda: v.identify("cpu_dp", ver("cpu", "float64", "cpu_dp", "def456"), H, False))
refused("a given binary without a recorded commit",
        lambda: v.identify("cpu_dp", ver("cpu", "float64", "cpu_dp", "unknown"), H, False))
check("a binary of this run without a recorded commit: accepted with a note",
      "built from this source tree" in v.identify("cpu_dp", ver("cpu", "float64", "cpu_dp", "unknown"), H, True)[1])
refused("a binary of this run of another commit", lambda: v.identify("cpu_dp", ver("cpu", "float64", "cpu_dp", "def456"), H, True))
check("a source tree without git: the binary's commit is noted, not checked",
      "not checked" in v.identify("cpu_dp", cpu64, "", False)[1])
refused("a program that is not CPPWRF (python --version)", lambda: v.identify("cpu_dp", sys.executable, H, False))
refused("a binary whose --version fails", lambda: v.identify("cpu_dp", fake("bad", "*) echo 'cppwrf 1.8.0 commit abc123 "
                                                                              "backend cpu precision float64';;", 3), H, False))
refused("a binary with no --version output", lambda: v.identify("cpu_dp", fake("mute", "*) ;;"), H, False))

# ---- --cmake-arg cannot change a build's key; the build's CMakeCache.txt must be the build's
for args in (["-DCPPWRF_DOUBLE=ON"], ["-D", "CPPWRF_ENABLE_CUDA=ON"], ["-DCPPWRF_CUDA_FP32_IDENTITY:BOOL=OFF"],
             ["-DCPPWRF_ENABLE_HIP=ON"], ["-DCPPWRF_CUDA_GLIBC_MATH=OFF"], ["-C", "init.cmake"], ["-Cinit.cmake"],
             ["-UCPPWRF_*"]):
    refused(f"--cmake-arg {' '.join(args)}", lambda args=args: v.check_cmake_args(args))
try:
    v.check_cmake_args(["-DCMAKE_CXX_COMPILER=g++-13", "-DCPPWRF_PORTABLE_LIBMVEC=OFF", "-G", "Ninja"])
    check("--cmake-arg of other options: accepted", True)
except v.Refuse as e:
    check(f"--cmake-arg of other options: accepted ({e})", False)
check("--cmake-arg -DNAME=VALUE (the documented form, a value starting with '-') reaches the CMake options",
      v.join_cmake_args(["--quick", "--cmake-arg", "-DCMAKE_CXX_COMPILER=g++-14", "--cmake-arg=-G", "--jobs", "2"]) ==
      ["--quick", "--cmake-arg=-DCMAKE_CXX_COMPILER=g++-14", "--cmake-arg=-G", "--jobs", "2"])

# ---- the report holds no path and no user name (docs/VERIFY.md, "Sending us your result")
_home = os.path.expanduser("~")
_rw = os.path.join(_home, "w", "build-verify")
_lines = [f"  compiler: GNU 14.2.0 ({_home}/opt/gcc/bin/g++); C: /usr/bin/gcc",
          f"  Please send the report and {_rw}/logs to x", f"  - --cpu-dp /usr/local/bin/cppwrf: no such executable",
          f"  - {_rw}/data/wrf_runs/run_P1/wrfout_d01_2026-10-12_00:00:00 differs", "data file:///tmp/x/empty",
          f"  C++ flags of the model: -O2 -ffile-prefix-map={REPO}=. -march=x86-64"]
_red = [v.redact(x, _rw) for x in _lines]
check("redact: no absolute path, home directory or work directory left",
      all(not v.ABS_PATH.search(x) and _rw not in x and (len(_home) < 2 or _home not in x) for x in _red))
check("redact: the lines keep what they say (<work>/logs, the file names, the URL of the data release)",
      "<work>/logs" in _red[1] and "(g++)" not in _red[0] and "cppwrf: no such" in _red[2] and
      "wrfout_d01_2026-10-12_00:00:00" in _red[3] and v.redact("of github.com/a/b https://x.org/c/d") ==
      "of github.com/a/b https://x.org/c/d" and v.redact("7/7 WRF frames, 219/219 variables") ==
      "7/7 WRF frames, 219/219 variables")


def private(path):
    """What a written report must not hold: an absolute path, the home directory, the work directory, the user name."""
    text = open(path).read()
    import getpass
    import re
    user = getpass.getuser()
    found = [m.group(0) for m in v.ABS_PATH.finditer(text)]
    found += [x for x in (_home if len(_home) > 1 else None, work) if x and x in text]
    if len(user) > 1 and re.search(r"(?<![\w.-])" + re.escape(user) + r"(?![\w-])", text):
        found.append("the user name")
    return found


gxx = fake("g++-14", "--version) echo 'g++ (Debian 14.2.0-19) 14.2.0';;\n-dumpfullversion) echo '14.2.0';;")
clang = fake("clang++", "--version) echo 'Debian clang version 19.1.7';;\n-dumpfullversion) echo '19.1.7';;")


def cache(name, cxx, **opts):
    p = os.path.join(work, f"{name}.CMakeCache.txt")
    with open(p, "w") as f:
        f.write(f"# This is the CMakeCache file.\nCMAKE_BUILD_TYPE:STRING=Release\nCMAKE_CXX_COMPILER:FILEPATH={cxx}\n"
                "CMAKE_C_COMPILER:FILEPATH=/usr/bin/cc\nCMAKE_CXX_FLAGS:STRING=\nCMAKE_CXX_FLAGS_RELEASE:STRING=-O3\n"
                "CPPWRF_INTERNAL_THING:INTERNAL=1\n")
        for k, x in opts.items():
            f.write(f"CPPWRF_{k}:BOOL={x}\n")
    return v.build_facts(p)


f64 = cache("f64", gxx, DOUBLE="ON", ENABLE_CUDA="OFF", PORTABLE_LIBMVEC="ON")
check("CMakeCache.txt: compiler, its version, flags and options read",
      f64["gnu"] and f64["cxx_ver"] == "14.2.0" and f64["options"]["CPPWRF_DOUBLE"] == "ON"
      and "CPPWRF_INTERNAL_THING" not in f64["options"])
os.makedirs(os.path.join(work, "bmk", "CMakeFiles", "cppwrf_core.dir"))
open(os.path.join(work, "bmk", "CMakeFiles", "cppwrf_core.dir", "flags.make"), "w").write(
    "# CMAKE generated file\nCXX_DEFINES = -DX\nCXX_FLAGS = -O3 -std=gnu++20 -ffp-contract=off\n")
check("the model's C++ flags from the build directory (flags.make), not the cache's CMAKE_CXX_FLAGS_RELEASE",
      v.compile_flags(os.path.join(work, "bmk")) == "-O3 -std=gnu++20 -ffp-contract=off")
try:
    v.check_key_options("cpu_dp", f64)
    check("a CPU FP64 cache for the CPU FP64 build: accepted", True)
except v.Refuse as e:
    check(f"a CPU FP64 cache for the CPU FP64 build: accepted ({e})", False)
refused("a CPU FP64 cache for the CPU FP32 build", lambda: v.check_key_options("cpu_sp", f64))
refused("a CPU cache for the CUDA FP64 build", lambda: v.check_key_options("cuda_dp", f64))
refused("a CUDA FP32 cache of the fast build for the identity build",
        lambda: v.check_key_options("cuda_sp_id", cache("cf", gxx, DOUBLE="OFF", ENABLE_CUDA="ON", CUDA_FP32_IDENTITY="OFF")))
info = {"arch": "x86_64", "cpu_vendor": "GenuineIntel", "glibc": "2.41", "cxx_ver": "14.2.0"}
check("conditions: g++ 14 from the build's cache: within", "cpu_dp" not in v.conditions(info, ["cpu_dp"], {"cpu_dp": f64})[1])
check("conditions: the build's compiler (clang from its cache), not $CXX's: outside",
      "cpu_dp" in v.conditions(info, ["cpu_dp"], {"cpu_dp": cache("cl", clang, DOUBLE="ON")})[1])
check("conditions: a given binary without its cache: outside (not established)",
      "cpu_dp" in v.conditions(info, ["cpu_dp"], {"cpu_dp": {}})[1])
check("conditions: CPPWRF_PORTABLE_LIBMVEC=OFF in the cache: outside",
      "cpu_dp" in v.conditions(info, ["cpu_dp"], {"cpu_dp": cache("pl", gxx, DOUBLE="ON", PORTABLE_LIBMVEC="OFF")})[1])
env, gone = v.clean_env({"CPPWRF_TILES": "2x2", "CPPWRF_LW_BANDSWEEP": "0", "CPPWRF_VERIFY_TRIES": "1", "PATH": "/bin"})
check("the caller's CPPWRF_* variables are cleared and named (not the tool's own)",
      env == {"PATH": "/bin"} and gone == ["CPPWRF_LW_BANDSWEEP", "CPPWRF_TILES"])

# ---- the data: a release made of local files (two parts of one tar)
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
# a tar of a later release (the tar releases after a full one): its "# R" line, its parts read from its release
two = os.path.join(work, "two")
for tag, data in (("first", blob), ("later", blob[::-1])):
    os.makedirs(os.path.join(two, tag))
    open(os.path.join(two, tag, ("t" if tag == "first" else "u") + ".tar.part000"), "wb").write(data)
mf = os.path.join(work, "two.tsv")
with open(mf, "w") as f:
    f.write("# release local/release first\n# T t.tar 5000 " + "0" * 64 + " 5000\n# T u.tar 5000 " + "0" * 64 +
            " 5000\n# R u.tar later\n")
    for path, tar, off, data in (("wrf_runs/a/x", "t.tar", 10, blob), ("wrf_runs/b/y", "u.tar", 20, blob[::-1])):
        f.write(f"F\t{path}\t100\t{hashlib.sha256(data[off:off + 100]).hexdigest()}\t{tar}\t{off}\tc1\n")
m2 = v.load_manifest(mf)
check("a manifest's release line: the tar's release, the others the first", m2[2]["u.tar"][3] == "later" and
      m2[2]["t.tar"][3] is None and v.tar_base(m2, "u.tar") == "https://github.com/local/release/releases/download/later"
      and v.tar_base(m2, "t.tar") == "https://github.com/local/release/releases/download/first")
d6 = os.path.join(work, "d6")
n, size, down = v.fetch_data(m2, ["c1"], d6, quiet, "file://" + two + "/{tag}")
check("data from two releases ({tag} in the base URL)", n == 2 and down == 200 and
      open(os.path.join(d6, "wrf_runs/b/y"), "rb").read() == blob[::-1][20:120])
with open(mf, "a") as f:
    f.write("# R v.tar later\n")
refused("a release line for a tar without part sizes", lambda: v.load_manifest(mf))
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
p1 = next(c["name"] for c in cases if c["build"] == "cpu_sp")
st, text = cli("--cases", p1, "--work", os.path.join(work, "w3"), "--cpu-sp", cpu64,
               env={"CPPWRF_VERIFY_DATA_URL": "file://" + empty, "CPPWRF_VERIFY_TRIES": "1"})
check("command line, a CPU FP64 binary given as --cpu-sp: status 2, refused before the data",
      st == 2 and "not the CPU FP32 build" in text and "RESULT: VERIFIED" not in text and "to download from" not in text)
st, text = cli("--quick", "--work", os.path.join(work, "w4"), "--cmake-arg=-DCPPWRF_DOUBLE=ON",
               env={"CPPWRF_TILES": "2x2", "CPPWRF_VERIFY_DATA_URL": "file://" + empty})
check("command line, --cmake-arg -DCPPWRF_DOUBLE=ON: status 2, refused",
      st == 2 and "the build's key sets this option" in text and "RESULT: VERIFIED" not in text)
check("... and the report names the cleared CPPWRF_TILES",
      "cleared for the builds and the cases" in text and "CPPWRF_TILES" in text)
for w in ("w1", "w2", "w3", "w4"):
    rp = os.path.join(work, w, "cppwrf_verify_report.txt")
    leak = private(rp) if os.path.exists(rp) else ["no report"]
    check(f"the report of the command line run {w}: no path, home directory or user name ({'; '.join(leak)[:120]})",
          not leak)
st, text = cli("--list")
check("--list prints the cases and sizes", st == 0 and all(n in text for n in names) and "MB to download" in text)
json.dump({"cases": [dict(cases[0], expect={"frames": 0, "variables": 1, "files": 1})]}, open(os.path.join(work, "c.json"), "w"))
refused("a curated case that expects nothing", lambda: v.load_cases(os.path.join(work, "c.json")))

if len(sys.argv) <= 1:
    shutil.rmtree(work, ignore_errors=True)
print(f"verify_tool_test: {'FAILED: ' + '; '.join(bad) if bad else 'all checks passed'}")
sys.exit(1 if bad else 0)
