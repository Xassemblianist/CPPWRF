#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Verify CPPWRF on your own machine (docs/VERIFY.md): build this source tree here, run a small curated set of
cases and compare their output with WRF v4.8.0's own output files at tolerance 0.

  tools/verify/verify_my_machine.sh [--quick] [--cases NAME,...] [--work DIR] [--jobs N] [--threads N]
      [--gpu | --gpu-only] [--cmake-arg ARG]... [--cpu-dp BIN] [--cpu-sp BIN] [--cuda-dp BIN] [--cuda-sp-id BIN]
      [--data-only] [--report FILE] [--list]

Steps: (1) the prerequisites (below), (2) the builds the selected cases need (CPU FP64 and CPU FP32, with the
source tree's default CMake options; --cmake-arg adds options; --cpu-dp ... take existing binaries instead),
(3) the data: only the files the selected cases read, each from its place in the public data release (data-v1 of
github.com/Xassemblianist/cppwrf-data) with HTTP range requests and checked against the sha256 recorded in
tools/verify/verify_data.tsv, (4) the cases with tests/verify/wrf_suite.py, the comparison of the project's own
continuous integration (tests/verify/exact.py: every variable of WRF's file, every WRF frame up to the case's
time, types and attributes; NaN equals only NaN, -0 differs from +0), (5) the summary and the report file.

  --quick     the quick cases only (about 65 MB of data); default: every case of tools/verify/verify_cases.json
  --cases     these cases of verify_cases.json (exact names)
  --work      the work directory: builds, data, runs, logs, report (default: build-verify in the source tree)
  --jobs      compile jobs (default: the CPUs, at most one per 2 GB of memory); --threads: OpenMP threads of a run
  --gpu       also the CUDA FP64 and CUDA FP32 identity builds and the GPU twins of the cases (needs nvcc and an
              NVIDIA GPU); --gpu-only: only those
  --data-only stop after the data (download and check)
  --list      print the cases and the size of their data and exit

Exit status: 0 VERIFIED: every selected case ran and is bit-identical to WRF's output; 1 MISMATCH: a case ran and
differs; 2 NOT VERIFIED: the tool refused (a missing prerequisite, a failed build, a binary whose `cppwrf --version`
is not the build it runs as or not the source tree's commit, data that is missing or differs from the recorded
sha256, a case that was skipped or gave no result, a comparison that covered less than verify_cases.json expects or
left out what the case does not list). A refusal is never reported as a pass.

Each binary, built or given, is asked what it is (`cppwrf --version`: backend, precision, build, commit) before a
case runs. The report's build facts (compilers, flags, options) come from each build's CMakeCache.txt; every
configuration starts from a fresh cache (cmake --fresh), and --cmake-arg cannot set the options that make the
build's key (precision, backend, the CUDA identity and glibc-math switches). CPPWRF_* environment variables of the
caller are cleared for the builds and the cases (they select other code paths); the report names them.

The report file holds no host name, user name or path: the work directory is written as <work>, the source tree as
<source>, the home directory as ~, any other path as its last component (the console and the logs keep the paths).

Prerequisites checked: Linux, x86-64 (another architecture runs but is outside the stated conditions), a C and a
C++ compiler (GNU, g++ 11 or later), CMake 3.24 or later, make or ninja, the NetCDF-C, HDF5 and zlib development
files, Python 3.8 or later with numpy and netCDF4, free disk space. No Fortran compiler, no MPI and no WRF build
are needed.
"""
import argparse
import getpass
import hashlib
import json
import os
import platform
import re
import shutil
import subprocess
import sys
import time
import urllib.error
import urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
DATA_URL = "https://github.com/{repo}/releases/download/{tag}"
CONTACT = "omer@cppwrf.org"
APT = ("apt-get install -y build-essential cmake libnetcdf-dev libhdf5-dev zlib1g-dev python3 python3-numpy "
       "python3-netcdf4 git ca-certificates")
# the CMake options that make a build's key: --cmake-arg must not set them (build() sets them per build)
KEY_OPTIONS = ("CPPWRF_DOUBLE", "CPPWRF_ENABLE_CUDA", "CPPWRF_ENABLE_HIP", "CPPWRF_CUDA_FP32_IDENTITY",
               "CPPWRF_CUDA_GLIBC_MATH")
# what `cppwrf --version` of each build reports: backend, precision (and build, the key itself)
IDENT = {"cpu_dp": ("cpu", "float64"), "cpu_sp": ("cpu", "float32"), "cuda_dp": ("cuda", "float64"),
         "cuda_sp_id": ("cuda", "float32")}
VERSION = re.compile(r"^cppwrf (\S+) commit (\S+) backend (\S+) precision (\S+)(?: build (\S+))?\s*$")
# environment variables of the tool itself (not read by the model)
TOOL_ENV = ("CPPWRF_VERIFY_DATA_URL", "CPPWRF_VERIFY_TRIES")
# wrf_suite.py's binary options by build
BUILDS = {
    "cpu_dp": ("--cpu-dp", "build-cpu-fp64", ["-DCPPWRF_ENABLE_CUDA=OFF", "-DCPPWRF_DOUBLE=ON"], "CPU FP64"),
    "cpu_sp": ("--cpu-sp", "build-cpu-fp32", ["-DCPPWRF_ENABLE_CUDA=OFF", "-DCPPWRF_DOUBLE=OFF"], "CPU FP32"),
    "cuda_dp": ("--cuda-dp", "build-cuda-fp64", ["-DCPPWRF_ENABLE_CUDA=ON", "-DCPPWRF_DOUBLE=ON"], "CUDA FP64"),
    "cuda_sp_id": ("--cuda-sp-id", "build-cuda-fp32", ["-DCPPWRF_ENABLE_CUDA=ON", "-DCPPWRF_DOUBLE=OFF"],
                   "CUDA FP32 identity"),
}


# an absolute path left in a report line (not a URL's "//host/..." and not a part of a relative path)
ABS_PATH = re.compile(r"(?<![\w.>~/:-])/(?:[^\s/'\"()\[\],;]+/)*([^\s/'\"()\[\],;]+)/?")


def redact(s, work=None):
    """A report line without host-specific paths or the user name (docs/VERIFY.md, "Sending us your result"): the
    work directory becomes <work>, the source tree <source>, the home directory ~, a file:// URL file://<local>, any
    other absolute path its last component, the user name <user>. The console and the logs keep the full paths."""
    home = os.path.expanduser("~")
    for d, tag in sorted(((work, "<work>"), (REPO, "<source>"), (home, "~")), key=lambda x: -len(x[0] or "")):
        if d and len(d) > 1:
            s = s.replace(d.rstrip("/"), tag)
    s = re.sub(r"file://\S+", "file://<local>", s)
    s = ABS_PATH.sub(lambda m: m.group(1), s)
    try:
        user = getpass.getuser()
    except Exception:  # noqa: BLE001 (no user name to hide)
        user = ""
    if len(user) > 1:
        s = re.sub(r"(?<![\w.-])" + re.escape(user) + r"(?![\w-])", "<user>", s)
    return s


class Refuse(Exception):
    """The tool cannot give a verdict: exit 2, NOT VERIFIED."""


def out(cmd, **kw):
    """stdout of a command, '' if it cannot run."""
    try:
        return subprocess.run(cmd, capture_output=True, text=True, timeout=60, **kw).stdout.strip()
    except (OSError, subprocess.SubprocessError):
        return ""


def version_tuple(text):
    m = re.search(r"(\d+)\.(\d+)(?:\.(\d+))?", text or "")
    return tuple(int(x or 0) for x in m.groups()) if m else ()


# ---------------------------------------------------------------- cases and data manifest

def load_cases(path=None):
    cases = json.load(open(path or os.path.join(HERE, "verify_cases.json")))["cases"]
    for c in cases:
        e = c.get("expect") or {}
        u = c.get("uncounted", [])
        if c.get("build") not in ("cpu_dp", "cpu_sp") or c.get("tier") not in ("quick", "standard") or \
                not all(isinstance(e.get(k), int) and e[k] > 0 for k in ("frames", "variables", "files")) or \
                not isinstance(u, list) or not all(isinstance(x, str) and re.fullmatch(r"[A-Z][A-Z0-9_]*", x) for x in u):
            raise Refuse(f"verify_cases.json: case {c.get('name')} is not well formed")
    return cases


def select(cases, quick=False, names=None, gpu=False, gpu_only=False):
    """The checks to run: [(suite case name, build, curated entry, on the GPU)]."""
    if names:
        known = {c["name"] for c in cases}
        bad = [n for n in names if n not in known]
        if bad:
            raise Refuse(f"no curated case named {', '.join(bad)} (see --list)")
        chosen = [c for c in cases if c["name"] in names]
    else:
        chosen = [c for c in cases if c["tier"] == "quick" or not quick]
    checks = []
    for c in chosen:
        if not gpu_only:
            checks.append((c["name"], c["build"], c, False))
        if (gpu or gpu_only) and c.get("gpu"):
            checks.append((c["gpu"], "cuda_dp" if c["build"] == "cpu_dp" else "cuda_sp_id", c, True))
    if not checks:
        raise Refuse("no case selected: nothing would be compared")
    return checks


def load_manifest(path=None):
    """verify_data.tsv: (release repo, tag, {tar: (bytes, sha256, [part sizes], release tag or None)}, files, links).
    A tar of another release than the first (the tar releases after a full one: "# R <tar> <tag>") has its tag."""
    path = path or os.path.join(HERE, "verify_data.tsv")
    if not os.path.exists(path):
        raise Refuse(f"{path} is missing: the source tree is incomplete")
    repo = tag = None
    tars, files, links, rel = {}, [], [], {}
    for ln in open(path):
        ln = ln.rstrip("\n")
        f = ln.split("\t")
        if ln.startswith("# release "):
            repo, tag = ln.split()[2:4]
        elif ln.startswith("# T "):
            t = ln.split()
            tars[t[2]] = (int(t[3]), t[4], [int(x) for x in t[5:]], None)
        elif ln.startswith("# R "):
            t = ln.split()
            if len(t) != 4:
                raise Refuse(f"{path}: unreadable line: {ln[:80]}")
            rel[t[2]] = t[3]
        elif f[0] == "F" and len(f) == 7:
            files.append({"path": f[1], "size": int(f[2]), "sha256": f[3], "tar": f[4], "offset": int(f[5]),
                          "cases": f[6].split(",")})
        elif f[0] == "L" and len(f) == 5:
            links.append({"path": f[1], "target": f[2], "cases": f[4].split(",")})
        elif ln and not ln.startswith("#"):
            raise Refuse(f"{path}: unreadable line: {ln[:80]}")
    if not repo or not files:
        raise Refuse(f"{path}: no release or no files")
    for t, r in rel.items():
        if t not in tars:
            raise Refuse(f"{path}: a release line for {t}, which has no part sizes")
        tars[t] = tars[t][:3] + (r,)
    return repo, tag, tars, files, links


def tar_base(manifest, tar, base=None):
    """The URL of a tar's parts: its release's (DATA_URL), or base / $CPPWRF_VERIFY_DATA_URL (a mirror: "{tag}" in it
    is the tar's release tag; without it every tar is read from there)."""
    repo, tag, tars, _, _ = manifest
    entry = tars.get(tar) or ()
    t = (entry[3] if len(entry) > 3 else None) or tag
    b = base or os.environ.get("CPPWRF_VERIFY_DATA_URL")
    return b.replace("{tag}", t) if b else DATA_URL.format(repo=repo, tag=t)


def needed(manifest, names):
    """The files and links of the checks `names`; a check without any data in the manifest is refused."""
    _, _, _, files, links = manifest
    fs = [f for f in files if set(f["cases"]) & set(names)]
    ls = [x for x in links if set(x["cases"]) & set(names)]
    for n in names:
        if not any(n in f["cases"] for f in fs):
            raise Refuse(f"the data manifest lists no file for the case {n}: its reference data is unknown")
    return fs, ls


def sha256_of(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for b in iter(lambda: f.read(8 << 20), b""):
            h.update(b)
    return h.hexdigest()


def read_range(base, tar, sizes, offset, size, sink, tries=0):
    """Bytes [offset, offset + size) of a tar published as parts TAR.partNNN, written to sink; returns the bytes
    read from the network. A broken transfer resumes where it stopped (CPPWRF_VERIFY_TRIES attempts, default 6)."""
    tries = tries or int(os.environ.get("CPPWRF_VERIFY_TRIES") or 6)
    start, got = 0, 0
    for i, psize in enumerate(sizes):
        lo, hi = max(offset, start), min(offset + size, start + psize)
        if lo < hi:
            url = f"{base}/{tar}.part{i:03d}"
            pos, fails = lo - start, 0
            end = hi - start
            while pos < end:
                try:
                    req = urllib.request.Request(url, headers={"Range": f"bytes={pos}-{end - 1}"})
                    with urllib.request.urlopen(req, timeout=120) as r:
                        skip = 0 if getattr(r, "status", 200) == 206 else pos  # a server without ranges: skip
                        while skip:
                            b = r.read(min(skip, 8 << 20))
                            if not b:
                                raise OSError("short read")
                            skip -= len(b)
                        while pos < end:
                            b = r.read(min(end - pos, 4 << 20))
                            if not b:
                                raise OSError("short read")
                            sink(b)
                            pos += len(b)
                            got += len(b)
                except (OSError, urllib.error.URLError, ValueError) as e:
                    fails += 1
                    if fails >= tries:
                        raise Refuse(f"download failed: {url} ({e})")
                    time.sleep(3 * fails)
        start += psize
    return got


def fetch_data(manifest, names, dest, say=print, base=None):
    """The files of the checks under dest (wrf_runs/..., wrf_ref/...), each checked against its sha256. Returns
    (files, bytes on disk, bytes downloaded). Any file that cannot be had as recorded: Refuse."""
    repo, tag, tars, _, _ = manifest
    shown = tar_base(manifest, "", base)  # the first release's (a tar of another release: tar_base)
    files, links = needed(manifest, names)
    os.makedirs(dest, exist_ok=True)
    have = {}  # sha256 -> a checked file with this content
    total = sum(f["size"] for f in files)
    todo = sum({f["sha256"]: f["size"] for f in files}.values())
    others = sorted({tars[f["tar"]][3] for f in files if len(tars.get(f["tar"], ())) > 3 and tars[f["tar"]][3]})
    say(f"data: {len(files)} files, {total / 1e6:.0f} MB on disk, up to {todo / 1e6:.0f} MB to download from {shown}"
        + (f" (and the release{'s' if len(others) > 1 else ''} {', '.join(others)})" if others else ""))
    done = down = 0
    t0 = last = time.time()
    for f in sorted(files, key=lambda f: (f["tar"], f["offset"])):
        path = os.path.join(dest, f["path"])
        if not os.path.realpath(path).startswith(os.path.realpath(dest) + os.sep):
            raise Refuse(f"the manifest names a path outside the data directory: {f['path']}")
        os.makedirs(os.path.dirname(path), exist_ok=True)
        if os.path.islink(path):
            os.remove(path)
        if os.path.isfile(path) and os.path.getsize(path) == f["size"] and sha256_of(path) == f["sha256"]:
            have.setdefault(f["sha256"], path)
        elif f["sha256"] in have:
            if os.path.exists(path):
                os.remove(path)
            try:
                os.link(have[f["sha256"]], path)
            except OSError:
                shutil.copyfile(have[f["sha256"]], path)
        else:
            if f["tar"] not in tars:
                raise Refuse(f"the manifest has no part sizes for {f['tar']}")
            h = hashlib.sha256()
            with open(path + ".part", "wb") as w:
                def sink(b, w=w, h=h):
                    w.write(b)
                    h.update(b)
                down += read_range(tar_base(manifest, f["tar"], base), f["tar"], tars[f["tar"]][2], f["offset"],
                                   f["size"], sink)
            if h.hexdigest() != f["sha256"]:
                os.remove(path + ".part")
                raise Refuse(f"{f['path']}: the downloaded bytes differ from the recorded sha256 (the data release "
                             f"changed, or the transfer was altered); nothing was compared")
            os.replace(path + ".part", path)
            have[f["sha256"]] = path
        done += f["size"]
        if time.time() - last > 20:
            last = time.time()
            say(f"  data {done / 1e6:.0f} / {total / 1e6:.0f} MB ({down / 1e6:.0f} MB downloaded, {last - t0:.0f} s)")
    for x in links:
        path = os.path.join(dest, x["path"])
        os.makedirs(os.path.dirname(path), exist_ok=True)
        if os.path.lexists(path):
            if os.path.isdir(path) and not os.path.islink(path):
                raise Refuse(f"{x['path']}: a directory is in the way of a link")
            os.remove(path)
        os.symlink(x["target"], path)
    for x in links:  # every link must lead somewhere inside the data
        path = os.path.join(dest, x["path"])
        if not os.path.exists(path):
            raise Refuse(f"{x['path']}: the link's target {x['target']} is not among the data")
    for f in files:  # the final word: every file is there with its size
        path = os.path.join(dest, f["path"])
        if not os.path.isfile(path) or os.path.getsize(path) != f["size"]:
            raise Refuse(f"{f['path']}: missing after the download")
    say(f"data: complete, every file matches its sha256 ({down / 1e6:.0f} MB downloaded in {time.time() - t0:.0f} s)")
    return len(files), total, down


# ---------------------------------------------------------------- the verdict

LINE = re.compile(r"^(PASS|FAIL|SKIP)\s+(\S+)\s*(.*)$")
COUNTS = re.compile(r"(\d+)/(\d+) WRF frames, (\d+)/(\d+) WRF variables.*? in (\d+) file pairs")
# the suite's qualifiers of what a comparison left out (tests/verify/exact.py summary, wrf_suite.py): "differences
# not counted: A, B (why)" and "VAR differences not counted (why)"
NOT_COUNTED = re.compile(r"(?:\b([A-Z][A-Z0-9_]*) )?differences not counted(?:: ([^(;\[\]]+))?")


def uncounted(text):
    """The variables a PASS line says it did not count (a set), or None when a qualifier names none."""
    names = set()
    for m in NOT_COUNTED.finditer(text):
        got = [x.strip() for x in (m.group(2) or "").split(",") if x.strip()] or ([m.group(1)] if m.group(1) else [])
        if not got:
            return None
        names.update(got)
    return names


def judge(checks, log, status):
    """The verdict of a wrf_suite.py run: (code, rows, problems). checks: select()'s list; log: the suite's
    output; status: its exit status. code 0: every check has a PASS line at tolerance 0 against WRF with at least
    the expected frames, variables and file pairs; 1: a check FAILed; 2: anything else (refused).
    rows: [(name, PASS | FAIL | REFUSED, text)]."""
    lines = {}
    for ln in (log or "").splitlines():
        m = LINE.match(ln)
        if m:
            lines.setdefault(m.group(2), []).append((m.group(1), ln.strip()))
    rows, problems, failed = [], [], False
    for name, _build, c, on_gpu in checks:
        got = lines.get(name, [])
        if len(got) != 1:
            rows.append((name, "REFUSED", "no result line" if not got else "more than one result line"))
            problems.append(f"{name}: {'no result' if not got else 'several results'} in the suite's output")
            continue
        kind, text = got[0]
        if kind == "FAIL":
            failed = True
            rows.append((name, "FAIL", text))
            continue
        if kind == "SKIP":
            rows.append((name, "REFUSED", text))
            problems.append(f"{name}: skipped, nothing was compared")
            continue
        m = COUNTS.search(text)
        if "[vs WRF tol 0]" not in text or not m:
            rows.append((name, "REFUSED", text))
            problems.append(f"{name}: its PASS line is not a comparison with WRF at tolerance 0")
            continue
        if "not compared" in text:  # e.g. "global attributes not compared": the reference lacked its namelist.input
            rows.append((name, "REFUSED", text))
            problems.append(f"{name}: its PASS line says a part of the output was not compared")
            continue
        unc = uncounted(text)
        extra = sorted(unc - set(c.get("uncounted", []))) if unc is not None else None
        if extra is None or extra:
            rows.append((name, "REFUSED", text))
            problems.append(f"{name}: differences not counted in "
                            f"{', '.join(extra) if extra else 'variables the line does not name'}, which "
                            f"verify_cases.json does not list for this case")
            continue
        frames, variables, files = int(m.group(1)), int(m.group(3)), int(m.group(5))
        e = c["expect"]  # a GPU twin compares the same WRF files as its CPU case
        short = [f"{k} {v} < {e[k]}" for k, v in (("frames", frames), ("variables", variables), ("files", files))
                 if v < e[k]]
        if short:
            rows.append((name, "REFUSED", text))
            problems.append(f"{name}: compared less than expected ({', '.join(short)})")
            continue
        rows.append((name, "PASS", text))
    if not rows or not any(r[1] in ("PASS", "FAIL") for r in rows):
        problems.append("nothing was compared")
    if failed:
        return 1, rows, problems
    if problems:
        return 2, rows, problems
    if status != 0:
        return 2, rows, [f"the suite ended with status {status} although every case has a PASS line"]
    return 0, rows, []


# ---------------------------------------------------------------- the machine

def machine():
    """What the report says about the machine and the tool chain (no host name, no user name, no paths)."""
    info = {"system": f"{platform.system()} {platform.release()}", "arch": platform.machine()}
    try:
        osr = dict(ln.rstrip("\n").split("=", 1) for ln in open("/etc/os-release") if "=" in ln)
        info["os"] = osr.get("PRETTY_NAME", "").strip('"')
    except OSError:
        info["os"] = ""
    try:
        info["glibc"] = os.confstr("CS_GNU_LIBC_VERSION").split()[-1]
    except (ValueError, OSError, AttributeError):
        info["glibc"] = platform.libc_ver()[1]
    cpu = {}
    try:
        for ln in open("/proc/cpuinfo"):
            k, _, v = ln.partition(":")
            if k.strip() in ("model name", "vendor_id", "flags") and k.strip() not in cpu:
                cpu[k.strip()] = v.strip()
    except OSError:
        pass
    flags = set(cpu.get("flags", "").split())
    info["cpu"] = cpu.get("model name", "")
    info["cpu_vendor"] = cpu.get("vendor_id", "")
    info["cpu_flags"] = " ".join(f for f in ("sse4_1", "avx2", "fma", "avx512f") if f in flags)
    info["cpus"] = os.cpu_count() or 1
    try:
        info["memory_gb"] = round(os.sysconf("SC_PAGE_SIZE") * os.sysconf("SC_PHYS_PAGES") / 2 ** 30, 1)
    except (ValueError, OSError):
        info["memory_gb"] = 0
    cxx = os.environ.get("CXX") or "c++"
    cc = os.environ.get("CC") or "cc"
    info["cxx"] = (out([cxx, "--version"]).splitlines() or [""])[0]
    info["cc"] = (out([cc, "--version"]).splitlines() or [""])[0]
    info["cxx_ver"] = out([cxx, "-dumpfullversion", "-dumpversion"])
    info["cmake"] = (out(["cmake", "--version"]).splitlines() or [""])[0]
    info["netcdf"] = out(["nc-config", "--version"])
    info["python"] = platform.python_version()
    for mod in ("numpy", "netCDF4"):
        try:
            info[mod] = __import__(mod).__version__
        except Exception:  # noqa: BLE001
            info[mod] = ""
    return info


def prerequisites(info, need_build, gpu, work):
    """The missing prerequisites as text lines ([] when all are there)."""
    miss = []
    if platform.system() != "Linux":
        miss.append(f"Linux is required (this is {platform.system()})")
    if need_build:
        if not info["cxx"]:
            miss.append("no C++ compiler (c++ or $CXX)")
        elif "clang" in info["cxx"].lower() or not re.search(r"g\+\+|gcc|GCC|c\+\+ \(", info["cxx"]):
            miss.append(f"the C++ compiler must be GNU g++ (found: {info['cxx']}); set CXX and CC")
        elif version_tuple(info["cxx_ver"])[:1] < (11,):
            miss.append(f"g++ 11 or later is required (found {info['cxx_ver']})")
        if not info["cc"]:
            miss.append("no C compiler (cc or $CC)")
        if version_tuple(info["cmake"]) < (3, 24):
            miss.append(f"CMake 3.24 or later is required (found: {info['cmake'] or 'none'})")
        if not shutil.which("make") and not shutil.which("ninja"):
            miss.append("make or ninja")
        inc = ["/usr/include", "/usr/local/include"] + [p for p in os.environ.get("CPATH", "").split(":") if p]
        inc += [os.path.join(p, "include") for p in os.environ.get("CMAKE_PREFIX_PATH", "").split(":") if p]
        nc = out(["nc-config", "--includedir"])
        if not info["netcdf"] and not any(os.path.exists(os.path.join(d, "netcdf.h")) for d in inc + [nc]):
            miss.append("the NetCDF-C development files (netcdf.h, nc-config)")
        hdf = inc + ["/usr/include/hdf5/serial"]
        if not any(os.path.exists(os.path.join(d, "hdf5.h")) for d in hdf) and not shutil.which("h5cc"):
            miss.append("the HDF5 C development files (hdf5.h)")
        if not any(os.path.exists(os.path.join(d, "zlib.h")) for d in inc):
            miss.append("the zlib development files (zlib.h)")
    if sys.version_info < (3, 8):
        miss.append(f"Python 3.8 or later (this is {info['python']})")
    for mod in ("numpy", "netCDF4"):
        if not info[mod]:
            miss.append(f"the Python module {mod}")
    if gpu:
        if not shutil.which("nvcc") and need_build:
            miss.append("nvcc (the CUDA Toolkit 12.1 or later) for --gpu")
        if not out(["nvidia-smi", "--query-gpu=name", "--format=csv,noheader"]):
            miss.append("an NVIDIA GPU that nvidia-smi sees, for --gpu")
    return miss


def conditions(info, builds, facts=None):
    """(lines of the stated conditions, reasons why this machine is outside them: {build or '': [reason]}). facts:
    {build: build_facts()} of the builds made or given (their compiler and options instead of $CXX's)."""
    text = [
        "Stated conditions of bit identity (docs/STATUS.md, docs/FP32_IDENTITY.md):",
        "  - the verified configurations of docs/STATUS.md only; this run covers the cases listed below, not",
        "    every namelist;",
        "  - the WRF references: WRF v4.8.0, gfortran 14.2, glibc 2.41 (Debian 13), one process, made on Intel",
        "    CPUs: real*8 (-r8, or -r8 -fdefault-double-8 where STATUS.md says so) for FP64, default real*4 for",
        "    FP32. WRF's own last bits change with the compiler, its flags and the MPI layout;",
        "  - CPPWRF on x86-64 Linux built with GNU compilers (verified builds: g++ 14.2; g++ 11 to 14 are known",
        "    to work);",
        "  - CPU FP64 calls the machine's glibc math library: the stated system is glibc 2.41. On another glibc",
        "    version an FP64 difference can come from that library;",
        "  - CPU FP32 carries glibc 2.41's float functions in the executable: on x86-64 its result does not",
        "    depend on the machine's glibc version;",
        "  - Intel and AMD CPUs give the same result (glibc's vector log / log10 are computed as on Intel,",
        "    CPPWRF_PORTABLE_LIBMVEC); tested generations: Intel Comet Lake, Emerald Rapids, Granite Rapids; AMD",
        "    Zen 3, Zen 4, Zen 5. Older CPUs were not tested;",
        "  - GPU (--gpu): NVIDIA CUDA only (verified on sm_75, sm_80, sm_89, sm_120); AMD GPUs are not verified.",
    ]
    outside = {}
    if info["arch"] not in ("x86_64", "AMD64"):
        outside.setdefault("", []).append(f"architecture {info['arch']} (stated: x86-64)")
    for b in builds:
        f = (facts or {}).get(b)
        if f is None:
            continue
        if not f.get("cxx"):
            outside.setdefault(b, []).append("its compiler and options are not established (a given binary without "
                                             "its build's CMakeCache.txt)")
            continue
        major = version_tuple(f.get("cxx_ver", ""))[:1]
        if not f.get("gnu") or not major or not ((11,) <= major <= (14,)):
            outside.setdefault(b, []).append(f"compiler {f.get('cxx_id') or f['cxx']} (stated: GNU g++, known to work: "
                                             f"11 to 14)")
        if f.get("options", {}).get("CPPWRF_PORTABLE_LIBMVEC", "ON").upper() in ("OFF", "0", "FALSE", "NO"):
            outside.setdefault(b, []).append("CPPWRF_PORTABLE_LIBMVEC=OFF (the CPU's own vector log / log10)")
    if info["cpu_vendor"] and info["cpu_vendor"] not in ("GenuineIntel", "AuthenticAMD"):
        outside.setdefault("", []).append(f"CPU vendor {info['cpu_vendor']}")
    if version_tuple(info["glibc"])[:2] != (2, 41):
        for b in ("cpu_dp", "cuda_dp"):
            if b in builds:
                outside.setdefault(b, []).append(f"glibc {info['glibc']} (stated for FP64: 2.41)")
    return text, outside


def head_commit():
    """The source tree's commit ('' without a git checkout)."""
    git = ["git", "-c", f"safe.directory={REPO}", "-C", REPO]  # a checkout mounted into a container: another owner
    return out(git + ["rev-parse", "HEAD"]) if os.path.exists(os.path.join(REPO, ".git")) else ""


def source_id():
    v = ""
    m = re.search(r"project\(CPPWRF VERSION ([0-9.]+)", open(os.path.join(REPO, "CMakeLists.txt")).read())
    if m:
        v = m.group(1)
    git = ["git", "-c", f"safe.directory={REPO}", "-C", REPO]
    commit = head_commit()
    if not commit:
        return f"CPPWRF {v} (no git checkout: a source archive)"
    st = [ln for ln in out(git + ["status", "--porcelain", "--untracked-files=all"]).splitlines() if ln]
    mod, new = sum(1 for ln in st if not ln.startswith("??")), sum(1 for ln in st if ln.startswith("??"))
    return f"CPPWRF {v}, commit {commit}" + (f", with {mod} locally modified files" if mod else "") + \
        (f", {new} untracked files" if new else "")


def clean_env(environ):
    """(the environment for the builds and the cases: without the caller's CPPWRF_* variables, sorted names of
    those removed (the tool's own CPPWRF_VERIFY_* not named)). A CPPWRF_* variable selects another code path of the
    model (CPPWRF_TILES, CPPWRF_LW_BANDSWEEP, ...): the verdict is about the default one."""
    env = {k: v for k, v in environ.items() if not k.startswith("CPPWRF_")}
    return env, sorted(k for k in environ if k.startswith("CPPWRF_") and k not in TOOL_ENV)


def check_cmake_args(args):
    """--cmake-arg values that would change a build's key (precision, backend, the CUDA identity / glibc-math
    switches) or replace its cache: Refuse."""
    for x in args:
        if re.search(r"(" + "|".join(KEY_OPTIONS) + r")(?![A-Za-z0-9_])", x):
            raise Refuse(f"--cmake-arg {x}: the build's key sets this option (each build has its own; --cpu-dp ... "
                         f"take other binaries)")
        if x in ("-C", "-U", "--fresh") or x.startswith(("-C", "-U")):
            raise Refuse(f"--cmake-arg {x}: an initial cache or removed cache entries could change the build's key")


def read_cache(path):
    """{name: value} of a CMakeCache.txt (the INTERNAL entries left out); {} without one."""
    vals = {}
    try:
        for ln in open(path, errors="replace"):
            m = re.match(r"^([A-Za-z_][A-Za-z0-9_.+-]*):([A-Z]+)=(.*)$", ln.rstrip("\n"))
            if m and m.group(2) not in ("INTERNAL", "STATIC"):
                vals[m.group(1)] = m.group(3)
    except OSError:
        return {}
    return vals


def compile_flags(bdir):
    """The C++ flags the build compiles the model with (the cppwrf_core library's, as the generator wrote them:
    flags.make of a Makefile build, build.ninja's FLAGS of a Ninja build); '' when not found."""
    fm = os.path.join(bdir, "CMakeFiles", "cppwrf_core.dir", "flags.make")
    try:
        for ln in open(fm, errors="replace"):
            if ln.startswith("CXX_FLAGS = "):
                return ln.split("=", 1)[1].strip()
    except OSError:
        pass
    try:
        inside = False
        for ln in open(os.path.join(bdir, "build.ninja"), errors="replace"):
            if ln.startswith("build ") and "cppwrf_core.dir" in ln and ln.split(":")[0].endswith(".cpp.o"):
                inside = True
            elif inside and ln.strip().startswith("FLAGS = "):
                return ln.split("=", 1)[1].strip()
            elif inside and not ln.startswith(" "):
                inside = False
    except OSError:
        pass
    return ""


def build_facts(cache_path):
    """What a build's CMakeCache.txt says: compilers (and their versions), build type, flags, the CPPWRF_* options.
    {} when there is no cache."""
    c = read_cache(cache_path)
    if not c:
        return {}
    cxx = c.get("CMAKE_CXX_COMPILER", "")
    ident = (out([cxx, "--version"]).splitlines() or [""])[0] if cxx else ""
    bt = c.get("CMAKE_BUILD_TYPE", "")
    return {"cache": cache_path, "cxx": cxx, "cxx_id": ident, "cxx_ver": out([cxx, "-dumpfullversion", "-dumpversion"]) if cxx else "",
            "gnu": bool(re.search(r"g\+\+|gcc|GCC|c\+\+ \(", ident)) and "clang" not in ident.lower(),
            "cc": c.get("CMAKE_C_COMPILER", ""),
            "cuda": c.get("CMAKE_CUDA_COMPILER", "") if c.get("CPPWRF_ENABLE_CUDA", "").upper() in ("ON", "1", "TRUE") else "",
            "cuda_arch": c.get("CMAKE_CUDA_ARCHITECTURES", ""), "build_type": bt,
            "flags": compile_flags(os.path.dirname(cache_path)) or "(not found in the build directory)",
            "options": {k: v for k, v in sorted(c.items()) if k.startswith("CPPWRF_")}}


def check_key_options(key, facts):
    """The cache's key options must be the build's: Refuse otherwise (a stale or altered cache)."""
    want = {"CPPWRF_DOUBLE": "ON" if key in ("cpu_dp", "cuda_dp") else "OFF",
            "CPPWRF_ENABLE_CUDA": "ON" if key.startswith("cuda") else "OFF"}
    if key == "cuda_sp_id":
        want["CPPWRF_CUDA_FP32_IDENTITY"] = "ON"
    if key == "cuda_dp":
        want["CPPWRF_CUDA_GLIBC_MATH"] = "ON"
    on = lambda v: str(v).upper() in ("ON", "1", "TRUE", "YES", "Y")  # noqa: E731
    bad = [f"{k}={facts['options'].get(k, 'unset')}" for k, w in want.items()
           if on(facts["options"].get(k, "OFF")) != (w == "ON")]
    if bad:
        raise Refuse(f"the {BUILDS[key][3]} build's CMakeCache.txt has {', '.join(bad)}: not the {BUILDS[key][3]} build")


def identify(key, exe, head, built):
    """What the binary says it is (`cppwrf --version`), checked against the build key it runs as and the source
    tree's commit: (version line, note or ''). Refuse when it is another backend, precision or build, when it does
    not answer, or when it comes from another commit (a binary of this run without a recorded commit is noted)."""
    opt, _, _, title = BUILDS[key]
    try:
        r = subprocess.run([exe, "--version"], capture_output=True, text=True, timeout=60)
    except (OSError, subprocess.SubprocessError) as e:
        raise Refuse(f"{opt} {exe}: `--version` could not run ({e})")
    first = (r.stdout or "").strip().splitlines()[:1]
    m = VERSION.match(first[0]) if first else None
    if r.returncode != 0 or not m:
        raise Refuse(f"{opt} {exe}: `--version` does not identify a CPPWRF binary ({(first or ['no output'])[0][:80]})")
    _, commit, backend, prec, bkey = m.groups()
    if (backend, prec) != IDENT[key]:
        raise Refuse(f"{opt} {exe} is a {backend} {prec} build, not the {title} build (backend {IDENT[key][0]}, "
                     f"precision {IDENT[key][1]})")
    if bkey is None and key == "cuda_sp_id":
        raise Refuse(f"{opt} {exe}: its `--version` does not tell the FP32 identity build from the fast one (a binary "
                     f"older than this tool)")
    if bkey is not None and bkey != key:
        raise Refuse(f"{opt} {exe} is the {bkey} build, not the {title} build ({key})")
    note = ""
    if not head:
        note = f"commit {commit}; the source tree has no git commit (a source archive): not checked against it"
    elif commit != head:
        if built and commit == "unknown":
            note = "commit not recorded by CMake; built from this source tree by this run"
        else:
            raise Refuse(f"{opt} {exe} was built from commit {commit}, the source tree (its cases, references and "
                         f"comparison) is at {head}: the verdict would be about another commit")
    return first[0], note


# ---------------------------------------------------------------- build and run

def run_logged(cmd, log, say, what, env=None, cwd=None):
    """Run cmd with its output in the file log; a progress line every minute. Returns (status, seconds)."""
    t0 = last = time.time()
    with open(log, "ab") as f:
        f.write((" ".join(cmd) + "\n").encode())
        f.flush()
        p = subprocess.Popen(cmd, stdout=f, stderr=subprocess.STDOUT, env=env, cwd=cwd)
        while p.poll() is None:
            try:
                time.sleep(2)
            except KeyboardInterrupt:
                p.terminate()
                raise
            if time.time() - last > 60:
                last = time.time()
                tail = ""
                try:
                    with open(log, "rb") as r:
                        r.seek(max(0, os.path.getsize(log) - 4000))
                        marks = re.findall(r"\[\s*(\d+)%\]|^(PASS|FAIL|SKIP)\s+(\S+)", r.read().decode(errors="replace"), re.M)
                        if marks:
                            tail = f"{marks[-1][0]} %" if marks[-1][0] else f"last: {marks[-1][1]} {marks[-1][2]}"
                except OSError:
                    pass
                say(f"  {what}: {last - t0:.0f} s {tail}")
    return p.returncode, time.time() - t0


def build(key, work, jobs, extra, say, logs, env=None):
    """Configure (from a fresh cache: options of an earlier run do not stay) and build one key; its cache must hold
    the key's options. env: the build's environment (clean_env; git may read a checkout of another owner)."""
    opt, bdir, flags, title = BUILDS[key]
    b = os.path.join(work, bdir)
    log = os.path.join(logs, f"{bdir}.log")
    check_cmake_args(extra)
    cmd = ["cmake", "--fresh", "-S", REPO, "-B", b, "-DCMAKE_BUILD_TYPE=Release"] + flags + list(extra)
    env = dict(env if env is not None else os.environ)
    n = int(env.get("GIT_CONFIG_COUNT") or 0)  # CMake records the commit with git (a container's mounted checkout)
    env.update({"GIT_CONFIG_COUNT": str(n + 1), f"GIT_CONFIG_KEY_{n}": "safe.directory", f"GIT_CONFIG_VALUE_{n}": REPO})
    say(f"build {title}: {' '.join(cmd[6:])} (log: {log})")
    st, t1 = run_logged(cmd, log, say, f"configure {title}", env=env)
    if st != 0:
        raise Refuse(f"the CMake configuration of the {title} build failed (see {log})")
    facts = build_facts(os.path.join(b, "CMakeCache.txt"))
    if not facts:
        raise Refuse(f"the {title} build has no CMakeCache.txt")
    check_key_options(key, facts)
    st, t2 = run_logged(["cmake", "--build", b, "--target", "cppwrf", f"-j{jobs}"], log, say, f"build {title}", env=env)
    exe = os.path.join(b, "cppwrf")
    if st != 0 or not os.path.exists(exe):
        raise Refuse(f"the {title} build failed (see {log})")
    say(f"build {title}: done in {t1 + t2:.0f} s")
    return exe, t1 + t2, " ".join(cmd[6:]), facts


def join_cmake_args(argv):
    """`--cmake-arg -DNAME=VALUE` (docs/VERIFY.md) as `--cmake-arg=-DNAME=VALUE`: argparse would take a value that
    starts with '-' for an option of its own and stop."""
    out_, i = [], 0
    while i < len(argv):
        if argv[i] == "--cmake-arg" and i + 1 < len(argv):
            out_.append("--cmake-arg=" + argv[i + 1])
            i += 2
        else:
            out_.append(argv[i])
            i += 1
    return out_


def main(argv=None):
    ap = argparse.ArgumentParser(add_help=False)
    ap.add_argument("-h", "--help", action="store_true")
    ap.add_argument("--quick", action="store_true")
    ap.add_argument("--cases", default="")
    ap.add_argument("--work", default=os.path.join(REPO, "build-verify"))
    ap.add_argument("--jobs", type=int, default=0)
    ap.add_argument("--threads", type=int, default=0)
    ap.add_argument("--gpu", action="store_true")
    ap.add_argument("--gpu-only", action="store_true")
    ap.add_argument("--cmake-arg", action="append", default=[])
    ap.add_argument("--cpu-dp")
    ap.add_argument("--cpu-sp")
    ap.add_argument("--cuda-dp")
    ap.add_argument("--cuda-sp-id")
    ap.add_argument("--data-only", action="store_true")
    ap.add_argument("--report")
    ap.add_argument("--list", action="store_true")
    a = ap.parse_args(join_cmake_args(sys.argv[1:] if argv is None else argv))
    if a.help:
        print(__doc__)
        return 0
    work = os.path.abspath(a.work)
    logs = os.path.join(work, "logs")
    report_path = os.path.abspath(a.report) if a.report else os.path.join(work, "cppwrf_verify_report.txt")
    rep = []  # the report's lines

    def say(s=""):
        print(s, flush=True)

    def both(s=""):
        say(s)
        rep.append(redact(s, work))  # the report: no paths, no user name (the console and the logs keep them)

    t_start = time.time()
    code, rows, problems, stage = 2, [], [], {}
    info, checks, outside = None, [], {}
    ident, facts = {}, {}  # per build: (`--version` line, note), build_facts()
    shown = []

    def report_builds():
        """The builds' facts (each build's CMakeCache.txt, the binary's own --version) and whether they are within
        the stated conditions; once, after the builds (or at a refusal, with what is known)."""
        nonlocal outside
        if shown or info is None:
            return
        shown.append(1)
        bl = list(dict.fromkeys(b for _, b, _, _ in checks))
        _, outside = conditions(info, bl, {b: facts.get(b, {}) for b in bl if b in ident})
        if ident:
            both("Builds (the binary's `cppwrf --version`; compilers and options from the build's CMakeCache.txt):")
        for b in bl:
            if b not in ident:
                continue
            ver, note = ident[b]
            f = facts.get(b) or {}
            both(f"  {BUILDS[b][3]}: {ver}" + (" [given binary]" if stage.get(f"build {BUILDS[b][3]}", (1, ""))[1].startswith("given") else ""))
            if note:
                both(f"    note: {note}")
            if f:
                both(f"    compiler: {f['cxx_id'] or f['cxx']} ({f['cxx']}); C: {f['cc']}" +
                     (f"; CUDA: {f['cuda']} (architectures {f['cuda_arch']})" if f["cuda"] else ""))
                both(f"    build type {f['build_type']}, C++ flags of the model: {f['flags']}")
                both("    options: " + " ".join(f"{k}={v}" for k, v in f["options"].items()))
            else:
                both("    compiler and options: not established (no CMakeCache.txt next to the given binary)")
        if outside:
            both("  OUTSIDE the stated conditions:")
            for b, why in outside.items():
                both(f"    {BUILDS[b][3] + ': ' if b else ''}{'; '.join(why)}")
            both("    A difference found here is then no contradiction of the stated claim; a match still counts.")
        elif ident:
            both("  within the stated conditions: yes")
        both()

    try:
        cases = load_cases()
        manifest = load_manifest()
        if a.list:
            for c in cases:
                fs, _ = needed(manifest, [c["name"]])
                print(f"{c['name']:34s} {c['tier']:8s} {BUILDS[c['build']][3]:9s} {sum(f['size'] for f in fs) / 1e6:6.0f} MB  {c['what']}")
            for tier in ("quick", "all"):
                names = [c["name"] for c in cases if tier == "all" or c["tier"] == "quick"]
                fs, _ = needed(manifest, names)
                print(f"{tier}: {len(names)} cases, {sum({f['sha256']: f['size'] for f in fs}.values()) / 1e6:.0f} MB to download, "
                      f"{sum(f['size'] for f in fs) / 1e6:.0f} MB on disk")
            return 0
        checks = select(cases, a.quick, [n for n in a.cases.split(",") if n], a.gpu, a.gpu_only)
        builds = list(dict.fromkeys(b for _, b, _, _ in checks))
        given = {"cpu_dp": a.cpu_dp, "cpu_sp": a.cpu_sp, "cuda_dp": a.cuda_dp, "cuda_sp_id": a.cuda_sp_id}
        info = machine()
        cond, outside = conditions(info, builds)
        env0, cleared = clean_env(os.environ)
        both("CPPWRF: verify on your own machine (docs/VERIFY.md)")
        both(f"date (UTC): {time.strftime('%Y-%m-%d %H:%M', time.gmtime())}")
        both(f"source: {source_id()}")
        both(f"reference data: release {manifest[1]} of github.com/{manifest[0]} (WRF v4.8.0 output files); manifest "
             f"sha256 {sha256_of(os.path.join(HERE, 'verify_data.tsv'))[:16]}")
        both("comparison: tolerance 0 (tests/verify/exact.py: every variable of WRF's file, every WRF frame up to the")
        both("  case's time, types and attributes; NaN equals only NaN, -0 differs from +0)")
        both("environment: " + (f"CPPWRF_* variables of the caller cleared for the builds and the cases (they select "
                                f"other code paths): {', '.join(cleared)}" if cleared else "no CPPWRF_* variable set"))
        both()
        for ln in cond:
            both(ln)
        both()
        both("This machine:")
        both(f"  system: {info['os'] or info['system']} ({info['system']}, {info['arch']}), glibc {info['glibc']}")
        both(f"  CPU: {info['cpu']} ({info['cpu_vendor']}; {info['cpu_flags']}), {info['cpus']} CPUs, {info['memory_gb']} GB memory")
        both(f"  compilers on the PATH: {info['cxx']} | {info['cc']}")
        both(f"  {info['cmake']}; NetCDF: {info['netcdf'] or 'no nc-config'}; Python {info['python']}, numpy {info['numpy']}, netCDF4 {info['netCDF4']}")
        if a.gpu or a.gpu_only:
            both(f"  GPU: {out(['nvidia-smi', '--query-gpu=name,driver_version', '--format=csv,noheader']) or 'none seen'}; "
                 f"{(out(['nvcc', '--version']).splitlines() or ['no nvcc'])[-1]}")
        both()
        check_cmake_args(a.cmake_arg)
        need_build = [b for b in builds if not given[b]]
        miss = prerequisites(info, bool(need_build), a.gpu or a.gpu_only, work)
        os.makedirs(logs, exist_ok=True)
        fs, _ = needed(manifest, [n for n, _, _, _ in checks])
        free = shutil.disk_usage(work).free
        want = sum(f["size"] for f in fs) * 2.2 + len(need_build) * 1.5e9 + 1e9
        if free < want:
            miss.append(f"free disk space in {work}: {free / 1e9:.1f} GB, about {want / 1e9:.1f} GB needed")
        if miss:
            both("Missing prerequisites:")
            for m in miss:
                both(f"  - {m}")
            both(f"On Debian 13 or Ubuntu 24.04: sudo {APT}")
            raise Refuse("prerequisites are missing")
        # the given binaries first: one that is not what it is given as stops before the data and the builds
        head = head_commit()
        bins = {}
        for b in builds:
            if given[b]:
                if not os.path.isfile(given[b]) or not os.access(given[b], os.X_OK):
                    raise Refuse(f"{BUILDS[b][0]} {given[b]}: no such executable")
                bins[b] = os.path.abspath(given[b])
                ident[b] = identify(b, bins[b], head, False)
                facts[b] = build_facts(os.path.join(os.path.dirname(bins[b]), "CMakeCache.txt"))
                if facts[b]:
                    check_key_options(b, facts[b])
        # the data first: a machine without network access stops before the long builds
        t0 = time.time()
        nfiles, nbytes, down = fetch_data(manifest, [n for n, _, _, _ in checks], os.path.join(work, "data"), say)
        stage["data"] = (time.time() - t0, f"{nfiles} files, {nbytes / 1e6:.0f} MB, {down / 1e6:.0f} MB downloaded now")
        if a.data_only:
            both(f"data only: {stage['data'][1]}; no case was run")
            raise Refuse("--data-only: nothing was compared")
        jobs = a.jobs or max(1, min(info["cpus"], int(info["memory_gb"] // 2) or 1))
        for b in builds:
            if given[b]:
                stage[f"build {BUILDS[b][3]}"] = (0, "given binary (not built by this run)")
            else:
                exe, secs, flags, facts[b] = build(b, work, jobs, a.cmake_arg, say, logs, env0)
                bins[b] = exe
                ident[b] = identify(b, exe, head, True)
                stage[f"build {BUILDS[b][3]}"] = (secs, f"{flags}, -j{jobs}")
        report_builds()
        # the cases: the suite of the project's CI, on exactly the selected names
        runs = os.path.join(work, "runs")
        shutil.rmtree(runs, ignore_errors=True)
        env = dict(env0, CPPWRF_WRF_RUNS=os.path.join(work, "data", "wrf_runs"),
                   CPPWRF_WRF_REF=os.path.join(work, "data", "wrf_ref"), CPPWRF_SCRATCH=os.path.join(work, "scratch"),
                   OMP_NUM_THREADS=str(a.threads or info["cpus"]), PYTHONDONTWRITEBYTECODE="1")
        os.makedirs(env["CPPWRF_SCRATCH"], exist_ok=True)
        cmd = [sys.executable, os.path.join(REPO, "tests", "verify", "wrf_suite.py")]
        for b, exe in bins.items():
            cmd += [BUILDS[b][0], exe]
        cmd += ["--only", ",".join(n for n, _, _, _ in checks), "--exact", "--jobs", "1", "--out", runs]
        slog = os.path.join(logs, "suite.log")
        if os.path.exists(slog):
            os.remove(slog)
        say(f"cases: {len(checks)} with {env['OMP_NUM_THREADS']} threads (log: {slog})")
        st, secs = run_logged(cmd, slog, say, "cases", env=env, cwd=REPO)
        stage["cases"] = (secs, f"{len(checks)} cases, {env['OMP_NUM_THREADS']} threads")
        text = open(slog, errors="replace").read()
        text = text.split("\n", 1)[1] if "\n" in text else ""  # without the command line
        code, rows, problems = judge(checks, text, st)
    except Refuse as e:
        code = 2
        problems.append(str(e))
    except KeyboardInterrupt:
        code = 2
        problems.append("interrupted")
    # the summary
    report_builds()
    both("Cases:")
    by = {r[0]: r for r in rows}
    for name, b, c, on_gpu in checks:
        r = by.get(name, (name, "NOT RUN", ""))
        both(f"  {r[1]:8s} {name}  [{BUILDS[b][3]}]")
        both(f"           {c['what']}" + (" (on the GPU)" if on_gpu else ""))
        if r[2]:
            both(f"           {r[2]}")
    both()
    for k, (secs, what) in stage.items():
        both(f"  {k}: {secs:.0f} s ({what})")
    both(f"  total: {time.time() - t_start:.0f} s")
    both()
    npass = sum(1 for r in rows if r[1] == "PASS")
    if code == 0:
        both(f"RESULT: VERIFIED: {npass}/{len(checks)} cases bit-identical to WRF v4.8.0's output at tolerance 0")
        gb = [BUILDS[b][3] for b in ident if stage.get(f"build {BUILDS[b][3]}", (1, ""))[1].startswith("given")]
        if gb:
            both(f"  (the cases above, run on this machine; given binaries, checked by their `--version` but not built "
                 f"by this run: {', '.join(gb)}; not a statement about other configurations)")
        else:
            both("  (the cases above, built and run on this machine; not a statement about other configurations)")
        for b, (_, note) in ident.items():
            if note:
                both(f"  note ({BUILDS[b][3]}): {note}")
    elif code == 1:
        bad = [r[0] for r in rows if r[1] == "FAIL"]
        both(f"RESULT: MISMATCH: {len(bad)} of {len(checks)} cases differ from WRF's output: {', '.join(bad)}")
        fo = sorted({(BUILDS[b][3], why) for n, b, _, _ in checks if n in bad
                     for why in outside.get(b, []) + outside.get("", [])})
        if fo:
            both("  This machine is outside the stated conditions for these: " + "; ".join(f"{t}: {w}" for t, w in fo))
            both("  Repeat in a Debian 13 container (docs/VERIFY.md) to check under the stated conditions.")
        for p in problems:
            both(f"  also: {p}")
        both(f"  Please send the report and {logs} to {CONTACT}.")
    else:
        both("RESULT: NOT VERIFIED: the tool refused to give a verdict; this is not a pass")
        for p in problems:
            both(f"  - {p}")
    try:
        os.makedirs(os.path.dirname(report_path), exist_ok=True)
        with open(report_path, "w") as f:
            f.write("\n".join(rep) + "\n")
        say(f"report: {report_path} (to share it: {CONTACT})")
    except OSError as e:
        say(f"the report could not be written: {e}")
        code = code or 2
    return code


if __name__ == "__main__":
    sys.exit(main())
