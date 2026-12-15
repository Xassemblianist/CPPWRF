#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""wrf_ref_run.py RUNS DEST WRFEXE NAME BASE SECTION.key=value ... [--prepare-only]

A WRF reference run in the layout of the suite references (tests/verify/wrf_suite.py): DEST/run_NAME with the
inputs and tables of RUNS/BASE (links), wrf.exe -> WRFEXE and BASE's namelist.input with the given changes (key
replaced or added in &SECTION; run_* and history_interval_s from time_control.run_seconds /
time_control.history_interval_s, one history file), and DEST/run_NAME/steps: the same namelist for 3 time steps
with history every step. Both run wrf.exe (in parallel) unless --prepare-only. Special keys: run.real=EXE:DIR,...
makes the inputs first: real.exe (EXE, next to WRFEXE) runs in run_NAME on the met_em files of RUNS/DIR,... (the
first directory holding a file name gives it) with the same namelist, and both runs read its wrfinput / wrfbdy
(/ wrflowinp / wrffdda) instead of BASE's; run.steps=0 leaves the 3-step run out (long references). run.segment=S runs wrf.exe in parts of
S seconds, each resumed from the previous part's wrfrst files (WRF's own restart; for runs longer than a spot VM
lasts), and merges each domain's history files into the first part's (each part but the last runs one history
interval past its end, so that the history frames and wrfrst files at the part's end come from within the run as in
an uninterrupted run: at a run's last step WRF's nest history differs); with the adaptive time step
(use_adaptive_time_step) each part keeps its own history files instead, cut before the next part's first frame: WRF's
resumed adaptive run is not its uninterrupted run (the CFL maxima are not in wrfrst), so the reference serves only a
run restarted at the same time, whose resumed files carry the step and start of WRF's resumed files (DT, START_DATE);
with the environment WRFREF_PARTS (a bucket
prefix) the run directory goes there after each part and a new run continues after the last part found there.
run.parts=A-B (with run.segment, not with WRFREF_PARTS; for runs longer than one CI job, tools/longrun): only parts
A..B (0-based) of that segmentation; part A > 0 resumes from BASE's wrfrst files at its start (one per domain, linked
in for the part and removed after it), and each part keeps its own history files with their overlap frames, not
merged (tools/longrun/assemble.py merges the parts of all jobs and checks each overlap frame against the next part's).
run.copy=SRC:DEST,... copies the repository files SRC (paths from the repository root, e.g. an
observation file of tests/data/obs) into run_NAME and run_NAME/steps as DEST (a copy, so that the reference's data
tar carries it).
run.wrf=PATH runs the wrf.exe at PATH instead of WRFEXE (e.g. a build of the same flavour without nesting, which WRF's
2D idealized cases need).
Prints one line per run: NAME[/steps] SUCCESS | WRF-FAILED [error lines] (NAME REAL-FAILED [error lines] when
real.exe fails)."""
import datetime
import glob
import os
import re
import shutil
import subprocess
import sys
import time

args = [a for a in sys.argv[1:] if a != "--prepare-only"]
prepare_only = len(args) != len(sys.argv) - 1
runs, dest, wrfexe, name, base = args[:5]
sets = [a.split("=", 1) for a in args[5:]]
special = {k: v for k, v in sets if k in ("run.real", "run.steps", "run.segment", "run.parts", "run.copy", "run.wrf")}
sets = [(k, v) for k, v in sets if k not in special]
wrfexe_run = special.get("run.wrf", wrfexe)
src = os.path.join(runs, base)
INPUTS = r"(wrfinput.*|wrfbdy.*|wrflowinp.*|wrffdda.*)$"


def setkey(nl, sec, key, val):  # as tools/gcp/matrix_variant.py (keeping the line breaks)
    m = re.search(rf"&{sec}\b(.*?)\n\s*/", nl, re.S | re.I)
    if not m:
        return nl.rstrip("\n") + f"\n\n&{sec}\n {key} = {val},\n/\n"
    body = m.group(1)
    pat = re.compile(rf"^[ \t]*{key}\s*=.*$", re.M | re.I)
    line = f" {key} = {val},"
    body = pat.sub(line, body) if pat.search(body) else body + "\n" + line
    return nl[:m.start(1)] + body + nl[m.end(1):]


def wrf_failed(d, logname="wrf.log", rc=0):
    """None when wrf.exe exited with status 0 (rc) and with SUCCESS in d, else its error lines (never empty). A dmpar
    wrf.exe (mpiexec -n 1) writes its messages to rsl.error.0000, read when the log lacks the SUCCESS line."""
    log = open(os.path.join(d, logname), errors="replace").read()
    if rc:
        lines = log.strip().splitlines()
        return [f"exit status {rc}"] + ([l.strip() for l in lines if 'ERROR' in l or 'FATAL' in l][:3] or lines[-1:])
    if "SUCCESS COMPLETE WRF" in log:
        return None
    rsl = os.path.join(d, "rsl.error.0000")
    if os.path.exists(rsl):
        r = open(rsl, errors="replace").read()
        if "SUCCESS COMPLETE WRF" in r:
            return None
        log = log + "\n" + r
    lines = log.strip().splitlines()
    return [l.strip() for l in lines if 'ERROR' in l or 'FATAL' in l][:4] or lines[-1:] or [f"{logname}: empty, no SUCCESS"]


def nlint(nl, key, default=None):
    """The (first) integer value of a namelist key; `default` when the namelist does not set it (WRF's default)."""
    m = re.search(rf"^\s*{key}\s*=\s*(\d+)", nl, re.M | re.I)
    if m is None and default is None:
        raise KeyError(f"namelist.input sets no {key}")
    return int(m.group(1)) if m else default


def segmented(R, nl, seg, parts_prefix, parts=None):
    """wrf.exe in R in parts of `seg` seconds (run.segment), each but the last one history interval longer, the wrfrst
    files of the namelist's restart_interval kept; then each domain's history files appended to the first part's file
    up to the next part's start. None or the error lines."""
    total, ri, ndom = nlint(nl, "run_seconds"), nlint(nl, "restart_interval") * 60, nlint(nl, "max_dom", 1)
    his = re.search(r"^\s*history_interval_s\s*=\s*([\d,\s]+)", nl, re.M).group(1)
    hi = max(int(x) for x in his.replace(",", " ").split())  # the overlap of the parts
    if total % seg or seg % 60 or hi >= seg:
        return [f"run_seconds {total} is not a multiple of run.segment {seg} (whole minutes, above the history interval)"]
    t0 = datetime.datetime(*(nlint(nl, f"start_{k}", 0 if k in ("minute", "second") else None)
                             for k in ("year", "month", "day", "hour", "minute", "second")))
    tag = lambda t: t.strftime("%Y-%m-%d_%H:%M:%S")
    first, kend = 0, total // seg - 1
    if os.path.lexists(os.path.join(R, "longrun_manifest.json")):  # only this run's success writes one
        os.remove(os.path.join(R, "longrun_manifest.json"))
    if parts:  # run.parts=A-B: parts A..B only, part A > 0 from BASE's wrfrst files at its start
        m = re.fullmatch(r"(\d+)(?:-(\d+))?", parts.strip())
        if not m:
            return [f"run.parts {parts}: not A or A-B"]
        first, kend = int(m.group(1)), int(m.group(2) or m.group(1))
        if parts_prefix or not 0 <= first <= kend <= total // seg - 1:
            return [f"run.parts {parts}: outside parts 0-{total // seg - 1} or with WRFREF_PARTS"]
        t = t0 + datetime.timedelta(seconds=first * seg)
        seeds = sorted(glob.glob(os.path.join(src, f"wrfrst_d??_{tag(t)}"))) if first else []
        if first and len(seeds) != ndom:
            return [f"run.parts {parts}: BASE has {len(seeds)} wrfrst files at {tag(t)} for {ndom} domains"]
        for f in seeds:
            dst = os.path.join(R, os.path.basename(f))
            if os.path.lexists(dst):
                os.remove(dst)
            os.symlink(os.path.realpath(f), dst)
    if parts_prefix:  # the last part a previous VM kept
        ls = subprocess.run(["gcloud", "storage", "ls", f"{parts_prefix}-part*.tar"], capture_output=True, text=True)
        done = sorted(int(m.group(1)) for m in re.finditer(r"-part(\d+)\.tar", ls.stdout))
        if done:
            subprocess.run(f"gcloud storage cat {parts_prefix}-part{done[-1]}.tar | tar xf - -C {os.path.dirname(R)}",
                           shell=True, check=True)
            first = done[-1]
    wall = {}
    for k in range(first, kend + 1):
        t = t0 + datetime.timedelta(seconds=k * seg)
        n = nl
        last = k == total // seg - 1
        for key, v in [("run_seconds", seg if last else seg + hi), ("restart", ".true." if k else ".false."),
                       ("restart_interval", seg // 60)] \
                + [(f"start_{u}", getattr(t, u)) for u in ("year", "month", "day", "hour", "minute", "second")]:
            n = setkey(n, "time_control", key, ", ".join([str(v)] * (1 if key in ("run_seconds", "restart",
                                                                                  "restart_interval") else ndom)))
        open(os.path.join(R, "namelist.input"), "w").write(n)
        for f in ("rsl.error.0000", "rsl.out.0000"):  # a dmpar wrf.exe's log of this part only
            if os.path.exists(os.path.join(R, f)):
                os.remove(os.path.join(R, f))
        w0 = time.monotonic()
        rc = subprocess.run(f"./wrf.exe > wrf_part{k}.log 2>&1", shell=True, cwd=R, env=wrf_env).returncode
        wall[k] = round(time.monotonic() - w0)
        bad = wrf_failed(R, f"wrf_part{k}.log", rc)
        # the part's wall time (tools/longrun/dispatch.sh budget: the week's dispatches from part 0's time)
        print(f"{os.path.basename(R)} PART {k}: {seg if last else seg + hi} s simulated, {wall[k]} s wall"
              + (", FAILED" if bad else ""), flush=True)
        if bad:
            return [f"part {k}"] + bad
        if k:  # the wrfrst files this part started from, unless at a restart time of the reference's namelist
            for f in glob.glob(os.path.join(R, f"wrfrst_d??_{tag(t)}")):
                if (k * seg) % ri or os.path.islink(f):  # (a link: run.parts' seed from BASE)
                    os.remove(f)
        if parts_prefix:
            subprocess.run(f"tar cf - -C {os.path.dirname(R)} {os.path.basename(R)} | "
                           f"gcloud storage cp - {parts_prefix}-part{k + 1}.tar -q > /dev/null 2>&1", shell=True)
    for f in glob.glob(os.path.join(R, "wrfrst_d??_*")):  # the last part's restart_interval may differ
        tf = datetime.datetime.strptime(f[-19:], "%Y-%m-%d_%H:%M:%S")
        if (tf - t0).total_seconds() % ri:
            os.remove(f)
    if parts:  # each part's own history files, overlap frames included (tools/longrun/assemble.py)
        open(os.path.join(R, "namelist.input"), "w").write(nl)
        return manifest(R, nl, seg, first, kend, seeds, wall)
    import netCDF4
    adaptive = re.search(r"^\s*use_adaptive_time_step\s*=\s*\.true\.", nl, re.M | re.I) is not None
    for d in range(1, ndom + 1):  # one history file per domain, as an uninterrupted run with frames_per_outfile
        files = sorted(glob.glob(os.path.join(R, f"wrfout_d{d:02d}_*")))
        main = os.path.join(R, f"wrfout_d{d:02d}_{tag(t0)}")
        starts = []  # each file's first frame: a part's frames from the next part's first frame on are its overlap
        for f in files:
            with netCDF4.Dataset(f) as b:
                starts.append(b["Times"][0].tobytes())
        if adaptive:  # each part's own files (wrf_suite.reference_stream follows them), the overlap cut off
            for f, end in zip(files, starts[1:]):
                trim(f, end)
            continue
        with netCDF4.Dataset(main, "a") as a:
            a.set_auto_maskandscale(False)
            for i, f in enumerate(files):
                end = starts[i + 1] if i + 1 < len(files) else None
                if f == main:
                    n0 = sum(1 for t in a["Times"][:] if end is None or t.tobytes() < end)
                    continue
                with netCDF4.Dataset(f) as b:  # appended after the frames kept so far (the overlap overwritten)
                    b.set_auto_maskandscale(False)
                    m = sum(1 for t in b["Times"][:] if end is None or t.tobytes() < end)
                    for v in b.variables:
                        if b[v].dimensions[:1] == ("Time",):
                            a[v][n0:n0 + m] = b[v][:m]
                n0 += m
                os.remove(f)
    open(os.path.join(R, "namelist.input"), "w").write(nl)  # the reference's namelist (suite configuration check)
    return None


def sha256(path):
    import hashlib
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for b in iter(lambda: f.read(1 << 22), b""):
            h.update(b)
    return h.hexdigest()


def manifest(R, nl, seg, first, kend, seeds, wall=None):
    """R/longrun_manifest.json, written only when every part of run.parts succeeded (tools/longrun/assemble.py
    and prep_stage_b.sh accept a job's parts only with it): the part range and segment, the simulation start, the
    sha256 of wrf.exe, of the LD_PRELOAD libraries, of every input file of BASE (lrcommon.input_hashes: inputs,
    tables, namelist, myoutfields, stage A's record), of the seed wrfrst files the first part started from, of every
    output file (history and wrfrst) of the job and of the reference's namelist.input it leaves in R (the schedule
    assemble.py checks), each part's wall time (part_wall_s) and the CPPWRF commit of these tools (read from its .git
    files: the workflow's container has no git). None, or the error lines (no manifest) when that commit cannot be read."""
    import json
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.realpath(__file__))), "longrun"))
    import lrcommon
    head = lrcommon.head(os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(__file__)))))
    if not head:
        return ["the tools' commit cannot be read (.git of the CPPWRF checkout): no manifest"]
    out = {"parts": [first, kend], "segment": seg, "run_seconds": nlint(nl, "run_seconds"),
           "start": [nlint(nl, f"start_{k}", 0) for k in ("year", "month", "day", "hour", "minute", "second")],
           "src": head, "wrf_exe": sha256(os.path.realpath(wrfexe_run)),
           "preload": {os.path.basename(x): sha256(x) for x in preload()},
           "inputs": lrcommon.input_hashes(src),
           "seeds": {os.path.basename(f): sha256(f) for f in seeds},
           "namelist": sha256(os.path.join(R, "namelist.input")),
           "outputs": {f: sha256(os.path.join(R, f)) for f in sorted(os.listdir(R))
                       if re.match(r"(wrfout|wrfrst)_d\d\d_", f) and not os.path.islink(os.path.join(R, f))},
           "part_wall_s": {str(k): v for k, v in sorted((wall or {}).items())}}
    with open(os.path.join(R, "longrun_manifest.json"), "w") as f:
        json.dump(out, f, indent=1, sort_keys=True)
    return None


def preload():
    """LD_PRELOAD's libraries (the references' libmvec_intel.so); a missing one is an error (ld.so would only warn
    and run wrf.exe with glibc's own libmvec)."""
    return [x for x in re.split(r"[:\s]+", os.environ.get("LD_PRELOAD", "")) if x]


def trim(f, end):
    """The history file f without its frames from the Times `end` on (a copy with every dimension, variable and
    attribute in its order and type: NetCDF cannot shorten a record dimension in place)."""
    import netCDF4
    with netCDF4.Dataset(f) as b:
        n = sum(1 for t in b["Times"][:] if t.tobytes() < end)
        if n == len(b["Times"]):
            return
        b.set_auto_maskandscale(False)
        with netCDF4.Dataset(f + ".trim", "w", format=b.data_model) as a:
            a.set_auto_maskandscale(False)
            a.setncatts({k: b.getncattr(k) for k in b.ncattrs()})
            for name, dim in b.dimensions.items():
                a.createDimension(name, None if dim.isunlimited() else len(dim))
            for name, v in b.variables.items():
                atts = {k: v.getncattr(k) for k in v.ncattrs()}
                f4 = (v.filters() or {}) if b.data_model == "NETCDF4" else {}  # WRF's deflation and chunks
                chunks = v.chunking() if f4 else None
                x = a.createVariable(name, v.dtype, v.dimensions, fill_value=atts.pop("_FillValue", None),
                                     zlib=bool(f4.get("zlib")), complevel=f4.get("complevel") or 4,
                                     shuffle=bool(f4.get("shuffle")), fletcher32=bool(f4.get("fletcher32")),
                                     chunksizes=None if chunks in (None, "contiguous") else chunks)
                x.setncatts(atts)
                if v.dimensions[:1] == ("Time",):
                    if n:
                        x[:n] = v[:n]
                else:
                    x[:] = v[:]
    os.replace(f + ".trim", f)


def prepare(R, nl, inputs=src):
    """R with BASE's tables and the input files of the directory `inputs` (none: real.exe makes them)."""
    subprocess.run(["rm", "-rf", R])
    os.makedirs(R)
    for f in os.listdir(src):
        p = os.path.join(src, f)
        if not os.path.isdir(p) and not re.match(r"(wrfout.*|wrfrst.*|rsl\..*|namelist\.(output|input)|.*\.log|.*\.exe)$", f) \
                and not re.match(INPUTS, f):
            os.symlink(os.path.realpath(p), os.path.join(R, f))
    for f in os.listdir(inputs) if inputs else []:
        if re.match(INPUTS, f):
            os.symlink(os.path.realpath(os.path.join(inputs, f)), os.path.join(R, f))
    os.symlink(os.path.realpath(wrfexe_run), os.path.join(R, "wrf.exe"))
    open(os.path.join(R, "namelist.input"), "w").write(nl)


nl = open(os.path.join(src, "namelist.input")).read()
for k, v in [("run_days", "0"), ("run_hours", "0"), ("run_minutes", "0"), ("frames_per_outfile", "10000"),
             ("restart", ".false.")]:
    nl = setkey(nl, "time_control", k, v)
nl = re.sub(r"^\s*history_interval\s*=.*\n", "", nl, flags=re.M)
for sk, v in sets:
    sec, k = sk.split(".", 1)
    nl = setkey(nl, sec, k, v)
dt = int(re.search(r"^\s*time_step\s*=\s*(\d+)", nl, re.M).group(1))
steps = nl
for k, v in [("run_seconds", str(3 * dt)), ("history_interval_s", f"{dt}, {dt}, {dt}")]:
    steps = setkey(steps, "time_control", k, v)
R = os.path.join(dest, f"run_{name}")
env = dict(os.environ, OMP_NUM_THREADS="1")
# MALLOC_PERTURB_=128 (as tests/verify/make_restart_refs.sh and make_resumed_refs.sh): fills malloc'd buffers with
# 0x7f (finite float/double) so 0.0*cupclwm in GFL's module_cu_gfl_wrf.F90 (cupclwm uninitialised when imid=0) does
# not hit 0.0*NaN from 0xffffffffffffff.. bytes freed by HDF5 during mid-run wrfout / wrfrst writes.
wrf_env = dict(env, MALLOC_PERTURB_="128")
real = special.get("run.real")
prepare(R, nl, None if real else src)
if real:  # real.exe on the met_em files of the listed directories, in R with the reference's namelist
    exe, dirs = real.split(":", 1)
    os.symlink(os.path.realpath(os.path.join(os.path.dirname(wrfexe), exe)), os.path.join(R, "real.exe"))
    for d in dirs.split(","):
        for f in sorted(os.listdir(os.path.join(runs, d))):
            if f.startswith("met_em") and not os.path.lexists(os.path.join(R, f)):
                os.symlink(os.path.realpath(os.path.join(runs, d, f)), os.path.join(R, f))
    if not prepare_only:
        subprocess.run("./real.exe > real.log 2>&1", shell=True, cwd=R, env=env)
        log = "".join(open(os.path.join(R, f), errors="replace").read()
                      for f in ("real.log", "rsl.out.0000", "rsl.error.0000") if os.path.exists(os.path.join(R, f)))
        if "SUCCESS COMPLETE REAL_EM" not in log:
            lines = log.strip().splitlines()
            print(f"{name} REAL-FAILED {[l.strip() for l in lines if 'ERROR' in l or 'FATAL' in l][:4] or lines[-1:]}",
                  flush=True)
            sys.exit(1)
runs_now = [R]
if special.get("run.steps", "1") != "0":
    prepare(os.path.join(R, "steps"), steps, R if real else src)
    runs_now.append(os.path.join(R, "steps"))
REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(__file__))))
for pair in filter(None, special.get("run.copy", "").split(",")):
    s_, d_ = pair.split(":", 1)
    for d in runs_now:
        shutil.copyfile(os.path.join(REPO, s_), os.path.join(d, d_))
if prepare_only:
    sys.exit(0)
seg = int(special.get("run.segment", "0"))
missing = [x for x in preload() if not os.path.isfile(x)]
if missing:
    print(f"{name} WRF-FAILED ['LD_PRELOAD {missing}: missing']", flush=True)
    sys.exit(1)
if "run.parts" in special and not re.fullmatch(r"\d+(-\d+)?", special["run.parts"]):
    print(f"{name} WRF-FAILED ['run.parts={special['run.parts']}: not A or A-B']", flush=True)
    sys.exit(1)
if special.get("run.parts") and not seg:
    print(f"{name} WRF-FAILED ['run.parts needs run.segment']", flush=True)
    sys.exit(1)
jobs = {d: subprocess.Popen("./wrf.exe > wrf.log 2>&1", shell=True, cwd=d, env=wrf_env) for d in runs_now
        if not (seg and d == R)}
failed = False
if seg:
    bad = segmented(R, nl, seg, os.environ.get("WRFREF_PARTS"), special.get("run.parts"))
    if bad:
        failed = True
    print(f"{name} SUCCESS" if not bad else f"{name} WRF-FAILED {bad}", flush=True)
for d, p in jobs.items():
    bad = wrf_failed(d, rc=p.wait())
    if bad:
        failed = True
    tag = name if d == R else f"{name}/steps"
    print(f"{tag} SUCCESS" if not bad else f"{tag} WRF-FAILED {bad}", flush=True)
sys.exit(1 if failed else 0)
