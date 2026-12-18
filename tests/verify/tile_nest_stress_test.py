#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""The tiles of a nested run, started many times: every run ends, none crashes or hangs.

The tile threads of a decomposed run enter cases::run_nested together and share the run's configuration; host code
that runs before tile::Serial, or a shared reader without a lock, is a race that a single run rarely shows (v1.7.2's
&stoch check before tile::Serial corrupted io::Config's set of keys read: a crash or a run that never ended, about one
start in twenty on a loaded 64-core machine). This test starts N3s (configs/real_n3_steps.ini, d02 ratio 3) as 2 x 2
tiles for one parent step (the start, d02's forcing, three steps, feedback and output) RUNS times (at least 2), JOBS
runs at once (more threads than cores on a small machine), each with a time limit. It fails on any exit status other
than 0 (including signal kills), on any run over the limit (a hang; its output's end printed) and on a run that did
not start its 2 x 2 tile threads (no "cppwrf: 2 x 2 tiles" line: the race is between the tiles of one run). JOBS is
lowered to the runs the memory holds (host: about 4.2 GB each, cgroup memory limit minus non-reclaimable usage and
MemAvailable over 4.5 GiB, at least 1 on CPU; GPU builds: also capped by free device memory over one N3s 2 x 2 GPU
run's footprint, failing instead of skipping or dropping below 2 concurrent runs when requested JOBS >= 2).

  tile_nest_stress_test.py CPPWRF_BINARY WORK_DIR [RUNS] [JOBS]   (from the repository root; exit 77 without
                                                                  ${CPPWRF_WRF_RUNS}/run_N3s_r8/wrfinput_d01)
Environment: TILE_STRESS_RUNS (default 32, >= 2), TILE_STRESS_JOBS (4, >= 1), TILE_STRESS_TIMEOUT (seconds, 600).
"""
import concurrent.futures as cf
import math
import os
import shutil
import subprocess
import sys
import time

GIB = 2 ** 30
RUN_BYTES = 4.5 * GIB  # one N3s 2 x 2 run's resident memory (about 4.2 GB on a CI runner) and some room
# One N3s 2 x 2 GPU run's device memory: fixed fields (with 2 x 2 halos), context, per-GPU stack reserve and
# device_work_budget() (total / 8, capped at 7.0 GiB so 80 GB A100 / 96 GB G4 FP64 stay above G4's ~11.4 GiB 2 x 2
# peak while leaving 15 GB T4 and 24 GB L4 estimates unchanged; docs/PERF.md single-patch peaks: 6.4 GiB FP64 /
# 5.0 GiB FP32 on L4, 10.4 / 9.1 GiB on G4, ~5.5 / 4.1 GiB on T4).
GPU_BASE_BYTES = {"float64": 5.1 * GIB, "float32": 3.5 * GIB}
GPU_BUDGET_CAP = 7.0 * GIB
_GPU_HIDDEN = ("", "-1", "nodevfiles", "none", "void")
_GPU_NA = ("[n/a]", "n/a", "[not supported]")
_CHILD_ENV_SCRUB = ("CPPWRF_TILES", "CPPWRF_TILE_DEVICES", "CPPWRF_TILE_CHECK")
_CGROUP_V1_UNLIMITED = 1 << 60

_PROC_MEMINFO = "/proc/meminfo"
_PROC_CGROUP = "/proc/self/cgroup"
_CGROUP_ROOT = "/sys/fs/cgroup"


def _read_int(path):
    try:
        with open(path) as f:
            return int(f.read().strip())
    except (OSError, ValueError):
        return None


def _read_stat_bytes(path, keys):
    vals = {}
    try:
        with open(path) as f:
            for line in f:
                parts = line.split()
                if len(parts) >= 2 and parts[0] in keys:
                    try:
                        vals[parts[0]] = int(parts[1])
                    except ValueError:
                        pass
    except OSError:
        return 0
    for k in keys:
        if k in vals:
            return vals[k]
    return 0


def _cgroup_dirs(root, rel):
    parts = [p for p in (rel or "").split("/") if p and p not in (".", "..")]
    out = []
    for n in range(len(parts), -1, -1):
        out.append(os.path.join(root, *parts[:n]) if n else root)
    return out


def _cgroup_relpaths():
    """(v2_relpath, v1_memory_relpath) from /proc/self/cgroup."""
    v2 = v1 = None
    try:
        with open(_PROC_CGROUP) as f:
            for line in f:
                parts = line.rstrip("\n").split(":", 2)
                if len(parts) != 3:
                    continue
                hid, ctrls, path = parts
                rel = path.lstrip("/")
                if hid == "0" and ctrls == "":
                    v2 = rel
                elif "memory" in ctrls.split(","):
                    v1 = rel
    except OSError:
        pass
    return v2, v1


def _host_memory_bounds():
    """(avail_bytes, total_bytes) taking the tightest of cgroup v2/v1 headroom and /proc/meminfo."""
    avail = total = None
    try:
        with open(_PROC_MEMINFO) as f:
            for line in f:
                if line.startswith("MemAvailable:"):
                    avail = int(line.split()[1]) * 1024
                elif line.startswith("MemTotal:"):
                    total = int(line.split()[1]) * 1024
    except (OSError, ValueError, IndexError):
        pass

    v2_rel, v1_rel = _cgroup_relpaths()

    # Cgroup v2: walk from process cgroup up to root; subtract active usage (current - inactive_file).
    for d in _cgroup_dirs(_CGROUP_ROOT, v2_rel):
        try:
            with open(os.path.join(d, "memory.max")) as f:
                m = f.read().strip()
        except OSError:
            continue
        if m == "max":
            continue
        try:
            limit = int(m)
        except ValueError:
            continue
        cur = _read_int(os.path.join(d, "memory.current")) or 0
        reclaim = _read_stat_bytes(os.path.join(d, "memory.stat"), ("inactive_file",))
        cg_avail = max(0, limit - max(0, cur - reclaim))
        avail = cg_avail if avail is None else min(avail, cg_avail)
        total = limit if total is None else min(total, limit)

    # Cgroup v1 memory controller (legacy containers / hybrid hosts).
    v1_root = os.path.join(_CGROUP_ROOT, "memory")
    for d in _cgroup_dirs(v1_root, v1_rel):
        limit = _read_int(os.path.join(d, "memory.limit_in_bytes"))
        if limit is None or limit >= _CGROUP_V1_UNLIMITED:
            continue
        cur = _read_int(os.path.join(d, "memory.usage_in_bytes")) or 0
        reclaim = _read_stat_bytes(os.path.join(d, "memory.stat"), ("total_inactive_file", "inactive_file"))
        cg_avail = max(0, limit - max(0, cur - reclaim))
        avail = cg_avail if avail is None else min(avail, cg_avail)
        total = limit if total is None else min(total, limit)

    return avail, total


def host_memory_bytes():
    """Available host memory in bytes: min of cgroup headroom (memory.max - working set) and MemAvailable."""
    return _host_memory_bounds()[0]


def memory_jobs():
    """The runs that fit at once on CPU: available host memory over RUN_BYTES, floored at 1."""
    avail = host_memory_bytes()
    return None if avail is None else max(1, int(avail // RUN_BYTES))


def binary_build(binary):
    """(backend, precision) from `binary --version`, e.g. ('cuda', 'float64') or ('cpu', 'float64')."""
    try:
        r = subprocess.run([binary, "--version"], capture_output=True, text=True, timeout=60)
    except (OSError, subprocess.SubprocessError):
        return None, None
    if r.returncode != 0:
        return None, None
    for line in r.stdout.splitlines():
        fields = line.split()
        if len(fields) >= 8 and fields[0] == "cppwrf":
            info = dict(zip(fields[2::2], fields[3::2]))
            if "backend" in info and "precision" in info:
                return info["backend"], info["precision"]
    return None, None


def _is_uint(s):
    return bool(s) and s.isascii() and s.isdigit()


def _parse_visible_list(var):
    """Tokens before any hidden/empty/negative entry if `var` is set, [] if hidden, or None if unset."""
    vis = os.environ.get(var)
    if vis is None:
        return None
    if vis.strip().lower() in _GPU_HIDDEN:
        return []
    out = []
    for raw in vis.split(","):
        tok = raw.strip()
        if not tok or tok.lower() in _GPU_HIDDEN or (tok.startswith("-") and _is_uint(tok[1:])):
            break
        out.append(tok)
    return out


def _cuda_visible_gpu():
    """First visible CUDA device id, '' if CUDA_VISIBLE_DEVICES is unset, or None if hidden."""
    devs = _parse_visible_list("CUDA_VISIBLE_DEVICES")
    if devs is None:
        return ""
    return devs[0] if devs else None


def _hip_visible_gpu():
    """Physical GPU index for HIP device 0, '' if unset, None if hidden, or False if unresolvable."""
    rocr = _parse_visible_list("ROCR_VISIBLE_DEVICES")
    hip = _parse_visible_list("HIP_VISIBLE_DEVICES")
    if rocr == [] or hip == []:
        return None
    if rocr is None and hip is None:
        return ""
    if rocr is None:
        dev = hip[0]
    elif hip is None:
        dev = rocr[0]
    else:
        if not _is_uint(hip[0]):
            return False
        idx = int(hip[0])
        if idx >= len(rocr):
            return None
        dev = rocr[idx]
    return dev if _is_uint(dev) else False


def gpu_memory_bytes(backend):
    """(free_bytes, total_bytes, unified) of device 0, (0, 0, False) if hidden, or None if unreadable."""
    if backend == "cuda":
        dev = _cuda_visible_gpu()
        if dev is None:
            return 0, 0, False
        cmd = ["nvidia-smi"] + (["-i", dev] if dev else []) + [
            "--query-gpu=memory.free,memory.total", "--format=csv,noheader,nounits"
        ]
        try:
            r = subprocess.run(cmd, capture_output=True, text=True, timeout=20)
        except (OSError, subprocess.SubprocessError):
            return None
        if r.returncode != 0:
            return None
        lines = [ln.strip() for ln in r.stdout.splitlines() if ln.strip()]
        if not lines:
            return None
        parts = [p.strip() for p in lines[0].split(",")]
        if len(parts) < 2:
            return None
        try:
            free_mib = float(parts[0])
            total_mib = float(parts[1])
            if not (math.isfinite(free_mib) and math.isfinite(total_mib)) or total_mib <= 0:
                return None
            return max(0, int(free_mib * 2 ** 20)), int(total_mib * 2 ** 20), False
        except (ValueError, OverflowError):
            # Unified-memory GPUs report [N/A] for memory.free / memory.total; host memory is shared with the GPU.
            if parts[0].lower() in _GPU_NA or parts[1].lower() in _GPU_NA:
                avail, total = _host_memory_bounds()
                if avail is None:
                    return None
                return avail, max(avail, total) if total is not None else avail, True
            return None
    if backend == "hip":
        dev = _hip_visible_gpu()
        if dev is None:
            return 0, 0, False
        if dev is False:
            return None
        cmd = ["rocm-smi"] + (["-d", dev] if dev else []) + ["--showmeminfo", "vram", "--csv"]
        try:
            r = subprocess.run(cmd, capture_output=True, text=True, timeout=20)
        except (OSError, subprocess.SubprocessError):
            return None
        if r.returncode != 0:
            return None
        for ln in r.stdout.splitlines():
            parts = [p.strip() for p in ln.split(",")]
            if len(parts) >= 3 and _is_uint(parts[1]) and _is_uint(parts[2]):
                total = int(parts[1])
                if total <= 0:
                    return None
                return max(0, total - int(parts[2])), total, False
        return None
    return None


def gpu_run_bytes(precision, total_bytes, unified=False):
    """Estimated device (plus host, if unified) memory for one N3s 2 x 2 GPU run of `precision`."""
    dev = GPU_BASE_BYTES[precision] + min(total_bytes / 8.0, GPU_BUDGET_CAP)
    return dev + RUN_BYTES if unified else dev


def gpu_memory_jobs(backend, precision):
    """(fit, free_bytes, run_bytes, unified) for a GPU build, or None if unreadable."""
    if precision not in GPU_BASE_BYTES:
        return None
    mem = gpu_memory_bytes(backend)
    if mem is None:
        return None
    free_b, total_b, unified = mem
    run_b = gpu_run_bytes(precision, total_b, unified=unified)
    return int(free_b // run_b), free_b, run_b, unified


def _find_tile_line(stdout):
    for raw in stdout.splitlines():
        ln = raw.strip()
        if ln == "cppwrf: 2 x 2 tiles" or ln.startswith("cppwrf: 2 x 2 tiles,"):
            return ln
    return None


def main(argv=None):
    args = sys.argv[1:] if argv is None else list(argv)
    if len(args) < 2:
        print("FAIL tile_nest_stress: usage: tile_nest_stress_test.py CPPWRF_BINARY WORK_DIR [RUNS] [JOBS]")
        return 1
    binary, work = args[0], args[1]
    try:
        runs = int(args[2]) if len(args) > 2 else int(os.environ.get("TILE_STRESS_RUNS", "32"))
        jobs = int(args[3]) if len(args) > 3 else int(os.environ.get("TILE_STRESS_JOBS", "4"))
        limit = float(os.environ.get("TILE_STRESS_TIMEOUT", "600"))
    except ValueError as e:
        print(f"FAIL tile_nest_stress: invalid parameter ({e})")
        return 1
    if runs < 2:
        print(f"FAIL tile_nest_stress: runs must be at least 2 (got {runs})")
        return 1
    if jobs < 1:
        print(f"FAIL tile_nest_stress: jobs must be at least 1 (got {jobs})")
        return 1
    if not (limit > 0 and math.isfinite(limit)):
        print(f"FAIL tile_nest_stress: timeout must be finite and positive (got {limit})")
        return 1

    data = os.path.join(os.environ.get("CPPWRF_WRF_RUNS", ""), "run_N3s_r8")
    if not os.path.isfile(os.path.join(data, "wrfinput_d01")):
        print(f"skip: no {data}/wrfinput_d01")
        return 77

    backend, precision = binary_build(binary)
    if backend not in ("cpu", "cuda", "hip"):
        print(f"FAIL tile_nest_stress: unrecognized `{binary} --version` backend ({backend!r})")
        return 1

    if backend in ("cuda", "hip"):
        if precision not in GPU_BASE_BYTES:
            print(f"FAIL tile_nest_stress: unrecognized GPU precision ({precision!r})")
            return 1
        gpu = gpu_memory_jobs(backend, precision)
        if gpu is None:
            print(f"FAIL tile_nest_stress: cannot determine free GPU memory ({backend})")
            return 1
        gfit, free_b, run_b, unified = gpu
        kind = "unified GPU" if unified else "free GPU"
        if gfit < 2:
            print(f"FAIL tile_nest_stress: fewer than 2 runs fit in {kind} memory "
                  f"({free_b / GIB:.1f} GiB free, {run_b / GIB:.1f} GiB/run, fits {gfit})")
            return 1
        avail = None if unified else host_memory_bytes()
        host_fit = None if avail is None else int(avail // RUN_BYTES)
        if host_fit is not None and jobs >= 2 and host_fit < 2:
            print(f"FAIL tile_nest_stress: fewer than 2 runs fit in available host memory "
                  f"({avail / GIB:.1f} GiB available, {RUN_BYTES / GIB:.1f} GiB/run, fits {host_fit})")
            return 1
        host_cap = None if host_fit is None else max(1, host_fit)
        if host_cap is not None and host_cap < jobs and host_cap <= gfit:
            print(f"tile_nest_stress: {host_cap} runs at once instead of {jobs} "
                  f"(host memory: {avail / GIB:.1f} GiB available, {RUN_BYTES / GIB:.1f} GiB/run)")
            jobs = host_cap
        elif gfit < jobs:
            label = "unified GPU memory" if unified else "GPU memory"
            print(f"tile_nest_stress: {gfit} runs at once instead of {jobs} "
                  f"({label}: {free_b / GIB:.1f} GiB free, {run_b / GIB:.1f} GiB/run)")
            jobs = gfit
    else:
        fit = memory_jobs()
        if fit is not None and fit < jobs:
            print(f"tile_nest_stress: {fit} runs at once instead of {jobs} (memory for {fit})")
            jobs = fit

    os.makedirs(work, exist_ok=True)
    env = dict(os.environ, OMP_NUM_THREADS="1", OMP_WAIT_POLICY="passive")
    for var in _CHILD_ENV_SCRUB:
        env.pop(var, None)

    def one(k):
        d = os.path.join(work, f"run{k}")
        shutil.rmtree(d, ignore_errors=True)
        cmd = [binary, "configs/real_n3_steps.ini", "--set", f"output.dir={d}", "--set", f"real.dir={data}",
               "--set", f"phys.table_dir={data}", "--set", "run.tiles=2x2", "--set", "run.run_time=60",
               "--set", "output.diag_interval=1000",
               # FP32 builds: no suite case decomposes a nested FP32 run (the verified-combination gate only warns)
               "--set", "cppwrf.allow_unverified=true"]
        t0 = time.monotonic()
        try:
            r = subprocess.run(cmd, capture_output=True, text=True, env=env, timeout=limit)
        except subprocess.TimeoutExpired as e:
            shutil.rmtree(d, ignore_errors=True)
            out = e.stdout.decode(errors="replace") if isinstance(e.stdout, bytes) else (e.stdout or "")
            err = e.stderr.decode(errors="replace") if isinstance(e.stderr, bytes) else (e.stderr or "")
            return k, None, time.monotonic() - t0, out + err, None
        except OSError as e:
            shutil.rmtree(d, ignore_errors=True)
            return k, f"exec error: {e}", time.monotonic() - t0, str(e), None
        shutil.rmtree(d, ignore_errors=True)
        # tile::run's line: the run went through its 2 x 2 tile threads (a run without them would test nothing here)
        tile_line = _find_tile_line(r.stdout)
        rc = r.returncode if r.returncode != 0 or tile_line is not None else "not tiled"
        return k, rc, time.monotonic() - t0, r.stdout + r.stderr, tile_line

    done = 0
    tiled = 0
    fails = 0
    with cf.ThreadPoolExecutor(max_workers=jobs) as ex:
        for k, rc, dt, out, tile_line in ex.map(one, range(runs)):
            done += 1
            if rc == 0 and tile_line:
                tiled += 1
                print(f"ok   run {k}: {dt:.1f} s ({tile_line})")
            else:
                fails += 1
                if rc is None:
                    what = "TIMEOUT (hang)"
                elif rc == "not tiled":
                    what = "no 2 x 2 tiles line"
                elif isinstance(rc, int) and rc < 0:
                    what = f"killed by signal {-rc}"
                else:
                    what = f"exit {rc}"
                tail = " | ".join(out.strip().splitlines()[-4:])
                print(f"FAIL run {k}: {what} after {dt:.0f} s: {tail}")
    print(f"tile_nest_stress: {done - fails}/{runs} runs ended cleanly ({tiled}/{runs} with 2 x 2 tiles, {jobs} at once)")
    return 1 if fails or done != runs or tiled != runs else 0


if __name__ == "__main__":
    sys.exit(main())
