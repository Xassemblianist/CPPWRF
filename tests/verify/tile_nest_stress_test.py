#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""The tiles of a nested run, started many times: every run ends, none crashes or hangs.

The tile threads of a decomposed run enter cases::run_nested together and share the run's configuration; host code
that runs before tile::Serial, or a shared reader without a lock, is a race that a single run rarely shows (v1.7.2's
&stoch check before tile::Serial corrupted io::Config's set of keys read: a crash or a run that never ended, about one
start in twenty on a loaded 64-core machine). This test starts N3s (configs/real_n3_steps.ini, d02 ratio 3) as 2 x 2
tiles for one parent step (the start, d02's forcing, three steps, feedback and output) RUNS times, JOBS runs at once
(more threads than cores on a small machine), each with a time limit. It fails on any exit status other than 0, on
any run over the limit (a hang; its output's end printed) and on a run that did not start its 2 x 2 tile threads (no
"cppwrf: 2 x 2 tiles" line: the race is between the tiles of one run). JOBS is lowered to the runs the memory holds
(about 4.2 GB each: the container's memory limit, else MemAvailable, over 4.5 GiB), at least 1.

  tile_nest_stress_test.py CPPWRF_BINARY WORK_DIR [RUNS] [JOBS]   (from the repository root; exit 77 without
                                                                  ${CPPWRF_WRF_RUNS}/run_N3s_r8/wrfinput_d01)
Environment: TILE_STRESS_RUNS (default 32), TILE_STRESS_JOBS (4), TILE_STRESS_TIMEOUT (seconds per run, 600).
"""
import concurrent.futures as cf
import os
import shutil
import subprocess
import sys
import time

RUN_BYTES = 4.5 * 2 ** 30  # one N3s 2 x 2 run's resident memory (about 4.2 GB on a CI runner) and some room


def memory_jobs():
    """The runs that fit at once: the cgroup's memory.max (a capped container), else MemAvailable."""
    avail = None
    try:
        m = open("/sys/fs/cgroup/memory.max").read().strip()
        if m != "max":
            avail = int(m)
    except (OSError, ValueError):
        pass
    if avail is None:
        try:
            for line in open("/proc/meminfo"):
                if line.startswith("MemAvailable:"):
                    avail = int(line.split()[1]) * 1024
        except (OSError, ValueError):
            return None
    return None if avail is None else max(1, int(avail // RUN_BYTES))


def main():
    binary, work = sys.argv[1], sys.argv[2]
    runs = int(sys.argv[3]) if len(sys.argv) > 3 else int(os.environ.get("TILE_STRESS_RUNS", "32"))
    jobs = int(sys.argv[4]) if len(sys.argv) > 4 else int(os.environ.get("TILE_STRESS_JOBS", "4"))
    limit = float(os.environ.get("TILE_STRESS_TIMEOUT", "600"))
    fit = memory_jobs()
    if fit is not None and fit < jobs:
        print(f"tile_nest_stress: {fit} runs at once instead of {jobs} (memory for {fit})")
        jobs = fit
    data = os.path.join(os.environ.get("CPPWRF_WRF_RUNS", ""), "run_N3s_r8")
    if not os.path.isfile(os.path.join(data, "wrfinput_d01")):
        print(f"skip: no {data}/wrfinput_d01")
        return 77
    os.makedirs(work, exist_ok=True)
    env = dict(os.environ, OMP_NUM_THREADS="1", OMP_WAIT_POLICY="passive")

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
            err = e.stderr.decode(errors="replace") if isinstance(e.stderr, bytes) else (e.stderr or "")
            return k, None, time.monotonic() - t0, err
        shutil.rmtree(d, ignore_errors=True)
        # tile::run's line: the run went through its 2 x 2 tile threads (a run without them would test nothing here)
        rc = r.returncode if r.returncode != 0 or "cppwrf: 2 x 2 tiles" in r.stdout else "not tiled"
        return k, rc, time.monotonic() - t0, r.stdout + r.stderr

    fails = 0
    with cf.ThreadPoolExecutor(max_workers=jobs) as ex:
        for k, rc, dt, out in ex.map(one, range(runs)):
            bad = rc != 0
            what = "TIMEOUT (hang)" if rc is None else ("no 2 x 2 tiles line" if rc == "not tiled" else f"exit {rc}")
            if bad:
                fails += 1
                tail = " | ".join(out.strip().splitlines()[-4:])
                print(f"FAIL run {k}: {what} after {dt:.0f} s: {tail}")
            else:
                print(f"ok   run {k}: {dt:.1f} s")
    print(f"tile_nest_stress: {runs - fails}/{runs} runs ended cleanly ({jobs} at once)")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
