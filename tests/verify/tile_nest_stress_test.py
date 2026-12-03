#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""The tiles of a nested run, started many times: every run ends, none crashes or hangs.

The tile threads of a decomposed run enter cases::run_nested together and share the run's configuration; host code
that runs before tile::Serial, or a shared reader without a lock, is a race that a single run rarely shows (v1.7.2's
&stoch check before tile::Serial corrupted io::Config's set of keys read: a crash or a run that never ended, about one
start in twenty on a loaded 64-core machine). This test starts N3s (configs/real_n3_steps.ini, d02 ratio 3) as 2 x 2
tiles for one parent step (the start, d02's forcing, three steps, feedback and output) RUNS times, JOBS runs at once
(more threads than cores on a small machine), each with a time limit. It fails on any exit status other than 0 and on
any run over the limit (a hang; its output's end printed).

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


def main():
    binary, work = sys.argv[1], sys.argv[2]
    runs = int(sys.argv[3]) if len(sys.argv) > 3 else int(os.environ.get("TILE_STRESS_RUNS", "32"))
    jobs = int(sys.argv[4]) if len(sys.argv) > 4 else int(os.environ.get("TILE_STRESS_JOBS", "4"))
    limit = float(os.environ.get("TILE_STRESS_TIMEOUT", "600"))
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
               "--set", "output.diag_interval=1000"]
        t0 = time.monotonic()
        try:
            r = subprocess.run(cmd, capture_output=True, text=True, env=env, timeout=limit)
        except subprocess.TimeoutExpired as e:
            err = e.stderr.decode(errors="replace") if isinstance(e.stderr, bytes) else (e.stderr or "")
            return k, None, time.monotonic() - t0, err
        shutil.rmtree(d, ignore_errors=True)
        return k, r.returncode, time.monotonic() - t0, r.stdout + r.stderr

    fails = 0
    with cf.ThreadPoolExecutor(max_workers=jobs) as ex:
        for k, rc, dt, out in ex.map(one, range(runs)):
            bad = rc != 0
            what = "TIMEOUT (hang)" if rc is None else f"exit {rc}"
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
