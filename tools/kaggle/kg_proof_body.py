#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Kaggle worker for one CPPWRF proof shard. The kernel wrapper publishes its exit receipt."""

from concurrent.futures import ThreadPoolExecutor
import csv
import errno
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tarfile
import tempfile
import threading
import time

BUILDS = {"dp": ("ON", "OFF", "--cuda-dp"), "id": ("OFF", "ON", "--cuda-sp-id")}
GIB = 2**30
CHUNK = 4 * 2**20


# /kaggle/working (logs and the result archive) is a separate 20 GB volume: each command log keeps its first
# LOG_HEAD and last LOG_TAIL bytes (the verdict lines are at the end), and all heads together at most LOG_BUDGET.
LOG_HEAD = 16 * 2**20
LOG_TAIL = 4 * 2**20
LOG_BUDGET = 8 * GIB
LOGGED = [0]
LOG_LOCK = threading.Lock()


def copy_capped(stream, output, head=None, tail=None):
    """Copy stream to output, keeping its head and its last `tail` bytes. Returns the bytes left out."""
    with LOG_LOCK:
        if head is None:
            head = max(0, min(LOG_HEAD, LOG_BUDGET - LOGGED[0]))
        if tail is None:
            tail = LOG_TAIL
        LOGGED[0] += head  # reserved up front so that concurrent lanes cannot overrun the budget
    written = 0
    buffer = bytearray()
    dropped = 0
    while chunk := stream.read1(CHUNK):
        if written < head:
            part = chunk[:head - written]
            output.write(part)
            written += len(part)
            chunk = chunk[len(part):]
        buffer += chunk
        if len(buffer) > tail:
            dropped += len(buffer) - tail
            del buffer[:len(buffer) - tail]
    if dropped:
        output.write(f"\n[... {dropped} bytes of output left out (log size cap) ...]\n".encode())
    output.write(buffer)
    with LOG_LOCK:
        LOGGED[0] -= head - written
    return dropped


def kill_tree(pid):
    """SIGKILL pid and its descendants (make, nvcc, cppwrf under a build or a case). The children stay in the
    kernel's process group, so the wrapper's timeout still reaches them; /proc gives the tree."""
    children = {}
    for stat in Path("/proc").glob("[0-9]*/stat"):
        try:
            fields = stat.read_text().rsplit(")", 1)[1].split()
        except (OSError, IndexError):
            continue
        children.setdefault(int(fields[1]), []).append(int(stat.parent.name))
    tree, todo = [], [pid]
    while todo:
        current = todo.pop()
        tree.append(current)
        todo.extend(children.get(current, ()))
    for member in tree:
        try:
            os.kill(member, 9)
        except OSError:
            pass


class DiskGuard:
    """Watch the bytes this worker keeps under one directory and kill its commands when they pass a limit.

    The batch checks budget from planned sizes; the guard catches what the plan did not foresee (a build, a part file
    next to extracted data, a case's output, a cleanup that failed) before the overlay hits ENOSPC and turns
    read-only."""

    def __init__(self):
        self.path = self.limit = None
        self.exceeded = None
        self.children = set()
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.thread = None

    def start(self, path, limit, interval=10.0):
        self.path, self.limit, self.exceeded = Path(path), limit, None
        self.stop.clear()
        self.thread = threading.Thread(target=self.watch, args=(interval,), daemon=True)
        self.thread.start()

    def close(self):
        self.stop.set()
        if self.thread:
            self.thread.join()
        self.thread = None

    def watch(self, interval):
        while not self.stop.wait(interval):
            self.poll()

    def poll(self):
        if self.limit is None or self.exceeded is not None:
            return
        used = disk_used(self.path)
        if used > self.limit:
            self.exceeded = used
            with self.lock:
                for child in self.children:
                    kill_tree(child.pid)

    def track(self, child):
        with self.lock:
            if self.exceeded is not None:
                kill_tree(child.pid)
            self.children.add(child)

    def untrack(self, child):
        with self.lock:
            self.children.discard(child)

    def check(self, where):
        if self.exceeded is not None:
            raise RuntimeError(f"SCRATCH_BUDGET_EXCEEDED {where}: {self.exceeded / GIB:.2f} GiB kept under "
                               f"{self.path}, limit {self.limit / GIB:.2f} GiB (see disk.txt)")


GUARD = DiskGuard()


def log_command(argv, log, *, env=None, cwd=None, append=False):
    with log.open("ab" if append else "wb") as output:
        child = subprocess.Popen(argv, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, env=env, cwd=cwd)
        GUARD.track(child)
        try:
            with child.stdout:
                copy_capped(child.stdout, output)
            rc = child.wait()
        finally:
            GUARD.untrack(child)
        output.write(f"\nexit {rc}\n".encode())
    return rc


# Kaggle's root overlay (/, /tmp, /var/tmp, /root) reports the host disk's free space (terabytes), not the session's
# real budget. A 2026-12-05 probe kernel wrote 160 GiB there with deletes in between, then failed at 88-92 GiB kept at
# once: ENOSPC once, after which the whole overlay is read-only for the rest of the session (no write, no unlink).
# Every v1.8.0 shard died that way ("[Errno 30] Read-only file system"), so the session's budget (job
# "session_disk"), not statvfs, bounds what a batch keeps. /kaggle/working is a separate 20 GB volume for the logs and
# the result artifact only; /kaggle/tmp does not exist (it stays first in case Kaggle adds it).
SCRATCH_PATHS = ("/kaggle/tmp", "/tmp", "/var/tmp", "/root")
PROBE_BYTES = 64 * 2**20
WRITTEN = [0]  # bytes this worker has written to scratch (fetched data), for the read-only diagnostics


def probe_scratch(path, nbytes=PROBE_BYTES):
    """Create, write, fsync and remove a file under path. None when that works, else the error text."""
    probe = Path(path) / f".cppwrf-probe-{os.getpid()}"
    try:
        probe.mkdir(exist_ok=True)
        target = probe / "probe.bin"
        with target.open("wb") as output:
            for _ in range(nbytes // CHUNK):
                output.write(b"\xa5" * CHUNK)
            output.write(b"\xa5" * (nbytes % CHUNK))
            output.flush()
            os.fsync(output.fileno())
        size = target.stat().st_size
        target.unlink()
        probe.rmdir()
        return None if size == nbytes else f"short write ({size} of {nbytes} bytes)"
    except OSError as error:
        return f"{errno.errorcode.get(error.errno, error.errno)}: {error.strerror or error}"


def disk_used(path):
    """Bytes of the regular files under path (the session budget counts what this worker keeps on scratch)."""
    total = 0
    for root, _, files in os.walk(path):
        for name in files:
            try:
                total += os.lstat(os.path.join(root, name)).st_blocks * 512
            except OSError:
                pass
    return total


def require_writable(path, where):
    """Fail fast (one cheap probe) instead of running cases on a scratch that went read-only."""
    problem = probe_scratch(path, 2**20)
    if problem:
        raise RuntimeError(f"SCRATCH_NOT_WRITABLE {path} {where}: {problem}; "
                           f"{WRITTEN[0] / GIB:.1f} GiB of data written to it in this session")


def measured_scratch(out, required, budget=None):
    paths = [Path("/"), *map(Path, SCRATCH_PATHS), Path("/kaggle/working")]
    choices = []
    with (out / "disk.txt").open("w") as log:
        for path in paths:
            if path.exists():
                usage = shutil.disk_usage(path)
                print(f"{path}  dev {path.stat().st_dev}  total {usage.total}  free {usage.free}", file=log)
        for path in map(Path, SCRATCH_PATHS):
            if not path.is_dir():
                print(f"probe {path}: missing", file=log)
                continue
            problem = probe_scratch(path)
            print(f"probe {path}: {problem or f'wrote, synced and removed {PROBE_BYTES} bytes'}", file=log, flush=True)
            if not problem:
                choices.append(path)
        if budget:
            print(f"session scratch budget {budget}", file=log)
    if not choices:
        raise RuntimeError(f"SCRATCH_NOT_WRITABLE none of {', '.join(SCRATCH_PATHS)} accepts a "
                           f"{PROBE_BYTES >> 20} MiB write (see disk.txt)")
    scratch = choices[0]
    free = shutil.disk_usage(scratch).free
    if budget:
        free = min(free, budget)
    if free < required:
        raise RuntimeError(f"{scratch} needs {required / GIB:.2f} GiB, the session allows {free / GIB:.2f} GiB (see disk.txt)")
    return scratch


def get_gpus(out):
    query = "index,name,uuid,memory.total,compute_cap,driver_version"
    gpus = subprocess.check_output(["nvidia-smi", f"--query-gpu={query}", "--format=csv,noheader"], text=True)
    with (out / "env.txt").open("w") as log:
        log.write(gpus)
        print(f"CPUs available: {len(os.sched_getaffinity(0))}", file=log, flush=True)
        for command in (["nvcc", "--version"], ["mpirun", "--version"], ["cmake", "--version"], ["gcc", "--version"]):
            # Environment record only: a tool that is present but fails here must not end the proof.
            if shutil.which(command[0]):
                rc = subprocess.call(command, stdout=log, stderr=subprocess.STDOUT)
                print(f"{' '.join(command)}: exit {rc}", file=log, flush=True)
    rows = list(csv.reader(gpus.splitlines(), skipinitialspace=True))
    if len(rows) != 2 or len({row[2] for row in rows}) != 2 or any(row[1] != "Tesla T4" or row[4] != "7.5" for row in rows):
        raise RuntimeError("expected exactly two Tesla T4 GPUs with compute capability 7.5 (see env.txt)")
    return [row[2] for row in rows]


def setup_packages(out):
    env = dict(os.environ, DEBIAN_FRONTEND="noninteractive")
    if not shutil.which("nc-config"):
        packages = (["apt-get", "-qq", "update"], ["apt-get", "-qq", "install", "-y", "libnetcdf-dev", "netcdf-bin"])
        for i, cmd in enumerate(packages):
            if log_command(cmd, out / "apt.log", env=env, append=i > 0):
                raise RuntimeError("NetCDF-C setup failed (see apt.log)")
        # The package cache is on the same overlay as scratch, outside the guarded work tree.
        log_command(["apt-get", "clean"], out / "apt.log", env=env, append=True)
    if subprocess.call([sys.executable, "-c", "import netCDF4, numpy"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL):
        if log_command([sys.executable, "-m", "pip", "install", "-q", "--no-cache-dir", "netCDF4", "numpy"], out / "pip.log"):
            raise RuntimeError("NetCDF Python setup failed (see pip.log)")


def fetch_part(url, asset, digest, path, ceiling):
    for attempt in range(3):
        child = subprocess.Popen(["curl", "-fsSL", "--retry", "2", "--retry-delay", "2", "--connect-timeout", "20",
                                  "--max-time", "600", "--max-filesize", str(ceiling), "-o", str(path), f"{url}/{asset}"])
        GUARD.track(child)
        try:
            rc = child.wait()
        finally:
            GUARD.untrack(child)
        GUARD.check(f"while fetching {asset}")
        if rc == 0 and 0 < path.stat().st_size <= ceiling:
            with path.open("rb") as stream:
                if hashlib.file_digest(stream, "sha256").hexdigest() == digest:
                    return
        path.unlink(missing_ok=True)
        if attempt < 2:
            print(f"retrying download or SHA256 for {asset}", flush=True)
            time.sleep(8)
    raise RuntimeError(f"DATA_FAILED {asset} (download or SHA256)")


def extract_overlay(stream, dest, members, ceiling):
    remaining = set(members)
    size = 0
    with tarfile.open(fileobj=stream, mode="r|", ignore_zeros=True) as archive:
        for member in archive:
            name = member.name.removeprefix("./")
            if name not in remaining:
                continue
            target = dest / name
            if (not member.isfile() or target.is_symlink() or not target.resolve().is_relative_to(dest.resolve())
                    or Path(name).is_absolute() or ".." in Path(name).parts):
                raise RuntimeError(f"invalid selected reference {name}")
            size += member.size
            if size > ceiling:
                raise RuntimeError("selected overlay exceeds its planned disk budget")
            target.parent.mkdir(parents=True, exist_ok=True)
            target.unlink(missing_ok=True)
            with archive.extractfile(member) as source, target.open("wb") as output:
                shutil.copyfileobj(source, output, CHUNK)
            remaining.remove(name)
    if remaining:
        raise RuntimeError(f"overlay files missing from archive: {', '.join(sorted(remaining))}")


def overlay_cli(dest, member_file, ceiling):
    extract_overlay(sys.stdin.buffer, Path(dest), Path(member_file).read_text().splitlines(), int(ceiling))


def fetch_tar(job, spec, scratch, dest, log, *, links=False):
    url = spec.get("url", job["data_url"])  # the tar's data release (data-v1, data-v3, ...)
    assets = [spec["links"]] if links else spec["assets"]
    size = 0
    maximum = job["asset_limit"] if links else spec["bytes"]
    total_digest = hashlib.sha256()
    members = spec["members"] if not links else []
    path = scratch / "current.part"
    start = time.monotonic()
    if members:
        member_file = scratch / "members.txt"
        member_file.write_text("\n".join(members) + "\n")
        cmd = [sys.executable, __file__, "overlay", str(dest), str(member_file), str(spec["disk"])]
    else:
        cmd = ["tar", "--no-same-owner", "--no-same-permissions", "--ignore-zeros", "-xf", "-", "-C", str(dest)]
    with subprocess.Popen(cmd, stdin=subprocess.PIPE) as tar:
        GUARD.track(tar)
        try:
            for asset, digest in assets:
                ceiling = min(job["asset_limit"], maximum - size)
                if not links and not spec["exact"]:
                    ceiling = min(ceiling, maximum // len(assets))
                if ceiling <= 0:
                    raise RuntimeError(f"DATA_FAILED {asset} (archive exceeds planned size)")
                fetch_part(url, asset, digest, path, ceiling)
                size += path.stat().st_size
                WRITTEN[0] += path.stat().st_size
                with path.open("rb") as stream:
                    while chunk := stream.read(CHUNK):
                        GUARD.check(f"while unpacking {asset}")
                        total_digest.update(chunk)
                        tar.stdin.write(chunk)
                path.unlink()
            tar.stdin.close()
            if tar.wait():
                GUARD.check(f"while unpacking {spec['name']}")
                raise RuntimeError(f"DATA_FAILED {spec['name']} (unpack)")
        except Exception:
            tar.kill()
            raise
        finally:
            GUARD.untrack(tar)
            path.unlink(missing_ok=True)
    if not links and spec["exact"] and (size != spec["bytes"] or total_digest.hexdigest() != spec["sha256"]):
        raise RuntimeError(f"DATA_FAILED {spec['name']} (aggregate size or SHA256)")
    name = assets[0][0] if links else spec["name"]
    with log.open("a") as f:
        print(f"{'LINKS' if links else 'TAR'} {name} {size} bytes {time.monotonic() - start:.0f} s", file=f)


def build_all(src, work, out, cpus, ctest, modes=tuple(BUILDS)):
    for mode in modes:
        dp, identity, _ = BUILDS[mode]
        build = work / f"b-{mode}"
        log = out / f"build-b-{mode}.log"
        cmake = ["cmake", "-S", str(src), "-B", str(build), "-DCMAKE_BUILD_TYPE=Release", "-DCPPWRF_ENABLE_CUDA=ON",
                 "-DCMAKE_CUDA_ARCHITECTURES=75", f"-DCPPWRF_DOUBLE={dp}", f"-DCPPWRF_CUDA_FP32_IDENTITY={identity}"]
        cmd = ["cmake", "--build", str(build), "--parallel", str(cpus), "--target", "all" if ctest else "cppwrf"]
        if log_command(cmake, log) or log_command(cmd, log, append=True) or not (build / "cppwrf").is_file():
            GUARD.check(f"while building b-{mode}")
            raise RuntimeError(f"BUILD FAILED b-{mode} (see {log.name})")
        # Linked programs and CTest need no object files; they would take scratch from the data batches.
        for obj in build.rglob("*.o"):
            obj.unlink()


def run_ctest(src, work, out, env, gpu):
    env = dict(env, CUDA_VISIBLE_DEVICES=gpu, CPPWRF_SCRATCH=str(work / "ctest-scratch"))
    (work / "ctest-scratch").mkdir()
    bad = False
    for mode in BUILDS:
        log = out / f"ctest-b-{mode}.log"
        rc = log_command(["ctest", "--test-dir", str(work / f"b-{mode}"), "--output-on-failure", "--no-tests=error"], log, env=env)
        GUARD.check(f"during ctest b-{mode}")
        bad |= rc != 0
    remove_tree(work / "ctest-scratch", "CTest scratch")  # its runs would count against the later batches
    proof = work / "glibc_math_proof_cuda"
    log = out / "glibc-math.log"
    cmd = ["nvcc", "-std=c++20", "-O3", "--fmad=false", "-arch=sm_75", "-DCPPWRF_GLIBC_MATH", "-Isrc", "-Itools",
           "-Xcompiler", "-fopenmp,-ffp-contract=off", "tools/glibc_math_proof_cuda.cu", "-o", str(proof)]
    rc = log_command(cmd, log, cwd=src, env=env) or log_command([str(proof), "10000000"], log, env=env, append=True)
    return bad or rc != 0


def save_failed(run_dir, dest):
    # Preserve diagnostic text, with a per-case limit so failed runs cannot fill /kaggle/working.
    remaining = 4 * 2**20
    for path in sorted(run_dir.rglob("*")):
        if remaining == 0:
            break
        if path.is_symlink() or path.suffix not in {".log", ".txt", ".json", ".csv"} or not path.is_file():
            continue
        target = dest / path.relative_to(run_dir)
        target.parent.mkdir(parents=True, exist_ok=True)
        count = min(remaining, path.stat().st_size, 2**20)
        with path.open("rb") as source:
            source.seek(-count, os.SEEK_END)
            target.write_bytes(source.read(count))
        remaining -= count


def remove_tree(path, what):
    """Remove path; a tree left behind would count against everything that follows it on scratch."""
    shutil.rmtree(path, ignore_errors=True)
    if os.path.lexists(path):
        shutil.rmtree(path, ignore_errors=True)
        if os.path.lexists(path):
            raise RuntimeError(f"CLEANUP_FAILED {what} {path}: {disk_used(path) / GIB:.2f} GiB left on scratch")


def run_lane(cases, gpu, src, work, out, env):
    env = dict(env, CUDA_VISIBLE_DEVICES=gpu)
    bad = False
    for case in cases:
        name, mode = case["name"], case["mode"]
        GUARD.check(f"before {mode} {name}")
        log = out / "suite" / mode / f"{name}.log"
        log.parent.mkdir(parents=True, exist_ok=True)
        build = work / f"b-{mode}"
        with tempfile.TemporaryDirectory(prefix="case-", dir=work, ignore_cleanup_errors=True) as temp:
            cmd = [sys.executable, "-B", str(src / "tests/verify/wrf_suite.py"), BUILDS[mode][2], str(build / "cppwrf"),
                   "--exact", "--only", name, "--out", temp]
            print(f"suite_{mode} {name} {gpu}", flush=True)
            rc = log_command(cmd, log, env=env, cwd=src)
            if rc:
                save_failed(Path(temp), out / "failed" / mode / name)
                bad = True
                GUARD.check(f"during {mode} {name}")
                # A case that failed because the scratch went read-only would make every later case fail too.
                require_writable(work, f"after {mode} {name} failed")
        remove_tree(temp, f"case {mode} {name}")
    return bad


def main(job_path, out):
    job = json.loads(job_path.read_text())
    shard = job["shard"]
    budget = job.get("session_disk")
    # Builds come first and stay to the end: budget them with the data, the reserve and one downloaded part.
    builds = job.get("build_disk", 0)
    scratch = measured_scratch(out, shard["disk"] + job["reserve"] + builds + job["asset_limit"], budget)
    gpus = get_gpus(out)
    setup_packages(out)
    cpus = len(os.sched_getaffinity(0))
    with tempfile.TemporaryDirectory(prefix="cppwrf-proof-", dir=scratch, ignore_cleanup_errors=True) as temp:
        work = Path(temp)
        if budget:
            # The overlay failed between 88 and 92 GiB with budget 86: stop a GiB short of the budget.
            GUARD.start(work, budget - GIB)
        try:
            return run_shard(job, shard, budget, scratch, work, gpus, out, cpus, job_path.parent)
        finally:
            GUARD.close()


def run_shard(job, shard, budget, scratch, work, gpus, out, cpus, bundle):
    # Compilers, CTest and the suite write temporary files: keep them on the probed scratch, not on the default /tmp.
    (work / "tmp").mkdir()
    os.environ["TMPDIR"] = tempfile.tempdir = str(work / "tmp")
    src = work / "src"
    src.mkdir()
    subprocess.run(["tar", "xzf", str(bundle / "src.tgz.dat"), "-C", str(src)], check=True)
    if (src / "src/cases/commit.txt").read_text().strip() != job["commit"]:
        raise RuntimeError("candidate commit does not match the git archive")
    print(f"building {job['commit']} on {scratch}", flush=True)
    ctest = any(batch["ctest"] for batch in shard["batches"])
    # CTest needs both builds; suite batches need only the builds of their cases' modes.
    modes = [m for m in BUILDS if ctest or any(c["mode"] == m for b in shard["batches"] for lane in b["lanes"]
                                               for c in lane)]
    build_all(src, work, out, cpus, ctest, modes)
    with (out / "disk.txt").open("a") as log:
        print(f"after builds {' '.join(modes)}  {work}  used {disk_used(work)}", file=log)
    bad = False
    for i, batch in enumerate(shard["batches"], 1):
        GUARD.check(f"before batch {i}")
        require_writable(work, f"before batch {i}")
        free = shutil.disk_usage(work).free
        if budget:
            free = min(free, budget - disk_used(work))
        # The extracted tars, one downloaded part next to them and the reserve for the cases' output.
        need = batch["disk"] + job["asset_limit"] + job["reserve"]
        with (out / "disk.txt").open("a") as log:
            print(f"batch {i}  {work}  free {free}  data {batch['disk']}  part {job['asset_limit']}  "
                  f"reserve {job['reserve']}", file=log)
        if free < need:
            raise RuntimeError(f"insufficient scratch for batch {i} (see disk.txt)")
        dest = Path(tempfile.mkdtemp(prefix="data-", dir=work))
        print(f"batch {i}: staging {', '.join(batch['tars'])}", flush=True)
        specs = [job["tars"][name] for name in batch["tars"]]
        for spec in specs:
            require_writable(work, f"before {spec['name']}")
            fetch_tar(job, spec, work, dest, out / "data.txt")
        for spec in specs:
            if spec["links"]:
                fetch_tar(job, spec, work, dest, out / "data.txt", links=True)
        env = dict(os.environ, CPPWRF_WRF_RUNS=str(dest / "wrf_runs"), CPPWRF_WRF_REF=str(dest / "wrf_ref"),
                   OMP_NUM_THREADS=str(max(cpus // 2, 1)), OMP_WAIT_POLICY="passive")
        if batch["ctest"]:
            bad |= run_ctest(src, work, out, env, gpus[0])
        else:
            with ThreadPoolExecutor(max_workers=2) as pool:
                tasks = [pool.submit(run_lane, lane, gpu, src, work, out, env) for lane, gpu in zip(batch["lanes"], gpus)]
                for task in tasks:
                    bad |= task.result()
        # No later batch refers to this directory. Free all its extracted tars before fetching the next batch.
        remove_tree(dest, f"batch {i} data")
    return int(bad)


if __name__ == "__main__":
    if sys.argv[1] == "overlay":
        overlay_cli(*sys.argv[2:])
    else:
        try:
            sys.exit(main(Path(sys.argv[1]), Path(sys.argv[2])))
        except (OSError, RuntimeError, ValueError, subprocess.SubprocessError) as error:
            message = f"PROOF FAILED: {error}"
            if isinstance(error, OSError) and error.errno == errno.EROFS:
                message = (f"PROOF FAILED: SCRATCH_READ_ONLY {error} after {WRITTEN[0] / GIB:.1f} GiB of data were "
                           "written to scratch in this session (see disk.txt)")
            print(message, file=sys.stderr)
            (Path(sys.argv[2]) / "setup.log").write_text(message + "\n")
            sys.exit(1)
