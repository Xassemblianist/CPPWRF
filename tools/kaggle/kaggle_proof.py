#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Plan, stage, submit and collect the two-T4 CPPWRF release proof."""

import argparse
from collections import Counter, defaultdict
import gzip
import hashlib
import json
import math
import os
from pathlib import Path
import re
import secrets
import shutil
import subprocess
import sys
import tarfile
import tempfile
import time

HERE = Path(__file__).resolve().parent
REPO = HERE.parent.parent
SCRATCH = Path(os.environ.get("CPPWRF_SCRATCH", Path.home() / "cppwrf_scratch"))
DATA_RELEASES = "https://github.com/Xassemblianist/cppwrf-data/releases/download"
DATA_TAG = "data-v1"
DATA_URL = f"{DATA_RELEASES}/{DATA_TAG}"
# The tar releases after data-v1 (a GitHub release holds at most 1000 assets); a tar comes from the first release that
# lists it, as in tools/verify/verify_manifest.py and cppwrf-data's ci/fetch_data.sh. epssm32_data.tar (the N3E5
# FP64 twins) is on data-v3 only.
EXTRA_TAGS = "data-v3"
# Extracted reference data per batch: the largest batch of the FP64 list (suite_data + v05_files_data and their
# companions, 47 GiB) fits; with the reserve, the builds and a download part it stays within SESSION_DISK_GIB.
DISK_GIB = 50
GIB = 2**30
PART_BYTES = 512 * 2**20
ASSET_LIMIT = 2 * GIB
# What a Kaggle session may keep on its root overlay at once (kg_proof_body.SCRATCH_PATHS: a probe kernel failed
# between 88 and 92 GiB) and the room for the sources and the two CUDA builds (target all on the CTest shard).
SESSION_DISK_GIB = 86
BUILD_GIB = 20
BUILDS = {"dp": "cuda_dp", "id": "cuda_sp_id"}
# Every CUDA build of the release suite, for the NOT RUN lines of the summary. The fast FP32 build is deprecated and
# outside the proof: its absence is stated but does not make the run partial.
DESCRIPTIONS = {"dp": "FP64 CUDA build", "id": "FP32 identity CUDA build", "fast": "fast FP32 CUDA build"}
DEPRECATED = {"fast"}
MIN_LIMIT = 600  # seconds; `timeout 0` would disable the worker deadline
# Receipt exit codes of the kernel wrapper: timeout(1) and the kill after its grace period.
EXITS = {124: "worker deadline (--limit-hours) reached", 137: "killed after the worker deadline",
         2: "kernel setup failed", 1: "proof failures"}
KINDS = ("vs WRF tol 0", "vs WRF rel L2", "self only")
OVERLAY = "v05_files_data.tar"
BODY = "kg_proof_body.py"
RESULTS = "kgproof-results.tgz"
NAME = re.compile(r"[A-Za-z0-9_.-]+")
SHA = re.compile(r"[0-9a-fA-F]{64}")
CASE_RESULT = re.compile(r"^(PASS|FAIL|SKIP)\s+(\S+)(?:\s|$)")
PASS_KIND = re.compile(r"\[(vs WRF tol 0|vs WRF rel L2|self only)\]  \(\d+ s\)$")
CTEST_TOTAL = re.compile(r"^\d+% tests passed, (\d+) tests failed out of ([1-9]\d*).*$", re.M)
# A test that did not run its checks: the per-test row ("***Skipped", "***Not Run ...") or the closing list
# ("The following tests did not run:  34 - name (Skipped)").
CTEST_NOT_RUN = re.compile(r"^\s*\d+/\d+ Test\s+#\d+: (\S+) \.*\s*\*\*\*(Skipped|Not Run\b.*?)\s+[\d.]+ sec\s*$"
                           r"|^\s*\d+ - (\S+) \(([^)]*)\)\s*$", re.M)


def run(*args, **kw):
    return subprocess.run(args, check=True, **kw)


def capture(*args, **kw):
    return run(*args, text=True, stdout=subprocess.PIPE, **kw).stdout.strip()


def write_json(path, obj):
    path.write_text(json.dumps(obj, indent=2) + "\n")


def lines(path):
    return [s for line in path.read_text().splitlines() if (s := line.split("#", 1)[0].strip())]


def split_line(count):
    return (f"SPLIT PASS vs WRF at tolerance 0: {count[KINDS[0]]}; vs WRF by relative L2: {count[KINDS[1]]}; "
            f"CPPWRF self-consistency only: {count[KINDS[2]]}")


def suite_line(count):
    return f"SUITE PASS {count['PASS']} FAIL {count['FAIL']} SKIP {count['SKIP']}"


class ReleaseData:
    """The data releases' metadata: `metadata` holds data-v1's, `extra` is [(tag, directory)] of the later releases.
    A tar, its parts and its .links tar come from the first release that lists the tar."""

    def __init__(self, metadata, g4, extra=()):
        self.sums = {}
        self.sizes = {}
        self.release = {}  # tar or asset -> tag
        self.index = defaultdict(set)
        claimed = set()  # logical files already provided by an earlier release
        for tag, directory in [(DATA_TAG, metadata), *extra]:
            sums, sizes = {}, {}
            for line in lines(directory / "SHA256SUMS"):
                digest, asset = line.split()
                asset = asset.removeprefix("*")
                if not SHA.fullmatch(digest) or not NAME.fullmatch(asset) or asset in sums:
                    raise ValueError(f"invalid or repeated asset in {tag} SHA256SUMS: {asset}")
                sums[asset] = digest.lower()
            for line in lines(directory / "TARS.txt"):
                name, size, digest, count = line.split()
                if not NAME.fullmatch(name) or not SHA.fullmatch(digest) or name in sizes:
                    raise ValueError(f"invalid or repeated tar in {tag} TARS.txt: {name}")
                sizes[name] = int(size), digest.lower(), int(count)
            new = {name for name in sizes if name not in claimed and name not in self.release}
            for asset, digest in sums.items():
                owner = re.sub(r"\.part\d+$", "", asset)
                base = owner[:-6] if owner.endswith(".links") else owner
                if owner in claimed or (owner.endswith(".links") and base in claimed):
                    continue
                if asset not in self.sums:
                    self.sums[asset] = digest
                    self.release.setdefault(asset, tag)
            for name in new:
                self.sizes[name] = sizes[name]
                self.release[name] = tag
            claimed |= {re.sub(r"\.part\d+$", "", a) for a in sums} | set(sizes)
            index = directory / "INDEX.tsv.gz"
            with (gzip.open(index, "rt") if index.is_file() else (directory / "INDEX.tsv").open()) as f:
                for line in f:
                    name, typ, path, *_ = line.rstrip("\n").split("\t")
                    if typ == "0" and (tag == DATA_TAG or name in new):
                        self.index[name].add(path.removeprefix("./"))
        self.tags = [DATA_TAG, *(tag for tag, _ in extra)]
        self.g4 = g4
        self.specs = {}

    def tar(self, name):
        if name not in self.specs:
            self.specs[name] = self.read_tar(name)
        return self.specs[name]

    def read_tar(self, name):
        if not NAME.fullmatch(name) or not name.endswith(".tar"):
            raise ValueError(f"invalid data tar name: {name}")
        parts = sorted(
            (int(asset[len(name) + 5:]), asset) for asset in self.sums
            if re.fullmatch(re.escape(name) + r"\.part\d+", asset)
        )
        assets = [name] if name in self.sums else [asset for _, asset in parts]
        if not assets or (name not in self.sums and [i for i, _ in parts] != list(range(len(parts)))):
            raise ValueError(f"missing or noncontiguous assets for {name} in the SHA256SUMS of {', '.join(self.tags)}")
        links = name + ".links"
        tag = self.release.get(name, self.release[assets[0]])
        if any(self.release[a] != tag for a in assets + ([links] if links in self.sums else [])):
            raise ValueError(f"the assets of {name} are spread over several data releases")
        size, digest, count = self.sizes.get(name, (0, None, len(assets)))
        if count != len(assets):
            raise ValueError(f"SHA256SUMS and TARS.txt disagree on the asset count for {name}")
        if not size and len(assets) < 2:
            raise ValueError(f"need an exact TARS.txt size for {name}")
        # C08 is in the release SHA list but has been omitted from some TARS.txt snapshots.
        transfer = size or PART_BYTES * len(assets)
        members = []
        disk = transfer
        if name == OVERLAY and (self.g4 / "pack_members.tsv").is_file():
            pairs = [line.split("\t") for line in lines(self.g4 / "pack_members.tsv")]
            packs, paths = zip(*pairs)
            members = sorted(set(paths))
            missing = set(members) - self.index[name]
            if missing:
                raise ValueError(f"{name} overlay members missing from INDEX: {sorted(missing)}")
            sizes = {n: int(b) for n, b in (line.split() for line in lines(self.g4 / "data_sizes.tsv"))}
            disk = min(transfer, sum(sizes[p] for p in set(packs)) + GIB)
        return {"name": name, "url": f"{DATA_RELEASES}/{tag}", "bytes": transfer, "exact": bool(size),
                "sha256": digest, "disk": disk,
                "assets": [[a, self.sums[a]] for a in assets], "members": members,
                "links": [links, self.sums[links]] if links in self.sums else None}


def historical_times(g4):
    result = {}
    for mode in BUILDS:
        log = g4 / "res_G4" / "g4res" / f"suite_{mode}.log"
        if log.is_file():
            for line in log.read_text().splitlines():
                match = CASE_RESULT.match(line)
                elapsed = re.search(r"\((\d+) s\)$", line)
                if match and elapsed:
                    result[mode, match[2]] = int(elapsed[1])
    return result


def candidate_modes(src):
    """{case: suite key} of the candidate revision's wrf_suite.py (CASES and the FP64 CUDA SPECIAL checks)."""
    suite = src / "tests/verify/wrf_suite.py"
    sys.path.insert(0, str(suite.parent))
    import wrf_suite as wrf

    modes = {c[0]: c[1] for c in wrf.CASES}
    modes.update({n: "cuda_dp" for n in wrf.SPECIAL if n.endswith("_fp64_cuda")})
    modes["restart_p1_fp32_cuda"] = "cuda"
    return modes


def omitted_cases(src, g4, builds=tuple(BUILDS)):
    """{mode: [case]}: the candidate's cases of each build that <mode>_cases.txt leaves out (a list of an older
    revision, or a shortened one); a plan with any is a reduced run, not a release proof (not_run_lines)."""
    modes = candidate_modes(src)
    out = {}
    for mode in builds:
        names = set(lines(g4 / f"{mode}_cases.txt"))
        left = sorted(n for n, key in modes.items() if key == BUILDS[mode] and n not in names)
        if left:
            out[mode] = left
    return out


def suite_cases(src, g4, release, scale, builds=tuple(BUILDS)):
    suite = src / "tests/verify/wrf_suite.py"
    sys.path.insert(0, str(suite.parent))
    import wrf_suite as wrf

    modes = candidate_modes(src)
    times = historical_times(g4)
    cases = []
    for mode in builds:
        key = BUILDS[mode]
        names = lines(g4 / f"{mode}_cases.txt")
        if not names or len(names) != len(set(names)):
            raise ValueError(f"empty or repeated cases in {mode}_cases.txt")
        for name in names:
            if modes.get(name) != key or not NAME.fullmatch(name):
                raise ValueError(f"{name} is not a {key} case at the candidate revision")
            # Use the candidate's CLI so map errors are surfaced before anything is submitted.
            tars = capture(sys.executable, "-B", str(suite), "--data-for", name, cwd=src).split(",")
            if name == "real_kesskf_r8_fp64_cuda_t3x1":
                # The tiled KESSKF case also reads run_P4_r8/steps from suite_data.tar.
                tars.append("suite_data.tar")
            for tar in tars:
                release.tar(tar)
            secs = times.get((mode, name), 15 if mode == "dp" else 8)
            cases.append({"name": name, "mode": mode, "tars": list(dict.fromkeys(tars)),
                          "kind": wrf.KINDS[wrf.kind(name)][1:-1],
                          "seconds": 2 + max(1, secs) * (scale if mode == "dp" else 4.5)})
    return cases


def plan_shards(src, args, release):
    cases = suite_cases(src, args.cases_dir, release, args.dp_scale, args.modes)
    verify = src / "tests" / "verify"
    order = {name: i for i, name in enumerate(lines(verify / "vm_data.txt"))}

    def ordered(names):
        return sorted(names, key=lambda n: (order.get(n, len(order)), n))

    def total(names, field):
        return sum(release.tar(n)[field] for n in names)

    def make_batch(names, cases=(), ctest=False):
        lanes = [[], []]
        seconds = [0, 0]
        for case in sorted(cases, key=lambda c: (-c["seconds"], c["name"])):
            lane = min(range(2), key=seconds.__getitem__)
            lanes[lane].append(case)
            seconds[lane] += case["seconds"]
        disk = total(names, "disk")
        if disk > limit:
            raise ValueError(f"batch needs {disk / GIB:.2f} GiB with --disk-gib {args.disk_gib}: {', '.join(ordered(names))}")
        transfer = total(names, "bytes")
        return {"tars": ordered(names), "lanes": lanes, "ctest": ctest, "disk": disk,
                "transfer": transfer, "seconds": seconds[0] + seconds[1],
                "estimate": math.ceil(transfer / (args.mbps * 10**6) + (1800 if ctest else max(seconds)))}

    limit = int(args.disk_gib * GIB)
    groups = []
    for case in sorted(cases, key=lambda c: (-total(c["tars"], "bytes"), -c["seconds"], c["name"])):
        need = set(case["tars"])
        fits = [g for g in groups if total(need | g[0], "disk") <= limit]
        if fits:
            names, group = min(fits, key=lambda g: (total(need - g[0], "bytes"), -total(need & g[0], "bytes")))
            names.update(need)
            group.append(case)
        else:
            groups.append((need, [case]))
    batches = [make_batch(names, group) for names, group in groups]
    # Cover the CTests with external WRF inputs wherever the public release provides them.
    ctest_tars = set(lines(verify / "ctest_data.txt")) | {"ideal_data.tar", "suite_data.tar", "port_b03_data.tar"}
    ctest = make_batch(ctest_tars, ctest=True) if args.ctest else None
    overhead = round(args.build_hours * 3600)
    # Search by session count, then balance batches by estimated wall time. Keep the largest batch on its own
    # if necessary. Shard 1 always pays for the CTest builds and runs.
    min_sessions = min(2, len(batches))
    cap = args.session_hours * 3600
    for count in range(min_sessions, len(batches) + 2):
        shards = [{"batches": [], "estimate": overhead} for _ in range(count)]
        if ctest:
            shards[0]["batches"].append(ctest)
            shards[0]["estimate"] += ctest["estimate"] + 900
        for batch in sorted(batches, key=lambda b: -b["estimate"]):
            shard = min(shards, key=lambda s: s["estimate"])
            shard["batches"].append(batch)
            shard["estimate"] += batch["estimate"]
        if max(s["estimate"] for s in shards) <= cap:
            break
    else:
        raise ValueError("a data batch plus its builds exceeds the session estimate limit; reduce --disk-gib or revise timings")
    shards = [s for s in shards if s["batches"]]
    for i, shard in enumerate(shards, 1):
        shard.update(number=i, disk=max(b["disk"] for b in shard["batches"]),
                     transfer=sum(b["transfer"] for b in shard["batches"]))
    return shards


def kernel_slug(plan, number):
    return f"cppwrf-proof-{plan['commit'][:10]}-{plan['id'][:10]}-s{number:02d}"


def print_plan(plan, selected):
    print(f"Candidate {plan['commit']}   Plan {plan['id'][:10]}")
    print("Shard   FP64   FP32-ID  Batches  Tars   Peak GiB   Fetch GB   Est. h  Selected")
    for shard in plan["shards"]:
        n = shard["number"]
        batches = shard["batches"]
        counts = Counter(c["mode"] for b in batches for lane in b["lanes"] for c in lane)
        tars = {t for b in batches for t in b["tars"]}
        print(f"{n:5} {counts['dp']:6} {counts['id']:9} {len(batches):8} {len(tars):5}"
              f" {shard['disk'] / GIB:10.2f} {shard['transfer'] / 1e9:10.2f}"
              f" {shard['estimate'] / 3600:8.2f}  {'yes' if n in selected else ''}")
        for b in batches:
            print(f"  {'ctest' if b['ctest'] else 'suite'} {b['disk'] / GIB:.2f} GiB, "
                  f"GPU cases {'/'.join(str(len(lane)) for lane in b['lanes'])}  {','.join(b['tars'])}")
    hours = sum(s["estimate"] for s in plan["shards"]) / 3600
    print(f"Estimated total {hours:.2f} session-hours, {2 * hours:.2f} T4 device-hours; "
          f"reserve {plan['reserve'] / GIB:g} GiB beyond peak data on each shard.")
    if 2 * hours >= 30:
        print("WARNING estimated T4 device-hours meet or exceed 30", file=sys.stderr)
    for mode, left in plan.get("omitted", {}).items():
        print(f"WARNING {mode}_cases.txt leaves out {len(left)} {BUILDS[mode]} cases of the candidate: the collector "
              "reports this run as PARTIAL, not a release proof", file=sys.stderr)
    for name, spec in plan["tars"].items():
        if not spec["exact"]:
            print(f"  {name}: bounded size from its {len(spec['assets'])} SHA256SUMS parts (512 MiB each)")


KERNEL = '''\
import hashlib
import json
from pathlib import Path
import subprocess
import tarfile
import tempfile

proof_id = {proof_id!r}
shard_name = {shard_name!r}
manifest_sha = {manifest_sha!r}  # the shard manifest this push was planned with: it pins the sources and the data
nonce = {nonce!r}  # this push only: an artifact of an earlier push of the same plan is not this run's evidence
working = Path("/kaggle/working")
with tempfile.TemporaryDirectory(dir=working) as tmp:
    logs = Path(tmp)
    rc = 2
    try:
        for marker in Path("/kaggle/input").rglob(shard_name):
            with marker.open("rb") as stream:
                if hashlib.file_digest(stream, "sha256").hexdigest() == manifest_sha:
                    break
        else:
            raise RuntimeError("private proof dataset or the planned shard manifest not mounted")
        job = json.loads(marker.read_text())
        if job["id"] != proof_id or int(job["limit"]) < {min_limit}:
            raise RuntimeError("shard manifest of another plan or without a worker deadline")
        for name, digest in job["bundle"].items():
            with (marker.parent / name).open("rb") as stream:
                if hashlib.file_digest(stream, "sha256").hexdigest() != digest:
                    raise RuntimeError(f"wrong SHA256 for {{name}}")
        rc = subprocess.call(["timeout", "--kill-after=30", str(int(job["limit"])),
                              "python3", "-u", str(marker.parent / {body!r}), str(marker), tmp])
    except Exception as error:  # any setup error still gets an exit receipt and an artifact
        print(f"SETUP_FAILED {{error!r}}", flush=True)
        (logs / "setup.log").write_text(repr(error) + "\\n")
    print(f"proof shard exit {{rc}}", flush=True)
    (logs / "done.json").write_text(json.dumps({{"id": proof_id, "shard": {number}, "exit": rc,
                                                "manifest": manifest_sha, "nonce": nonce}}) + "\\n")
    # Kaggle publishes one artifact even for a known proof failure. The collector uses the exit receipt. Each log
    # leaves /kaggle/working once it is in the archive, so packaging needs no room for a second copy of the logs.
    with tarfile.open(working / {results!r}, "w:gz") as archive:
        for path in sorted(logs.rglob("*")):
            if path != logs / "done.json":
                archive.add(path, arcname=str(path.relative_to(logs)), recursive=False)
                if path.is_file():
                    path.unlink()
        archive.add(logs / "done.json", arcname="done.json")
'''


def shard_manifest(plan, shard):
    """The exact bytes of shard-NN.json: their SHA256 is in the kernel and its receipt."""
    tars = {name for b in shard["batches"] for name in b["tars"]}
    job = {**{key: plan[key] for key in ("id", "commit", "reserve", "limit", "bundle", "session_disk", "build_disk")},
           "data_url": DATA_URL, "asset_limit": ASSET_LIMIT,
           "shard": shard, "tars": {name: plan["tars"][name] for name in sorted(tars)}}
    return (json.dumps(job, indent=2) + "\n").encode()


def kernel_program(plan, number, nonce):
    shard = next(s for s in plan["shards"] if s["number"] == number)
    return KERNEL.format(proof_id=plan["id"], shard_name=f"shard-{number:02d}.json", min_limit=MIN_LIMIT,
                         manifest_sha=hashlib.sha256(shard_manifest(plan, shard)).hexdigest(), nonce=nonce,
                         body=BODY, number=number, results=RESULTS)


def prepare(plan, src_archive, out, owner, selected):
    ds = out / "dataset"
    ds.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(src_archive, ds / "src.tgz.dat")
    shutil.copyfile(HERE / BODY, ds / BODY)
    slug = f"cppwrf-proof-{plan['commit'][:10]}-{plan['id'][:10]}-src"
    dataset = f"{owner}/{slug}"
    write_json(ds / "dataset-metadata.json", {"title": slug, "id": dataset, "licenses": [{"name": "other"}]})
    for shard in plan["shards"]:
        n = shard["number"]
        (ds / f"shard-{n:02d}.json").write_bytes(shard_manifest(plan, shard))
        if n not in selected:
            continue
        kernel = out / f"kernel-{n:02d}"
        kernel.mkdir(exist_ok=True)
        slug = kernel_slug(plan, n)
        write_json(kernel / "kernel-metadata.json", {"id": f"{owner}/{slug}", "title": slug, "code_file": "run.py",
                   "language": "python", "kernel_type": "script", "is_private": True, "enable_gpu": True,
                   "enable_internet": True, "machine_shape": "NvidiaTeslaT4", "dataset_sources": [dataset],
                   "competition_sources": [], "kernel_sources": []})
        # upload() writes the program again with the nonce of each push.
        (kernel / "run.py").write_text(kernel_program(plan, n, "dry-run"))
    return dataset


def file_digest(path):
    with path.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def selected_shards(value, plan):
    have = {s["number"] for s in plan["shards"]}
    chosen = {int(n) for n in value.split(",")} if value else have
    if not chosen <= have:
        raise ValueError(f"unknown shards: {sorted(chosen - have)}")
    return chosen


def kaggle(*args, timeout=120):
    command = ["kaggle", *args]
    try:
        return subprocess.run(command, text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=timeout)
    except subprocess.TimeoutExpired as error:
        partial = (error.stdout or b"").decode(errors="replace")
        return subprocess.CompletedProcess(command, 124, f"{partial}\nKaggle CLI timed out after {timeout} seconds\n")


def owner_name(value, offline=False):
    owner = value or os.environ.get("KAGGLE_USERNAME")
    if not owner and offline:
        return "dry-run"
    if not owner:
        config = kaggle("config", "view")
        match = re.search(r"(?m)^\s*-?\s*username:\s*(\S+)\s*$", config.stdout)
        owner = match[1] if match else None
    if not owner or not re.fullmatch(r"[A-Za-z0-9_-]+", owner):
        raise ValueError("set --owner or KAGGLE_USERNAME to the Kaggle account")
    return owner


def upload(out, plan, owner, dataset, selected):
    state = kaggle("datasets", "status", dataset)
    if state.returncode:
        upload = kaggle("datasets", "create", "-p", str(out / "dataset"), "-r", "skip", timeout=1800)
        (out / "dataset.log").write_text(upload.stdout)
        upload.check_returncode()
    for _ in range(60):
        state = kaggle("datasets", "status", dataset)
        if state.returncode == 0 and re.search(r"\bready\b", state.stdout, re.I):
            break
        if state.returncode == 0 and re.search(r"\b(error|failed)\b", state.stdout, re.I):
            raise ValueError(f"dataset {dataset}: {state.stdout.strip()}")
        time.sleep(10)
    else:
        raise ValueError(f"dataset {dataset} did not become ready")
    submitted = set()
    for n in sorted(selected):
        version_path = out / f"submitted-{n:02d}.json"
        version_path.unlink(missing_ok=True)
        # The previous push's artifact is not evidence for this one.
        root = out / f"shard-{n:02d}"
        (root / RESULTS).unlink(missing_ok=True)
        if (root / "logs").exists():
            shutil.rmtree(root / "logs")
        nonce = secrets.token_hex(16)
        (out / f"kernel-{n:02d}" / "run.py").write_text(kernel_program(plan, n, nonce))
        result = kaggle("kernels", "push", "-p", str(out / f"kernel-{n:02d}"),
                        "--timeout", str(plan["limit"] + 300), timeout=300)
        (out / f"push-{n:02d}.log").write_text(result.stdout)
        print(f"{owner}/{kernel_slug(plan, n)}\n{result.stdout.strip()}", flush=True)
        version = re.search(r"Kernel version (\d+) successfully pushed", result.stdout, re.I)
        if result.returncode == 0 and version:
            write_json(version_path, {"version": int(version[1]), "nonce": nonce,
                                      "pushed": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())})
            submitted.add(n)
    return submitted


def collect_download(out, plan, owner, selected, wait):
    pending = set(selected)
    downloaded = set()
    deadline = time.monotonic() + plan["limit"] + 3600
    while pending:
        for n in sorted(pending):
            slug = f"{owner}/{kernel_slug(plan, n)}"
            version_path = out / f"submitted-{n:02d}.json"
            if version_path.is_file():
                slug += f"/{json.loads(version_path.read_text())['version']}"
            status = kaggle("kernels", "status", slug)
            match = re.search(r'has status "(?:KernelWorkerStatus\.)?(\w+)"', status.stdout, re.I)
            state = match[1].lower() if match else "unknown"
            (out / f"status-{n:02d}.log").write_text(status.stdout)
            if status.returncode and re.search(r"\b(401|403)\b|permission .* denied", status.stdout, re.I):
                pending.remove(n)
            elif status.returncode and not version_path.is_file() and re.search(r"404|not found", status.stdout, re.I):
                pending.remove(n)
            if status.returncode == 0 and state in {"complete", "error", "cancelled", "canceled"}:
                pending.remove(n)
                # A failed latest Kaggle session might expose output from a previous version of the kernel.
                if state != "complete":
                    continue
                root = out / f"shard-{n:02d}"
                root.mkdir(exist_ok=True)
                with tempfile.TemporaryDirectory(dir=root) as temp:
                    result = kaggle("kernels", "output", slug, "-p", temp,
                                    "--file-pattern", r"^kgproof-results\.tgz$", timeout=900)
                    (root / "download.log").write_text(result.stdout)
                    archive = Path(temp) / RESULTS
                    if result.returncode == 0 and archive.is_file():
                        archive.replace(root / RESULTS)
                        downloaded.add(n)
        if not wait or not pending or time.monotonic() >= deadline:
            break
        time.sleep(30)
    return downloaded


def read_case(text, case):
    lines = [line for line in text.splitlines() if line]
    rows = [(m[1], m[2], line) for line in lines if (m := CASE_RESULT.match(line))]
    if len(rows) != 1 or rows[0][1] != case["name"]:
        return None, None
    state, _, line = rows[0]
    if state == "PASS":
        kind = PASS_KIND.search(line)
        expected = [split_line(Counter({case["kind"]: 1})), "SUITE PASS 1 FAIL 0 SKIP 0"]
        if not kind or kind[1] != case["kind"] or lines[-3:] != [*expected, "exit 0"]:
            return "FAIL", f"FAIL {case['name']} incomplete or inconsistent PASS evidence"
    return state, line


def read_receipt(out, plan, shard, temp):
    """The shard's exit code from an artifact of this plan's latest push, else (None, why not)."""
    n = shard["number"]
    receipt = json.loads((Path(temp) / "done.json").read_text())
    pushed = out / f"submitted-{n:02d}.json"
    if not pushed.is_file():
        return None, "no push record (submitted-NN.json) for this plan"
    nonce = json.loads(pushed.read_text())["nonce"]
    manifest = hashlib.sha256(shard_manifest(plan, shard)).hexdigest()
    if receipt.get("id") != plan["id"] or receipt.get("shard") != n:
        return None, "receipt of another plan or shard"
    if receipt.get("nonce") != nonce:
        return None, "receipt of an earlier push, not the latest submission"
    if receipt.get("manifest") != manifest:
        return None, "receipt for a shard manifest other than the planned one"
    if type(receipt.get("exit")) is not int:
        return None, "receipt without an exit code"
    return receipt["exit"], None


def read_ctest(text, expected, allowed):
    """(ok, lines) for one CTest log: exit 0, no failures, exactly `expected` tests, skips only when allowed."""
    total = CTEST_TOTAL.search(text)
    if not total or not text.endswith("\nexit 0\n") or total[1] != "0":
        detail = text.splitlines()[-1] if text else "MISSING"
        return False, [f"{detail}: {total[0] if total else 'no CTest summary'}"]
    ok = True
    lines = [f"exit 0: {total[0]}"]
    if expected is None or int(total[2]) != expected:
        ok = False
        lines.append(f"FAIL {total[2]} tests registered, the plan expects {expected}")
    not_run = {}
    for match in CTEST_NOT_RUN.finditer(text):
        not_run[match[1] or match[3]] = match[2] or match[4]
    for name, why in sorted(not_run.items()):
        if name in allowed:
            lines.append(f"allowed {why} {name}: {allowed[name]}")
        else:
            ok = False
            lines.append(f"FAIL {why} {name} (not on the CTest skip allowlist)")
    return ok, lines


def not_run_lines(plan):
    """What this plan does not cover, and whether that makes the run a partial proof."""
    lines = []
    partial = False
    modes = plan.get("modes", list(BUILDS))
    for mode, what in DESCRIPTIONS.items():
        if mode in DEPRECATED:
            lines.append(f"NOT RUN suite_{mode} and ctest b-{mode}: {what} (deprecated, outside the proof)")
        elif mode not in modes:
            partial = True
            lines.append(f"NOT RUN suite_{mode}: {what} (left out by --modes)")
    if not plan.get("ctest", True):
        partial = True
        lines.append(f"NOT RUN ctest {', '.join(f'b-{m}' for m in BUILDS)} and the glibc math proof (--no-ctest)")
    for mode in modes:
        left = plan.get("omitted", {}).get(mode, [])
        if mode not in BUILDS or mode in DEPRECATED or not left:
            continue
        partial = True
        shown = ", ".join(left[:5]) + (f", ... ({len(left) - 5} more)" if len(left) > 5 else "")
        lines.append(f"NOT RUN {len(left)} {BUILDS[mode]} cases of the candidate that {mode}_cases.txt leaves out: "
                     f"{shown}")
    if "omitted" not in plan:  # a plan written before the check: its case lists were not compared with the candidate
        partial = True
        lines.append("NOT CHECKED the case lists against the candidate's suite (a plan without 'omitted')")
    return lines, partial


def merge(out, plan, available):
    summaries = []
    outcomes = defaultdict(Counter)
    splits = defaultdict(Counter)
    diagnostics = []
    ctests = []
    failed = False
    for shard in plan["shards"]:
        n = shard["number"]
        root = out / f"shard-{n:02d}"
        logs = root / "logs"
        state = "MISSING"
        code = None
        if n in available and (root / RESULTS).is_file():
            try:
                with tempfile.TemporaryDirectory(dir=root) as temp:
                    with tarfile.open(root / RESULTS, "r:gz") as archive:
                        archive.extractall(temp, filter="data")
                    code, why = read_receipt(out, plan, shard, temp)
                    if why:
                        diagnostics.append(f"shard {n:02d} artifact rejected: {why}")
                    else:
                        if logs.exists():
                            shutil.rmtree(logs)
                        shutil.move(temp, logs)
                        state = "PASS" if code == 0 else "FAIL"
            except (OSError, ValueError, KeyError, tarfile.TarError) as error:
                diagnostics.append(f"shard {n:02d} artifact: {error}")
        trusted = state != "MISSING"
        for batch in shard["batches"]:
            for lane in batch["lanes"]:
                for case in lane:
                    mode, name = case["mode"], case["name"]
                    log = logs / "suite" / mode / f"{name}.log"
                    result, line = read_case(log.read_text(errors="replace"), case) if trusted and log.is_file() else (None, None)
                    outcomes[mode][result or "MISSING"] += 1
                    if result == "PASS":
                        splits[mode][case["kind"]] += 1
                    else:
                        if state == "PASS":
                            state = "FAIL"
                        diagnostics.append(f"shard {n:02d} suite_{mode} {line or f'MISSING {name}'}")
        if any(b["ctest"] for b in shard["batches"]):
            expected = plan.get("ctest_tests", {})
            allowed = plan.get("ctest_skip_allow", {})
            for mode in BUILDS:
                log = logs / f"ctest-b-{mode}.log"
                ok, lines = read_ctest(log.read_text(errors="replace") if trusted and log.is_file() else "",
                                       expected.get(mode), allowed)
                ctests.extend(f"ctest b-{mode}: {line}" for line in lines)
                if not ok and state == "PASS":
                    state = "FAIL"
            proof = logs / "glibc-math.log"
            math = proof.read_text(errors="replace") if trusted and proof.is_file() else ""
            if math.endswith("\nexit 0\n") and "glibc_math_proof_cuda: identical" in math:
                ctests.append("glibc math proof exit 0: glibc_math_proof_cuda: identical")
            else:
                ctests.append(f"glibc math proof {math.splitlines()[-1] if math else 'MISSING'}")
                if state == "PASS":
                    state = "FAIL"
        if state == "MISSING":
            # Kaggle's last reported state explains a missing artifact (still running, error, cancelled).
            status = out / f"status-{n:02d}.log"
            text = status.read_text(errors="replace").strip() if status.is_file() else ""
            if text:
                diagnostics.append(f"shard {n:02d} Kaggle status: {text.splitlines()[-1]}")
        exit_note = f" exit {code}" + (f": {EXITS[code]}" if code in EXITS else "") if code else ""
        summaries.append(f"SHARD {n:02d} {state}{exit_note} ({kernel_slug(plan, n)})")
        if trusted:
            setup = logs / "setup.log"
            if setup.is_file():
                diagnostics.append(f"shard {n:02d} {setup.read_text(errors='replace').strip()}")
            diagnostics.extend(f"shard {n:02d} failed log {p.relative_to(out)}"
                               for p in sorted((logs / "failed").rglob("*")) if p.is_file())
        failed |= state != "PASS"
    for mode in plan.get("modes", BUILDS):
        count = outcomes[mode]
        summaries.extend([f"suite_{mode} exit {int(bool(count['FAIL'] or count['SKIP'] or count['MISSING']))} (expected {sum(count.values())})",
                          split_line(splits[mode]), suite_line(count), f"MISSING {count['MISSING']}"])
    skipped, partial = not_run_lines(plan)
    verdict = "FAIL" if failed else "PARTIAL (a reduced run, not a release proof)" if partial else "PASS"
    summaries.extend(ctests + diagnostics + skipped + [f"KAGGLE PROOF {verdict}"])
    summary = "\n".join([f"candidate {plan['commit']}", *summaries]) + "\n"
    temporary = out / "summary.txt.tmp"
    temporary.write_text(summary)
    temporary.replace(out / "summary.txt")
    print(summary, end="")
    return 1 if failed else 3 if partial else 0


def read_ctest_tests(value, default):
    """{build: exact CTest count}: a partly registered test set must not pass."""
    if value is None:
        if not default.is_file():
            raise ValueError(f"the CTest batch needs the exact test count of each build: --ctest-tests dp=N,id=M "
                             f"or {default}")
        value = ",".join("=".join(line.split()) for line in lines(default))
    counts = {}
    for item in value.split(","):
        mode, _, count = item.partition("=")
        if mode not in BUILDS or mode in counts or not count.isdigit() or int(count) < 1:
            raise ValueError(f"invalid CTest count {item!r}: give dp=N,id=M")
        counts[mode] = int(count)
    if set(counts) != set(BUILDS):
        raise ValueError(f"CTest counts for {','.join(BUILDS)} are required")
    return counts


def read_skip_allow(path):
    """{test: reason}: a CTest that skips or does not run fails the shard unless it is listed with a reason."""
    allowed = {}
    for line in lines(path) if path.is_file() else ():
        name, _, reason = line.partition(" ")
        if not reason.strip() or name in allowed:
            raise ValueError(f"{path}: '{line}' needs one 'name reason' line per test")
        allowed[name] = reason.strip()
    return allowed


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", nargs="?", choices=("run", "collect"), default="run")
    parser.add_argument("--rev", default="HEAD")
    parser.add_argument("--cases-dir", type=Path, default=SCRATCH / "g4v15", help="G4 dp/id/sp case lists and timing data")
    parser.add_argument("--metadata-dir", type=Path, help="data-v1 TARS.txt, SHA256SUMS and INDEX.tsv[.gz]; those of "
                        "each --extra-tags release in the subdirectory of its name (METADATA_DIR/data-v3/...)")
    parser.add_argument("--extra-tags", default=EXTRA_TAGS,
                        help="comma list of the data releases after data-v1, searched in order (default %(default)s; "
                             "'' for data-v1 only)")
    parser.add_argument("--out", type=Path, required=True, help="plan, staging files, downloads and summary directory")
    parser.add_argument("--owner", help="Kaggle username (alternatively KAGGLE_USERNAME)")
    parser.add_argument("--shards", help="comma-separated one-based shard numbers")
    parser.add_argument("--plan", action="store_true", help="write and print the offline plan")
    parser.add_argument("--dry-run", action="store_true", help="write the plan and stage upload files offline")
    parser.add_argument("--no-wait", action="store_true", help="push selected shards and return")
    parser.add_argument("--local", action="store_true", help="collect existing local artifacts only")
    parser.add_argument("--disk-gib", type=float, default=DISK_GIB,
                        help="max extracted reference data per batch (default %(default)g)")
    parser.add_argument("--session-disk-gib", type=float, default=SESSION_DISK_GIB,
                        help="scratch the Kaggle session really allows: builds, extracted data and reserve together "
                             f"(default {SESSION_DISK_GIB:g}; statvfs there reports the host disk)")
    parser.add_argument("--limit-hours", type=float, default=11,
                        help="hard wall-time limit of each kernel (default 11; smoke tests use less)")
    parser.add_argument("--modes", default=",".join(BUILDS), help="builds whose suite cases run (default dp,id)")
    parser.add_argument("--no-ctest", dest="ctest", action="store_false",
                        help="no CTest batch (smoke tests of the tool; not a release proof)")
    parser.add_argument("--ctest-tests", help="exact CTest count of each build, as dp=N,id=M (default: the 'dp N' and "
                        "'id M' lines of CASES_DIR/ctest_tests.txt); from ctest -N of the candidate's CUDA builds")
    parser.add_argument("--ctest-skip-allow", type=Path, default=HERE / "ctest_skip_allow.txt",
                        help="CTests that may skip or not run, one 'name reason' per line (default %(default)s)")
    parser.add_argument("--reserve-gib", type=float, default=12, help="free scratch reserve beyond reference data (default 12)")
    parser.add_argument("--session-hours", type=float, default=10.5, help="max estimated hours per shard (default 10.5)")
    parser.add_argument("--build-hours", type=float, default=1.10, help="estimated setup and three builds per shard (default 1.10)")
    parser.add_argument("--mbps", type=float, default=30, help="estimated HTTP transfer in decimal MB/s (default 30)")
    parser.add_argument("--dp-scale", type=float, default=7, help="scale factor for historical G4 FP64 case times (default 7)")
    args = parser.parse_args()
    out = args.out.resolve()
    if args.action == "collect":
        if args.plan or args.dry_run or args.no_wait:
            parser.error("--plan, --dry-run and --no-wait apply to run")
        plan = json.loads((out / "plan.json").read_text())
        selected = selected_shards(args.shards, plan)
        all_shards = selected_shards(None, plan)
        available = all_shards if args.local else (all_shards - selected) | collect_download(
            out, plan, owner_name(args.owner), selected, wait=False)
        return merge(out, plan, available)
    if args.local:
        parser.error("--local requires collect")
    if not all(math.isfinite(v) and v > 0 for v in (args.disk_gib, args.reserve_gib, args.session_hours,
                                                     args.build_hours, args.mbps, args.dp_scale, args.limit_hours)) or args.session_hours > 11 \
            or args.limit_hours > 11:
        parser.error("estimate and disk parameters must be positive, with --session-hours and --limit-hours at most 11")
    if round(args.limit_hours * 3600) < MIN_LIMIT:
        parser.error(f"--limit-hours must be at least {MIN_LIMIT / 3600:g} ({MIN_LIMIT} s): timeout 0 has no deadline")
    if args.metadata_dir is None:
        parser.error("--metadata-dir is required to plan or submit")
    args.modes = tuple(dict.fromkeys(args.modes.split(",")))
    if not args.modes or not set(args.modes) <= set(BUILDS):
        parser.error(f"--modes takes a comma-separated subset of {','.join(BUILDS)}")
    part_gib = ASSET_LIMIT / GIB
    if args.disk_gib + args.reserve_gib + BUILD_GIB + part_gib > args.session_disk_gib:
        parser.error(f"--disk-gib {args.disk_gib:g} + --reserve-gib {args.reserve_gib:g} + {BUILD_GIB:g} GiB of builds "
                     f"+ a {part_gib:g} GiB download part exceed --session-disk-gib {args.session_disk_gib:g}")
    extra = [(tag, args.metadata_dir / tag) for tag in dict.fromkeys(t.strip() for t in args.extra_tags.split(","))
             if tag]
    for tag, directory in extra:
        if not NAME.fullmatch(tag) or tag == DATA_TAG or not (directory / "SHA256SUMS").is_file() \
                or not (directory / "TARS.txt").is_file():
            parser.error(f"--extra-tags {tag}: put the release's SHA256SUMS, TARS.txt and INDEX.tsv.gz in {directory} "
                         "(or leave the release out with --extra-tags '')")
    ctest_tests, skip_allow = {}, {}
    if args.ctest:
        try:
            ctest_tests = read_ctest_tests(args.ctest_tests, args.cases_dir / "ctest_tests.txt")
            skip_allow = read_skip_allow(args.ctest_skip_allow)
        except (OSError, ValueError) as error:
            parser.error(str(error))
    out.mkdir(parents=True, exist_ok=True)
    commit = capture("git", "-C", str(REPO), "rev-parse", "--verify", "--end-of-options", args.rev + "^{commit}")
    with tempfile.TemporaryDirectory(dir=out) as temp:
        root = Path(temp)
        src = root / "src"
        src.mkdir()
        archive = root / "src.tgz"
        run("git", "-C", str(REPO), "archive", "--format=tar.gz", "-o", str(archive), commit)
        run("tar", "xzf", str(archive), "-C", str(src))
        release = ReleaseData(args.metadata_dir, args.cases_dir, extra)
        shards = plan_shards(src, args, release)
        plan = {"commit": commit, "reserve": int(args.reserve_gib * GIB), "limit": round(args.limit_hours * 3600),
                "session_disk": int(args.session_disk_gib * GIB), "build_disk": BUILD_GIB * GIB,
                "modes": list(args.modes), "ctest": args.ctest,
                "omitted": omitted_cases(src, args.cases_dir, args.modes),
                "ctest_tests": ctest_tests, "ctest_skip_allow": skip_allow,
                "bundle": {"src.tgz.dat": file_digest(archive), BODY: file_digest(HERE / BODY)},
                "shards": shards, "tars": release.specs}
        identity = json.dumps(plan, sort_keys=True).encode() + Path(__file__).read_bytes()
        plan["id"] = hashlib.sha256(identity).hexdigest()
        selected = selected_shards(args.shards, plan)
        plan_path = out / "plan.json"
        if plan_path.is_file() and json.loads(plan_path.read_text())["id"] != plan["id"]:
            raise ValueError(f"{out} already contains a different plan; choose another --out")
        write_json(plan_path, plan)
        print_plan(plan, selected)
        if args.plan and not args.dry_run:
            return 0
        owner = owner_name(args.owner, offline=args.dry_run)
        dataset = prepare(plan, archive, out, owner, selected)
    if args.dry_run:
        print(f"Dry-run staging is in {out}")
        return 0
    submitted = upload(out, plan, owner, dataset, selected)
    rc = int(submitted != selected)
    if args.no_wait:
        return rc
    available = (selected_shards(None, plan) - selected) | collect_download(out, plan, owner, submitted, wait=True)
    return merge(out, plan, available) or rc


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (OSError, ValueError, KeyError, subprocess.SubprocessError) as error:
        print(f"kaggle_proof: {error}", file=sys.stderr)
        sys.exit(2)
