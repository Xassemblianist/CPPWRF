# SPDX-License-Identifier: GPL-3.0-or-later
"""Portable wrfref assets -> suite data. Called only by --finish --go."""
import fcntl
import gzip
import importlib.util
import os
import subprocess
import sys
import tempfile
from contextlib import ExitStack
from pathlib import Path
from types import SimpleNamespace

from . import REPO, ROOT, VERIFY, wrf

SCRATCH = Path.home() / "cppwrf_scratch"
META = ("INDEX.tsv.gz", "TARS.txt", "SHA256SUMS")
GENERATORS = ("verified_combos", "verified_options", "claims")


def run(cmd):
    subprocess.run(cmd, cwd=ROOT, check=True)


def download(tag, target, patterns):
    return ["gh", "release", "download", tag, "-R", REPO, "-D", str(target),
            *(x for p in patterns for x in ("-p", p))]


def metadata(folder):
    run(download("data-v3", folder, META))
    return [gzip.decompress((folder / META[0]).read_bytes()).decode(),
            *((folder / n).read_text() for n in META[1:])]


def register(work, rows, locks):
    """Merge new rows only, under both the shared and release-specific locks."""
    with ExitStack() as stack:
        for tag in ("data-v1", "data-v3"):
            lock = stack.enter_context((locks / (tag + ".lock")).open("a"))
            fcntl.flock(lock, fcntl.LOCK_EX)
        live = metadata(work / "live")
        if any(not s.endswith("\n") for s in live) or "  LAYOUT\n" in live[2]:
            raise ValueError("unexpected data-v3 metadata layout")
        for name in rows:
            if (any(s.split()[:1] == [name] for s in (live[0] + live[1]).splitlines())
                    or f"  {name}.part" in live[2]):
                raise ValueError(f"already registered: {name}")
        merged = [old + "".join(row[i] for row in rows.values()) for i, old in enumerate(live)]
        for i, filename in enumerate(META):
            payload = merged[i].encode()
            (work / filename).write_bytes(gzip.compress(payload, mtime=0) if i == 0 else payload)
        parts = sorted(work.glob("*.tar.part*"))
        if not parts:
            raise ValueError("no staged parts")
        run(["gh", "release", "upload", "data-v3", "-R", REPO, *map(str, parts)])
        if metadata(work / "before") != live:
            raise ValueError("data-v3 changed during upload, inspect unregistered parts")
        for filename in META:  # publish SHA256SUMS last
            run(["gh", "release", "upload", "data-v3", "-R", REPO, "--clobber", str(work / filename)])
        if metadata(work / "after") != merged:
            raise ValueError("data-v3 read-back differs, inspect release metadata")


def stage(plans, tag, work, checkout):
    # Use the data repo's portable-refs primitives. Its CLI only knows a fixed set of port names.
    spec = importlib.util.spec_from_file_location("stage_port_refs", checkout / "ci/stage_port_refs.py")
    port = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(port)
    assets, runs = work / "assets", work / "wrf_runs"
    runs.mkdir()
    run(download("wrfref", assets, [tag + "-refs.tar.part*", tag + "-refs_md5.txt"]))
    parts, manifest = port.inputs(assets, tag)
    port.unpack(parts, manifest, runs)
    checked = {line.split()[1] for line in manifest.read_text().splitlines()}
    for plan in plans:
        for output in plan.outputs:
            folder = (runs / output).parent
            if output not in checked or not all((folder / n).is_file() for n in plan.inputs):
                raise ValueError(f"missing checked output or inputs for {output}")
            actual = wrf.parse_namelist((folder / "namelist.input").read_text())
            if actual != wrf.parse_namelist(plan.namelist):
                raise ValueError(f"unexpected namelist for {output}, check base snapshot")
    return runs, port


def pack(plans, work, runs, port):
    import cases
    from case_data import derive

    rows = {}
    for plan in plans:
        # The planner loaded the registry before we installed the new group.
        group = cases._load(str(ROOT / next(iter(plan.files()))))
        cmd = ["tools/colab/stage_data.py", "--whole", "--only", ",".join(plan.cpu)]
        sums, whole, members = port.pack(cmd, plan.tar, work, SimpleNamespace(src=ROOT),
                                        dict(os.environ, CPPWRF_WRF_RUNS=str(runs)))
        listing = {p: (0, "") for p in members}
        start = len(cases.CASES)
        cases.CASES.extend(group.CASES)
        try:
            for name in plan.cpu:
                _, problems = derive(name, {plan.tar: listing}, [plan.tar])
                if problems:
                    raise ValueError(f"{name}: {problems}")
        finally:
            del cases.CASES[start:]
        index = "".join(f"{plan.tar}\t{k}\t{p}\t{link}\n" for p, (k, link) in sorted(members.items()))
        rows[plan.tar] = (index, whole, "".join(sums))
    return rows


def publish(plans, tag, checkout):
    with tempfile.TemporaryDirectory(dir=ROOT, prefix=".reffactory-") as tmp:
        work = Path(tmp)
        runs, port = stage(plans, tag, work, checkout)
        paths = [VERIFY / "vm_data.txt", ROOT / "data/claims.tsv", ROOT / "data/verified_options.txt",
                 ROOT / "data/verified_combos.txt", ROOT / "docs/STATUS.md", ROOT / "docs/USER_GUIDE.md"]
        saved = {path: path.read_bytes() for path in paths}
        created = []
        try:
            for p in plans:
                for path, content in p.files().items():
                    with (ROOT / path).open("x") as f:
                        created.append(ROOT / path)
                        f.write(content)
                with paths[0].open("a") as f:
                    f.write(f"\n# wrfref {tag} on data-v3\n{p.tar}\n")
                with paths[1].open("a") as f:
                    f.write(f"\npending\t{','.join(p.gpu)}\t{tag} awaiting GPU proof\n")
            rows = pack(plans, work, runs, port)
            for generator in GENERATORS:
                run([sys.executable, f"tools/{generator}.py"])
            register(work, rows, SCRATCH / "locks")
        except BaseException:
            for path in created:
                path.unlink(missing_ok=True)
            for path, content in saved.items():
                if not path.exists() or path.read_bytes() != content:
                    path.write_bytes(content)
            raise
