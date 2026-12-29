# SPDX-License-Identifier: GPL-3.0-or-later
"""cppwrf_real with bdy_inname never writes over a file it did not make (private copies of P4's met_em files).

Refused before anything is written: a bdy_inname that is the namelist, a met_em file, a wrfinput of the run (also through a
directory link), a foreign file by a path, a symbolic or a hard link, also when cppwrf-run starts the real step by itself; a
wrfinput_d01 that is a link to the namelist. Written: a new name, the same name again, a link to an earlier boundary file of
cppwrf_real and a link to a file that is not there yet (the link stays), wrfbdy_d01 whatever it held.

  boundary_paths.py CPPWRF_REAL CPPWRF WORK_DIR   (exit 77 without ${CPPWRF_WRF_RUNS}/real/run_P4_r8)
"""
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile


def main():
    exe, model, base = sys.argv[1:]
    ref = Path(os.environ.get("CPPWRF_WRF_RUNS", "")) / "real/run_P4_r8"
    if not (ref / "namelist.input").is_file():
        print(f"skip: no {ref}")
        return 77
    text = (ref / "namelist.input").read_text()
    text = re.sub(r"(?im)^\s*(bdy_inname|run_days|run_hours|run_minutes|run_seconds|end_day|end_hour)\s*=.*\n", "", text)
    day = int(re.search(r"(?i)start_day\s*=\s*(\d+)", text)[1])
    fails = 0

    def check(what, ok, got=""):
        nonlocal fails
        fails += not ok
        print(("ok   " if ok else "FAIL ") + what + ("" if ok else f": {str(got)[-600:]}"), flush=True)

    with tempfile.TemporaryDirectory(dir=base) as tmp:
        root = Path(tmp).resolve()
        d = root / "run"
        d.mkdir()
        for f in sorted(ref.glob("met_em.d01.*.nc"))[:2]:
            shutil.copyfile(f, d / f.name)
        met = sorted(d.glob("met_em.*.nc"))[0]
        nml = d / "namelist.input"
        met_bytes = met.read_bytes()
        for name in ("target", "other", "third"):
            (root / name).write_bytes(b"mine " + name.encode())
        (d / "link").symlink_to(root / "target")
        os.link(root / "other", d / "hard")
        (d / "alias").symlink_to(d, target_is_directory=True)

        def real(name, auto=False):
            entry = f"\n end_day = {day}, end_hour = 6,\n" + ("" if name is None else f" bdy_inname = '{name}',\n")
            if met.read_bytes() != met_bytes:  # each case on its own, also after one that failed
                met.write_bytes(met_bytes)
            for f in ("target", "other", "third"):
                (root / f).write_bytes(b"mine " + f.encode())
            nml.write_text(re.sub(r"(?i)&time_control", lambda m: m[0] + entry, text, count=1))
            keep = {p: p.read_bytes() for p in (root / "target", root / "other", root / "third", met, nml)}
            env, cmd = dict(os.environ), [exe]
            if auto:  # wrfinput_d01 missing, met_em there: cppwrf-run starts the real step
                env.update(CPPWRF_REAL_EXE=exe, PYTHONPATH=str(Path(__file__).resolve().parents[2] / "python"))
                cmd = [sys.executable, "-B", "-c", "from cppwrf.dropin import run_main; raise SystemExit(run_main())",
                       "--exe", model, "--echo"]
            r = subprocess.run(cmd, cwd=d, env=env, text=True, capture_output=True)
            check(f"{name}: no other file touched", all(p.read_bytes() == v for p, v in keep.items()))
            check(f"{name}: no staging directory left", not list(root.rglob(".cppwrf_real_*")))
            return r.returncode, r.stdout + r.stderr

        def is_bdy(p):
            return p.is_file() and p.read_bytes()[:3] in (b"CDF", b"\x89HD")

        for name in ("namelist.input", met.name, "wrfinput_d01", "alias/wrfinput_d01", str(root / "target"), "../target",
                     "link", "hard"):
            rc, out = real(name)
            check(f"bdy_inname = {name}: refused before any output",
                  rc != 0 and "not overwritten" in out and not (d / "wrfinput_d01").exists(), out)
            (d / "wrfinput_d01").unlink(missing_ok=True)
        rc, out = real("../target", auto=True)
        check("bdy_inname = ../target in cppwrf-run's own real step: refused", rc != 0 and "not overwritten" in out, out)
        (d / "wrfbdy_d01").symlink_to(root / "third")
        rc, out = real(None)
        check("wrfbdy_d01 a link to a foreign file: refused", rc != 0 and "not overwritten" in out, out)
        (d / "wrfbdy_d01").unlink()
        for again in ("new name", "the same name again"):
            rc, out = real("sides_d<domain>")
            check(f"bdy_inname = sides_d01, {again}: written",
                  rc == 0 and is_bdy(d / "sides_d01") and (d / "wrfinput_d01").is_file(), out)
        (d / "wrfbdy_d01").write_bytes(b"an older file")
        rc, out = real(None)
        check("wrfbdy_d01 as a plain file: replaced", rc == 0 and is_bdy(d / "wrfbdy_d01"), out)
        same = (d / "wrfbdy_d01").read_bytes() == (d / "sides_d01").read_bytes()
        check("... with the same content as sides_d01", same)
        (root / "far").mkdir()
        (d / "sides_d01").rename(root / "far/own")
        for name, target in (("to_own", root / "far/own"), ("to_new", root / "far/new")):
            (d / name).symlink_to(target)
            inode = target.stat().st_ino if target.exists() else None
            rc, out = real(name)
            check(f"{name}: written through the link",
                  rc == 0 and (d / name).is_symlink() and is_bdy(target) and target.stat().st_ino != inode, out)
        (d / "wrfinput_d01").unlink()
        (d / "wrfinput_d01").symlink_to(nml)
        rc, out = real("sides_d<domain>")
        check("wrfinput_d01 a link to the namelist: refused", rc != 0 and "is an input of this run" in out, out)
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
