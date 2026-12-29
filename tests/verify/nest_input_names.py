# SPDX-License-Identifier: GPL-3.0-or-later
"""TN: both child streams must use the configured two-record file."""
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile


def main():
    binary, base = sys.argv[1:]
    src = Path(os.environ.get("CPPWRF_WRF_RUNS", "")) / "base_M187Br8/run_TN"
    if not (src / "wrfinput_d02").is_file():
        print(f"skip: no TN in {src}")
        return 77
    from netCDF4 import Dataset
    with tempfile.TemporaryDirectory(dir=base) as tmp:
        root = Path(tmp).resolve()
        inputs = root / "inputs"
        inputs.mkdir()
        for f in src.iterdir():
            if not f.name.startswith(("wrfout", "wrfrst", "wrfinput")):
                (inputs / f.name).symlink_to(f.resolve())
        for domain in ("d01", "d02"):
            shutil.copyfile(src / f"wrfinput_{domain}", root / f"init_{domain}")

        def run(name, folder, pattern):
            out = root / name
            cmd = [binary, "configs/real_n3.ini"]
            for opt in ("run.run_time=120", f"real.dir={folder}", f"phys.table_dir={src.resolve()}",
                        "real.start_date=2026-10-12_00:00:00", f"real.wrfinput={pattern}_d01", f"d02.wrfinput={pattern}_d02",
                        "output.format=wrfout", "output.out_interval=1", "d02.out_interval=3", f"output.dir={out}",
                        f"output.wrf_dir={out}",
                        "restart.interval=120", "restart.native=false", "cppwrf.allow_unverified=true"):
                cmd.extend(["--set", opt])
            subprocess.run(cmd, check=True)
            return out

        ref = run("plain", src.resolve(), "wrfinput")
        for case in ("missing", "stale"):
            if case == "stale":
                stale = inputs / "wrfinput_d02"
                shutil.copyfile(root / "init_d02", stale)
                with Dataset(stale, "a") as ds:
                    ds.CEN_LAT += 3
                    ds.MMINLU = "STALE"
            out = run(case, inputs, root / "init")
            for kind in ("wrfout", "wrfrst"):
                files = sorted(ref.glob(f"{kind}_d02_*"))
                if not files:
                    raise AssertionError(f"missing reference {kind}")
                for f in files:
                    with Dataset(f) as a, Dataset(out / f.name) as b:
                        for k in ("CEN_LAT", "MMINLU", "NUM_LAND_CAT", "SIMULATION_INITIALIZATION_TYPE"):
                            if a.getncattr(k) != b.getncattr(k):
                                raise AssertionError((case, f.name, k))
                        for k in ("Times", "HGT", "TSK"):
                            if a[k][:].tobytes() != b[k][:].tobytes():
                                raise AssertionError((case, f.name, k))
    return 0


if __name__ == "__main__":
    sys.exit(main())
