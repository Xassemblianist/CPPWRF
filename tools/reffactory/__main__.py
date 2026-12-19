# SPDX-License-Identifier: GPL-3.0-or-later
"""Preview, dispatch, or finish a batch of WRF 4.8.0 references."""
import argparse
import json
import secrets
import shlex
import subprocess
import sys
from pathlib import Path

from . import REPO, ROOT, VERIFY, plan
from .publish import GENERATORS, META, SCRATCH, download, publish, run


def dispatch(plans, tag):
    refs = [line for p in plans for line in p.refs]
    data = {t for p in plans for t in p.data}
    order = (VERIFY / "vm_data.txt").read_text().splitlines()
    if data.difference(order):
        raise ValueError(f"unknown base data {data.difference(order)}")
    prep = ["set -e"]
    if any("input_sounding" in p.inputs for p in plans):
        script, bases = ("fp32par2", "IDEAL") if any("/base_SQXR4 " in r for r in refs) else ("fp32par1", "QSS")
        prep.append(f"BASES={bases} bash /w/src/tests/verify/refs/{script}_prep.sh")
    for base, flavor in dict.fromkeys(tuple(line.split()[1:3]) for line in refs):
        if base.startswith("/w/wrf_runs/base_"):
            continue
        tables = f"/w/wrf/WRF-4.8.0-{flavor}/run"
        prep.append(f"bash /w/ci/ci/wrfref_fill_tables.sh {tables} /w/data/{base}")
        if flavor == "r4":
            prep.append("for t in RRTM_DATA RRTMG_LW_DATA RRTMG_SW_DATA; do "
                        f'ln -sfn "{tables}/$t" "/w/data/{base}/$t"; done')
    fields = dict(tag=tag, refs="\n".join(refs), flavors=" ".join(dict.fromkeys(r.split()[2] for r in refs)),
                  data=",".join(t for t in order if t in data), data_tag="data-v1", restart_refs="none",
                  portable="true", prep="\n".join(prep))
    if len(json.dumps(fields)) > 65000:
        raise ValueError("split this batch into smaller workflow inputs")
    return ["gh", "workflow", "run", "wrfref.yml", "-R", REPO, "--ref", "refs-github",
            *(x for k, v in fields.items() for x in ("-f", f"{k}={v}"))]


def load_specs(args):
    if args.yaml:
        if any((args.base, args.name, args.set, args.builds, args.dp)):
            raise ValueError("put all settings in the YAML list")
        import yaml

        class UniqueLoader(yaml.SafeLoader):
            def construct_mapping(self, node, deep=False):
                mapping = super().construct_mapping(node, deep=deep)
                if len(mapping) != len(node.value):
                    raise ValueError("duplicate YAML key")
                return mapping

        try:
            specs = yaml.load(args.yaml.read_text(), Loader=UniqueLoader)
        except yaml.YAMLError as exc:
            raise ValueError(str(exc)) from exc
        if not isinstance(specs, list) or not specs:
            raise ValueError("expected a nonempty YAML list")
        return specs
    return [{k: v for k, v in vars(args).items() if k in ("base", "name", "set", "builds", "dp") and v is not None}]


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--base")
    parser.add_argument("--set", action="append", metavar="SECTION.KEY=VALUE")
    parser.add_argument("--name", help="unique suite tag, default derived from settings")
    parser.add_argument("--builds", help="cpu_dp,cpu_sp (default both, with CUDA twins)")
    parser.add_argument("--dp", choices=["auto", "r8", "r8d8"])
    parser.add_argument("--yaml", "--spec", type=Path)
    parser.add_argument("--preview", type=Path, help="save dry-run files under a new directory")
    parser.add_argument("--data-repo", type=Path, default=SCRATCH / "cppwrf-data")
    parser.add_argument("--finish", metavar="TAG", help="use completed wrfref assets instead of dispatching")
    parser.add_argument("--go", action="store_true", help="dispatch, or with --finish install and upload")
    args = parser.parse_args(argv)
    try:
        plans = [plan(s) for s in load_specs(args)]
        if len({p.name for p in plans}) != len(plans):
            raise ValueError("duplicate names in batch")
        for p in plans:
            for path in p.files():
                if (ROOT / path).exists():
                    raise ValueError(f"refusing to overwrite {path}")
        tag = args.finish or "rf-" + secrets.token_hex(8)
        if not tag.startswith("rf-") or not tag[3:].isalnum():
            raise ValueError("expected the rf-... tag from dispatch")
        restrictions = [f"{p.name}: {msg}" for p in plans for msg in p.restrictions]
        if restrictions and (args.go or args.finish):
            raise ValueError("preview only: " + ", ".join(restrictions))
        cmd = dispatch(plans, tag)
        if args.preview:
            if args.go:
                raise ValueError("--preview is for dry runs only")
            args.preview.mkdir(parents=True, exist_ok=False)
            for p in plans:
                for path, body in p.files().items():
                    target = args.preview / path
                    target.parent.mkdir(parents=True, exist_ok=True)
                    target.write_text(body)
                (args.preview / f"{p.name}.input").write_text(p.namelist)
        if not args.go:
            print("# DRY RUN — no workflow or release changes")
            for p in plans:
                print("#", next(iter(p.files())))
                print(p.source)
        if restrictions:
            for msg in restrictions:
                print("# PREVIEW ONLY", msg)
            for p in plans:
                print(*p.refs, sep="\n")
            return
        if not args.finish:
            print(shlex.join(cmd), flush=True)
            if args.go:
                run(cmd)
            original = list(sys.argv[1:] if argv is None else argv)
            if "--preview" in original:
                i = original.index("--preview")
                del original[i:i + 2]
            original = [x for x in original if x != "--go" and not x.startswith("--preview=")]
            print("# After success, with the same specs")
            print(shlex.join(["python3", "-m", "tools.reffactory", *original, "--finish", tag, "--go"]))
            if args.go:
                return
        if args.go:
            publish(plans, tag, args.data_repo)
        else:
            print("# Finish commands relative to a fresh staging directory. Part names depend on archive size.")
            print(shlex.join(download("wrfref", "assets", [tag + "-refs.tar.part*", tag + "-refs_md5.txt"])))
            for p in plans:
                print("#", p.tar, "via", args.data_repo / "ci/stage_port_refs.py")
                print(shlex.join([sys.executable, "tools/colab/stage_data.py", "--whole", "--only", ",".join(p.cpu), "-"]))
            for g in GENERATORS:
                print(shlex.join([sys.executable, f"tools/{g}.py"]))
            print("# Under data-v1.lock and data-v3.lock, merge and verify all rows")
            print(shlex.join(download("data-v3", "live", META)))
            print("gh release upload data-v3 -R", REPO, *(p.tar + ".part*" for p in plans))
            print(shlex.join(download("data-v3", "before", META)))
            for n in META:
                print(shlex.join(["gh", "release", "upload", "data-v3", "-R", REPO, "--clobber", n]))
            print(shlex.join(download("data-v3", "after", META)))
        print("# After review and commit, CPU CI only")
        print("tools/ci/ci_submit.sh HEAD --cases", ",".join(n for p in plans for n in p.cpu), "--no-wait")
        print("# GPU proof pending for", ",".join(n for p in plans for n in p.gpu))
    except (OSError, ValueError, ImportError, subprocess.CalledProcessError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
