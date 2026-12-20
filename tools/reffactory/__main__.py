# SPDX-License-Identifier: GPL-3.0-or-later
"""Preview, dispatch, or finish a batch of WRF 4.8.0 references."""
import argparse
import json
import re
import secrets
import shlex
import subprocess
from pathlib import Path

from . import REPO, ROOT, VERIFY, plan
from .publish import SCRATCH, publish, run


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
    # Break shared links before adding stress output, once per base across flavors.
    for base in sorted({b for p in plans for b in p.base_dirs.values() if b.startswith("run_G2_")}):
        prep.extend([f"fields=/w/data/wrf_runs/{base}/myoutfields.txt",
                     'tmp=$(mktemp "$fields.XXXXXX")',
                     'cat "$fields" > "$tmp"',
                     'echo +:h:0:DUSFCG,DVSFCG >> "$tmp"',
                     'mv -f "$tmp" "$fields"'])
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
            raise ValueError("invalid YAML specification") from exc
        if not isinstance(specs, list) or not specs:
            raise ValueError("expected a nonempty YAML list")
        return specs
    return [{k: v for k, v in vars(args).items() if k in ("base", "name", "set", "builds", "dp") and v is not None}]


class Parser(argparse.ArgumentParser):
    def error(self, message):
        # argparse may quote arbitrary input, including local filenames.
        super().error(re.sub(r"\S*/\S*", "[path]", message))


def finish_command(args, tag):
    cmd = ["python3", "-m", "tools.reffactory"]
    if args.yaml:
        cmd.extend(["--yaml", "SPEC.yaml"])
    else:
        for key in ("base", "name", "builds", "dp"):
            if getattr(args, key):
                cmd.extend(["--" + key, getattr(args, key)])
        for setting in args.set:
            cmd.extend(["--set", setting])
    if args.data_repo != SCRATCH / "cppwrf-data":
        cmd.extend(["--data-repo", "DATA_CHECKOUT"])
    return shlex.join([*cmd, "--finish", tag, "--go"])


def main(argv=None):
    parser = Parser(description=__doc__, allow_abbrev=False)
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
        tag = "rf-" + secrets.token_hex(8) if args.finish is None else args.finish
        if not tag.startswith("rf-") or not tag[3:].isalnum():
            raise ValueError("expected the rf-... tag from dispatch")
        restrictions = [f"{p.name}: {msg}" for p in plans for msg in p.restrictions]
        if restrictions and (args.go or args.finish is not None):
            raise ValueError("preview only: " + ", ".join(restrictions))
        cmd = dispatch(plans, tag)
        for p in plans:
            for msg in dict.fromkeys(p.messages):
                print("#", p.name, msg)
        if args.preview:
            if args.go:
                raise ValueError("--preview is for dry runs only")
            args.preview.mkdir(parents=True, exist_ok=False)
            for p in plans:
                for path, body in p.files().items():
                    target = args.preview / path
                    target.parent.mkdir(parents=True, exist_ok=True)
                    target.write_text(body)
                if len(set(p.namelists.values())) == 1:
                    (args.preview / f"{p.name}.input").write_text(p.namelist)
                else:
                    for name, text in p.namelists.items():
                        (args.preview / f"{name}.input").write_text(text)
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
        if args.finish is None:
            print(shlex.join(cmd), flush=True)
            if args.go:
                run(cmd)
        if args.finish is None or not args.go:
            print("# Guarded data-v3 finish after success. Replace SPEC.yaml and DATA_CHECKOUT if shown.")
            print(finish_command(args, tag))
            if args.go:
                return
        else:
            publish(plans, tag, args.data_repo)
        print("# After review and commit, CPU CI only")
        print("tools/ci/ci_submit.sh HEAD --cases", ",".join(n for p in plans for n in p.cpu), "--no-wait")
        print("# GPU proof pending for", ",".join(n for p in plans for n in p.gpu))
    except (OSError, ImportError, subprocess.CalledProcessError) as exc:
        parser.error(f"{type(exc).__name__} during reference processing")
    except ValueError as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
