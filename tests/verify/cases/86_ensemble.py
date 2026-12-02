# SPDX-License-Identifier: GPL-3.0-or-later
"""Ensembles (docs/ENSEMBLE.md): a case of another group run as an ensemble of B members in one process
(ensemble.mode = batched: one kernel per launch for all members, CUDA FP64 and CUDA FP32 identity builds), every file
of every member byte-identical to that member's single run, and member 1 (the case as it is) against the case's WRF
reference at tolerance 0 (wrf_suite.ensemble_case: members 2..B start from the case's wrfinput with perturbed
temperatures, perturbed_real_dir).

CASES: see tests/verify/cases/__init__.py. Each case here is NAME_ens<B>: the case NAME (a cpu_sp case: its CUDA FP32
identity twin, cases/__init__.py) with suite.ensemble=batched,B added to its --set list (same configuration,
reference, time, tolerances and data)."""
import glob
import importlib.util
import os

_DIR = os.path.dirname(os.path.abspath(__file__))


def _groups():
    for p in sorted(glob.glob(os.path.join(_DIR, "[0-9][0-9]_*.py"))):
        # (85_tiles loads every other group, this one included)
        if os.path.basename(p) in (os.path.basename(__file__), "85_tiles.py"):
            continue
        spec = importlib.util.spec_from_file_location(f"cases._ens_{os.path.basename(p)[:-3]}", p)
        m = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(m)
        yield m


_G = list(_groups())
_BASE = {c[0]: c for g in _G for c in g.CASES}
_BASE_DATA = {n: t for g in _G for n, t in getattr(g, "DATA", {}).items()}

# (case, members, binary key): P4 (WSM6, KF, YSU, sfclayrev, Noah, RRTMG every minute) and D0 (WRF's CONUS suite:
# Thompson, Tiedtke, MYJ, Eta surface layer, Noah, GWDO, RRTMG every 15 minutes), 1 h
_ENS = [("real_p4_r8_fp64_cuda_1h", 4, "cuda_dp"),
        ("real_d0_r8_fp64_cuda_1h", 4, "cuda_dp"),
        ("real_p4_fp32_cpu_1h", 4, "cuda_sp_id")]


def _name(n, b, key):
    base = n.replace("_cpu", "_cuda_id", 1) if key == "cuda_sp_id" else n
    return f"{base}_ens{b}"


CASES = [(_name(n, b, key), key, c[2], list(c[3]) + [f"suite.ensemble=batched,{b}"], c[4], c[5], dict(c[6]))
         for n, b, key in _ENS for c in [_BASE[n]]]
DATA = {_name(n, b, key): _BASE_DATA[n] for n, b, key in _ENS if n in _BASE_DATA}
