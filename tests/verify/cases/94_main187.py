# SPDX-License-Identifier: GPL-3.0-or-later
"""Runs resumed from wrfrst files and derived attributes against WRF 4.8.0 (tests/verify/refs/main187_prep.sh: what each run
is). Drop-in runs of WRF's own run directories; wrfout and wrfrst files compared at tolerance 0.

MYR, MQR: U10E / V10E of a run resumed with MYJ / QNSE before the surface layer's next call; HLR: HAILNC, HAILNCV and
I_RAINNC above 2**24 of the restart file with WSM6; KSR: SNOWNC, GRAUPELNC and their step values with Kessler; UB:
SF_URBAN_PHYSICS of d01 when only d01 has it; RB: RINBLW of the nest; SV: SKEBS_VERTSTRUC; QS: HYPSOMETRIC_OPT and
NUM_LAND_CAT of an ideal run."""
from cases.common import WR  # noqa: F401

_D = "2026-10-12"
_V = ("U", "W", "THM", "QV", "MU")


def _cases(fl, key, tag):
    b = f"{WR}/base_M187{fl}"

    def case(name, first=f"{_D}_00:00:00", end=180, doms=("d01",), seed=None, sets=()):
        ref = {d: f"{b}/run_{name}/wrfout_{d}_{first}" for d in doms}
        link = ([f"suite.dropin_namelist={b}/run_{name}", f"suite.dropin_link={b}/run_{name}/wrfrst_d01_{_D}_00:03:00"]
                if seed else [])
        return (f"dropin_m187{name.lower()}_{tag}", key, f"dropin:{b}/run_{seed or name}", link + list(sets),
                ref["d01"] if len(doms) == 1 else ref, end,
                {v if len(doms) == 1 else f"{d}.{v}": 0.0 for d in doms for v in _V})
    two = ("d01", "d02")
    out = [case(f"{n}R", f"{_D}_00:04:00", 540, seed=n, sets=["suite.wrfrst"]) for n in ("MY", "MQ", "HL", "KS")]
    if fl == "r8":
        return out + [case("UB", end=120, doms=two, sets=["suite.wrfrst"]), case("RB", end=300, doms=two)]
    return out + [case("SV"), case("QS", "0001-01-01_00:00:00", 120,
                                   sets=["suite.wrfrst", "suite.ignore_atts=NTASKS_X,NTASKS_Y"])]


CASES, DATA = [], {}
for _a, _tar in ((("r8", "cpu_dp", "r8_fp64_cpu"), "main187_data.tar"), (("r4", "cpu_sp", "fp32_cpu"), "main187r4_data.tar")):
    _C = _cases(*_a)
    CASES += _C
    DATA.update({c[0]: _tar for c in _C})
# Kessler resumed in the CUDA FP64 build: no other case has it
_C = [(c[0].replace("_cpu", "_cuda"), "cuda_dp") + c[2:] for c in CASES if c[0] == "dropin_m187ksr_r8_fp64_cpu"]
CASES += _C
DATA.update({c[0]: "main187_data.tar" for c in _C})
# the suite case of each run's physics and domains (tools/verified_combos.py)
_LIKE = {"myr": "p4", "mqr": "q4", "hlr": "p4", "ksr": "kesskf", "ub": "n3", "rb": "sfn", "sv": "stk"}


def _like(name, key):
    run = name.split("_")[1].removeprefix("m187")
    if run == "qs":
        return "ideal_quarter_ss_fp32_cpu"
    if key == "cuda_dp":
        return "real_kesskf_r8_fp64_cuda_1h"
    return f"real_{_LIKE[run]}_" + ("fp32_cpu" if key == "cpu_sp" else "r8_fp64_cpu")


DROPIN_LIKE = {c[0]: _like(c[0], c[1]) for c in CASES}
# the options of the runs' namelists that those cases do not have
_SETS = {"myr": ["phys.sf_sfclay_physics=2", "phys.bl_pbl_physics=2", "phys.bldt=5"], "mqr": ["phys.bldt=5"],
         "hlr": ["phys.bucket_mm=1"]}
DROPIN_SETS = {n: _SETS[k] for n in DROPIN_LIKE if (k := n.split("_")[1].removeprefix("m187")) in _SETS}
