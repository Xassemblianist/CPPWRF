# SPDX-License-Identifier: GPL-3.0-or-later
"""Runs resumed from wrfrst files and derived attributes against WRF 4.8.0 (tests/verify/refs/main187_prep.sh: what each run
is). Drop-in runs of WRF's own run directories; wrfout and wrfrst files compared at tolerance 0.

MYR, MQR: U10E / V10E of a run resumed with MYJ / QNSE before the surface layer's next call; HLR: HAILNC, HAILNCV and
I_RAINNC above 2**24 of the restart file with WSM6; KSR: SNOWNC, GRAUPELNC and their step values with Kessler; UB:
SF_URBAN_PHYSICS of d01 when only d01 has it; RB: RINBLW of the nest; SV: SKEBS_VERTSTRUC; QS: HYPSOMETRIC_OPT and
NUM_LAND_CAT of an ideal run.

Not in CASES until the runs' data tars are staged (staged() returns the cases)."""
from cases.common import WR  # noqa: F401

_D = "2026-10-12"
_V = ("U", "W", "THM", "QV", "MU")


def staged(fl, key, tag):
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


CASES = []
DATA = {}
