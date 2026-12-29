# SPDX-License-Identifier: GPL-3.0-or-later
"""Runs resumed from wrfrst files and derived attributes against WRF 4.8.0 (tests/verify/refs/main187_prep.sh: what each run
is). Drop-in runs of WRF's own run directories; wrfout and wrfrst files compared at tolerance 0.

MYR, MQR: U10E / V10E of a run resumed with MYJ / QNSE before the surface layer's next call; HLR: HAILNC, HAILNCV and
I_RAINNC above 2**24 of the restart file with WSM6; KSR: SNOWNC, GRAUPELNC and their step values with Kessler; UB:
SF_URBAN_PHYSICS of d01 when only d01 has it; RB: RINBLW of the nest; SV: SKEBS_VERTSTRUC; QS: HYPSOMETRIC_OPT and
NUM_LAND_CAT of an ideal run.

base_M187Br8 (FP64): IN: input_inname and bdy_inname with a leading blank, beside the files without it, which wrf.exe reads (the data
of 2026-12-28 has the default names there, so it cannot show an ignored option; main187_prep.sh now makes other names); ON, OS: obs
nudging of two domains with grid_id = 1,1 and 2,1; KNR, KRR, KXR, KAR: resumed with Kessler and SNOWNCV, GRAUPELNCV,
HAILNCV in the restart file, with Noah-MP (opt_snf = 1, which does not read them), RUC, Pleim-Xiu, prec_acc_dt; KX:
ACM2 and Pleim-Xiu with Kessler (no ice) from the start; TX, TXR, TN: a wrfinput file whose first record is 6 h before
the start (from the start, resumed, both domains of a nest)."""
from cases.common import WR  # noqa: F401

_D = "2026-10-12"
_V = ("U", "W", "THM", "QV", "MU")


def _cases(fl, key, tag):
    b = f"{WR}/base_M187{fl}"

    def case(name, first=f"{_D}_00:00:00", end=180, doms=("d01",), seed=None, sets=(), at="00:03:00"):
        ref = {d: f"{b}/run_{name}/wrfout_{d}_{first}" for d in doms}
        link = ([f"suite.dropin_namelist={b}/run_{name}", f"suite.dropin_link={b}/run_{name}/wrfrst_d01_{_D}_{at}"]
                if seed else [])
        return (f"dropin_m187{name.lower()}_{tag}", key, f"dropin:{b}/run_{seed or name}", link + list(sets),
                ref["d01"] if len(doms) == 1 else ref, end,
                {v if len(doms) == 1 else f"{d}.{v}": 0.0 for d in doms for v in _V})
    two = ("d01", "d02")
    if fl == "Br8":
        return [case("IN", end=120), case("ON", end=600, doms=two), case("OS", end=600, doms=two)] + [
            case(f"{n}R", f"{_D}_00:04:00", 540, seed=n, sets=["suite.wrfrst"]) for n in ("KN", "KR", "KX", "KA")] + [
            case("KX", sets=["suite.wrfrst"]), case("TX", end=120, sets=["suite.wrfrst"]),
            case("TXR", f"{_D}_00:02:00", 180, seed="TX", sets=["suite.wrfrst"], at="00:01:00"),
            case("TN", end=120, doms=two)]
    out = [case(f"{n}R", f"{_D}_00:04:00", 540, seed=n, sets=["suite.wrfrst"]) for n in ("MY", "MQ", "HL", "KS")]
    if fl == "r8":
        return out + [case("UB", end=120, doms=two, sets=["suite.wrfrst"]), case("RB", end=300, doms=two)]
    return out + [case("SV"), case("QS", "0001-01-01_00:00:00", 120,
                                   sets=["suite.wrfrst", "suite.ignore_atts=NTASKS_X,NTASKS_Y"])]


CASES, DATA = [], {}
for _a, _tar in ((("r8", "cpu_dp", "r8_fp64_cpu"), "main187_data.tar"), (("r4", "cpu_sp", "fp32_cpu"), "main187r4_data.tar"),
                 (("Br8", "cpu_dp", "r8_fp64_cpu"), "main187b_data.tar")):
    _C = _cases(*_a)
    CASES += _C
    DATA.update({c[0]: _tar for c in _C})
# the CUDA FP64 twins: Kessler resumed (no other case has it) and every base_M187Br8 run
_C = [(c[0].replace("_cpu", "_cuda"), "cuda_dp") + c[2:] for c in CASES
      if c[0] == "dropin_m187ksr_r8_fp64_cpu" or DATA[c[0]] == "main187b_data.tar"]
CASES += _C
DATA.update({c[0]: DATA[c[0].replace("_cuda", "_cpu")] for c in _C})
# the suite case of each run's physics and domains (tools/verified_combos.py)
_LIKE = {"myr": "p4", "mqr": "q4", "hlr": "p4", "ksr": "kesskf", "ub": "n3", "rb": "sfn", "sv": "stk", "in": "p4", "on": "obn", "os": "obn",
         "knr": "kesskf", "krr": "ruc4", "kxr": "px1", "kx": "px1", "kar": "kesskf", "tx": "p4", "txr": "p4", "tn": "n3"}


def _like(name, key):
    run = name.split("_")[1].removeprefix("m187")
    if run == "qs":
        return "ideal_quarter_ss_fp32_cpu"
    if key == "cuda_dp":
        return f"real_{_LIKE[run]}_r8_fp64_cuda_1h"
    return f"real_{_LIKE[run]}_" + ("fp32_cpu" if key == "cpu_sp" else "r8_fp64_cpu")


DROPIN_LIKE = {c[0]: _like(c[0], c[1]) for c in CASES}
# the options of the runs' namelists that those cases do not have
_SETS = {"myr": ["phys.sf_sfclay_physics=2", "phys.bl_pbl_physics=2", "phys.bldt=5"], "mqr": ["phys.bldt=5"],
         "hlr": ["phys.bucket_mm=1"], "knr": ["phys.sf_surface_physics=4"], "krr": ["phys.mp_physics=1"],
         "kxr": ["phys.mp_physics=1"], "kx": ["phys.mp_physics=1"], "kar": ["phys.prec_acc_dt=2"]}
DROPIN_SETS = {n: _SETS[k] for n in DROPIN_LIKE if (k := n.split("_")[1].removeprefix("m187")) in _SETS}
