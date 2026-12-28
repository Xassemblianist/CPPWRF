# SPDX-License-Identifier: GPL-3.0-or-later
"""A nest without an input file (time_control input_from_file .false. or missing for the nest): WRF fills it from its
parent (init_domain_constants, med_interp_domain; share/mediation_integrate.F:662-685, 771-786) and start_em keeps the
interpolated MUB and PHB (dyn_em/start_em.F:569-570).
References: tests/verify/refs/parent_input_refs.txt.

N3 with a 12 x 12 nest (A; B a missing nest entry; C no entry at all; D one-way; E1-E3 the parities of the centre
point; E4 ratio 2; F an unused fine_input_stream) and with N3's own nest (H); 3 parent steps, 1 h, 1 h restarted at 30 min
(against WRF's own run resumed from its wrfrst). The INI cases name the nest's flag themselves; the drop-in cases of B and
C take it from the WRF run's namelist.input, so a missing entry is the translator's to find.

CASES: see tests/verify/cases/__init__.py."""
from cases.common import WR  # noqa: F401

_D = "2026-10-12_00:00:00"
# the prognostic state, the base state, what only the interpolation gives, and the physics start (WRF's names): in both
# files and compared on both domains (suite.require_vars)
_V = ("U", "V", "W", "PH", "THM", "T", "MU", "P", "PB", "PHB", "MUB", "QVAPOR", "QCLOUD", "QRAIN", "QICE", "QSNOW",
      "QGRAUP", "HGT", "XLAT", "XLONG", "LU_INDEX", "ISLTYP", "IVGTYP", "XLAND", "TSLB", "SMOIS", "SH2O", "SNOW", "VEGFRA",
      "TMN", "SST", "MAPFAC_M", "F", "SINALPHA", "T2", "Q2", "PSFC", "U10", "V10", "TSK", "HFX", "ALBEDO", "ZNT", "RAINC",
      "RAINNC")
_T = {f"{d}.{x}": 0.0 for d in ("d01", "d02") for x in _V}  # tolerance 0: every variable of the files is compared
_NOFILE = ["d02.input_from_file=false"]


def _size(we, sn):
    return [f"d02.e_we={we}", f"d02.e_sn={sn}"]


_S = {
    "a": _size(13, 13), "b": _size(13, 13), "c": _size(13, 13) + ["real.input_from_file=false"],
    "d": _size(13, 13) + ["domains.feedback=0"], "e1": _size(16, 13), "e2": _size(13, 16), "e3": _size(16, 16),
    "e4": _size(13, 13) + ["domains.parent_grid_ratio=2", "domains.parent_time_step_ratio=2", "d02.dt=30"],
    "f": _size(13, 13) + ["d02.fine_input_stream=2"], "h": _size(121, 91)}


def _case(tag, build, kind, sets):
    fl, fp = ("r4", "fp32_cpu") if build == "cpu_sp" else ("r8", "fp64_cpu")
    run = f"{WR}/run_P01{tag.upper()}{'R' if kind == 'rst' else ''}_{fl}" + ("/steps" if kind == "steps" else "")
    name = f"real_p01{tag}_{'' if fl == 'r4' else 'r8_'}{fp}" + {"steps": "", "1h": "_1h", "rst": "_1h_rst"}[kind]
    if tag == "e4":  # 30 s: a frame every minute (steps) or every 10 min
        n = 2 if kind == "steps" else 20
        sets = sets + [f"d02.out_interval={n}", f"d02.diag_interval={n}"]
    return (name, build, "configs/real_n3_steps.ini" if kind == "steps" else "configs/real_n3.ini",
            [f"real.dir={run}", f"phys.table_dir={run}"] + _NOFILE + sets +
            (["suite.restart_at=1800"] if kind == "rst" else []) + ["suite.require_vars=" + ",".join(_V)],
            {d: f"{run}/wrfout_{d}_{_D}" for d in ("d01", "d02")}, 180 if kind == "steps" else 3600, _T)


CASES = [_case(t, b, k, s) for b in ("cpu_dp", "cpu_sp") for t, s in _S.items() for k in ("steps", "1h", "rst")
         if k != "rst" or t in ("a", "c", "d", "h")]
for _t in ("b", "c"):
    _r = f"{WR}/run_P01{_t.upper()}_r8/steps"
    CASES.append((f"dropin_p01{_t}_r8_fp64_cpu", "cpu_dp", f"dropin:{_r}", [],
                  {d: f"{_r}/wrfout_{d}_{_D}" for d in ("d01", "d02")}, 180, _T))
CASES += [(c[0].replace("_fp64_cpu", "_fp64_cuda"), "cuda_dp") + tuple(c[2:]) for c in list(CASES)
          if c[1] == "cpu_dp" and not c[0].endswith("_rst")]
STATUS = []
DATA = {c[0]: "parent_input_r4_data.tar" if c[1] == "cpu_sp" else "parent_input_data.tar" for c in CASES}
# the suite case of each drop-in case's physics and domains (tools/verified_combos.py)
DROPIN_LIKE = {c[0]: "real_" + c[0][len("dropin_"):] for c in CASES if c[0].startswith("dropin_")}

# THROWAWAY BRANCH: every case with its deliberate bug (CPPWRF_MUT): each must FAIL against WRF's files
def _bug(name):
    tag = name.split("_")[1]
    if name.startswith("real_p01") and name.endswith("_rst"):
        return "lag"
    return {"qr12": "round", "qu": "bdylu", "qz": "thm", "qt0": "lag", "qtp": "again" if name.endswith("_20m") else "plz",
            "qk": "frozen", "qpb": "nestpbl", "qcu": "nestcu", "qe": "edge", "qj": "edge", "qh": "d01file", "q3a": "again",
            "q3b": "late", "q3c": "late", "rni": "rst", "qur": "tables", "qi": "ice", "qun": "bdylu", "qssw": "phydw", "qsswo": "phydw"}.get(
                tag, "ratio" if tag.startswith("qr") else "base")


CASES = [tuple(c[:3]) + (list(c[3]) + [f"suite.env=CPPWRF_MUT={_bug(c[0])}"],) + tuple(c[4:]) for c in CASES]
