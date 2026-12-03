# SPDX-License-Identifier: GPL-3.0-or-later
"""The Ferrier-Aligo microphysics (mp_physics = 5, phys/module_mp_fer_hires.F): FER1 = P4 with Ferrier-Aligo instead
of WSM6 (Kain-Fritsch, YSU, Noah, RRTMG), FERN = a NAM-like suite on P4 (Ferrier-Aligo, Betts-Miller-Janjic, MYJ PBL,
Eta surface layer, Noah, RRTMG). Each against its WRF v4.8.0 real*8 run on real.exe's input from run_P4_r8's met_em
files (tests/verify/refs/fer_refs.txt: WRF's ETAMPNEW_DATA.expanded_rain_DBL as the table; wrfrst at 30 min).
FEN3 = N3 (two-way nest, d01 60 s, d02 20 s, the P4 physics) with Ferrier-Aligo on both domains; FEN3R = FEN3
restarted at 30 min against WRF's run resumed from its wrfrst at 30 min (WRF's restart initialises the nest after the
parent, so fer_hires_init's CBFR is then the nest's: the parent's in the uninterrupted run). FP32: FER1, FEN3, FEN3R
against WRF real*4 (run_P4_cpu_sp's / run_N3_cpu_sp's real*4 inputs, WRF's REAL*4 table). References
tests/verify/refs/fern_refs.txt (wrfref, data fern_data.tar).

CASES: see tests/verify/cases/__init__.py."""
from cases.common import WR  # noqa: F401

_D = "2026-10-12_00:00:00"
_T = {"U": 0.0, "V": 0.0, "W": 0.0, "PH": 0.0, "THM": 0.0, "QV": 0.0, "MU": 0.0, "QCLOUD": 0.0, "QRAIN": 0.0,
      "QICE": 0.0, "CWM": 0.0, "F_ICE_PHY": 0.0, "F_RAIN_PHY": 0.0, "F_RIMEF_PHY": 0.0, "RAINNC": 0.0, "SR": 0.0,
      "CLDFRA": 0.0, "SWDOWN": 0.0, "GLW": 0.0}
_1H = ["run.run_time=3600", "output.out_interval=10", "output.diag_interval=10"]

CASES = []
for _n in ("FER1", "FERN"):
    _run, _c, _cfg = f"{WR}/run_{_n}_r8", _n.lower(), f"configs/real_{_n.lower()}_r8.ini"
    CASES += [
        # 3 steps (history every step), 1 h, and 1 h restarted at 30 min (its wrfrst identical to WRF's)
        (f"real_{_c}_r8_fp64_cpu", "cpu_dp", _cfg, [], f"{_run}/steps/wrfout_d01_{_D}", 180, _T),
        (f"real_{_c}_r8_fp64_cpu_1h", "cpu_dp", _cfg, ["real.dir=" + _run] + _1H, f"{_run}/wrfout_d01_{_D}", 3600, _T),
        (f"real_{_c}_r8_fp64_cpu_1h_rst", "cpu_dp", _cfg, ["real.dir=" + _run] + _1H + ["suite.restart_at=1800"],
         f"{_run}/wrfout_d01_{_D}", 3600, _T),
    ]
_N3 = ["phys.mp_physics=5", "moist.species=qv,qc,qr,qi,qt"]


def _n3(run, steps=False):
    d = f"{WR}/run_{run}" + ("/steps" if steps else "")
    return ["real.dir=" + d, "phys.table_dir=" + d] + _N3


def _n3ref(run, steps=False):
    return {dm: f"{WR}/run_{run}" + ("/steps" if steps else "") + f"/wrfout_{dm}_{_D}" for dm in ("d01", "d02")}


CASES += [
    # FEN3: 3 parent steps (history every minute on both domains), 1 h; FEN3R: 1 h restarted at 30 min against WRF's
    # resumed run
    ("real_fen3_r8_fp64_cpu", "cpu_dp", "configs/real_n3_steps.ini", _n3("FEN3_r8", True), _n3ref("FEN3_r8", True),
     180, _T),
    ("real_fen3_r8_fp64_cpu_1h", "cpu_dp", "configs/real_n3.ini", _n3("FEN3_r8"), _n3ref("FEN3_r8"), 3600, _T),
    ("real_fen3r_r8_fp64_cpu_1h", "cpu_dp", "configs/real_n3.ini", _n3("FEN3R_r8") + ["suite.restart_at=1800"],
     _n3ref("FEN3R_r8"), 3600, _T),
]
# CUDA FP64 twins (tolerance 0) of the CPU cases that are not restarted at 30 min within one domain (the nested FEN3R
# is restarted on the GPU too): the same configuration, overrides, reference and variables, kind cuda_dp
CASES += [(c[0].replace("_fp64_cpu", "_fp64_cuda"), "cuda_dp") + tuple(c[2:]) for c in list(CASES)
          if c[1] == "cpu_dp" and not c[0].endswith("_rst")]
# CPU FP32 against WRF real*4, bit for bit (each also a cuda_sp_id case, cases/__init__.py): FER1 (3 steps, 1 h, 1 h
# restarted at 30 min), FEN3 (3 parent steps, 1 h), FEN3R
_FP32 = [
    ("real_fer1_fp32_cpu", "cpu_sp", "configs/real_fer1_r8.ini", [f"real.dir={WR}/run_FER1_r4/steps"],
     f"{WR}/run_FER1_r4/steps/wrfout_d01_{_D}", 180, _T),
    ("real_fer1_fp32_cpu_1h", "cpu_sp", "configs/real_fer1_r8.ini", [f"real.dir={WR}/run_FER1_r4"] + _1H,
     f"{WR}/run_FER1_r4/wrfout_d01_{_D}", 3600, _T),
    ("real_fer1_fp32_cpu_1h_rst", "cpu_sp", "configs/real_fer1_r8.ini",
     [f"real.dir={WR}/run_FER1_r4"] + _1H + ["suite.restart_at=1800"], f"{WR}/run_FER1_r4/wrfout_d01_{_D}", 3600, _T),
    ("real_fen3_fp32_cpu", "cpu_sp", "configs/real_n3_steps.ini", _n3("FEN3_r4", True), _n3ref("FEN3_r4", True), 180,
     _T),
    ("real_fen3_fp32_cpu_1h", "cpu_sp", "configs/real_n3.ini", _n3("FEN3_r4"), _n3ref("FEN3_r4"), 3600, _T),
    ("real_fen3r_fp32_cpu_1h", "cpu_sp", "configs/real_n3.ini", _n3("FEN3R_r4") + ["suite.restart_at=1800"],
     _n3ref("FEN3R_r4"), 3600, _T),
]
CASES += _FP32

STATUS = [
    ('FER1', 'P4 with the Ferrier-Aligo microphysics (mp_physics 5) instead of WSM6 (restarted at 30 min)', '1 h'),
    ('FERN', 'NAM-like suite on P4: Ferrier-Aligo, Betts-Miller-Janjic, MYJ PBL, Eta surface layer, Noah, RRTMG '
             '(restarted at 30 min)', '1 h'),
    ('FEN3 / FEN3R', 'N3 (two-way nest) with the Ferrier-Aligo microphysics on both domains, FP64 and FP32 (FEN3R '
                     'restarted at 30 min); FER1 also in FP32', '3 parent steps, 1 h'),
]

DATA = {c[0]: 'fern_data.tar' if "_fen3" in c[0] or "_fp32_" in c[0] else 'v17fer_data.tar' for c in CASES}
