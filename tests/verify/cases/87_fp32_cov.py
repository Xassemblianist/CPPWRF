# SPDX-License-Identifier: GPL-3.0-or-later
"""CPU FP32 against WRF real*4, bit for bit, for common configurations that had FP64 cases only (each also a
cuda_sp_id case, cases/__init__.py): D0 (WRF's default em_real namelist, physics_suite CONUS, on the P2 domain),
SU1 (D0V with sst_update 1, 7 h: the 6 h wrflowinp update included), D0R (D0 restarted at 30 min), TN3 / TN3R (N3, the two-way nest, with Thompson
on both domains; TN3R restarted at 30 min), and P4 with one scheme changed: Grell-Freitas (GFP4), BMJ (BMJP4),
multi-scale KF (M4), Grell-3D (G3P4), WSM3 / WSM5 (P4W3 / P4W5), BouLac (BL4), RRTM longwave (RRTMP4), observation
nudging (OB1) and grid nudging (FD1). References: WRF v4.8.0 real*4 runs of the wrfref workflow
(tests/verify/refs/covfp32_refs.txt with covfp32_prep.sh; data covfp32_data.tar, FD1's covfp32fd1_data.tar): D0 / SU1
on real.exe real*4's inputs from the P2 / V2 met_em files with the -r8 runs' namelists, TN3 on run_N3_cpu_sp's real*4
inputs, the P4 variants on run_P4_cpu_sp's (FD1: real.exe real*4's inputs and wrffdda_d01). run_NAME_r4/steps: 3 steps,
history every step; run_NAME_r4: 1 h (SU1 7 h), history every 10 (30) minutes.

CASES: see tests/verify/cases/__init__.py."""
from cases.common import WR  # noqa: F401

_D = "2026-10-12_00:00:00"
_V = ("U", "V", "W", "PH", "MU", "THM", "QV")
_TH = _V + ("QCLOUD", "QRAIN", "QICE", "QSNOW", "QGRAUP", "QNICE", "QNRAIN")
_1H = ["run.run_time=3600", "output.out_interval=10", "output.diag_interval=10"]


def _one(tag, ref, cfg, sets, var, long=_1H, t=3600, suffix="1h"):
    """3 steps and the long run of a one-domain FP32 case against run_<ref>_r4 (/steps)."""
    run = f"{WR}/run_{ref}_r4"
    return [
        (f"real_{tag}_fp32_cpu", "cpu_sp", cfg, sets + [f"real.dir={run}/steps", "run.run_time=180",
                                                         "output.out_interval=1", "output.diag_interval=1"],
         f"{run}/steps/wrfout_d01_{_D}", 180, {v: 0.0 for v in var}),
        (f"real_{tag}_fp32_cpu_{suffix}", "cpu_sp", cfg, sets + [f"real.dir={run}"] + long,
         f"{run}/wrfout_d01_{_D}", t, {v: 0.0 for v in var}),
    ]


CASES = []
CASES += _one("d0", "D0", "configs/real_d0_r8.ini", [], _TH)
CASES += _one("su1", "SU1", "configs/real_su1_r8.ini", [], _TH,
              ["run.run_time=25200", "output.out_interval=30", "output.diag_interval=30"], 25200, "7h")
for _tag, _ref, _cfg, _sets, _var in (
        ("gfp4", "GFP4", "configs/real_p4_r8.ini", ["phys.cu_physics=3"], _V + ("RAINC",)),
        ("bmjp4", "BMJP4", "configs/real_p4_r8.ini", ["phys.cu_physics=2"], _V + ("RAINC",)),
        ("m4", "MSKFP4", "configs/real_m4_r8.ini", [], _V + ("RAINC",)),
        ("g3p4", "G3P4", "configs/real_p4_r8.ini", ["phys.cu_physics=5"], _V + ("RAINC",)),
        ("p4w3", "W3", "configs/real_p4w3_r8.ini", [], _V + ("QCLOUD", "QRAIN", "RAINNC")),
        ("p4w5", "W5", "configs/real_p4w5_r8.ini", [], _V + ("QCLOUD", "QRAIN", "QICE", "QSNOW", "RAINNC")),
        ("bl4", "BL4", "configs/real_bl4_r8.ini", [], _V + ("PBLH", "HFX")),
        ("rrtmp4", "RRTMP4", "configs/real_p4_r8.ini", ["phys.ra_lw_physics=1"], _V + ("GLW", "OLR")),
        ("ob1", "OB1", "configs/real_ob1_r8.ini", [], _V),
        ("fd1", "FD1", "configs/real_fd1_r8.ini", [], _V + ("HFX_FDDA",))):
    CASES += _one(_tag, _ref, _cfg, _sets, _var)

# TN3 / TN3R: N3 with Thompson (mp_physics 8) on both domains, 3 parent steps, 1 h, and 1 h restarted at 30 min (WRF's
# wrfrst at 30 min in the reference)
_TN3 = ["phys.mp_physics=8", "moist.species=qv,qc,qr,qi,qs,qg,qni,qnr"]
_TN3V = {f"{d}.{x}": 0.0 for d in ("d01", "d02") for x in _TH}


def _n3(steps=False):
    d = f"{WR}/run_TN3_r4" + ("/steps" if steps else "")
    return ["real.dir=" + d, "phys.table_dir=" + d] + _TN3


def _n3ref(steps=False):
    return {dm: f"{WR}/run_TN3_r4" + ("/steps" if steps else "") + f"/wrfout_{dm}_{_D}" for dm in ("d01", "d02")}


CASES += [
    ("real_tn3_fp32_cpu", "cpu_sp", "configs/real_n3_steps.ini", _n3(True), _n3ref(True), 180, _TN3V),
    ("real_tn3_fp32_cpu_1h", "cpu_sp", "configs/real_n3.ini", _n3(), _n3ref(), 3600, _TN3V),
    ("real_tn3r_fp32_cpu_1h", "cpu_sp", "configs/real_n3.ini", _n3() + ["suite.restart_at=1800"], _n3ref(), 3600,
     _TN3V),
]

# D0R: D0 restarted at 30 min against WRF real*4's run D0R_r4 (D0_r4's directory with wrfrst every 30 min,
# tests/verify/refs/covtile32_refs.txt; data covtile32_data.tar)
CASES += [("real_d0r_fp32_cpu_1h", "cpu_sp", "configs/real_d0_r8.ini",
           [f"real.dir={WR}/run_D0R_r4", "suite.restart_at=1800"] + _1H, f"{WR}/run_D0R_r4/wrfout_d01_{_D}", 3600,
           {v: 0.0 for v in _TH})]

DATA = {c[0]: "covfp32fd1_data.tar" if c[0].startswith("real_fd1_fp32") else
        "covtile32_data.tar" if c[0].startswith("real_d0r_fp32") else "covfp32_data.tar" for c in CASES}
