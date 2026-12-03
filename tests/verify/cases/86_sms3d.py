# SPDX-License-Identifier: GPL-3.0-or-later
"""SMS-3DTKE, the scale-adaptive 3-D TKE scheme (km_opt = 5 with diff_opt = 2 and bl_pbl_physics = 0;
dyn_em/module_diffusion_em.F: nonlocal_flux, free_atmos_length, meso_length_scale, tke_km's km_opt 5 branch,
tke_rhs's km_opt 5 terms, vertical_diffusion_implicit): SMS1 = P4 (15 km, WSM6, KF, RRTMG, Noah) with the revised MM5
surface layer (sf_sfclay_physics 1), SMS5 = the MYNN surface layer (sf_sfclay_physics 5, WRF -r8 -fdefault-double-8),
each against its WRF v4.8.0 run (tests/verify/refs/sms3d_refs.txt; data sms3d_data.tar): 3 steps (history every
step) and 1 h (history every 10 min), CPU and CUDA FP64, every variable at tolerance 0; SMS1 also 1 h restarted at
30 min from CPPWRF's own restart file (its wrfrst, GAMU / GAMV included, against WRF's at 30 min), the restart check
restart_sms1 (restarts.py: CPPWRF resumed from WRF's wrfrst) and FP32 against WRF real*4 (run_SMS1_r4: run_P4_cpu_sp's
real*4 inputs), each FP32 case also a cuda_sp_id case.

CASES: see tests/verify/cases/__init__.py."""
from cases.common import WR

_D = "2026-10-12_00:00:00"
_T = {v: 0.0 for v in ("U", "V", "W", "PH", "MU", "THM", "QV", "QCLOUD", "QRAIN", "TKE", "PBLH", "TSK", "HFX", "LH",
                       "UST", "RAINC", "RAINNC")}
_1H = ["run.run_time=3600", "output.out_interval=10", "output.diag_interval=10"]

CASES = []
for _n, _run in (("sms1", "run_SMS1_r8"), ("sms5", "run_SMS5_r8d8")):
    _cfg, _r = f"configs/real_{_n}_r8.ini", f"{WR}/{_run}"
    CASES += [
        (f"real_{_n}_r8_fp64_cpu", "cpu_dp", _cfg, [], f"{_r}/steps/wrfout_d01_{_D}", 180, _T),
        (f"real_{_n}_r8_fp64_cpu_1h", "cpu_dp", _cfg, ["real.dir=" + _r] + _1H, f"{_r}/wrfout_d01_{_D}", 3600, _T),
        (f"real_{_n}_r8_fp64_cuda_1h", "cuda_dp", _cfg, ["real.dir=" + _r] + _1H, f"{_r}/wrfout_d01_{_D}", 3600, _T),
    ]
# SMS1 restarted at 30 min from CPPWRF's own restart file (WRF's run writes wrfrst every 30 min)
_R8 = f"{WR}/run_SMS1_r8"
CASES += [
    ("real_sms1_r8_fp64_cpu_1h_rst", "cpu_dp", "configs/real_sms1_r8.ini",
     ["real.dir=" + _R8] + _1H + ["suite.restart_at=1800"], f"{_R8}/wrfout_d01_{_D}", 3600, _T),
    ("real_sms1_r8_fp64_cuda_1h_rst", "cuda_dp", "configs/real_sms1_r8.ini",
     ["real.dir=" + _R8] + _1H + ["suite.restart_at=1800"], f"{_R8}/wrfout_d01_{_D}", 3600, _T),
]
# SMS1 in FP32 against WRF real*4: 3 steps, 1 h, 1 h restarted at 30 min; each also a cuda_sp_id case
_R4 = f"{WR}/run_SMS1_r4"
CASES += [
    ("real_sms1_fp32_cpu", "cpu_sp", "configs/real_sms1_r8.ini", ["real.dir=" + f"{_R4}/steps"],
     f"{_R4}/steps/wrfout_d01_{_D}", 180, _T),
    ("real_sms1_fp32_cpu_1h", "cpu_sp", "configs/real_sms1_r8.ini", ["real.dir=" + _R4] + _1H,
     f"{_R4}/wrfout_d01_{_D}", 3600, _T),
    ("real_sms1_fp32_cpu_1h_rst", "cpu_sp", "configs/real_sms1_r8.ini",
     ["real.dir=" + _R4] + _1H + ["suite.restart_at=1800"], f"{_R4}/wrfout_d01_{_D}", 3600, _T),
]

STATUS = [
    ('SMS1', 'P4 with SMS-3DTKE (km_opt 5, diff_opt 2, no PBL scheme) over the revised MM5 surface layer', '1 h'),
    ('SMS5', 'P4 with SMS-3DTKE over the MYNN surface layer (sf_sfclay_physics 5)', '1 h'),
]

DATA = {c[0]: 'sms3d_data.tar' for c in CASES}
