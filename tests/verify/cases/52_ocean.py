# SPDX-License-Identifier: GPL-3.0-or-later
"""1-D ocean mixed layer (sf_ocean_physics = 1, phys/module_sf_oml.F: omlinit and OML1D after the land surface model
at the water points): OML1 = P4 (WSM6, Kain-Fritsch, RRTMG, YSU, sfclayrev, Noah) with the OML at its defaults
(oml_hml0 50 m, oml_gamma 0.14), OML2 = isftcflx 1, oml_hml0 20 m, oml_gamma 0.2, oml_relaxation_time 1 h, OML3 =
oml_hml0 0 (HML from the input's H0ML: none, so 0 m), OML4 = oml_hml0 -1 (HML and TMOML from the input: none) with
isftcflx 2, OMLV = V1 (Bay of Bengal) with isftcflx 1, OMLNM = NMP1 (Noah-MP), OMLN3 = the two-way nest N3 with the
OML on both domains; each against its WRF v4.8.0 real*8 run (tests/verify/refs/ocean_refs.txt, the inputs with
SF_OCEAN_PHYSICS = 1; data ocean_data.tar). OML1 also restarted at 30 min, the restart check restart_oml1
(restarts.py) and in FP32 against WRF real*4 (run_OML1_r4).

3-D PWP ocean (sf_ocean_physics = 2, phys/module_sf_3dpwp.F: omlinit, then DPWP after the land surface model on the
OM_* fields of real.exe's wrfinput): PWP1 = P4 with the warm ocean profile of WRF's examples.namelist (30 levels, omdt
1 min), PWP2 = omdt 3 min (DPWP at step 1 and every third step), 20 levels, isftcflx 1, PWPV = V1 (Bay of Bengal)
with isftcflx 1 (the OM_* fields of real.exe's PWP block added to V1's input); each against its WRF v4.8.0 real*8 run
(tests/verify/refs/pwp_refs.txt; data pwp_data.tar). PWP1 also restarted at 30 min, the restart check restart_pwp1
(restarts.py) and in FP32 against WRF real*4 (run_PWP1_r4).

CASES: see tests/verify/cases/__init__.py."""
from cases.common import WR  # noqa: F401

_D = "2026-10-12_00:00:00"
_T = {"U": 0.0, "V": 0.0, "W": 0.0, "PH": 0.0, "THM": 0.0, "QV": 0.0, "MU": 0.0, "TSK": 0.0, "HFX": 0.0, "LH": 0.0,
      "T2": 0.0, "Q2": 0.0, "UST": 0.0, "TML": 0.0, "HML": 0.0, "HUML": 0.0, "HVML": 0.0}
_1H = ["run.run_time=3600", "output.out_interval=10", "output.diag_interval=10"]

CASES = []
for _n in ("OML1", "OML2", "OML3", "OML4", "OMLV", "OMLNM"):
    _s = _n.lower()
    _cfg, _run = f"configs/real_{_s}_r8.ini", f"{WR}/run_{_n}_r8"
    CASES += [
        # 3 steps (history every step) and 1 h, CPU and CUDA FP64, tolerance 0
        (f"real_{_s}_r8_fp64_cpu", "cpu_dp", _cfg, [], f"{_run}/steps/wrfout_d01_{_D}", 180, _T),
        (f"real_{_s}_r8_fp64_cpu_1h", "cpu_dp", _cfg, ["real.dir=" + _run] + _1H, f"{_run}/wrfout_d01_{_D}", 3600, _T),
        (f"real_{_s}_r8_fp64_cuda_1h", "cuda_dp", _cfg, ["real.dir=" + _run] + _1H, f"{_run}/wrfout_d01_{_D}", 3600,
         _T),
    ]
# OML1 restarted at 30 min from CPPWRF's own restart file (WRF's run writes wrfrst every 30 min)
_R8 = f"{WR}/run_OML1_r8"
CASES += [
    ("real_oml1_r8_fp64_cpu_1h_rst", "cpu_dp", "configs/real_oml1_r8.ini",
     ["real.dir=" + _R8] + _1H + ["suite.restart_at=1800"], f"{_R8}/wrfout_d01_{_D}", 3600, _T),
    ("real_oml1_r8_fp64_cuda_1h_rst", "cuda_dp", "configs/real_oml1_r8.ini",
     ["real.dir=" + _R8] + _1H + ["suite.restart_at=1800"], f"{_R8}/wrfout_d01_{_D}", 3600, _T),
]
# OMLN3: N3 (d01 15 km 60 s, d02 5 km 20 s, feedback 1, smooth_option 2) with the OML on both domains: omlinit on the
# nest and again on the parent after the initial feedback, TML ... TMOML fed back after every parent step; 3 parent
# steps (history every minute) and 1 h
_N3 = ["phys.sf_ocean_physics=1"]
_N3R = f"{WR}/run_OMLN3_r8"
_N3T = {f"{d}.{x}": 0.0 for d in ("d01", "d02") for x in ("U", "W", "THM", "QV", "TSK", "HFX", "LH", "TML", "HML")}
CASES += [
    ("real_omln3_r8_fp64_cpu", "cpu_dp", "configs/real_n3_steps.ini",
     ["real.dir=" + f"{_N3R}/steps", "phys.table_dir=" + f"{_N3R}/steps"] + _N3,
     {d: f"{_N3R}/steps/wrfout_{d}_{_D}" for d in ("d01", "d02")}, 180, _N3T),
    ("real_omln3_r8_fp64_cpu_1h", "cpu_dp", "configs/real_n3.ini",
     ["real.dir=" + _N3R, "phys.table_dir=" + _N3R] + _N3,
     {d: f"{_N3R}/wrfout_{d}_{_D}" for d in ("d01", "d02")}, 3600, _N3T),
    ("real_omln3_r8_fp64_cuda_1h", "cuda_dp", "configs/real_n3.ini",
     ["real.dir=" + _N3R, "phys.table_dir=" + _N3R] + _N3,
     {d: f"{_N3R}/wrfout_{d}_{_D}" for d in ("d01", "d02")}, 3600, _N3T),
]

STATUS = [
    ('OML1', 'P4 with the 1-D ocean mixed layer (sf_ocean_physics 1, oml_hml0 50 m, oml_gamma 0.14)', '1 h'),
    ('OML2', 'OML1 with isftcflx 1, oml_hml0 20 m, oml_gamma 0.2, oml_relaxation_time 1 h', '1 h'),
    ('OML3 / OML4', 'OML1 with oml_hml0 0 / -1 (the input\'s H0ML, TMOML: none), OML4 with isftcflx 2', '1 h'),
    ('OMLV', 'V1 (Bay of Bengal) with the ocean mixed layer and isftcflx 1', '1 h'),
    ('OMLNM', 'NMP1 (Noah-MP) with the ocean mixed layer', '1 h'),
    ('OMLN3', 'N3 (two-way nest) with the ocean mixed layer on both domains', '1 h'),
]

DATA = {c[0]: 'ocean_data.tar' for c in CASES}

# OML1 in FP32 against WRF real*4 (run_OML1_r4 from run_P4_cpu_sp's real*4 inputs): 3 steps (history every step),
# 1 h, 1 h restarted at 30 min; each also a cuda_sp_id case
_R4 = f"{WR}/run_OML1_r4"
_FP32 = [
    ("real_oml1_fp32_cpu", "cpu_sp", "configs/real_oml1_r8.ini", ["real.dir=" + f"{_R4}/steps"],
     f"{_R4}/steps/wrfout_d01_{_D}", 180, _T),
    ("real_oml1_fp32_cpu_1h", "cpu_sp", "configs/real_oml1_r8.ini", ["real.dir=" + _R4] + _1H, f"{_R4}/wrfout_d01_{_D}",
     3600, _T),
    ("real_oml1_fp32_cpu_1h_rst", "cpu_sp", "configs/real_oml1_r8.ini",
     ["real.dir=" + _R4] + _1H + ["suite.restart_at=1800"], f"{_R4}/wrfout_d01_{_D}", 3600, _T),
]
CASES += _FP32
DATA.update({c[0]: 'ocean_data.tar' for c in _FP32})

# the 3-D PWP ocean: the OML's fields (omlinit) and the ocean state of the history stream
_TP = dict(_T, OM_TMP=0.0, OM_S=0.0, OM_U=0.0, OM_V=0.0, OM_ML=0.0)
_PWP = []
for _n in ("PWP1", "PWP2", "PWPV"):
    _s = _n.lower()
    _cfg, _run = f"configs/real_{_s}_r8.ini", f"{WR}/run_{_n}_r8"
    _PWP += [
        (f"real_{_s}_r8_fp64_cpu", "cpu_dp", _cfg, [], f"{_run}/steps/wrfout_d01_{_D}", 180, _TP),
        (f"real_{_s}_r8_fp64_cpu_1h", "cpu_dp", _cfg, ["real.dir=" + _run] + _1H, f"{_run}/wrfout_d01_{_D}", 3600, _TP),
        (f"real_{_s}_r8_fp64_cuda_1h", "cuda_dp", _cfg, ["real.dir=" + _run] + _1H, f"{_run}/wrfout_d01_{_D}", 3600,
         _TP),
    ]
# PWP1 restarted at 30 min from CPPWRF's own restart file (WRF's run writes wrfrst every 30 min)
_P8 = f"{WR}/run_PWP1_r8"
_PWP += [
    ("real_pwp1_r8_fp64_cpu_1h_rst", "cpu_dp", "configs/real_pwp1_r8.ini",
     ["real.dir=" + _P8] + _1H + ["suite.restart_at=1800"], f"{_P8}/wrfout_d01_{_D}", 3600, _TP),
    ("real_pwp1_r8_fp64_cuda_1h_rst", "cuda_dp", "configs/real_pwp1_r8.ini",
     ["real.dir=" + _P8] + _1H + ["suite.restart_at=1800"], f"{_P8}/wrfout_d01_{_D}", 3600, _TP),
]
# PWP1 in FP32 against WRF real*4 (run_PWP1_r4: real*4 real.exe on P4's met_em files): 3 steps, 1 h, 1 h restarted at
# 30 min; each also a cuda_sp_id case
_P4 = f"{WR}/run_PWP1_r4"
_PWP += [
    ("real_pwp1_fp32_cpu", "cpu_sp", "configs/real_pwp1_r8.ini", ["real.dir=" + f"{_P4}/steps"],
     f"{_P4}/steps/wrfout_d01_{_D}", 180, _TP),
    ("real_pwp1_fp32_cpu_1h", "cpu_sp", "configs/real_pwp1_r8.ini", ["real.dir=" + _P4] + _1H,
     f"{_P4}/wrfout_d01_{_D}", 3600, _TP),
    ("real_pwp1_fp32_cpu_1h_rst", "cpu_sp", "configs/real_pwp1_r8.ini",
     ["real.dir=" + _P4] + _1H + ["suite.restart_at=1800"], f"{_P4}/wrfout_d01_{_D}", 3600, _TP),
]
CASES += _PWP
DATA.update({c[0]: 'pwp_data.tar' for c in _PWP})
STATUS += [
    ('PWP1', 'P4 with the 3-D PWP ocean (sf_ocean_physics 2, omdt 1 min, the 30-level warm ocean profile of WRF\'s '
     'examples.namelist)', '1 h'),
    ('PWP2', 'PWP1 with omdt 3 min, 20 ocean levels, isftcflx 1', '1 h'),
    ('PWPV', 'V1 (Bay of Bengal) with the 3-D PWP ocean and isftcflx 1', '1 h'),
]
