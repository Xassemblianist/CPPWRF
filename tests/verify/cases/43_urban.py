# SPDX-License-Identifier: GPL-3.0-or-later
"""Single-layer urban canopy model
(sf_urban_physics = 1 with Noah, phys/module_sf_urban.F): U4 = P4 (WSM6, Kain-Fritsch, RRTMG, YSU, Noah) with the
UCM on URBPARM.TBL, U4L = U4 with use_wudapt_lcz = 1 (URBPARM_LCZ.TBL), each against its WRF v4.8.0 real*8 run
(wrfref workflow of Xassemblianist/cppwrf-data, tag b14-urban: run_P4_r8's inputs with the wrfinput attribute
SF_URBAN_PHYSICS = 1 and WRF 4.8.0's URBPARM tables, directory base_U4; U4 also writes wrfrst at 30 min). U4R = U4
restarted at 30 min from its wrfrst files, against WRF's run of U4 restarted there (wrfref tag ucmrst, run.segment=1800:
WRF's restart sets QC_URB2D to 0.01 and SH / LH / G / RN_URB2D to 0, so the uninterrupted run is not its reference),
in FP64 and FP32; U4 resumed from CPPWRF's own restart file at 30 min continues the uninterrupted run.

CASES: see tests/verify/cases/__init__.py."""
from cases.common import WR  # noqa: F401

_D = "2026-10-12_00:00:00"
_T = {"U": 0.0, "V": 0.0, "W": 0.0, "PH": 0.0, "THM": 0.0, "QV": 0.0, "MU": 0.0, "QCLOUD": 0.0, "QRAIN": 0.0,
      "TSK": 0.0, "HFX": 0.0, "LH": 0.0, "T2": 0.0, "U10": 0.0, "RAINNC": 0.0}
_1H = ["run.run_time=3600", "output.out_interval=10", "output.diag_interval=10"]

CASES = []
for _n, _s in (("U4", "p4u"), ("U4L", "p4ul")):
    _cfg, _run = f"configs/real_{_s}_r8.ini", f"{WR}/run_{_n}_r8"
    CASES += [
        # 3 steps (history every step) and 1 h
        (f"real_{_s}_r8_fp64_cpu", "cpu_dp", _cfg, [], f"{_run}/steps/wrfout_d01_{_D}", 180, _T),
        (f"real_{_s}_r8_fp64_cpu_1h", "cpu_dp", _cfg, ["real.dir=" + _run] + _1H,
         f"{_run}/wrfout_d01_{_D}", 3600, _T),
    ]
CASES += [
    # CUDA FP64 (exact) and FP32 (about 3x the G4 measurement: U 6.2e-4 W 1.6e-2 THM 8.3e-6 QV 5.2e-4)
    ("real_p4u_r8_fp64_cuda_1h", "cuda_dp", "configs/real_p4u_r8.ini", [f"real.dir={WR}/run_U4_r8"] + _1H,
     f"{WR}/run_U4_r8/wrfout_d01_{_D}", 3600, {"U": 0.0, "W": 0.0, "THM": 0.0, "QV": 0.0, "TSK": 0.0}),
    ("real_p4u_fp32_1h", "cuda", "configs/real_p4u_r8.ini", [f"real.dir={WR}/run_U4_r8"] + _1H,
     f"{WR}/run_U4_r8/wrfout_d01_{_D}", 3600, {"U": 1.9e-3, "W": 5.1e-2, "THM": 2.6e-5, "QV": 1.6e-3}),
]
# CUDA FP64 twins (tolerance 0) of U4L's CPU cases: the same configuration, reference and variables, kind cuda_dp
CASES += [(c[0].replace("_fp64_cpu", "_fp64_cuda"), "cuda_dp") + tuple(c[2:]) for c in list(CASES)
          if c[1] == "cpu_dp" and c[0].startswith("real_p4ul_")]

STATUS = [
    ('U4', 'P4 with the single-layer urban canopy model (sf_urban_physics 1, URBPARM.TBL)', '1 h'),
    ('U4L', 'U4 with use_wudapt_lcz 1 (URBPARM_LCZ.TBL)', '1 h'),
]

DATA = {c[0]: 'suite_data.tar,port_b14_data.tar' for c in CASES}

# U4 in FP32 against WRF real*4 (wrfref flavor r4, tag v17fp32lu; data v17fp32lu_data.tar: run_U4_r4 from
# run_P4_cpu_sp's real*4 inputs with the wrfinput attribute SF_URBAN_PHYSICS = 1 and WRF 4.8.0's URBPARM.TBL,
# base_U4R4): 3 steps (history every step) and 1 h; each also a cuda_sp_id case
_R4 = f"{WR}/run_U4_r4"
_FP32 = [
    ("real_p4u_fp32_cpu", "cpu_sp", "configs/real_p4u_r8.ini", ["real.dir=" + f"{_R4}/steps"],
     f"{_R4}/steps/wrfout_d01_{_D}", 180, _T),
    ("real_p4u_fp32_cpu_1h", "cpu_sp", "configs/real_p4u_r8.ini", ["real.dir=" + _R4] + _1H,
     f"{_R4}/wrfout_d01_{_D}", 3600, _T),
]
CASES += _FP32
DATA.update({c[0]: 'v17fp32lu_data.tar' for c in _FP32})

# U4R: U4 restarted at 30 min from its own wrfrst files (wrfrst at 30 min against WRF's), against WRF 4.8.0 run in two
# parts, the second resumed from the first's wrfrst files at 30 min (wrfref tag ucmrst-20261202T1459Z, flavors r8 /
# r4, tools/gcp/wrf_ref_run.py run.segment=1800 on run_U4_r8 / run_U4_r4; data ucmrst_data.tar): phy_init's
# urban_var_init with restart = .true. resets QC_URB2D (0.01) and SH / LH / G / RN_URB2D (0), so WRF's resumed run
# differs from its uninterrupted one (from the first frame after 30 min). FP32: also a cuda_sp_id case.
# wrfrst FLXHUMVG_URB and FLXHUMT_URB are not compared (suite.rst_waive): WRF writes FLXHUMVG = ELEVG/RHO/EL/100 and
# FLXHUMT = ELET*(1/697.7/60.)/RHO/EL/100 with ELEVG and ELET set only in the urban-tree branch (TREEOPTION 1,
# module_sf_urban.F:1968 / 2028, 2302 / 2304), uninitialised locals otherwise (WRF real*4's uninterrupted U4 and its
# segmented rerun differ in FLXHUMVG_URB at the urban points and in no other wrfrst variable; WRF r8's FLXHUMT_URB is
# denormal garbage there, ~1.8e-316, where CPPWRF writes 0); neither is read in the default branch
_RST = [
    ("real_p4ur_r8_fp64_cpu_1h", "cpu_dp", "configs/real_p4u_r8.ini",
     [f"real.dir={WR}/run_U4R_r8"] + _1H + ["suite.restart_at=1800", "suite.rst_waive=FLXHUMVG_URB,FLXHUMT_URB"], f"{WR}/run_U4R_r8/wrfout_d01_{_D}", 3600, _T),
    ("real_p4ur_fp32_cpu_1h", "cpu_sp", "configs/real_p4u_r8.ini",
     [f"real.dir={WR}/run_U4R_r4"] + _1H + ["suite.restart_at=1800", "suite.rst_waive=FLXHUMVG_URB,FLXHUMT_URB"], f"{WR}/run_U4R_r4/wrfout_d01_{_D}", 3600, _T),
]
# U4 resumed at 30 min from CPPWRF's own restart file (the UCM state carried, no reset): the uninterrupted WRF run
_NRST = [
    ("real_p4u_r8_fp64_cpu_1h_nrst", "cpu_dp", "configs/real_p4u_r8.ini",
     [f"real.dir={WR}/run_U4_r8"] + _1H + ["suite.restart_at=1800", "suite.native_restart"],
     f"{WR}/run_U4_r8/wrfout_d01_{_D}", 3600, _T),
    ("real_p4u_fp32_cpu_1h_nrst", "cpu_sp", "configs/real_p4u_r8.ini",
     [f"real.dir={_R4}"] + _1H + ["suite.restart_at=1800", "suite.native_restart"], f"{_R4}/wrfout_d01_{_D}", 3600, _T),
]
# CUDA FP64 twins (tolerance 0)
_RST_GPU = [(c[0].replace("_fp64_cpu", "_fp64_cuda"), "cuda_dp") + tuple(c[2:]) for c in _RST + _NRST
            if c[1] == "cpu_dp"]
CASES += _RST + _NRST + _RST_GPU
DATA.update({c[0]: 'ucmrst_data.tar' for c in _RST + _RST_GPU if "_nrst" not in c[0]})
DATA.update({c[0]: 'suite_data.tar,port_b14_data.tar' for c in _NRST + _RST_GPU if "_nrst" in c[0] and "_r8_" in c[0]})
DATA.update({c[0]: 'v17fp32lu_data.tar' for c in _NRST if c[1] == "cpu_sp"})
STATUS += [
    ('U4R', 'U4 restarted at 30 min from its wrfrst files (WRF restarted there); U4 also resumed from CPPWRF\'s own '
     'restart file', '1 h'),
]

# BP4: P4 with the multi-layer urban canopy model BEP (sf_urban_physics = 2 with Noah and YSU, module_sf_bep.F) against
# WRF v4.8.0 real*8 and real*4 (wrfref tag bep-20261202T2251Z: run_U4_r8's / run_U4_r4's inputs with the wrfinput
# attribute SF_URBAN_PHYSICS = 2, base_BP4 / base_BP4R4; data bep_data.tar): 3 steps (history every step) and 1 h,
# FP64 (cpu_dp and its cuda_dp twin) and FP32 (cpu_sp, each also a cuda_sp_id case). Restarts with BEP are not ported.
_BP = []
for _k, _kind, _w in (("r8_fp64_cpu", "cpu_dp", "r8"), ("r8_fp64_cuda", "cuda_dp", "r8"), ("fp32_cpu", "cpu_sp", "r4")):
    _run = f"{WR}/run_BP4_{_w}"
    _BP += [
        (f"real_bp4_{_k}", _kind, "configs/real_bp4_r8.ini", ["real.dir=" + f"{_run}/steps"],
         f"{_run}/steps/wrfout_d01_{_D}", 180, _T),
        (f"real_bp4_{_k}_1h", _kind, "configs/real_bp4_r8.ini", ["real.dir=" + _run] + _1H, f"{_run}/wrfout_d01_{_D}",
         3600, _T),
    ]
CASES += _BP
DATA.update({c[0]: 'bep_data.tar' for c in _BP})
STATUS += [('BP4', 'P4 with the multi-layer urban canopy model BEP (sf_urban_physics 2, URBPARM.TBL)', '1 h')]

# BM4: P4 with the multi-layer urban canopy model and the building energy model BEP+BEM (sf_urban_physics = 3 with
# Noah and YSU, module_sf_bep_bem.F, module_sf_bem.F) against WRF v4.8.0 real*8 and real*4 (wrfref tag
# bep-20261202T2251Z: run_U4_r8's / run_U4_r4's inputs with the wrfinput attribute SF_URBAN_PHYSICS = 3, base_BM4 /
# base_BM4R4; data bem_data.tar): 3 steps (history every step) and 1 h, FP64 (cpu_dp and its cuda_dp twin) and FP32
# (cpu_sp, each also a cuda_sp_id case).
_BM = []
for _k, _kind, _w in (("r8_fp64_cpu", "cpu_dp", "r8"), ("r8_fp64_cuda", "cuda_dp", "r8"), ("fp32_cpu", "cpu_sp", "r4")):
    _run = f"{WR}/run_BM4_{_w}"
    _BM += [
        (f"real_bm4_{_k}", _kind, "configs/real_bm4_r8.ini", ["real.dir=" + f"{_run}/steps"],
         f"{_run}/steps/wrfout_d01_{_D}", 180, _T),
        (f"real_bm4_{_k}_1h", _kind, "configs/real_bm4_r8.ini", ["real.dir=" + _run] + _1H, f"{_run}/wrfout_d01_{_D}",
         3600, _T),
    ]
CASES += _BM
DATA.update({c[0]: 'bem_data.tar' for c in _BM})
STATUS += [('BM4', 'P4 with BEP+BEM (sf_urban_physics 3, URBPARM.TBL)', '1 h')]

# BPL4: BP4 with the BouLac PBL (bl_pbl_physics = 8: BOULAC's flag_bep terms) against WRF v4.8.0 real*8 (wrfref tag
# bep-20261202T2251Z: base_BP4 with physics.bl_pbl_physics = 8; data bem_data.tar): 3 steps and 1 h, cpu_dp and its
# cuda_dp twin
_TB = dict(_T, PBLH=0.0, UST=0.0, TKE_PBL=0.0, EL_PBL=0.0)
_BPL = []
for _k, _kind in (("r8_fp64_cpu", "cpu_dp"), ("r8_fp64_cuda", "cuda_dp")):
    _run = f"{WR}/run_BPL4_r8"
    _BPL += [
        (f"real_bpl4_{_k}", _kind, "configs/real_bpl4_r8.ini", ["real.dir=" + f"{_run}/steps"],
         f"{_run}/steps/wrfout_d01_{_D}", 180, _TB),
        (f"real_bpl4_{_k}_1h", _kind, "configs/real_bpl4_r8.ini", ["real.dir=" + _run] + _1H,
         f"{_run}/wrfout_d01_{_D}", 3600, _TB),
    ]
CASES += _BPL
DATA.update({c[0]: 'bem_data.tar' for c in _BPL})
STATUS += [('BPL4', 'BP4 with the BouLac PBL (bl_pbl_physics 8)', '1 h')]

# BP4R / BM4R: BP4 / BM4 restarted at 30 min from their own wrfrst files (wrfrst at 30 min against WRF's: BEP's and
# BEP+BEM's state TRB_URB4D ... LFG_URB3D, TSK_RURAL, the green-roof state urban_var_init left), against WRF 4.8.0 run
# in two parts, the second resumed from the first's wrfrst files at 30 min (wrfref tag bep-20261202T2251Z, run.segment
# 1800 on base_BP4 / base_BP4R4 / base_BM4; data bem_data.tar); BP4 and BM4 resumed from CPPWRF's own restart file
# against the uninterrupted runs. FP32: also cuda_sp_id cases; CUDA FP64 twins of the r8 cases.
_BRST = [
    ("real_bp4r_r8_fp64_cpu_1h", "cpu_dp", "configs/real_bp4_r8.ini",
     [f"real.dir={WR}/run_BP4R_r8"] + _1H + ["suite.restart_at=1800"], f"{WR}/run_BP4R_r8/wrfout_d01_{_D}", 3600, _T),
    ("real_bp4r_fp32_cpu_1h", "cpu_sp", "configs/real_bp4_r8.ini",
     [f"real.dir={WR}/run_BP4R_r4"] + _1H + ["suite.restart_at=1800"], f"{WR}/run_BP4R_r4/wrfout_d01_{_D}", 3600, _T),
    ("real_bm4r_r8_fp64_cpu_1h", "cpu_dp", "configs/real_bm4_r8.ini",
     [f"real.dir={WR}/run_BM4R_r8"] + _1H + ["suite.restart_at=1800"], f"{WR}/run_BM4R_r8/wrfout_d01_{_D}", 3600, _T),
]
_BNRST = [
    (f"real_{_n}_{_k}_1h_nrst", _kind, f"configs/real_{_n}_r8.ini",
     [f"real.dir={WR}/run_{_n.upper()}_{_w}"] + _1H + ["suite.restart_at=1800", "suite.native_restart"],
     f"{WR}/run_{_n.upper()}_{_w}/wrfout_d01_{_D}", 3600, _T)
    for _n in ("bp4", "bm4") for _k, _kind, _w in (("r8_fp64_cpu", "cpu_dp", "r8"), ("fp32_cpu", "cpu_sp", "r4"))
]
_BRST_GPU = [(c[0].replace("_fp64_cpu", "_fp64_cuda"), "cuda_dp") + tuple(c[2:]) for c in _BRST + _BNRST
             if c[1] == "cpu_dp"]
CASES += _BRST + _BNRST + _BRST_GPU
DATA.update({c[0]: 'bem_data.tar' for c in _BRST + _BNRST + _BRST_GPU})
DATA.update({c[0]: 'bep_data.tar' for c in _BNRST + _BRST_GPU if c[0].startswith("real_bp4_")})
STATUS += [('BP4R / BM4R', 'BP4 / BM4 restarted at 30 min from their wrfrst files (WRF restarted there); BP4 and BM4 '
            'also resumed from CPPWRF\'s own restart file', '1 h')]
