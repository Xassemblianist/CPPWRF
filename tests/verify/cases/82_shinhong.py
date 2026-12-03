# SPDX-License-Identifier: GPL-3.0-or-later
"""The Shin-Hong scale-aware PBL (bl_pbl_physics = 11, phys/physics_mmm/bl_shinhong.F90 through
phys/module_bl_shinhong.F) on P4 (sfclayrev, Noah, WSM6, Kain-Fritsch, RRTMG; dx 15 km): SH = the defaults (the SH15
nonlocal heat flux), SHO = shinhong_nonlocal_flux .false. (YSU's counter-gradient form), shinhong_scu_mixing,
shinhong_ke_dissipation and shinhong_tke_diag 1 (not read by WRF 4.8.0), SHR = SH restarted at 30 min against WRF's run
restarted there (run.segment). The references (wrfref, tests/verify/refs/shinhong_refs.txt) are WRF v4.8.0 with one
patch, wrf-model/WRF pull request 2376 (in v4.8.1): the scheme's input TKE from TKE_PBL. Stock WRF 4.8.0 passes an
uninitialised local array there, so its TKE_PBL / EL_PBL depend on the tiling and the heap's contents (every other
output is the same with and without the patch). Real*8 runs from P4's inputs (SH, SHO, SHR), real*4 runs from
run_P4_cpu_sp's (SH, SHO in FP32). Every variable of the wrfout files is compared at tolerance 0.

CASES: see tests/verify/cases/__init__.py."""
from cases.common import WR  # noqa: F401

_D = "2026-10-12_00:00:00"
_T = {"U": 0.0, "V": 0.0, "W": 0.0, "PH": 0.0, "THM": 0.0, "QV": 0.0, "MU": 0.0, "PBLH": 0.0, "UST": 0.0, "HFX": 0.0,
      "TKE_PBL": 0.0, "EL_PBL": 0.0}
_C = "configs/real_sh_r8.ini"
_1H = ["run.run_time=3600", "output.out_interval=10", "output.diag_interval=10"]
_O = ["phys.shinhong_nonlocal_flux=false", "phys.shinhong_scu_mixing=true", "phys.shinhong_ke_dissipation=true"]

CASES = [
    # 3 steps (history every step) and 1 h (history every 10 min)
    ("real_sh_r8_fp64_cpu", "cpu_dp", _C, [], f"{WR}/run_SH_r8/steps/wrfout_d01_{_D}", 180, _T),
    ("real_sh_r8_fp64_cpu_1h", "cpu_dp", _C, ["real.dir=" + f"{WR}/run_SH_r8"] + _1H, f"{WR}/run_SH_r8/wrfout_d01_{_D}",
     3600, _T),
    ("real_sho_r8_fp64_cpu", "cpu_dp", _C, ["real.dir=" + f"{WR}/run_SHO_r8/steps"] + _O,
     f"{WR}/run_SHO_r8/steps/wrfout_d01_{_D}", 180, _T),
    ("real_sho_r8_fp64_cpu_1h", "cpu_dp", _C, ["real.dir=" + f"{WR}/run_SHO_r8"] + _O + _1H,
     f"{WR}/run_SHO_r8/wrfout_d01_{_D}", 3600, _T),
]
# CUDA FP64 twins (tolerance 0) of the CPU cases above
CASES += [(c[0].replace("_fp64_cpu", "_fp64_cuda"), "cuda_dp") + tuple(c[2:]) for c in list(CASES)]
# CPU FP32 against WRF real*4 with the same patch (run_SH_r4 / run_SHO_r4: run_P4_cpu_sp's inputs, the real*4 RRTMG
# tables); each also a cuda_sp_id case (tests/verify/cases/__init__.py)
_FP32 = [
    ("real_sh_fp32_cpu", "cpu_sp", _C, ["real.dir=" + f"{WR}/run_SH_r4/steps"], f"{WR}/run_SH_r4/steps/wrfout_d01_{_D}",
     180, _T),
    ("real_sh_fp32_cpu_1h", "cpu_sp", _C, ["real.dir=" + f"{WR}/run_SH_r4"] + _1H, f"{WR}/run_SH_r4/wrfout_d01_{_D}",
     3600, _T),
    ("real_sho_fp32_cpu", "cpu_sp", _C, ["real.dir=" + f"{WR}/run_SHO_r4/steps"] + _O,
     f"{WR}/run_SHO_r4/steps/wrfout_d01_{_D}", 180, _T),
    ("real_sho_fp32_cpu_1h", "cpu_sp", _C, ["real.dir=" + f"{WR}/run_SHO_r4"] + _O + _1H,
     f"{WR}/run_SHO_r4/wrfout_d01_{_D}", 3600, _T),
]
CASES += _FP32
CASES += [
    # 1 h restarted at 30 min against WRF's run restarted at 30 min (run_SHR_r8: SH's namelist in two parts; its
    # wrfrst files and merged history)
    ("real_shr_r8_fp64_cpu_1h_rst", "cpu_dp", _C, ["real.dir=" + f"{WR}/run_SHR_r8"] + _1H + ["suite.restart_at=1800"],
     f"{WR}/run_SHR_r8/wrfout_d01_{_D}", 3600, _T),
]

STATUS = [
    ('SH', 'P4 with the Shin-Hong scale-aware PBL (bl_pbl_physics 11)', '1 h'),
    ('SHO', 'SH with the YSU-type nonlocal flux, the Scu top-down mixing and the dissipative heating', '1 h'),
    ('SHR', 'SH restarted at 30 min against WRF\'s run restarted at 30 min', '1 h'),
]

DATA = {c[0]: 'shinhong_data.tar' for c in CASES}
