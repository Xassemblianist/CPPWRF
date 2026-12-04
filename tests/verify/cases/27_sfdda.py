# SPDX-License-Identifier: GPL-3.0-or-later
"""Surface analysis nudging, grid_sfdda = 1 with grid_fdda = 1 (sfddagd in phys/module_fdda_psufddagd.F): SF1 ... SF9
on the P4 / P9 physics and SFN on the N3 nest, each against its WRF v4.8.0 run with the surface analyses wrfsfdda_d0N
of tools/fdda/make_wrfsfdda.py (auxinput9, every 30 min; tests/verify/refs/sfdda_refs.txt, sfdda_prep.sh).

CASES: see tests/verify/cases/__init__.py."""
from cases.common import WR  # noqa: F401

_D = "2026-10-12_00:00:00"
_T = {"U": 0.0, "V": 0.0, "W": 0.0, "PH": 0.0, "THM": 0.0, "QV": 0.0, "MU": 0.0, "HFX_FDDA": 0.0}
_TN = {f"{d}.{x}": 0.0 for d in ("d01", "d02") for x in ("U", "W", "THM", "QV", "HFX_FDDA")}
_1H = ["run.run_time=3600", "output.out_interval=10", "output.diag_interval=10"]
_100M = ["run.run_time=6000", "output.out_interval=10", "output.diag_interval=10"]
# SF1's surface nudging options (configs/real_sf1_r8.ini) for the configurations of the grid nudging cases
_SF = ["fdda.grid_sfdda=1", "fdda.sgfdda_interval_m=30", "fdda.sgfdda_end_h=6", "fdda.guv_sfc=0.0005",
       "fdda.gt_sfc=0.0005", "fdda.gq_sfc=0.0005", "fdda.rinblw=250"]
# SF2: the surface nudging ends at 1 h with a 30-min rampdown toward the old analyses only (if_ramping 1, dtramp_min
# 30); the upper-air nudging goes on to 6 h
_SF2 = ["fdda.sgfdda_end_h=1", "fdda.if_ramping=1", "fdda.dtramp_min=30"]
# SF3: no upper-air nudging, the lowest layers' weights, fgdt 2, both nudgings ending at 1 h with dtramp_min -30
_SF3 = ["fdda.guv=0", "fdda.gt=0", "fdda.gq=0", "fdda.if_zfac_uv=1", "fdda.k_zfac_uv=1", "fdda.if_zfac_t=1",
        "fdda.k_zfac_t=2", "fdda.if_zfac_q=1", "fdda.k_zfac_q=0", "fdda.fgdt=2", "fdda.gfdda_end_h=1",
        "fdda.sgfdda_end_h=1", "fdda.if_ramping=1", "fdda.dtramp_min=-30"]
_C = "configs/real_sf1_r8.ini"

CASES = [
    # SF1: 3 steps (history every step), 1 h, and 1 h restarted at 30 min (a read of the 30-min analyses at the
    # restart time; its wrfrst, with the surface analyses and AUXINPUT9_ALARM, identical to WRF's) against WRF's run
    # resumed at 30 min (run_SF1S_r8: wrf_ref_run.py run.segment 1800): fddagd's curr_mins2 counts from the resumed
    # run's start, so its 3-D analysis weights (interval 360 min) are not those of the uninterrupted run
    ("real_sf1_r8_fp64_cpu", "cpu_dp", _C, [], f"{WR}/run_SF1_r8/steps/wrfout_d01_{_D}", 180, _T),
    ("real_sf1_r8_fp64_cpu_1h", "cpu_dp", _C, ["real.dir=" + f"{WR}/run_SF1_r8"] + _1H,
     f"{WR}/run_SF1_r8/wrfout_d01_{_D}", 3600, _T),
    ("real_sf1_r8_fp64_cpu_1h_rst", "cpu_dp", _C, ["real.dir=" + f"{WR}/run_SF1S_r8"] + _1H + ["suite.restart_at=1800"],
     f"{WR}/run_SF1S_r8/wrfout_d01_{_D}", 3600, _T),
    # SF2 / SF3: 100 min (the rampdown, the end of the nudging)
    ("real_sf2_r8_fp64_cpu_100m", "cpu_dp", _C, ["real.dir=" + f"{WR}/run_SF2_r8"] + _SF2 + _100M,
     f"{WR}/run_SF2_r8/wrfout_d01_{_D}", 6000, _T),
    ("real_sf3_r8_fp64_cpu_100m", "cpu_dp", _C, ["real.dir=" + f"{WR}/run_SF3_r8"] + _SF3 + _100M,
     f"{WR}/run_SF3_r8/wrfout_d01_{_D}", 6000, _T),
    # SF9 = FD9 (MYJ surface layer: fddagd_driver's REGIME from PBLH, the wind scaling's free convection regime) with
    # SF1's surface nudging
    ("real_sf9_r8_fp64_cpu", "cpu_dp", "configs/real_fd9_r8.ini", ["real.dir=" + f"{WR}/run_SF9_r8/steps"] + _SF,
     f"{WR}/run_SF9_r8/steps/wrfout_d01_{_D}", 180, _T),
    ("real_sf9_r8_fp64_cpu_1h", "cpu_dp", "configs/real_fd9_r8.ini", ["real.dir=" + f"{WR}/run_SF9_r8"] + _SF + _1H,
     f"{WR}/run_SF9_r8/wrfout_d01_{_D}", 3600, _T),
    # SFN = FDN (N3 with grid nudging on both domains) with surface nudging on both (d02: guv_sfc 8e-4, wrfsfdda_d02)
    ("real_sfn_r8_fp64_cpu", "cpu_dp", "configs/real_fdn_r8.ini",
     ["real.dir=" + f"{WR}/run_SFN_r8/steps", "phys.table_dir=" + f"{WR}/run_SFN_r8/steps"] + _SF +
     ["d02.fdda_guv_sfc=0.0008"],
     {d: f"{WR}/run_SFN_r8/steps/wrfout_{d}_{_D}" for d in ("d01", "d02")}, 180, _TN),
    ("real_sfn_r8_fp64_cpu_1h", "cpu_dp", "configs/real_fdn_r8.ini",
     ["real.dir=" + f"{WR}/run_SFN_r8", "phys.table_dir=" + f"{WR}/run_SFN_r8", "run.run_time=3600",
      "output.out_interval=10", "output.diag_interval=10", "d02.out_interval=30", "d02.diag_interval=30"] + _SF +
     ["d02.fdda_guv_sfc=0.0008"],
     {d: f"{WR}/run_SFN_r8/wrfout_{d}_{_D}" for d in ("d01", "d02")}, 3600, _TN),
]
# CUDA FP64 twins (tolerance 0) of the CPU cases that are not restarted: the same configuration, overrides, reference
# and variables, kind cuda_dp
CASES += [(c[0].replace("_fp64_cpu", "_fp64_cuda"), "cuda_dp") + tuple(c[2:]) for c in list(CASES)
          if c[1] == "cpu_dp" and not c[0].endswith("_rst")]
# FP32: SF1 against WRF v4.8.0 real*4 on WRF r4 real.exe's inputs (run_SF1_r4; wrf_suite.py runs every cpu_sp case on
# the GPU as cuda_sp_id too)
_SF1R4 = f"{WR}/run_SF1_r4"
CASES += [
    ("real_sf1_r4_fp32_cpu", "cpu_sp", f"dropin:{_SF1R4}/steps", [], f"{_SF1R4}/steps/wrfout_d01_{_D}", 180, _T),
    ("real_sf1_r4_fp32_cpu_1h", "cpu_sp", f"dropin:{_SF1R4}", [], f"{_SF1R4}/wrfout_d01_{_D}", 3600, _T),
]
# the ini case of the same physics and domain (tools/verified_combos.py: the drop-in's row in data/verified_combos.txt)
DROPIN_LIKE = {"real_sf1_r4_fp32_cpu": "real_sf1_r8_fp64_cpu", "real_sf1_r4_fp32_cpu_1h": "real_sf1_r8_fp64_cpu"}

# the rows of docs/STATUS.md's table of the CPU FP64 cases (wrf_suite.py --status-table): case, configuration,
# duration
STATUS = [
    ('SF1', 'FD1 with surface analysis nudging (grid_sfdda 1, wrfsfdda every 30 min; restarted at 30 min against '
     'WRF\'s resumed run)', '1 h'),
    ('SF2', 'SF1 ending at 1 h with if_ramping 1, dtramp_min 30 (the upper-air nudging on)', '100 min'),
    ('SF3', 'SF1 without upper-air nudging, if_zfac_*, fgdt 2, both ending at 1 h (dtramp_min -30)', '100 min'),
    ('SF9', 'FD9 (MYJ surface layer, REGIME from PBLH) with surface analysis nudging', '1 h'),
    ('SFN', 'FDN (N3) with surface analysis nudging on both domains (wrfsfdda_d02)', '1 h'),
]

# the data tars (tests/verify/vm_data.txt) each case reads, in that file's order (tests/verify/case_data.py
# derives them from the tars' file lists; tools/colab/colab_suite.sh --cases fetches only these)
DATA = {c[0]: 'sfdda2_data.tar' if c[0] == 'real_sf1_r8_fp64_cpu_1h_rst' else 'sfdda_data.tar' for c in CASES}
