# SPDX-License-Identifier: GPL-3.0-or-later
"""nwp_diagnostics and the pressure- / height-level diagnostics beyond one patch of one domain (wrfref workflow of
Xassemblianist/cppwrf-data, tag diagn; data diagn_data.tar):
- History every 20 min in the nwp_diagnostics references (WRF adds history_interval = 10 and
  history_interval_s = 600; the maxima reset every 10 min).
- NWPT = P6 (Thompson) with nwp_diagnostics = 1: calc_refl10cm of the lowest level between the history steps
  (ke_diag = kms) for REFD_MAX, the hail diameter from Thompson's graupel intercept; WRF r8d8 run_NWPT_r8d8 from
  run_P6_r8's inputs, wrfrst at 30 min (NWPTR: restarted there).
- PLZ = P4 with p_lev_diags = 1 (7 levels, hydrostatic pressure) and z_lev_diags = 1 (4 heights above the ground,
  2 above sea level, z_lev_missing -777), both every 10 min, one frame per file; WRF r8 run_PLZ_r8 from run_P4_r8's
  inputs, wrfrst at 30 min (PLZR: restarted there; the auxhist22 / auxhist23 files of the resumed run after it).
- DGN3 = N3 (two-way nest) with nwp_diagnostics = 1 and PLZ's p_lev_diags on both domains (the parent's pld at the
  end of its solve, before the nest's feedback); WRF r8d8 run_DGN3P_r8d8 from run_N3h_r8's inputs (wrfref tag diagn2;
  data diagn2_data.tar). DGN3Z = DGN3 with PLZ's z_lev_diags too (run_DGN3_r8d8, diagn_data.tar). A nest's t = 0
  frame holds start_em's pld / zld of the state before the first med_nest_force's couple / uncouple round trip.
- FP32 against WRF real*4: NWP1 (P4, WSM6; radar_init's wgamma and refl10cm_wsm6's final log10 in real*4's 4-lane
  loops) and PLZ from run_P4_cpu_sp's real*4 inputs with the real*4 build's RRTMG tables (base_DGNSP): run_NWP1_r4,
  run_PLZ_r4. Each also runs as a cuda_sp_id case.
Tiled NWP1 / NWPT: tests/verify/cases/85_tiles.py (the level diagnostics refuse decomposed runs).

CASES: see tests/verify/cases/__init__.py."""
from cases.common import WR  # noqa: F401

_D = "2026-10-12_00:00:00"
_NWP = ("WSPD10MAX", "UP_HELI_MAX", "W_UP_MAX", "W_DN_MAX", "W_MEAN", "GRPL_MAX", "REFD_MAX", "HAIL_MAXK1", "HAIL_MAX2D")
_TT = {v: 0.0 for v in ("U", "W", "THM", "QV", "QGRAUP", "QNRAIN", "REFL_10CM") + _NWP}
_TW = {v: 0.0 for v in ("U", "W", "THM", "QV", "QGRAUP", "REFL_10CM") + _NWP}
_TP = {"U": 0.0, "W": 0.0, "THM": 0.0, "QV": 0.0}
_TN = {f"{d}.{x}": 0.0 for d in ("d01", "d02") for x in ("U", "W", "THM", "QV", "QGRAUP", "REFL_10CM") + _NWP}
_NT, _PZ, _DN, _DZ = f"{WR}/run_NWPT_r8d8", f"{WR}/run_PLZ_r8", f"{WR}/run_DGN3P_r8d8", f"{WR}/run_DGN3_r8d8"
_N4, _P4 = f"{WR}/run_NWP1_r4", f"{WR}/run_PLZ_r4"
_PLZ = ["diags.p_lev_diags=1", "diags.press_levels=100000,92500,85000,70000,50000,30000,20000", "diags.z_lev_diags=1",
        "diags.z_levels=-2,-10,-100,-500,1500,3000", "diags.z_lev_missing=-777", "output.auxhist23=true",
        "output.auxhist23_interval=10", "output.auxhist22=true", "output.auxhist22_interval=10"]
_1H = ["run.run_time=3600", "output.out_interval=10", "output.diag_interval=10"]
_N3 = ["real.dir=" + _DN, "phys.table_dir=" + _DN, "phys.nwp_diagnostics=1", "phys.nwp_history_interval=10",
       "phys.do_radar_ref=1", "output.format=both", "output.out_interval=20", "output.diag_interval=10",
       "d02.out_interval=60", "d02.diag_interval=30"] + _PLZ[:2] + _PLZ[5:7]

CASES = [
    ("real_nwpt_r8_fp64_cpu_1h", "cpu_dp", "configs/real_nwpt_r8.ini", [], f"{_NT}/wrfout_d01_{_D}", 3600, _TT),
    ("real_nwptr_r8_fp64_cpu_1h", "cpu_dp", "configs/real_nwpt_r8.ini", ["suite.restart_at=1800"],
     f"{_NT}/wrfout_d01_{_D}", 3600, _TT),
    ("real_plz_r8_fp64_cpu_1h", "cpu_dp", "configs/real_p4_r8.ini", _1H + ["real.dir=" + _PZ] + _PLZ,
     f"{_PZ}/wrfout_d01_{_D}", 3600, _TP),
    ("real_plzr_r8_fp64_cpu_1h", "cpu_dp", "configs/real_p4_r8.ini",
     _1H + ["real.dir=" + _PZ] + _PLZ + ["suite.restart_at=1800"], f"{_PZ}/wrfout_d01_{_D}", 3600, _TP),
    ("real_dgn3_r8_fp64_cpu_1h", "cpu_dp", "configs/real_n3.ini", _N3,
     {d: f"{_DN}/wrfout_{d}_{_D}" for d in ("d01", "d02")}, 3600, _TN),
    ("real_dgn3z_r8_fp64_cpu_1h", "cpu_dp", "configs/real_n3.ini",
     [x.replace(_DN, _DZ) for x in _N3] + _PLZ[2:5] + _PLZ[7:],
     {d: f"{_DZ}/wrfout_{d}_{_D}" for d in ("d01", "d02")}, 3600, _TN),
]
# CUDA FP64 twins (tolerance 0) of the CPU FP64 cases: the same configuration, reference and variables
CASES += [(c[0].replace("_fp64_cpu", "_fp64_cuda"), "cuda_dp") + tuple(c[2:]) for c in list(CASES)]
# CPU FP32 against WRF real*4, bit for bit (each also a cuda_sp_id case on the GPU)
CASES += [
    ("real_nwp1_fp32_cpu_1h", "cpu_sp", "configs/real_nwp1_r8.ini", ["real.dir=" + _N4, "output.out_interval=20",
                                                                 "output.diag_interval=20"],
     f"{_N4}/wrfout_d01_{_D}", 3600, _TW),
    ("real_plz_fp32_cpu_1h", "cpu_sp", "configs/real_p4_r8.ini", _1H + ["real.dir=" + _P4] + _PLZ,
     f"{_P4}/wrfout_d01_{_D}", 3600, _TP),
]

# the rows of docs/STATUS.md's table of the CPU FP64 cases (wrf_suite.py --status-table): case, configuration,
# duration
STATUS = [
    ('NWPT', 'P6 (Thompson) with nwp_diagnostics = 1 (calc_refl10cm of the lowest level between the history steps, '
     "the hail diameter from Thompson's graupel intercept); restarted at 30 min (NWPTR)", '1 h'),
    ('PLZ', 'P4 with p_lev_diags = 1 and z_lev_diags = 1 every 10 min (the auxhist23 / auxhist22 files); restarted at '
     '30 min (PLZR)', '1 h'),
    ('DGN3 / DGN3Z', 'N3 with nwp_diagnostics = 1 and p_lev_diags = 1 on both domains / also z_lev_diags', '1 h'),
]

# the data tars (tests/verify/vm_data.txt) each case reads
DATA = {c[0]: 'diagn2_data.tar' if c[0].startswith('real_dgn3_') else 'diagn_data.tar' for c in CASES}
