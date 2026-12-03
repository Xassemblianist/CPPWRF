# SPDX-License-Identifier: GPL-3.0-or-later
"""The NOAA/GSL orographic drag (gwd_opt = 3, phys/module_bl_gwdo_gsl.F: large-scale gravity wave drag and flow
blocking, small-scale gravity wave drag of the stable boundary layer, topographic form drag) on P2 (sfclayrev, Noah,
YSU, Kain-Fritsch; dx 15 km, every part untapered): GS = gwd_diags 1 (the drag's parts DTAUX3D_LS ... DVSFCG_FD in the
history and restart files), GS0 = gwd_diags 0, GSR = GS restarted at 30 min against WRF's run restarted there
(run.segment), GS FP32 against WRF real*4. G2's wrfinput with synthetic GSL statistics (WPS's low-resolution data has
no orogwd3 fields; tests/verify/refs/gslgwd_prep.sh, gslgwd_refs.txt).

CASES: see tests/verify/cases/__init__.py."""
from cases.common import WR  # noqa: F401

_D = "2026-10-12_00:00:00"
_T = {"U": 0.0, "V": 0.0, "W": 0.0, "PH": 0.0, "THM": 0.0, "QV": 0.0, "MU": 0.0, "PBLH": 0.0, "UST": 0.0}
_C = "configs/real_gs_r8.ini"

CASES = [
    # 3 steps (history every step) and 3 h (history every 30 min)
    ("real_gs_r8_fp64_cpu", "cpu_dp", _C, [], f"{WR}/run_GS_r8/steps/wrfout_d01_{_D}", 180, _T),
    ("real_gs_r8_fp64_cpu_3h", "cpu_dp", _C,
     ["real.dir=" + f"{WR}/run_GS_r8", "run.run_time=10800", "output.out_interval=30", "output.diag_interval=30"],
     f"{WR}/run_GS_r8/wrfout_d01_{_D}", 10800, _T),
    # gwd_diags = 0: 3 steps, 10 min (history every 5 min)
    ("real_gs0_r8_fp64_cpu", "cpu_dp", _C, ["real.dir=" + f"{WR}/run_GS0_r8/steps", "dyn.gwd_diags=0"],
     f"{WR}/run_GS0_r8/steps/wrfout_d01_{_D}", 180, _T),
    ("real_gs0_r8_fp64_cpu_10m", "cpu_dp", _C,
     ["real.dir=" + f"{WR}/run_GS0_r8", "dyn.gwd_diags=0", "run.run_time=600", "output.out_interval=5",
      "output.diag_interval=5"],
     f"{WR}/run_GS0_r8/wrfout_d01_{_D}", 600, _T),
]
# CUDA FP64 twins (tolerance 0) of the CPU cases above
CASES += [(c[0].replace("_fp64_cpu", "_fp64_cuda"), "cuda_dp") + tuple(c[2:]) for c in list(CASES)]
CASES += [
    # 1 h restarted at 30 min against WRF's run restarted at 30 min (run_GSR_r8: GS's namelist in two parts; its
    # wrfrst files and merged history)
    ("real_gsr_r8_fp64_cpu_1h_rst", "cpu_dp", _C,
     ["real.dir=" + f"{WR}/run_GSR_r8", "run.run_time=3600", "output.out_interval=10", "output.diag_interval=10",
      "suite.restart_at=1800"],
     f"{WR}/run_GSR_r8/wrfout_d01_{_D}", 3600, _T),
    # CPU FP32 against WRF real*4, bit for bit (each also a cuda_sp_id case)
    ("real_gs_fp32_cpu", "cpu_sp", _C, ["real.dir=" + f"{WR}/run_GS_r4/steps"],
     f"{WR}/run_GS_r4/steps/wrfout_d01_{_D}", 180, _T),
    ("real_gs_fp32_cpu_1h", "cpu_sp", _C,
     ["real.dir=" + f"{WR}/run_GS_r4", "run.run_time=3600", "output.out_interval=10", "output.diag_interval=10"],
     f"{WR}/run_GS_r4/wrfout_d01_{_D}", 3600, _T),
]

STATUS = [
    ('GS', 'P2 with the NOAA/GSL drag (gwd_opt 3, gwd_diags 1; synthetic GSL statistics)', '3 h'),
    ('GS0', 'GS with gwd_diags 0', '10 min'),
    ('GSR', 'GS restarted at 30 min against WRF\'s run restarted at 30 min', '1 h'),
]

DATA = {c[0]: 'gslgwd_data.tar' for c in CASES}
