# SPDX-License-Identifier: GPL-3.0-or-later
"""The week-long P4 run (slow: wrf_suite.py --slow; tools/longrun/README.md).

CASES: see tests/verify/cases/__init__.py."""
from cases.common import WR  # noqa: F401

# P4 (configs/real_p4_r8.ini: radt 1 as the 24 h / 72 h long runs of 65_long.py) for 7 days from 2026-10-12 00 UTC,
# inputs from real.exe on the GFS 2026101200 forecast f000-f168 through WPS (wrfbdy every 6 h; met_em f000-f072
# identical to the long runs'), history every 3 h (57 frames), CPPWRF restarted at day 4 from its own wrfrst files;
# every frame of both legs and the wrfrst files at day 4 equal WRF's run at tolerance 0. The WRF references
# (run_LR7_r8: real*8, run_LR7_r4: default real*4) come from wrf.exe in 12 h parts resumed from WRF's own wrfrst
# files (tools/gcp/wrf_ref_run.py run.segment / run.parts, several CI jobs), assembled by tools/longrun/assemble.py,
# which checks each part boundary's overlap frame (straight WRF) against the resumed part's, and run_LR7_r8's first
# 72 h against the uninterrupted 72 h reference run_P4_72h_r8 (long72_data.tar); wrfrst files every 12 h.
_V = {v: 0.0 for v in ("U", "W", "THM", "QV", "QCLOUD", "QRAIN", "QICE")}
_D = "2026-10-12_00:00:00"
_SETS = ["run.run_time=604800", "output.out_interval=180", "output.diag_interval=180", "suite.restart_at=345600",
         "suite.ref_segment=43200",
         "suite.slow"]
CASES = [
    ("real_p4_r8_fp64_cpu_7d", "cpu_dp", "configs/real_p4_r8.ini", [f"real.dir={WR}/run_LR7_r8"] + _SETS,
     f"{WR}/run_LR7_r8/wrfout_d01_{_D}", 604800, _V),
    ("real_p4_r8_fp64_cuda_7d", "cuda_dp", "configs/real_p4_r8.ini", [f"real.dir={WR}/run_LR7_r8"] + _SETS,
     f"{WR}/run_LR7_r8/wrfout_d01_{_D}", 604800, _V),
    # CPU FP32 against WRF real*4 (and, derived, real_p4_fp32_cuda_id_7d: the CUDA FP32 identity build)
    ("real_p4_fp32_cpu_7d", "cpu_sp", "configs/real_p4_r8.ini", [f"real.dir={WR}/run_LR7_r4"] + _SETS,
     f"{WR}/run_LR7_r4/wrfout_d01_{_D}", 604800, _V),
]

DATA = {
    'real_p4_r8_fp64_cpu_7d': 'longrun7_data.tar',
    'real_p4_r8_fp64_cuda_7d': 'longrun7_data.tar',
    'real_p4_fp32_cpu_7d': 'longrun7_data.tar',
}
