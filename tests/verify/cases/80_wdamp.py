# SPDX-License-Identifier: GPL-3.0-or-later
"""W1: active w_damping (dt 450 s).

CASES: see tests/verify/cases/__init__.py."""
from cases.common import WR  # noqa: F401

CASES = [
    ("wdamp_w1_fp64", "cpu_dp", "configs/real_r3.ini",
     ["real.dir=" + f"{WR}/run_W1_r8", "time.dt=450", "run.run_time=4500", "output.out_interval=1",
      "output.diag_interval=1"], f"{WR}/run_W1_r8/wrfout_d01_2026-10-12_00:00:00", 4500,
     {"U": 0.0, "W": 0.0, "THM": 0.0}),
    ("wdamp_w1_fp64_cuda", "cuda_dp", "configs/real_r3.ini",
     ["real.dir=" + f"{WR}/run_W1_r8", "time.dt=450", "run.run_time=4500", "output.out_interval=1",
      "output.diag_interval=1"], f"{WR}/run_W1_r8/wrfout_d01_2026-10-12_00:00:00", 4500,
      {"U": 0.0, "W": 0.0, "THM": 0.0}),
]
# W1C (FP32, tests/verify/refs/fp32par4_refs.txt; data fp32par4_data.tar): W1 on R3's WRF real*4 real.exe inputs
# against WRF real*4 with w_crit_cfl 1.2: at dt 450 s the vertical Courant number passes 1, so w_damping 1 and
# w_crit_cfl act (RULES 15; tools/verified_options.py DATA_ACTIVE); 3 steps and 75 min (10 steps)
_W1C = f"{WR}/run_W1C_r4"
_W1CS = ["time.dt=450", "dyn.w_crit_cfl=1.2", "output.out_interval=1", "output.diag_interval=1"]
_W1CV = {v: 0.0 for v in ("U", "V", "W", "PH", "MU", "THM", "QV")}
CASES += [
    ("real_w1c_fp32_cpu", "cpu_sp", "configs/real_r3.ini", [f"real.dir={_W1C}/steps", "run.run_time=1350"] + _W1CS,
     f"{_W1C}/steps/wrfout_d01_2026-10-12_00:00:00", 1350, _W1CV),
    ("real_w1c_fp32_cpu_75m", "cpu_sp", "configs/real_r3.ini", [f"real.dir={_W1C}", "run.run_time=4500"] + _W1CS,
     f"{_W1C}/wrfout_d01_2026-10-12_00:00:00", 4500, _W1CV),
]

# the rows of docs/STATUS.md's table of the CPU FP64 cases (wrf_suite.py --status-table): case, configuration,
# duration
STATUS = [
    ('W1', 'active w_damping (dt 450 s)', '10 steps'),
]

# the data tars (tests/verify/vm_data.txt) each case reads, in that file's order (tests/verify/case_data.py
# derives them from the tars' file lists; tools/colab/colab_suite.sh --cases fetches only these)
DATA = {
    'wdamp_w1_fp64': 'suite_data.tar,v05_suite_refs.tar',
    'wdamp_w1_fp64_cuda': 'suite_data.tar,v05_suite_refs.tar',
    'real_w1c_fp32_cpu': 'fp32par4_data.tar',
    'real_w1c_fp32_cpu_75m': 'fp32par4_data.tar',
}
