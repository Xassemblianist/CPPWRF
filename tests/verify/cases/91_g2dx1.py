# SPDX-License-Identifier: GPL-3.0-or-later
"""WRF 4.8.0 variant of G2 (tools/reffactory)."""
from cases.common import WR

CASES = [
    ("real_g2dx1_r8_fp64_cpu_1h", "cpu_dp", "configs/real_g2_r8.ini",
     [f"real.dir={WR}/run_G2DX1_r8", 'run.run_time=3600', 'output.out_interval=10', 'output.diag_interval=10', 'dyn.gwd_dx_factor=1'],
     f"{WR}/run_G2DX1_r8/wrfout_d01_2026-10-12_00:00:00", 3600, {'U': 0.0, 'W': 0.0, 'THM': 0.0, 'QV': 0.0}),
    ("real_g2dx1_r8_fp64_cuda_1h", "cuda_dp", "configs/real_g2_r8.ini",
     [f"real.dir={WR}/run_G2DX1_r8", 'run.run_time=3600', 'output.out_interval=10', 'output.diag_interval=10', 'dyn.gwd_dx_factor=1'],
     f"{WR}/run_G2DX1_r8/wrfout_d01_2026-10-12_00:00:00", 3600, {'U': 0.0, 'W': 0.0, 'THM': 0.0, 'QV': 0.0}),
]

# the data tars (tests/verify/vm_data.txt) each case reads
DATA = {
    'real_g2dx1_r8_fp64_cpu_1h': 'g2dx1_data.tar',
    'real_g2dx1_r8_fp64_cuda_1h': 'g2dx1_data.tar',
}
