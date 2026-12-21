# SPDX-License-Identifier: GPL-3.0-or-later
"""WRF 4.8.0 variant of P4 (tools/reffactory)."""
from cases.common import WR

CASES = [
    ("real_ck10_r8_fp64_cpu_1h", "cpu_dp", "configs/real_p4_r8.ini",
     [f"real.dir={WR}/run_CK10_r8", 'run.run_time=3600', 'output.out_interval=10', 'output.diag_interval=10', 'dyn.diff_opt=2', 'dyn.km_opt=2', 'dyn.c_k=0.1', 'dyn.tke_adv_opt=0'],
     f"{WR}/run_CK10_r8/wrfout_d01_2026-10-12_00:00:00", 3600, {'U': 0.0, 'W': 0.0, 'THM': 0.0, 'QV': 0.0}),
    ("real_ck10_r8_fp64_cuda_1h", "cuda_dp", "configs/real_p4_r8.ini",
     [f"real.dir={WR}/run_CK10_r8", 'run.run_time=3600', 'output.out_interval=10', 'output.diag_interval=10', 'dyn.diff_opt=2', 'dyn.km_opt=2', 'dyn.c_k=0.1', 'dyn.tke_adv_opt=0'],
     f"{WR}/run_CK10_r8/wrfout_d01_2026-10-12_00:00:00", 3600, {'U': 0.0, 'W': 0.0, 'THM': 0.0, 'QV': 0.0}),
]

# the data tars (tests/verify/vm_data.txt) each case reads
DATA = {
    'real_ck10_r8_fp64_cpu_1h': 'ck10_data.tar',
    'real_ck10_r8_fp64_cuda_1h': 'ck10_data.tar',
}
