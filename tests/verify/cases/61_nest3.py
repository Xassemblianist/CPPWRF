# SPDX-License-Identifier: GPL-3.0-or-later
"""Three domains, a nest of a nest: N3T (configs/real_n3t_r8.ini: d03 at 1.67 km inside d02 at 5 km inside d01 at
15 km, ratio 3 each, two-way feedback with smooth_option 2, the P4 physics on every domain) against WRF's run N3T_r8
(real*8; WPS 4.6.0 geogrid / metgrid and real.exe of the three domains, tests/verify/refs/nest3_refs.txt) at
tolerance 0 on every domain: 3 steps with history every d01 step (run_N3T_r8/steps) and 1 h with history every
10 min, on the CPU and the GPU. d03's step is 60/9 s (WRF's clock: 6 + 2/3 s); d02's feedback into d01 follows d03's
into d02 at each d01 step.

CASES: see tests/verify/cases/__init__.py."""
from cases.common import WR  # noqa: F401

_D = "2026-10-12_00:00:00"
_DOMS = ("d01", "d02", "d03")
_VARS = ("U", "W", "THM", "QV", "QCLOUD", "QRAIN", "QICE", "QSNOW", "QGRAUP")

CASES = [
    ("real_n3t_r8_fp64_cpu", "cpu_dp", "configs/real_n3t_r8.ini",
     ["real.dir=" + f"{WR}/run_N3T_r8/steps", "phys.table_dir=" + f"{WR}/run_N3T_r8/steps", "run.run_time=180",
      "output.out_interval=1", "output.diag_interval=1", "d02.out_interval=3", "d02.diag_interval=3",
      "d03.out_interval=9", "d03.diag_interval=9"],
     {d: f"{WR}/run_N3T_r8/steps/wrfout_{d}_{_D}" for d in _DOMS}, 180,
     {f"{d}.{x}": 0.0 for d in _DOMS for x in _VARS}),
    *[(f"real_n3t_r8_fp64_{b}_1h", f"{b}_dp", "configs/real_n3t_r8.ini", [],
       {d: f"{WR}/run_N3T_r8/wrfout_{d}_{_D}" for d in _DOMS}, 3600,
       {f"{d}.{x}": 0.0 for d in _DOMS for x in _VARS}) for b in ("cpu", "cuda")],
]

# N3T20: N3T with d01's time step 20 s (d02 20 / 3 s, d03 20 / 9 s): WRF divides each nest's REAL grid%dt from its
# parent's REAL grid%dt, so in real*4 d03's grid%dt is real(real(20 / 3) / 3), not real(20 / 9) (one ulp apart; the
# clock keeps 20 / 9 s exactly). WRF 4.8.0 real*8 (run_N3T20_r8) and real*4 (run_N3T20_r4) runs of 30 min with history
# every 10 min and wrfrst at 15 min, and their 3-step runs (history every d01 step), on run_N3T_r8's inputs; the real*4
# run reads them with every double rounded to float (wrfref flavors r8 / r4, tag fp32nb; data fp32nb_data.tar). 3 d01
# steps, 30 min, and 30 min restarted at 15 min (N3T20R) from the run's own wrfrst files, on the CPU in FP64 and FP32
_R20, _R20F = f"{WR}/run_N3T20_r8", f"{WR}/run_N3T20_r4"
_DT20 = ["time.dt=20", "d02.dt=6.666666666666667"]
_IV20 = ["output.out_interval=30", "output.diag_interval=10", "d02.out_interval=90", "d02.diag_interval=30",
         "d03.out_interval=270", "d03.diag_interval=90"]
_T20 = {f"{d}.{x}": 0.0 for d in _DOMS for x in _VARS}
_N3T20 = [
    ("real_n3t20_r8_fp64_cpu", "cpu_dp", "configs/real_n3t_r8.ini",
     ["real.dir=" + f"{_R20}/steps", "phys.table_dir=" + f"{_R20}/steps", "run.run_time=60", *_DT20,
      "output.out_interval=1", "output.diag_interval=1", "d02.out_interval=3", "d02.diag_interval=3",
      "d03.out_interval=9", "d03.diag_interval=9"],
     {d: f"{_R20}/steps/wrfout_{d}_{_D}" for d in _DOMS}, 60, _T20),
    ("real_n3t20_r8_fp64_cpu_30m", "cpu_dp", "configs/real_n3t_r8.ini",
     ["real.dir=" + _R20, "phys.table_dir=" + _R20, "run.run_time=1800", *_DT20, *_IV20],
     {d: f"{_R20}/wrfout_{d}_{_D}" for d in _DOMS}, 1800, _T20),
    ("real_n3t20r_r8_fp64_cpu_30m", "cpu_dp", "configs/real_n3t_r8.ini",
     ["real.dir=" + _R20, "phys.table_dir=" + _R20, "run.run_time=1800", *_DT20, *_IV20, "suite.restart_at=900"],
     {d: f"{_R20}/wrfout_{d}_{_D}" for d in _DOMS}, 1800, _T20),
]
CASES += _N3T20
# the same in FP32 against WRF real*4 (run_N3T20_r4): not yet identical (three FP32 domains differ from WRF real*4 at
# t = 0, docs/FP32_IDENTITY.md), so not in CASES; the FP32 build runs d03 only with cppwrf.allow_unverified
N3T20_FP32_OPEN = [(c[0].replace("_r8_fp64_cpu", "_fp32_cpu"), "cpu_sp", c[2],
                    [x.replace(_R20, _R20F) for x in c[3]] + ["cppwrf.allow_unverified=true"],
                    {d: f.replace(_R20, _R20F) for d, f in c[4].items()}) + tuple(c[5:]) for c in _N3T20]
# CUDA FP64 twins (tolerance 0) of the CPU FP64 cases
CASES += [(c[0].replace("_fp64_cpu", "_fp64_cuda"), "cuda_dp") + tuple(c[2:]) for c in _N3T20]

STATUS = [
    ('N3T', 'three domains, d03 (1.67 km) inside d02 (5 km) inside d01 (15 km), two-way feedback, smooth_option 2, '
     'P4 physics on every domain: every domain bit-identical with WRF (3 steps and 1 h)', '1 h'),
    ('N3T20', 'N3T with d01 dt 20 s (d03 20 / 9 s); restarted at 15 min (N3T20R): every domain bit-identical with WRF '
     '(3 steps and 30 min); FP32 against WRF real*4 not yet identical', '30 min'),
]

DATA = {
    'real_n3t_r8_fp64_cpu': 'nest3_data.tar',
    'real_n3t_r8_fp64_cpu_1h': 'nest3_data.tar',
    'real_n3t_r8_fp64_cuda_1h': 'nest3_data.tar',
}
DATA.update({c[0]: 'fp32nb_data.tar' for c in CASES if c[0].startswith(("real_n3t20_", "real_n3t20r_"))})
