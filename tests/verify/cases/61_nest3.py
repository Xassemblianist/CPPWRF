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
# the same in FP32 against WRF real*4, bit for bit (each also a cuda_sp_id case)
CASES += [(c[0].replace("_r8_fp64_cpu", "_fp32_cpu"), "cpu_sp", c[2], [x.replace(_R20, _R20F) for x in c[3]],
           {d: f.replace(_R20, _R20F) for d, f in c[4].items()}) + tuple(c[5:]) for c in _N3T20]
# CUDA FP64 twins (tolerance 0) of the CPU FP64 cases
CASES += [(c[0].replace("_fp64_cpu", "_fp64_cuda"), "cuda_dp") + tuple(c[2:]) for c in _N3T20]

# N3E5: N3T20 with WRF's off-centring of the acoustic steps per domain, epssm 0.1 / 0.1 / 0.5 (d03 off the default,
# as in a daily 9 / 3 / 1 km configuration): WRF 4.8.0 real*4 (run_N3E5_r4, on base_N3T20R4: N3T's inputs rounded to
# float) and real*8 (run_N3E5_r8, on run_N3T_r8's inputs) runs of 1 h with history every 10 min, and their 3-step runs
# (wrfref flavors r4 / r8, tag epssm32; data epssm32_data.tar). 3 d01 steps and 1 h, FP32 (each also a cuda_sp_id case)
# and FP64 (and its CUDA FP64 twin), every domain at tolerance 0
_RE4, _RE8 = f"{WR}/run_N3E5_r4", f"{WR}/run_N3E5_r8"
_EPS = ["d03.epssm=0.5"]
_N3E5 = [
    ("real_n3e5_r8_fp64_cpu", "cpu_dp", "configs/real_n3t_r8.ini",
     ["real.dir=" + f"{_RE8}/steps", "phys.table_dir=" + f"{_RE8}/steps", "run.run_time=60", *_DT20, *_EPS,
      "output.out_interval=1", "output.diag_interval=1", "d02.out_interval=3", "d02.diag_interval=3",
      "d03.out_interval=9", "d03.diag_interval=9"],
     {d: f"{_RE8}/steps/wrfout_{d}_{_D}" for d in _DOMS}, 60, _T20),
    ("real_n3e5_r8_fp64_cpu_1h", "cpu_dp", "configs/real_n3t_r8.ini",
     ["real.dir=" + _RE8, "phys.table_dir=" + _RE8, "run.run_time=3600", *_DT20, *_EPS, *_IV20],
     {d: f"{_RE8}/wrfout_{d}_{_D}" for d in _DOMS}, 3600, _T20),
]
CASES += _N3E5
CASES += [(c[0].replace("_r8_fp64_cpu", "_fp32_cpu"), "cpu_sp", c[2], [x.replace(_RE8, _RE4) for x in c[3]],
           {d: f.replace(_RE8, _RE4) for d, f in c[4].items()}) + tuple(c[5:]) for c in _N3E5]
CASES += [(c[0].replace("_fp64_cpu", "_fp64_cuda"), "cuda_dp") + tuple(c[2:]) for c in _N3E5]

STATUS = [
    ('N3T', 'three domains, d03 (1.67 km) inside d02 (5 km) inside d01 (15 km), two-way feedback, smooth_option 2, '
     'P4 physics on every domain: every domain bit-identical with WRF (3 steps and 1 h)', '1 h'),
    ('N3T20', 'N3T with d01 dt 20 s (d03 20 / 9 s); restarted at 15 min (N3T20R): every domain bit-identical with WRF '
     '(3 steps and 30 min), in FP32 with WRF real*4 (d03 runs with real*4\'s iterated grid%dt)', '30 min'),
    ('N3E5', 'N3T20 with epssm 0.1 / 0.1 / 0.5 (the acoustic off-centring per domain, d03 off the default): every '
     'domain bit-identical with WRF (3 steps and 1 h), in FP32 with WRF real*4', '1 h'),
]

DATA = {
    'real_n3t_r8_fp64_cpu': 'nest3_data.tar',
    'real_n3t_r8_fp64_cpu_1h': 'nest3_data.tar',
    'real_n3t_r8_fp64_cuda_1h': 'nest3_data.tar',
}
DATA.update({c[0]: 'fp32nb_data.tar' for c in CASES if c[0].startswith(("real_n3t20_", "real_n3t20r_"))})
DATA.update({c[0]: 'epssm32_data.tar' for c in CASES if c[0].startswith("real_n3e5_")})
