# SPDX-License-Identifier: GPL-3.0-or-later
"""Offline one-way nesting, WRF's test/em_real/run_1way.csh workflow (namelist.input.ndown_1 / _2 / _3) on N3's
domains with the P4 physics (tests/verify/refs/ndown_prep.sh, ndown_refs.txt): NDC, the coarse run (N3's d01 alone,
history every 20 min); ndown.exe on its wrfout_d01 and N3's wrfinput_d02 as wrfndi_d02 (cppwrf_ndown against it byte
for byte: tests/init_real/run_ndown_test.sh, ctest ndown_vs_wrf); NDF, the fine run (N3's d02 grid as domain 1, time
step 30 s) on ndown's wrfinput / wrfbdy: CPPWRF on those files against WRF's fine run, 3 steps and 1 h, real*8 and
real*4.

CASES: see tests/verify/cases/__init__.py."""
from cases.common import WR  # noqa: F401

_D = "2026-10-12_00:00:00"
_V = {x: 0.0 for x in ("U", "V", "W", "PH", "THM", "MU", "QV", "QCLOUD", "QRAIN", "T2", "PSFC", "TSK", "HFX")}


def _run(d, steps):
    d = d + ("/steps" if steps else "")
    return ["real.dir=" + d, "phys.table_dir=" + d]


_1H = ["run.run_time=3600", "output.out_interval={n}", "output.diag_interval={n}"]


def _h(n):
    return [s.format(n=n) for s in _1H]


_NDF8, _NDC8 = f"{WR}/run_NDF_r8", f"{WR}/base_NDC_r8"
_NDF4, _NDC4 = f"{WR}/run_NDF_r4", f"{WR}/base_NDC_r4"
CASES = [
    # the fine run on WRF's ndown output: 3 steps, 1 h (history every 10 min = 20 steps)
    ("real_ndf_r8_fp64_cpu", "cpu_dp", "configs/real_ndf_r8.ini", _run(_NDF8, True), f"{_NDF8}/steps/wrfout_d01_{_D}", 90,
     _V),
    ("real_ndf_r8_fp64_cpu_1h", "cpu_dp", "configs/real_ndf_r8.ini", _run(_NDF8, False) + _h(20),
     f"{_NDF8}/wrfout_d01_{_D}", 3600, _V),
    # the coarse run (history every 20 min = 20 steps)
    ("real_ndc_r8_fp64_cpu", "cpu_dp", "configs/real_ndc_r8.ini", _run(_NDC8, True), f"{_NDC8}/steps/wrfout_d01_{_D}",
     180, _V),
    ("real_ndc_r8_fp64_cpu_1h", "cpu_dp", "configs/real_ndc_r8.ini", _run(_NDC8, False) + _h(20),
     f"{_NDC8}/wrfout_d01_{_D}", 3600, _V),
    # real*4: WRF's real*4 run_1way workflow from N3's real*4 inputs
    ("real_ndf_fp32_cpu", "cpu_sp", "configs/real_ndf_r8.ini", _run(_NDF4, True), f"{_NDF4}/steps/wrfout_d01_{_D}", 90,
     _V),
    ("real_ndf_fp32_cpu_1h", "cpu_sp", "configs/real_ndf_r8.ini", _run(_NDF4, False) + _h(20),
     f"{_NDF4}/wrfout_d01_{_D}", 3600, _V),
    ("real_ndc_fp32_cpu_1h", "cpu_sp", "configs/real_ndc_r8.ini", _run(_NDC4, False) + _h(20),
     f"{_NDC4}/wrfout_d01_{_D}", 3600, _V),
]
# CUDA FP64 twins (tolerance 0) of the CPU FP64 cases
CASES += [(c[0].replace("_fp64_cpu", "_fp64_cuda"), "cuda_dp") + tuple(c[2:]) for c in list(CASES) if c[1] == "cpu_dp"]

STATUS = [
    ('NDF', "WRF's offline one-way nesting (run_1way.csh): the fine run (N3's d02 grid as domain 1, 30 s) on ndown.exe's "
            'wrfinput / wrfbdy (boundaries every 20 min)', '3 steps, 1 h'),
    ('NDC', 'its coarse run (N3\'s d01 alone, history every 20 min: the input of ndown)', '3 steps, 1 h'),
]

DATA = {c[0]: 'ndown_data.tar' for c in CASES}
