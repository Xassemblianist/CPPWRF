# SPDX-License-Identifier: GPL-3.0-or-later
"""A nest initialised from its own wrfinput through input stream 2 (fine_input_stream = 2, io_form_auxinput2 = 2):
med_initialdata_input reads only the Registry i2 fields of wrfinput_d02 (terrain, map factors, land use, soil and
surface fields, the vertical coordinate, the base-state parameters); the nest's wind, theta, geopotential, dry-air
mass, moisture and T2 / Q2 / TH2 / PSFC / U10 / V10 come from med_interp_domain's interpolation of the parent
(share/mediation_integrate.F:685, inc/fine_stream_input.inc). FIS3 = N3 (two-way, the P4 physics on both domains)
with fine_input_stream = 0, 2: 3 parent steps, 1 h, 1 h restarted at 30 min (against WRF's own run resumed from its
wrfrst at 30 min), and in FP32 against WRF real*4 (3 parent steps, 1 h). References: tests/verify/refs/fis_refs.txt.

CASES: see tests/verify/cases/__init__.py."""
from cases.common import WR  # noqa: F401

_D = "2026-10-12_00:00:00"
_V = ("U", "V", "W", "PH", "THM", "MU", "QV", "QCLOUD", "QRAIN", "T", "T2", "Q2", "PSFC", "U10", "V10", "TSK", "HFX")
_T = {f"{d}.{x}": 0.0 for d in ("d01", "d02") for x in _V}
_FIS = ["d02.fine_input_stream=2"]


def _dirs(run):
    return ["real.dir=" + run, "phys.table_dir=" + run]


def _ref(run):
    return {d: f"{run}/wrfout_{d}_{_D}" for d in ("d01", "d02")}


_R8, _R8R, _R4 = f"{WR}/run_FIS3_r8", f"{WR}/run_FIS3R_r8", f"{WR}/run_FIS3_r4"
CASES = [
    ("real_fis3_r8_fp64_cpu", "cpu_dp", "configs/real_n3_steps.ini", _dirs(f"{_R8}/steps") + _FIS,
     _ref(f"{_R8}/steps"), 180, _T),
    ("real_fis3_r8_fp64_cpu_1h", "cpu_dp", "configs/real_n3.ini", _dirs(_R8) + _FIS, _ref(_R8), 3600, _T),
    # resumed at 30 min from CPPWRF's own wrfrst (identical to WRF's), against WRF's run resumed from its wrfrst
    ("real_fis3_r8_fp64_cpu_1h_rst", "cpu_dp", "configs/real_n3.ini", _dirs(_R8R) + _FIS + ["suite.restart_at=1800"],
     _ref(_R8R), 3600, _T),
    ("real_fis3_fp32_cpu", "cpu_sp", "configs/real_n3_steps.ini", _dirs(f"{_R4}/steps") + _FIS,
     _ref(f"{_R4}/steps"), 180, _T),
    ("real_fis3_fp32_cpu_1h", "cpu_sp", "configs/real_n3.ini", _dirs(_R4) + _FIS, _ref(_R4), 3600, _T),
]
# CUDA FP64 twins (tolerance 0) of the CPU FP64 cases that are not restarted
CASES += [(c[0].replace("_fp64_cpu", "_fp64_cuda"), "cuda_dp") + tuple(c[2:]) for c in list(CASES)
          if c[1] == "cpu_dp" and not c[0].endswith("_rst")]

STATUS = [
    ('FIS3', 'N3 with the nest read through input stream 2 (fine_input_stream 2: the nest state interpolated from the '
             'parent, its static fields from wrfinput_d02); restarted at 30 min', '3 parent steps, 1 h'),
]

DATA = {c[0]: 'fis_data.tar' for c in CASES}
