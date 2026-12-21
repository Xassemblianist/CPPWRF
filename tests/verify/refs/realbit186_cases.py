# SPDX-License-Identifier: GPL-3.0-or-later
"""Suite cases of tests/verify/refs/realbit186_refs.txt, not registered: their WRF runs do not exist yet. Once
realbit186_data.tar is published, this file becomes tests/verify/cases/93_realbit186.py, with a line of the tar in
tests/verify/vm_data.txt. Each is a drop-in run (tools/cppwrf-wrf in the WRF run directory): every wrfout and wrfrst
file is compared with WRF's by name, variables, attributes and frames at tolerance 0.

ADJO: adjust_output_times with an adaptive time step that passes the output times (file names, Times, XTIME).
HGTP, HGTF: Z, Z_AT_W and LOWLYR in the history, with WSM6 and with Ferrier-Aligo.
NOQC: N3 under a cloudy parent without QCLOUD in wrfinput_d02.
HTC3: N3T's restart files after each of d01's first three steps (HT_COARSE).
PXSS, ALMX: PX1 resumed at 30 min from a wrfrst file with another SST / with MAX_WRF_ALARMS 54. The tar holds
base_PXSS and base_ALMX with that file, and base_*/nl/namelist.input: the run's namelist without rst_inname (the
reference reads the file by its path there; the drop-in run by its default name)."""
from cases.common import WR

_D = "2026-10-12_00"
_T = {v: 0.0 for v in ("U", "W", "THM", "QV", "MU")}


def _doms(n):
    return {f"d{d:02d}.{v}": 0.0 for d in range(1, n + 1) for v in _T}


def _case(name, first, time, tol, sets=(), ndom=1):
    run = f"{WR}/run_{name}_r8"
    ref = f"{run}/wrfout_d01_{_D}:{first}" if ndom == 1 else \
        {f"d{d:02d}": f"{run}/wrfout_d{d:02d}_{_D}:{first}" for d in range(1, ndom + 1)}
    return (f"dropin_{name.lower()}_r8_fp64_cpu", "cpu_dp", f"dropin:{run}", ["suite.wrfrst", *sets], ref, time, tol)


def _resumed(name):
    return [f"suite.dropin_namelist={WR}/base_{name}/nl", f"suite.dropin_link={WR}/base_{name}/wrfrst_d01_{_D}:30:00"]


CASES = [
    _case("ADJO", "00:00", 1800, _T),
    _case("HGTP", "00:00", 300, {**_T, "Z": 0.0, "Z_AT_W": 0.0}),
    _case("HGTF", "00:00", 300, {**_T, "Z": 0.0, "Z_AT_W": 0.0}),
    _case("NOQC", "00:00", 600, {**_doms(2), "d02.QCLOUD": 0.0}, ndom=2),
    _case("HTC3", "00:00", 180, _doms(3), ndom=3),
    _case("PXSS", "40:00", 3600, {**_T, "TSK": 0.0}, _resumed("PXSS")),
    _case("ALMX", "37:00", 3480, _T, _resumed("ALMX")),
]
DATA = {c[0]: "realbit186_data.tar" for c in CASES}
# the suite case of each drop-in case's physics and domains (tools/verified_combos.py)
DROPIN_LIKE = {"dropin_adjo_r8_fp64_cpu": "real_b01_r8_fp64_cpu_1h", "dropin_hgtp_r8_fp64_cpu": "real_p4_r8_fp64_cpu",
               "dropin_hgtf_r8_fp64_cpu": "real_fer1_r8_fp64_cpu", "dropin_noqc_r8_fp64_cpu": "real_n3_r8_fp64_cpu",
               "dropin_htc3_r8_fp64_cpu": "real_n3t_r8_fp64_cpu", "dropin_pxss_r8_fp64_cpu": "real_px1_r8_fp64_cpu",
               "dropin_almx_r8_fp64_cpu": "real_px1_r8_fp64_cpu"}
