# SPDX-License-Identifier: GPL-3.0-or-later
"""WRF 4.8.0 r8 runs of output, nest and restart rules (tests/verify/refs/realbit186_refs.txt, realbit186_prep.sh).
Each is a drop-in run (tools/cppwrf-wrf in the WRF run directory): every wrfout and wrfrst file is compared with WRF's
by name, variables, attributes and frames at tolerance 0 (HTC3, PXSS and ALMX write wrfrst files, the others none).
Each has a cuda_dp twin.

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
    return [(f"dropin_{name.lower()}_r8_fp64_{dev}", build, f"dropin:{run}", list(sets), ref, time, tol)
            for dev, build in (("cpu", "cpu_dp"), ("cuda", "cuda_dp"))]


def _resumed(name):
    return ["suite.wrfrst", f"suite.dropin_namelist={WR}/base_{name}/nl", f"suite.dropin_link={WR}/base_{name}/wrfrst_d01_{_D}:30:00"]


CASES = [
    *_case("ADJO", "00:00", 1847.96, _T),  # the clock of the frame named 00:30:00 (XTIME)
    *_case("HGTP", "00:00", 300, {**_T, "Z": 0.0, "Z_AT_W": 0.0}),
    *_case("HGTF", "00:00", 300, {**_T, "Z": 0.0, "Z_AT_W": 0.0}),
    *_case("NOQC", "00:00", 600, {**_doms(2), "d02.QCLOUD": 0.0}, ndom=2),
    *_case("HTC3", "00:00", 180, _doms(3), ["suite.wrfrst"], ndom=3),
    *_case("PXSS", "40:00", 3600, {**_T, "TSK": 0.0}, _resumed("PXSS")),
    *_case("ALMX", "37:00", 3480, _T, _resumed("ALMX")),
]
DATA = {c[0]: "realbit186_data.tar" for c in CASES}
# the suite case of each drop-in case's physics and domains (tools/verified_combos.py)
_LIKE = {"adjo": ("b01", "_1h"), "hgtp": ("p4", ""), "hgtf": ("fer1", ""), "noqc": ("n3", ""), "htc3": ("n3t", ""),
         "pxss": ("px1", ""), "almx": ("px1", "")}
DROPIN_LIKE = {f"dropin_{n}_r8_fp64_{dev}": f"real_{like}_r8_fp64_{dev}{h if dev == 'cpu' else '_1h'}"
               for n, (like, h) in _LIKE.items() for dev in ("cpu", "cuda")}
