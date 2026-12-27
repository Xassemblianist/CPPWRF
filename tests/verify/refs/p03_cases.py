# SPDX-License-Identifier: GPL-3.0-or-later
"""NOT YET A GROUP OF THE SUITE: the cases of the output stream references (tests/verify/refs/p03_prep.sh), kept here
until WRF has made them. No run has been compared. To use: put the references into a data tar listed in vm_data.txt,
move this file to tests/verify/cases/79_streams.py and give DATA that tar's name.

Drop-in runs of WRF's own run directories, compared file by file (suite.streams: names, records, values, attributes)
with the wrfrst files (suite.wrfrst: the WRF_ALARM_* attributes of every stream among them)."""
from cases.common import WR  # noqa: F401

_D = "2026-10-12"
_T = {v: 0.0 for v in ("U", "W", "THM", "QV", "MU")}
_DOMS = ("d01", "d02", "d03")
_TN = {f"{d}.{v}": 0.0 for d in _DOMS for v in ("U", "W", "THM", "QV", "MU")}


def _cases(fl, key, tag):
    b = f"{WR}/base_P03{fl}"
    src = f"dropin:{b}/run_P03B"

    def resumed(name):
        return [f"suite.dropin_namelist={b}/run_{name}", f"suite.dropin_link={b}/run_P03B/wrfrst_d01_{_D}_00:05:00",
                "suite.wrfrst", "suite.streams=0,7,8,24"]
    out = [
        (f"dropin_p03b_{tag}", key, src, ["suite.wrfrst", "suite.streams=0,7,8,24"],
         f"{b}/run_P03B/wrfout_d01_{_D}_00:00:00", 420, _T),
        # the wrfout file names: the first frame's time, back to a multiple of the interval (adjust_output_times)
        (f"dropin_p03br_{tag}", key, src, resumed("P03BR"), f"{b}/run_P03BR/wrfout_d01_{_D}_00:07:00", 660, _T),
        (f"dropin_p03bo_{tag}", key, src, resumed("P03BO"), f"{b}/run_P03BO/wrfout_d01_{_D}_00:05:00", 720, _T),
        (f"dropin_p03bw_{tag}", key, src, resumed("P03BW"), f"{b}/run_P03BW/wrfout_d01_{_D}_00:05:00", 660, _T),
        (f"dropin_p03e_{tag}", key, f"dropin:{b}/run_P03E", ["suite.wrfrst", "suite.streams=0,7,8"],
         {d: f"{b}/run_P03E/wrfout_{d}_{_D}_00:00:00" for d in _DOMS}, 180, _TN),
        (f"dropin_p03er_{tag}", key, f"dropin:{b}/run_P03E",
         [f"suite.dropin_namelist={b}/run_P03ER", "suite.wrfrst", "suite.streams=0,7,8"]
         + [f"suite.dropin_link={b}/run_P03E/wrfrst_{d}_{_D}_00:01:00" for d in _DOMS],
         {d: f"{b}/run_P03ER/wrfout_{d}_{_D}_00:02:00" for d in _DOMS}, 180, _TN),
    ]
    if fl == "r8":
        out.append((f"dropin_p03d_{tag}", key, f"dropin:{b}/run_P03D", ["suite.wrfrst", "suite.streams=0,1,3,7"],
                    f"{b}/run_P03D/wrfout_d01_{_D}_00:03:00", 540, _T))
    return out


CASES = _cases("r8", "cpu_dp", "r8_fp64_cpu") + _cases("r4", "cpu_sp", "fp32_cpu")
DATA = {c[0]: "p03_data.tar" for c in CASES}
