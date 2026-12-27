# SPDX-License-Identifier: GPL-3.0-or-later
"""Output streams of WRF 4.8.0 r8 and r4 runs (tests/verify/refs/p03_prep.sh): history windows and auxiliary history streams on
WRF's alarms (P03B: P4 with windows on the history, streams 7, 8 and 24; P03E: N3T20's three domains with fractional
steps; P03D: A09's output_diagnostics next to streams 1 and 7) and their restarts (P03BR, P03BO with
override_restart_timers, P03BW with write_hist_at_0h_rst, P03ER).

Drop-in runs of WRF's own run directories, compared file by file (suite.streams: names, records, values, attributes)
with the wrfrst files (suite.wrfrst: the WRF_ALARM_* attributes of every stream among them).

Alarms of the restart files (tests/verify/refs/p03s_prep.sh, P4's inputs): P03S, a stream's interval without files; resumed
without that interval (P03SL), with override_restart_timers and another restart interval (P03SO); a history whose time left
is 0 (P03Z past its window's end, P03ZR resumed) or no multiple of the time step (P03F, P03FR resumed). P03H
(p03h_prep.sh): N3T20's domains with d01's step 60 s, plain history, the grandchild's records inside d01's last step."""
from cases.common import WR  # noqa: F401

_D = "2026-10-12"
_T = {v: 0.0 for v in ("U", "W", "THM", "QV", "MU")}
_DOMS = ("d01", "d02", "d03")
_TN = {f"{d}.{v}": 0.0 for d in _DOMS for v in ("U", "W", "THM", "QV", "MU")}


def _cases(fl, key, tag):
    b = f"{WR}/base_P03{fl}"
    src = f"dropin:{b}/run_P03B"

    def resumed(name, streams="0,7,8,24"):
        return [f"suite.dropin_namelist={b}/run_{name}", f"suite.dropin_link={b}/run_P03B/wrfrst_d01_{_D}_00:05:00",
                "suite.wrfrst", f"suite.streams={streams}"]
    out = [
        (f"dropin_p03b_{tag}", key, src, ["suite.wrfrst", "suite.streams=0,7,8,24"],
         f"{b}/run_P03B/wrfout_d01_{_D}_00:00:00", 420, _T),
        # the wrfout file names: the first frame's time, back to a multiple of the interval (adjust_output_times)
        (f"dropin_p03br_{tag}", key, src, resumed("P03BR", "0,7,-8,24"), f"{b}/run_P03BR/wrfout_d01_{_D}_00:07:00", 660, _T),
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


def _alarm_cases(fl, key, tag):
    b, h = f"{WR}/base_P03S{fl}", f"{WR}/base_P03H{fl}/run_P03H"

    def case(name, first, end, seed=None):  # seed: the first run and the restart time of a resumed one
        src = f"{b}/run_{seed[0] if seed else name}"
        sets = ([f"suite.dropin_namelist={b}/run_{name}", f"suite.dropin_link={src}/wrfrst_d01_{_D}_{seed[1]}"] if seed else [])
        return (f"dropin_{name.lower()}_{tag}", key, f"dropin:{src}", sets + ["suite.wrfrst", "suite.streams=0,-9"],
                f"{b}/run_{name}/wrfout_d01_{_D}_{first}", end, _T)
    return [
        case("P03S", "00:00:00", 480),
        case("P03SL", "00:04:00", 480, ("P03S", "00:02:00")),
        case("P03SO", "00:04:00", 480, ("P03S", "00:02:00")),
        case("P03Z", "00:00:00", 0),  # one frame: the window ends before the second ring
        case("P03ZR", "00:04:00", 480, ("P03Z", "00:03:00")),
        case("P03F", "00:01:00", 480),
        case("P03FR", "00:03:00", 480, ("P03F", "00:02:00")),
        (f"dropin_p03h_{tag}", key, f"dropin:{h}", ["suite.streams=0"],
         {d: f"{h}/wrfout_{d}_{_D}_00:00:00" for d in _DOMS}, 120, _TN),
    ]


CASES = _cases("r8", "cpu_dp", "r8_fp64_cpu")
DATA = {c[0]: "p03_data.tar" for c in CASES}
# the same runs of WRF real*4 (P03D: real*8 only): XTIME of d03's 20 / 9 s steps in WRF's REAL (P03E, P03ER) among them
_SP = _cases("r4", "cpu_sp", "fp32_cpu")
CASES += _SP
DATA.update({c[0]: "p03r4_data.tar" for c in _SP})
for _fl, _key, _t, _tar in (("r8", "cpu_dp", "r8_fp64_cpu", "p03s_data.tar"), ("r4", "cpu_sp", "fp32_cpu", "p03sr4_data.tar")):
    _C = _alarm_cases(_fl, _key, _t)
    CASES += _C
    DATA.update({c[0]: _tar for c in _C})
# THROWAWAY BRANCH: beside each case its deliberate bug (CPPWRF_MUT), which must FAIL against WRF's files; the cases must PASS
_MUT = {"p03s": "alarmonly", "p03sl": "lost", "p03so": "rstoverride", "p03z": "end", "p03zr": "zero", "p03f": "begin",
        "p03fr": "keepiv", "p03h": "lasttime"}
for _c in list(CASES):
    _t = _c[0].split("_")[1]
    if _t in _MUT:
        _n = _c[0].replace(_t + "_", _t + "m_")
        CASES.append((_n, _c[1], _c[2], list(_c[3]) + [f"suite.env=CPPWRF_MUT={_MUT[_t]}"], *_c[4:]))
        DATA[_n] = DATA[_c[0]]
# the suite case of each drop-in case's physics and domains (tools/verified_combos.py)
DROPIN_LIKE = {c[0]: "real_a09_r8_fp64_cpu_1h" if "_p03d_" in c[0] else
               ("real_n3t20_" if "_p03e" in c[0] or "_p03h" in c[0] else "real_p4_") + ("fp32_cpu" if c[1] == "cpu_sp" else "r8_fp64_cpu")
               for c in CASES}
