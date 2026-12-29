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


def _maker(b, key, tag):
    def case(name, first, end, doms=("d01",), streams="0", seed=None, ideal=False):
        # seed: the first run and its restart time
        # ideal: an em_quarter_ss run of WRF's dmpar build (NTASKS_X / NTASKS_Y 1, CPPWRF has the serial ideal build's -1,
        # as 89_fp32_parity.py)
        check = [f"suite.streams={streams}"] + (["suite.ignore_atts=NTASKS_X,NTASKS_Y"] if ideal else [])
        src = f"{b}/run_{seed[0] if seed else name}"
        sets = ([f"suite.dropin_namelist={b}/run_{name}"]
                + [f"suite.dropin_link={src}/wrfrst_{d}_{seed[1]}" for d in doms] if seed else [])
        var = _T if len(doms) == 1 else {f"{d}.{v}": 0.0 for d in doms for v in _T}
        ref = {d: f"{b}/run_{name}/wrfout_{d}_{first}" for d in doms}
        return (f"dropin_{name.lower()}_{tag}", key, f"dropin:{src}", sets + ["suite.wrfrst"] + check,
                ref["d01"] if len(doms) == 1 else ref, end, var)
    return case


def _more_cases(fl, key, tag):
    """tests/verify/refs/p03x_prep.sh (its header: what each run is)."""
    case, two = _maker(f"{WR}/base_P03X{fl}", key, tag), ("d01", "d02")
    out = [
        case("P03X", f"{_D}_00:00:00", 180, streams="0,7"),
        case("P03XR", f"{_D}_00:07:00", 780, seed=("P03XB", f"{_D}_00:05:00")),
        case("P03XW", f"{_D}_00:01:00", 120, _DOMS, "0,7,8", ("P03XE", f"{_D}_00:01:00")),
        case("P03XA", f"{_D}_00:00:00", 480, two, "0,7"),
        case("P03XG", f"{_D}_00:00:00", 180),
        case("P03XN", f"{_D}_00:00:00", 360),
        case("P03XI", f"{_D}_00:00:00", 360),
        case("P03XV", f"{_D}_00:00:00", 4200),
    ]
    if fl == "r4":
        out += [case("P03XD", f"{_D}_00:03:00", 540, streams="0,1,3,7"),
                case("P03XLR", "2026-10-13_09:05:00", 120000, seed=("P03XL", "2026-10-13_09:00:00")),
                case("P03XTR", f"{_D}_05:05:00", 19200, two, seed=("P03XT", f"{_D}_05:00:00")),
                case("P03XQW", "0001-01-01_00:01:00", 120, seed=("P03XQ", "0001-01-01_00:01:00"), ideal=True)]
    return out


def _ring_cases(fl, key, tag):
    """tests/verify/refs/p03y_prep.sh (YB and YH need successful WRF runs, YF tests failure)."""
    case = _maker(f"{WR}/base_P03Y{fl}", key, tag)
    out = [
        case("P03YA", f"{_D}_00:00:00", 360),
        case("P03YAR", f"{_D}_00:06:00", 540, seed=("P03YA", f"{_D}_00:03:00")),
        case("P03YG", f"{_D}_00:00:00", 180),
        case("P03YI", f"{_D}_00:00:00", 360),
        case("P03YIR", f"{_D}_00:06:00", 540, seed=("P03YI", f"{_D}_00:03:00")),
    ]
    if fl == "r4":
        out.append(case("P03YQ", "0001-01-01_00:00:00", 180, ideal=True))
    return out


CASES = _cases("r8", "cpu_dp", "r8_fp64_cpu")
DATA = {c[0]: "p03_data.tar" for c in CASES}
# the same runs of WRF real*4 (P03D: real*8 only): XTIME of d03's 20 / 9 s steps in WRF's REAL (P03E, P03ER) among them
_SP = _cases("r4", "cpu_sp", "fp32_cpu")
CASES += _SP
DATA.update({c[0]: "p03r4_data.tar" for c in _SP})
for _make, _fl, _key, _t, _tar in ((_alarm_cases, "r8", "cpu_dp", "r8_fp64_cpu", "p03s_data.tar"),
                                   (_alarm_cases, "r4", "cpu_sp", "fp32_cpu", "p03sr4_data.tar"),
                                   (_more_cases, "r8", "cpu_dp", "r8_fp64_cpu", "p03x_data.tar"),
                                   (_more_cases, "r4", "cpu_sp", "fp32_cpu", "p03xr4_data.tar"),
                                   (_ring_cases, "r8", "cpu_dp", "r8_fp64_cpu", "p03y_data.tar"),
                                   (_ring_cases, "r4", "cpu_sp", "fp32_cpu", "p03y_data.tar")):
    _C = _make(_fl, _key, _t)
    CASES += _C
    DATA.update({c[0]: _tar for c in _C})
# a history interval shorter than d01's step (20 s, 60 s): WRF's alarm rings at every step; the two-way nest N2S1 / N2S2
# (60_nests.py), WRF's whole wrfout files
for _r in ("N2S1", "N2S2"):
    _d = f"{WR}/run_{_r}_r8/steps"
    CASES.append((f"dropin_{_r.lower()}_r8_fp64_cpu", "cpu_dp", f"dropin:{_d}", ["suite.streams=0"],
                  {d: f"{_d}/wrfout_{d}_{_D}_00:00:00" for d in _DOMS[:2]}, 180,
                  {f"{d}.{v}": 0.0 for d in _DOMS[:2] for v in ("U", "W", "THM", "QV", "MU")}))
    DATA[CASES[-1][0]] = "nest_data.tar,v05_files_data.tar,v05_files_links.tar"
# a history interval between two of its steps (600 s, step 180 s: records at 0, 720, 1260, 1800, ... s): WRF's IEV run of 1 h
# (82_ieva.py), real*8 and real*4
for _fl, _key, _t in (("r8", "cpu_dp", "r8_fp64_cpu"), ("r4", "cpu_sp", "fp32_cpu")):
    _d = f"{WR}/run_IEV_{_fl}"
    CASES.append((f"dropin_iev600_{_t}", _key, f"dropin:{_d}", ["suite.streams=0"], f"{_d}/wrfout_d01_{_D}_00:00:00", 3600, _T))
    DATA[CASES[-1][0]] = "ieva_data.tar"
# the nests' real*8 runs in a tar of their own
DATA.update({f"dropin_{r}_r8_fp64_cpu": "p03xn_data.tar" for r in ("p03xw", "p03xa")})
# the suite case of each drop-in case's physics and domains (tools/verified_combos.py), by the run's name; else P4
_LIKE = {"p03e": "n3t20", "p03er": "n3t20", "p03h": "n3t20", "p03xw": "n3t20", "p03xa": "adn3",
         "p03xtr": "n3", "n2s1": "n2s1", "n2s2": "n2s2", "iev600": "iev"}


def _like(name, key):
    run, sp = name.split("_")[1], key == "cpu_sp"
    fixed = {"p03xqw": "ideal_quarter_ss_fp32_cpu", "p03yq": "ideal_quarter_ss_fp32_cpu", "p03d": "real_a09_r8_fp64_cpu_1h", "p03xd": "real_a09_r8_fp64_cpu_1h"}
    if run == "p03xa" and not sp:
        return "real_adn3b_r8_fp64_cpu_1h"
    return fixed.get(run) or f"real_{_LIKE.get(run, 'p4')}_" + ("fp32_cpu" if sp else "r8_fp64_cpu")


# Neither set of new GPU twins is verification evidence until run (verified_combos.suite_legs).
GPU_NOT_RUN = {c[0] for c in CASES if c[1] in ("cpu_dp", "cpu_sp")}
for _cpu in list(CASES):
    if _cpu[1] == "cpu_dp":
        _name = _cpu[0].replace("_fp64_cpu", "_fp64_cuda", 1)
        CASES.append((_name, "cuda_dp") + _cpu[2:])
        DATA[_name] = DATA[_cpu[0]]
DROPIN_LIKE = {c[0]: _like(c[0], c[1]) for c in CASES}
