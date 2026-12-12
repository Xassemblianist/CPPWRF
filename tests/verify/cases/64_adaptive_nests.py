# SPDX-License-Identifier: GPL-3.0-or-later
"""The adaptive time step on the two-way nest N3 (use_adaptive_time_step with max_dom 2, adaptation_domain 1): domain 1
adapts its step from its CFL numbers and steps to the history times; the nest adapts at its first step of each domain-1
step (solve_em: dtbc ~ 0) and rounds its step down to one that divides domain 1's evenly (adapt_timestep's
CEILING(parent%dt / dt), the parent's clock step / that count), keeping its lbc_fcx_gcx weights of its first step's
dt; the physics run by their activation times on every step (first_rk_step_part1 takes use_adaptive_time_step, not
solve_em's adapt_step_flag). ADN3 (configs/real_adn3_r8.ini: d01 60 s from 4 * dx, max_step_increase_pct 5 / 51) and ADN3B
(configs/real_adn3b_r8.ini: target_cfl 1.0 / 0.9, target_hcfl 0.84 / 0.7, max_step_increase_pct 25 / 51,
starting_time_step 50 / 15, max_time_step 90 / 30, min_time_step 30 / 8: the nest's first step 12.5 s) against WRF
v4.8.0 real*8 (wrfref, adtn_data.tar: run_ADN3_r8, run_ADN3B_r8) at tolerance 0 on both domains: 3 minutes with
history every minute (steps/) and 1 h with history every 10 min; ADN3R restarted at 30 min from its own wrfrst files
against WRF's run resumed at 30 min (run_ADN3S_r8: wrf_ref_run.py run.segment 1800, each part's own history files, so
the resumed leg's DT and START_DATE are WRF's resumed files'; WRF's resumed run starts with zero CFL maxima, so it is
not its uninterrupted run), the wrfrst files at 30 min against WRF's; CUDA FP64 twins; ADN3 in
FP32 against WRF real*4 (run_ADN3_r4 from run_N3_cpu_sp's real*4 inputs).

CASES: see tests/verify/cases/__init__.py."""
from cases.common import WR  # noqa: F401

_D = "2026-10-12_00:00:00"
_DOMS = ("d01", "d02")
_VARS = ("U", "V", "W", "PH", "MU", "THM", "QV", "QCLOUD", "QRAIN", "QICE", "QSNOW", "QGRAUP", "TSK", "HFX", "RAINC",
         "RAINNC")
_TOL = {f"{d}.{x}": 0.0 for d in _DOMS for x in _VARS}


def _refs(run):
    return {d: f"{run}/wrfout_{d}_{_D}" for d in _DOMS}


def _long(run):
    return ["run.run_time=3600", "real.dir=" + run, "phys.table_dir=" + run, "time.history_interval_s=600"]


CASES = []
for _tag, _cfg in (("adn3", "configs/real_adn3_r8.ini"), ("adn3b", "configs/real_adn3b_r8.ini")):
    _run = f"{WR}/run_{_tag.upper()}_r8"
    for _b in ("cpu", "cuda"):
        CASES += [
            (f"real_{_tag}_r8_fp64_{_b}", f"{_b}_dp", _cfg, [], _refs(f"{_run}/steps"), 180, _TOL),
            (f"real_{_tag}_r8_fp64_{_b}_1h", f"{_b}_dp", _cfg, _long(_run), _refs(_run), 3600, _TOL),
        ]
# ADN3R: restarted at 30 min (the first leg's wrfrst files against WRF's, the resumed leg against WRF's resumed run)
for _b in ("cpu", "cuda"):
    CASES.append((f"real_adn3r_r8_fp64_{_b}_1h", f"{_b}_dp", "configs/real_adn3_r8.ini",
                  _long(f"{WR}/run_ADN3S_r8") + ["suite.restart_at=1800"], _refs(f"{WR}/run_ADN3S_r8"), 3600, _TOL))
# ADTK: Tiedtke on d01 and none on d02 with cudt 5 (check_a_mundo's adaptive-step reset of cudt tests domain 1's
# cu_physics on every domain: cudt 0 on both, d02's wrfrst STEPCU 1; a nest's cu_physics is domain 1's or 0); 10 min,
# history and wrfrst every 5 min (suite.wrfrst), against WRF v4.8.0 real*8 (adtk_data.tar,
# tests/verify/refs/adtk_refs.txt)
_ADTK_VARS = _VARS + ("RTHCUTEN", "RQVCUTEN")
_run = f"{WR}/run_ADTK_r8"
for _b in ("cpu", "cuda"):
    CASES.append((f"real_adtk_r8_fp64_{_b}_10m", f"{_b}_dp", "configs/real_adn3_r8.ini",
                  ["run.run_time=600", "real.dir=" + _run, "phys.table_dir=" + _run, "time.history_interval_s=300",
                   "phys.cu_physics=6", "d02.phys_cu_physics=0", "phys.cudt=5", "restart.interval=300",
                   "suite.wrfrst"],
                  _refs(_run), 600, {f"{d}.{x}": 0.0 for d in _DOMS for x in _ADTK_VARS}))
# FP32 against WRF real*4 (each also a cuda_sp_id case)
CASES += [
    ("real_adn3_fp32_cpu", "cpu_sp", "configs/real_adn3_r8.ini",
     ["real.dir=" + f"{WR}/run_ADN3_r4/steps", "phys.table_dir=" + f"{WR}/run_ADN3_r4/steps"],
     _refs(f"{WR}/run_ADN3_r4/steps"), 180, _TOL),
    ("real_adn3_fp32_cpu_1h", "cpu_sp", "configs/real_adn3_r8.ini", _long(f"{WR}/run_ADN3_r4"),
     _refs(f"{WR}/run_ADN3_r4"), 3600, _TOL),
]

STATUS = [
    ('ADN3 / ADN3B / ADN3R', 'the two-way nest N3 with the adaptive time step (adaptation_domain 1: the nest\'s step '
     'divides its parent\'s), default and per-domain target_cfl, target_hcfl, max_step_increase_pct, starting / max / '
     'min_time_step; ADN3R restarted at 30 min against WRF\'s resumed run', '3 min, 1 h'),
    ('ADTK', 'ADN3 with Tiedtke on d01, none on d02 and cudt 5: cudt reset by domain 1\'s cu_physics on every domain; '
     'the wrfrst files too', '10 min'),
]

DATA = {c[0]: 'adtk_data.tar' if c[0].startswith("real_adtk") else 'adtn_data.tar' for c in CASES}
