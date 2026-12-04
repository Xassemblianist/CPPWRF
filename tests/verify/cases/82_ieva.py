# SPDX-License-Identifier: GPL-3.0-or-later
"""Implicit-explicit vertical advection (IEVA, &dynamics zadvect_implicit = 1: WRF's dyn_em/module_ieva_em.F on the
last RK stage, w_damp's threshold w_crit_cfl; src/dyn/ieva.hpp), each against its WRF v4.8.0 run (wrfref workflow of
Xassemblianist/cppwrf-data, tags ieva-20261202T1857Z (steps/: 3 steps with history every step; data ieva_data.tar) and ievah-20261202T2103Z
(1 h with history every 15 min = 5 steps, the *H directories; data ieva2_data.tar); dt = 180 s on 15 km, 12 s/km with
reasonable_time_step_ratio = 13, w_crit_cfl = 2.0):
  IEV: the physics of WRF's test/em_real/namelist.input.IEVA.4km (Thompson, RRTMG radt 10, sf_sfclay 1, Noah, YSU, no
       cumulus, monotonic moist and scalar advection: advect_scalar_mono's ieva_corr) on the P6 inputs; real*8 -double-8
       (Thompson) and real*4 (inputs of run_P6_cpu_sp, the r4 build's RRTMG tables and P4's ozone files, directory
       base_P6R4); IEVR: IEV with wrfrst at 30 min, resumed from it (WRF's run in two parts, run.segment = 1800);
       dropin_iev: WRF's IEV run directory (its namelist.input with zadvect_implicit and reasonable_time_step_ratio)
       run by the drop-in wrf.exe;
  IEVK: the P4 physics (WSM6, Kain-Fritsch: RQVFTEN from the implicit tendency, RRTMG, YSU, Noah) with
       positive-definite advection on the P4 inputs; real*8 and real*4 (base_P4R4).

CASES: see tests/verify/cases/__init__.py."""
from cases.common import WR  # noqa: F401

_D = "2026-10-12_00:00:00"
_T = {"U": 0.0, "V": 0.0, "W": 0.0, "PH": 0.0, "THM": 0.0, "QV": 0.0, "MU": 0.0, "QCLOUD": 0.0, "QRAIN": 0.0,
      "QICE": 0.0, "QSNOW": 0.0, "QGRAUP": 0.0, "TSK": 0.0, "HFX": 0.0, "T2": 0.0, "RAINNC": 0.0}
_1H = ["run.run_time=3600", "output.out_interval=5", "output.diag_interval=5"]

CASES = []
for _tag, _dir in (("iev", "IEV"), ("ievk", "IEVK")):
    _cfg = f"configs/real_{_tag}_r8.ini"
    _r8, _r4 = f"{WR}/run_{_dir}_r8", f"{WR}/run_{_dir}_r4"  # steps/
    _h8, _h4 = f"{WR}/run_{_dir}H_r8", f"{WR}/run_{_dir}H_r4"  # 1 h
    CASES += [
        # 3 steps (history every step) and 1 h, CPU FP64; the 1 h run on the GPU (FP64)
        (f"real_{_tag}_r8_fp64_cpu", "cpu_dp", _cfg, [], f"{_r8}/steps/wrfout_d01_{_D}", 540, _T),
        (f"real_{_tag}_r8_fp64_cpu_1h", "cpu_dp", _cfg, [f"real.dir={_h8}"] + _1H, f"{_h8}/wrfout_d01_{_D}", 3600, _T),
        (f"real_{_tag}_r8_fp64_cuda_1h", "cuda_dp", _cfg, [f"real.dir={_h8}"] + _1H, f"{_h8}/wrfout_d01_{_D}", 3600,
         _T),
        # CPU FP32 against WRF real*4, bit for bit (and, derived, the CUDA FP32 identity build: _cuda_id)
        (f"real_{_tag}_fp32_cpu", "cpu_sp", _cfg, [f"real.dir={_r4}/steps"], f"{_r4}/steps/wrfout_d01_{_D}", 540, _T),
        (f"real_{_tag}_fp32_cpu_1h", "cpu_sp", _cfg, [f"real.dir={_h4}"] + _1H, f"{_h4}/wrfout_d01_{_D}", 3600, _T),
    ]
# restart: CPPWRF stops at 30 min, writes wrfrst (compared with WRF's) and resumes from it, against WRF's run in two
# parts (run.segment = 1800)
CASES += [
    ("real_ievr_r8_fp64_cpu_1h_rst", "cpu_dp", "configs/real_iev_r8.ini",
     [f"real.dir={WR}/run_IEVRH_r8"] + _1H + ["suite.restart_at=1800"], f"{WR}/run_IEVRH_r8/wrfout_d01_{_D}", 3600,
     _T),
    # the drop-in wrf.exe in WRF's own run directory: the namelist translation (zadvect_implicit, w_crit_cfl,
    # reasonable_time_step_ratio) and the model
    ("dropin_iev_r8_fp64_cpu", "cpu_dp", f"dropin:{WR}/run_IEV_r8/steps", [], f"{WR}/run_IEV_r8/steps/wrfout_d01_{_D}",
     540, _T),
]

STATUS = [
    ("IEV", "implicit-explicit vertical advection (zadvect_implicit 1, w_crit_cfl 2) with the physics of WRF's "
            "namelist.input.IEVA.4km (Thompson, RRTMG, YSU, Noah; monotonic advection), dt 180 s on 15 km; "
            "restarted at 30 min (IEVR)", "1 h"),
    ("IEVK", "IEVA with the P4 physics (WSM6, Kain-Fritsch, RRTMG, YSU, Noah; positive-definite advection), dt 180 s",
     "1 h"),
]

DATA = {c[0]: "ieva2_data.tar" if "_1h" in c[0] else "ieva_data.tar" for c in CASES}

# the suite case of the drop-in case's physics and domains (tools/verified_combos.py)
DROPIN_LIKE = {"dropin_iev_r8_fp64_cpu": "real_iev_r8_fp64_cpu"}
