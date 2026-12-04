# SPDX-License-Identifier: GPL-3.0-or-later
"""The lightning diagnostics (lightning_option, phys/module_lightning_driver.F): LTN1 / LTN2 = RADT (P6, Thompson,
do_radar_ref = 1) with the CRM Price and Rind 1992 flash rate from the maximum vertical velocity / the reflectivity
cloud top (cells of REFL_10CM > 20 dBZ, Boccippio's IC:CG partition: outside the CONUS box the prescribed ratio),
LTN1B = LTN1 with iccg_method 2 (IC:CG 2 / 3 outside the CONUS box), flashrate_factor 0.5, lightning_dt 120 s from
300 s, LTN3 = P6 with the lightning potential index (LPI), LTN11 = P4 with Grell-3D (cu_physics 5) and the CPM flash rate from its cloud top
(KTOP_DEEP). Each against its WRF v4.8.0 run (r8d8 for Thompson, r8 for P4; wrfref tags sevdiag-ltn and sevdiag-ltn1b, refs
tests/verify/refs/sevdiag_refs.txt; LTN2 with wrfrst at 30 and 60 min; LTN2R: LTN2 restarted at 30 min, tag sevdiag-ltn2r).

CASES: see tests/verify/cases/__init__.py."""
from cases.common import WR  # noqa: F401

_D = "2026-10-12_00:00:00"
_T = {"U": 0.0, "W": 0.0, "THM": 0.0, "QV": 0.0, "IC_FLASHCOUNT": 0.0, "CG_FLASHCOUNT": 0.0}
_1H = ["run.run_time=3600", "output.out_interval=10", "output.diag_interval=10"]
_B = ["phys.iccg_method=2", "phys.iccg_prescribed_num=2.", "phys.iccg_prescribed_den=3.", "phys.flashrate_factor=0.5",
      "phys.lightning_dt=120.", "phys.lightning_start_seconds=300."]

CASES = []
# (tag, config, its --set, variables, 3-step case, restarted 1 h case)
for _n, _cfg, _set, _t, _steps, _rst in (
        ("LTN1", "configs/real_radt_r8.ini", ["phys.lightning_option=1"], _T, True, False),
        ("LTN1B", "configs/real_radt_r8.ini", ["phys.lightning_option=1"] + _B, _T, False, False),
        ("LTN2", "configs/real_radt_r8.ini", ["phys.lightning_option=2"], _T, True, True),
        ("LTN3", "configs/real_p6_r8.ini", ["phys.lightning_option=3"], dict(_T, LPI=0.0), True, False),
        ("LTN11", "configs/real_p4_r8.ini", ["phys.cu_physics=5", "phys.lightning_option=11"], dict(_T, RAINC=0.0),
         True, False)):
    _c = _n.lower()
    _run = f"{WR}/run_{_n}_r8" if _n == "LTN11" else f"{WR}/run_{_n}_r8d8"
    if _steps:  # 3 steps, history (and so REFL_10CM) every step
        CASES.append((f"real_{_c}_r8_fp64_cpu", "cpu_dp", _cfg, ["real.dir=" + f"{_run}/steps"] + _set,
                      f"{_run}/steps/wrfout_d01_{_D}", 180, _t))
    CASES.append((f"real_{_c}_r8_fp64_cpu_1h", "cpu_dp", _cfg, ["real.dir=" + _run] + _set + _1H,
                  f"{_run}/wrfout_d01_{_D}", 3600, _t))
    if _rst:  # restarted at 30 min (its wrfrst identical to WRF's: LTNGACTTIME, the flash counts and rates), against
        # WRF's own run restarted at 30 min (run_<tag>R: wrf_ref_run.py run.segment=1800): REFL_10CM is no restart field,
        # so a restarted WRF has no reflectivity cells until the next history step and its counts differ from the
        # uninterrupted run's
        _rr = _run.replace(f"run_{_n}_", f"run_{_n}R_")
        CASES.append((f"real_{_c}_r8_fp64_cpu_1h_rst", "cpu_dp", _cfg,
                      ["real.dir=" + _rr] + _set + _1H + ["suite.restart_at=1800"], f"{_rr}/wrfout_d01_{_D}", 3600,
                      _t))
# LTN11C: LTN11 with cudt = 5 (Grell-3D every 5 steps, the CPM flash rate from the last cumulus step's KTOP_DEEP at
# every step), 1 h, and resumed at 30 min from CPPWRF's own restart file (which carries KTOP_DEEP) against the
# uninterrupted WRF run (wrfref tag rev173-20261204T0450Z, flavor r8; data rev173_data.tar)
_LC = f"{WR}/run_LTN11C_r8"
_LCSET = ["phys.cu_physics=5", "phys.lightning_option=11", "phys.cudt=5"]
_LTN11C = [
    ("real_ltn11c_r8_fp64_cpu_1h", "cpu_dp", "configs/real_p4_r8.ini", ["real.dir=" + _LC] + _LCSET + _1H,
     f"{_LC}/wrfout_d01_{_D}", 3600, dict(_T, RAINC=0.0)),
    ("real_ltn11c_r8_fp64_cpu_1h_nrst", "cpu_dp", "configs/real_p4_r8.ini",
     ["real.dir=" + _LC] + _LCSET + _1H + ["suite.restart_at=1800", "suite.native_restart"],
     f"{_LC}/wrfout_d01_{_D}", 3600, dict(_T, RAINC=0.0)),
]
CASES += _LTN11C
# CUDA FP64 twins (tolerance 0) of the 1 h cases: the same configuration, reference and variables
CASES += [(c[0].replace("_fp64_cpu", "_fp64_cuda"), "cuda_dp") + tuple(c[2:]) for c in list(CASES)
          if c[1] == "cpu_dp" and c[0].endswith("_1h")]

STATUS = [
    ('LTN1 / LTN2',
     'RADT (P6, Thompson, do_radar_ref 1) with lightning_option 1 / 2 (CRM Price and Rind 1992 from w_max / the '
     'reflectivity cloud top; IC_FLASHCOUNT, CG_FLASHCOUNT; LTN2 restarted at 30 min)', '3 steps, 1 h'),
    ('LTN1B', 'LTN1 with iccg_method 2 (IC:CG 2 / 3), flashrate_factor 0.5, lightning_dt 120 s from 300 s', '1 h'),
    ('LTN3', 'P6 with lightning_option 3 (lightning potential index LPI)', '3 steps, 1 h'),
    ('LTN11', 'P4 with Grell-3D and lightning_option 11 (CPM Price and Rind 1992 from KTOP_DEEP)', '3 steps, 1 h'),
    ('LTN11C', 'LTN11 with cudt = 5; resumed at 30 min from CPPWRF\'s own restart file', '1 h'),
]

DATA = {c[0]: 'rev173_data.tar' if c[0].startswith('real_ltn11c_') else
        'sevdiag2_data.tar' if c[0].endswith('_rst') else 'sevdiag_data.tar' for c in CASES}
