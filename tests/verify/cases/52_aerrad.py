# SPDX-License-Identifier: GPL-3.0-or-later
"""RRTMG's cloud and surface shortwave options of radiation_driver (phys/module_radiation_driver.F): ICL3 = P4
(WSM6, Kain-Fritsch, YSU, Noah, RRTMG) in daylight (06 UTC) with icloud = 3 (cal_cldfra3: G. Thompson's scale-aware
cloud fraction, which also adds sub-grid cloud water and ice to the qc / qi the radiation sees), ICL2 = the same with
icloud = 2 (cal_cldfra2: 0 or 1 by the condensate), SWI1 = the same with swint_opt = 1 and radt = 7 (the surface
shortwave SWDOWN / GSW / SWDDIR / SWDDNI / SWDDIF interpolated in the cosine of the solar zenith angle on every step
between the radiation steps), AER1 = the same with aer_opt = 1 (the Tegen monthly climatology of six aerosol types,
aerosol*.formatted, in the RRTMG shortwave: aerosol_in, aer_time_int, aer_p_int, rrtmg_sw's iaer = 6; AODTOT in
wrfrst), AER2 = the same with aer_opt = 2 (calc_aerosol_rrtmg_sw with the namelist defaults: AOD 0.12 at 550 nm,
Angstrom exponent 1.3, single scattering albedo 0.85, asymmetry 0.9, the exponential profile of aod_profiler; rrtmg_sw's
iaer = 10; AOD5502D, ANGEXP2D, AERSSA2D, AERASY2D, AOD5503D in wrfrst), AER2S = aer_opt = 2 with AOD 0.3, aer_type 3
and aer_angexp_opt = aer_ssa_opt = aer_asy_opt = 3 (the Shettle-Fenn tables interpolated in the relative humidity). Each against its WRF v4.8.0 run on real.exe's input from run_P4_r8's met_em files
(tests/verify/refs/aerrad_refs.txt): real*8 (3 steps, history every step; 1 h, history every 10 min; ICL3, SWI1 and
AER1 also 1 h restarted at 30 min, their wrfrst identical to WRF's: SWI1's at 30 min lies between two radiation steps, so the
resumed run reads BB, BX, GG, GX, COSZEN_REF, SWDOWN_REF and SWDDIR_REF from it) and real*4 (FP32 identity: 3 steps
and 1 h, each also a cuda_sp_id case).

CASES: see tests/verify/cases/__init__.py."""
from cases.common import WR  # noqa: F401

_D = "2026-10-12_06:00:00"
_T = {"U": 0.0, "V": 0.0, "W": 0.0, "PH": 0.0, "THM": 0.0, "QV": 0.0, "MU": 0.0, "QCLOUD": 0.0, "QRAIN": 0.0,
      "QICE": 0.0, "CLDFRA": 0.0, "SWDOWN": 0.0, "GLW": 0.0, "TSK": 0.0, "HFX": 0.0, "RAINNC": 0.0}
_1H = ["run.run_time=3600", "output.out_interval=10", "output.diag_interval=10"]

CASES = []
for _n, _rst in (("ICL3", True), ("ICL2", False), ("SWI1", True), ("AER1", True), ("AER2", True), ("AER2S", True)):
    _run, _c, _cfg = f"{WR}/run_{_n}_r8", _n.lower(), f"configs/real_{_n.lower()}_r8.ini"
    CASES += [
        (f"real_{_c}_r8_fp64_cpu", "cpu_dp", _cfg, [], f"{_run}/steps/wrfout_d01_{_D}", 180, _T),
        (f"real_{_c}_r8_fp64_cpu_1h", "cpu_dp", _cfg, ["real.dir=" + _run] + _1H, f"{_run}/wrfout_d01_{_D}", 3600, _T),
    ]
    if _rst:
        CASES.append((f"real_{_c}_r8_fp64_cpu_1h_rst", "cpu_dp", _cfg,
                      ["real.dir=" + _run] + _1H + ["suite.restart_at=1800"], f"{_run}/wrfout_d01_{_D}", 3600, _T))
# CUDA FP64 twins (tolerance 0) of the CPU cases that are not restarted: the same configuration, overrides, reference
# and variables, kind cuda_dp
CASES += [(c[0].replace("_fp64_cpu", "_fp64_cuda"), "cuda_dp") + tuple(c[2:]) for c in list(CASES)
          if c[1] == "cpu_dp" and not c[0].endswith("_rst")]

STATUS = [
    ('ICL3', 'P4 at 06 UTC with icloud 3 (cal_cldfra3, Thompson\'s cloud fraction; restarted at 30 min)', '1 h'),
    ('ICL2', 'P4 at 06 UTC with icloud 2 (cal_cldfra2)', '1 h'),
    ('SWI1', 'P4 at 06 UTC with swint_opt 1 and radt 7 (surface shortwave interpolated between the radiation steps; '
             'restarted at 30 min)', '1 h'),
    ('AER1', 'P4 at 06 UTC with aer_opt 1 (Tegen aerosol climatology in the RRTMG shortwave; restarted at 30 min)', '1 h'),
    ('AER2', 'P4 at 06 UTC with aer_opt 2 (the namelist\'s constant AOD, Angstrom exponent, SSA and asymmetry in the RRTMG '
             'shortwave; restarted at 30 min)', '1 h'),
    ('M28', 'P4 at 06 UTC with the aerosol-aware Thompson (mp_physics 28; WRF r8d8; restarted at 30 min)', '1 h'),
    ('AER3', 'M28 with aer_opt 3 (gt_aod of QNWFA / QNIFA, spectral properties from the relative humidity; restarted '
             'at 30 min)', '1 h'),
    ('AER2S', 'P4 at 06 UTC with aer_opt 2, aer_type 3 and aer_angexp_opt / aer_ssa_opt / aer_asy_opt 3 (spectral '
              'properties from the relative humidity; restarted at 30 min)', '1 h'),
]

DATA = {c[0]: 'aerrad_data.tar' for c in CASES}

# ICL3, ICL2, SWI1 and AER1 in FP32 against WRF real*4 (the same lines of aerrad_refs.txt, flavor r4: real*4 real.exe and
# wrf.exe): 3 steps (history every step) and 1 h; each also a cuda_sp_id case
_FP32 = []
for _n in ("ICL3", "ICL2", "SWI1", "AER1", "AER2", "AER2S"):
    _R4, _c = f"{WR}/run_{_n}_r4", _n.lower()
    _FP32 += [
        (f"real_{_c}_fp32_cpu", "cpu_sp", f"configs/real_{_c}_r8.ini", ["real.dir=" + f"{_R4}/steps"],
         f"{_R4}/steps/wrfout_d01_{_D}", 180, _T),
        (f"real_{_c}_fp32_cpu_1h", "cpu_sp", f"configs/real_{_c}_r8.ini", ["real.dir=" + _R4] + _1H,
         f"{_R4}/wrfout_d01_{_D}", 3600, _T),
    ]
CASES += _FP32
DATA.update({c[0]: 'aerrad_data.tar' for c in _FP32})
# AER1's run directories also need the Tegen climatology aerosol*.formatted (real copies, aerrad_tables.tar)
DATA.update({n: 'aerrad_data.tar,aerrad_tables.tar' for n in DATA if '_aer1_' in n})
# M28 (P4 with the aerosol-aware Thompson, mp_physics = 28, aer_opt = 0) and AER3 (the same with aer_opt = 3: gt_aod
# and calc_aerosol_rrtmg_sw) against WRF r8d8 (Thompson's DOUBLE PRECISION): FP64 only (aer_opt = 3 is refused in
# FP32); 3 minutes, 1 h, 1 h restarted at 30 min, and CUDA FP64 twins of the first two
# (AER3 also compares TAOD5502D, gt_aod's 550 nm AOD, a history field (Registry rh); TAOD5503D is restart-only (r),
# compared in the _rst case's wrfrst)
for _n in ("M28", "AER3"):
    _run, _c, _cfg = f"{WR}/run_{_n}_r8d8", _n.lower(), f"configs/real_{_n.lower()}_r8d8.ini"
    _v = dict(_T, TAOD5502D=0.0) if _n == "AER3" else _T
    _new = [
        (f"real_{_c}_r8d8_fp64_cpu", "cpu_dp", _cfg, [], f"{_run}/steps/wrfout_d01_{_D}", 180, _v),
        (f"real_{_c}_r8d8_fp64_cpu_1h", "cpu_dp", _cfg, ["real.dir=" + _run] + _1H, f"{_run}/wrfout_d01_{_D}", 3600, _v),
        (f"real_{_c}_r8d8_fp64_cpu_1h_rst", "cpu_dp", _cfg, ["real.dir=" + _run] + _1H + ["suite.restart_at=1800"],
         f"{_run}/wrfout_d01_{_D}", 3600, _v),
    ]
    _new += [(c[0].replace("_fp64_cpu", "_fp64_cuda"), "cuda_dp") + tuple(c[2:]) for c in _new[:2]]
    CASES += _new
    DATA.update({c[0]: 'aerrad3_data.tar' for c in _new})
# AER2 / AER2S (aer_opt = 2): their own references
DATA.update({n: 'aerrad2_data.tar' for n in DATA if '_aer2_' in n or '_aer2s_' in n})
