# SPDX-License-Identifier: GPL-3.0-or-later
"""Stochastic physics (&stoch; WRF's dyn_em/module_stoch.F: the pattern generators, FFTPACK5's complex backward
transforms and gfortran's random numbers; src/phys/stoch) on the P4 physics (WSM6, Kain-Fritsch, RRTMG, YSU, Noah),
dt 60 s on 15 km, against WRF v4.8.0 real*4 runs on the inputs of run_P4_cpu_sp (wrfref workflow of
Xassemblianist/cppwrf-data, tags stoch1-20261202T214758Z and stoch2-20261202T214802Z, flavor r4, base_P4R4; data
stoch_data.tar): steps/ = 3 steps with history every step, the 1 h runs history every 10 min. FP32 only: WRF's -r8
build passes its 8-byte REAL / 16-byte COMPLEX arrays to FFTPACK5's real(kind=4) cfft1i / cfft1b, so its patterns are
not a reference (the FP64 build refuses &stoch).
  STK: skebs = 1 (UPDATE_STOCH_TEN: streamfunction and potential temperature forcing);
  STKV: skebs = 1 with skebs_vertstruc = 1 (random phase in the vertical) and nens = 3;
  STP: sppt = 1 (perturb_physics_tend of the U, V, T and QV physics tendencies);
  STR: rand_perturb = 1 with rand_pert_vertstruc = 1 (the field RAND_PERT);
  SPP: spp = 1 (the patterns of spp_conv, spp_pbl (vertstruc_spp_pbl = 1) and spp_lsm; WRF 4.8.0's P4 schemes read
       none of them);
  STA: all of them at once; STAR: STA with wrfrst at 30 min, WRF's run resumed from it (run.segment = 1800): CPPWRF
       writes wrfrst at 30 min (compared with WRF's: the spectral coefficients and seeds) and resumes from it.

CASES: see tests/verify/cases/__init__.py."""
from cases.common import WR  # noqa: F401

_D = "2026-10-12_00:00:00"
_T = {"U": 0.0, "V": 0.0, "W": 0.0, "PH": 0.0, "THM": 0.0, "QV": 0.0, "MU": 0.0, "QCLOUD": 0.0, "QRAIN": 0.0,
      "RAINC": 0.0, "RAINNC": 0.0, "T2": 0.0, "HFX": 0.0, "TSK": 0.0}
_1H = ["run.run_time=3600", "output.out_interval=10", "output.diag_interval=10"]
_CFG = "configs/real_p4_r8.ini"
_ON = {
    "stk": ["stoch.skebs=1"],
    "stkv": ["stoch.skebs=1", "stoch.skebs_vertstruc=1", "stoch.nens=3"],
    "stp": ["stoch.sppt=1"],
    "str": ["stoch.rand_perturb=1", "stoch.rand_pert_vertstruc=1"],
    "spp": ["stoch.spp=1", "stoch.vertstruc_spp_pbl=1"],
    "sta": ["stoch.skebs=1", "stoch.sppt=1", "stoch.rand_perturb=1", "stoch.spp=1"],
}

CASES = []
for _tag, _on in _ON.items():
    _d = f"{WR}/run_{_tag.upper()}_r4"
    CASES += [
        # CPU FP32 against WRF real*4, bit for bit (and, derived, the CUDA FP32 identity build: _cuda_id)
        (f"real_{_tag}_fp32_cpu", "cpu_sp", _CFG, [f"real.dir={_d}/steps"] + _on, f"{_d}/steps/wrfout_d01_{_D}", 180,
         _T),
        (f"real_{_tag}_fp32_cpu_1h", "cpu_sp", _CFG, [f"real.dir={_d}"] + _on + _1H, f"{_d}/wrfout_d01_{_D}", 3600,
         _T),
    ]
# restart: CPPWRF stops at 30 min, writes wrfrst (compared with WRF's) and resumes from it, against WRF's run in two
# parts (run.segment = 1800)
CASES += [
    ("real_star_fp32_cpu_1h_rst", "cpu_sp", _CFG, [f"real.dir={WR}/run_STAR_r4"] + _ON["sta"] + _1H +
     ["suite.restart_at=1800"], f"{WR}/run_STAR_r4/wrfout_d01_{_D}", 3600, _T),
    # the drop-in wrf.exe in WRF's own run directory: the &stoch translation and the model
    ("dropin_sta_fp32_cpu", "cpu_sp", f"dropin:{WR}/run_STA_r4/steps", [], f"{WR}/run_STA_r4/steps/wrfout_d01_{_D}",
     180, _T),
]

DATA = {c[0]: "stoch_data.tar" for c in CASES}

# the suite case of the drop-in case's physics and domains (tools/verified_combos.py)
DROPIN_LIKE = {"dropin_sta_fp32_cpu": "real_sta_fp32_cpu"}
