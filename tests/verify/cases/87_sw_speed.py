# SPDX-License-Identifier: GPL-3.0-or-later
"""RRTMG SW's optional g-point / level forms (src/phys/ra_rrtmg_sw/rrtmg_sw_stages.hpp, rrtmg_sw_batch.cpp;
tests/unit/test_sw_speed.cpp), off by default in every build, as cases of 52_aerrad.py run again with the switch set
(suite.env=NAME=VALUE: the run's environment), against the same WRF reference at tolerance 0:
  CPPWRF_SW_SFCDIR=1: the direct-beam contributions (ccdd / cfdd) stored at the surface only, and the direct, UV and
    near-IR sums formed at the surface only (the surface diagnostics SWDDIR, SWDDIF, SWDDIRC, SWVISDIR, SWVISDIF,
    SWNIRDIR, SWNIRDIF and SWDOWN's direct part read nothing else); the batch's work arrays 2 x nlayers x 112 values
    per column smaller;
  CPPWRF_SW_REUSE=1: without aerosols, the clear-sky layers within reftra_sw_g0's conditions skip the operations
    whose results are known (zg = 0: no delta scaling; the direct beam's exponential computed once); the builds with
    CPPWRF_LOCAL_ROUNDING (not the fast CUDA FP32 build). With aerosols (AER1) it changes nothing.
Both up to 48 layers (the batch's <48> stages); above, the default forms.

Arms (06 UTC daylight, clouds): ICL3 (icloud 3) with both switches and with CPPWRF_SW_REUSE alone, ICL2 (icloud 2)
with both, SWI1 (swint_opt 1) with CPPWRF_SW_SFCDIR alone, AER1 (aer_opt 1: the aerosol arrays) with both; the CPU FP64
cases and their CUDA FP64 twins (cuda_dp). FP32 against WRF real*4: ICL3 and AER1 with both switches (cpu_sp; each
also a cuda_sp_id case by cases/__init__.py, the FP32 identity build's gathers: the gather forms), and ICL3 with both
and CPPWRF_SW_GATHER=1 on the CPU (the gather forms in the CPU FP32 build).

CASES: NAME_SFXV with SFX swsf (CPPWRF_SW_SFCDIR), swru (CPPWRF_SW_REUSE), swsr (both), swsrg (both and
CPPWRF_SW_GATHER), V the value."""
import importlib.util
import os

_DIR = os.path.dirname(os.path.abspath(__file__))


def _load(name):
    path = os.path.join(_DIR, name)
    spec = importlib.util.spec_from_file_location(f"cases._swspeed_{name[:-3]}", path)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


_G = _load("52_aerrad.py")
_BASE = {c[0]: c for c in _G.CASES}
_BASE_DATA = dict(_G.DATA)

_SF, _RU = ("CPPWRF_SW_SFCDIR",), ("CPPWRF_SW_REUSE",)
_SR = _SF + _RU
_SRG = _SR + ("CPPWRF_SW_GATHER",)
# (base case, switches, suffix)
_ARMS = []
for _b in ("r8_fp64_cpu_1h", "r8_fp64_cuda_1h"):
    _ARMS += [(f"real_icl3_{_b}", _SR, "swsr"), (f"real_icl3_{_b}", _RU, "swru"), (f"real_icl2_{_b}", _SR, "swsr"),
              (f"real_swi1_{_b}", _SF, "swsf"), (f"real_aer1_{_b}", _SR, "swsr")]
_ARMS += [("real_icl3_fp32_cpu_1h", _SR, "swsr"), ("real_aer1_fp32_cpu_1h", _SR, "swsr"),
          ("real_icl3_fp32_cpu_1h", _SRG, "swsrg")]

CASES, DATA = [], {}
for _n, _envs, _sfx in _ARMS:
    _c = _BASE[_n]
    _name = f"{_n}_{_sfx}1"
    CASES.append((_name, _c[1], _c[2], list(_c[3]) + [f"suite.env={e}=1" for e in _envs], _c[4], _c[5],
                  dict(_c[6])))
    DATA[_name] = _BASE_DATA[_n]
