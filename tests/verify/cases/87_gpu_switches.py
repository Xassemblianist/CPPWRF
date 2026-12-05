# SPDX-License-Identifier: GPL-3.0-or-later
"""GPU run-time switches with a permanent arm: cases of other groups run again with a switch of the CUDA builds set
(suite.env=NAME=VALUE in the --set list: the run's environment, wrf_suite.case_env), against the same WRF reference
at tolerance 0. A switch selects another form of the same computation (the same bits by construction and by its unit
test); its arm keeps that form exercised by the GPU suite until the switch is deleted.

CPPWRF_LW_BANDSWEEP (src/phys/ra_rrtmg_lw/rrtmg_lw_batch.cpp; tests/unit/test_lw_bandsweep.cpp): RRTMG LW's rtrnmc
per (column, band) with the levels outer, 1 = rrtmg_lw_bandsweep, 2 = rrtmg_lw_bandsweep2 (the band's g-points in
registers), 0 = per g-point (KLwGpoint + KLwLevel); default 2 in the CUDA FP32 identity build, 0 in the others. Arms:
the FP32 identity build (whose plain cases run form 2) on P4 (WSM6 clouds, McICA maximum-random overlap; forms 0 and 1)
and ICL3 (icloud 3, 06 UTC; form 0); the FP64 build on P4 and on the McICA overlap cases
OVL1 (random), OVL3 (maximum), OVL4I (exponential, idcor 1), OVL5 (exponential-random) of 69_coverage.py. No WRF
real*4 run of an OVL configuration exists, so the overlaps other than maximum-random have FP64 arms only.

CPPWRF_SW_GATHER (src/phys/ra_rrtmg_sw/rrtmg_sw_batch.cpp; tests/unit/test_sw_gather.cpp): RRTMG SW's g-point kernel
with layer-chunk gathers (rrtmg_sw_gpoint_gather) at 1; default 0 = rrtmg_sw_gpoint. Arms (daylight: the 06 UTC
cases of 52_aerrad.py): ICL3 (icloud 3) and AER1 (aer_opt 1: the aerosol arrays) in the FP32 identity build, AER1 in
the FP64 build.

CASES: see tests/verify/cases/__init__.py. Each case is NAME_lwbsV (NAME_swgV): the case NAME with
suite.env=CPPWRF_LW_BANDSWEEP=V (CPPWRF_SW_GATHER=V) added (same configuration, reference, time, tolerances and data);
a cpu_sp NAME gives its cuda_sp_id case."""
import importlib.util
import os

_DIR = os.path.dirname(os.path.abspath(__file__))


def _load(name):
    path = os.path.join(_DIR, name)
    spec = importlib.util.spec_from_file_location(f"cases._sw_{name[:-3]}", path)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


_G = [_load(n) for n in ("20_p2_p4.py", "52_aerrad.py", "69_coverage.py")]
_BASE = {c[0]: c for g in _G for c in g.CASES}
_BASE_DATA = {n: t for g in _G for n, t in getattr(g, "DATA", {}).items()}


def _id_name(n):  # cases/__init__.py's cuda_sp_id name of a cpu_sp case
    return n.replace("_cpu", "_cuda_id", 1) if "_cpu" in n else n + "_cuda_id"


# (base case, switch, value, suffix); a cpu_sp base: its cuda_sp_id case
_LWBS = [("real_p4_fp32_cpu_1h", 1), ("real_p4_fp32_cpu_1h", 0), ("real_icl3_fp32_cpu_1h", 0),
         ("real_p4_r8_fp64_cuda_1h", 2), ("real_ovl1_r8_fp64_cuda_1h", 1)]
_LWBS += [(f"real_{t}_r8_fp64_cuda_1h", 2) for t in ("ovl1", "ovl3", "ovl4i", "ovl5")]
_ARMS = [(n, "CPPWRF_LW_BANDSWEEP", v, "lwbs") for n, v in _LWBS]
_ARMS += [(n, "CPPWRF_SW_GATHER", 1, "swg") for n in ("real_icl3_fp32_cpu_1h", "real_aer1_fp32_cpu_1h",
                                                       "real_aer1_r8_fp64_cuda_1h")]

CASES, DATA = [], {}
for _n, _env, _v, _sfx in _ARMS:
    _c = _BASE[_n]
    _name, _key = (_id_name(_n), "cuda_sp_id") if _c[1] == "cpu_sp" else (_n, _c[1])
    CASES.append((f"{_name}_{_sfx}{_v}", _key, _c[2], list(_c[3]) + [f"suite.env={_env}={_v}"], _c[4], _c[5],
                  dict(_c[6])))
    DATA[f"{_name}_{_sfx}{_v}"] = _BASE_DATA[_n]
