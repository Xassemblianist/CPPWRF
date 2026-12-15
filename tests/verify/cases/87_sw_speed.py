# SPDX-License-Identifier: GPL-3.0-or-later
"""RRTMG SW's optional g-point / level forms of the GPU batch (src/phys/ra_rrtmg_sw/rrtmg_sw_batch.cpp RrtmgSwBatch,
rrtmg_sw_stages.hpp; tests/unit/test_sw_speed.cpp, test_sw_batch_speed.cpp), off by default, as cases of other groups
run again with the switches set (suite.env=NAME=VALUE: the run's environment), against the same WRF reference at
tolerance 0. Only the GPU builds run RrtmgSwBatch (CPU builds: rrtmg_sw_column, which has no such forms), so the arms
are cuda_dp and cuda_sp_id cases only (as 87_gpu_switches.py):
  CPPWRF_SW_SFCDIR=1: the direct-beam contributions (ccdd / cfdd) stored at the surface only, and the direct, UV and
    near-IR sums formed at the surface only (the surface diagnostics SWDDIR, SWDDIF, SWDDIRC, SWVISDIR, SWVISDIF,
    SWNIRDIR, SWNIRDIF and SWDOWN's direct part read nothing else); the batch's work arrays 2 x nlayers x 112 values
    per column smaller (so other column chunks);
  CPPWRF_SW_REUSE=1: without aerosols, the clear-sky layers within reftra_sw_g0's conditions skip the operations
    whose results are known (zg = 0: no delta scaling; the direct beam's exponential computed once); the builds with
    CPPWRF_LOCAL_ROUNDING (FP64, FP32 identity; not the fast CUDA FP32 build). With aerosols it is not taken.
Both up to 48 layers (the batch's <48> stages); above, the default forms.

Arms. Daylight (06 UTC: 52_aerrad.py's ICL3, ICL2, SWI1, AER1, AER2, AER3): in both builds ICL3 (icloud 3) with both
switches, with each alone; ICL2, SWI1 (swint_opt 1: SWDDIR / SWDDNI / SWDDIF), AER1 / AER2 (aer_opt 1 / 2: the
aerosol arrays, kSwSfcDir only) with both; FP64 AER3 (aer_opt 3) with both. The g-point kernel's forms: the FP64
build's default is KSwGpoint without launch padding, the FP32 identity build's KSwGpointGather with 16 KB: ICL3 with
both and CPPWRF_SW_GATHER=1 (FP64 gathers), CPPWRF_SW_GPOINT_PAD=16 (FP64 padding), CPPWRF_SW_GATHER=0 (FP32 identity
KSwGpoint, padded) and CPPWRF_SW_GPOINT_PAD=0 (FP32 identity gathers unpadded). ICL3 with both and
CPPWRF_DEVICE_MEMORY_MIB=512 (several column chunks of the smaller layout) in both builds; ICL3 with both on 2 x 2
tiles (FP64). At 00 UTC (P4 inputs, night: the per-column stages' layout offsets and the night columns): P4 with both
in both builds; OVL4I and OVL5 (cldovrlp 4 / 5: mcalpha, after the smaller ccdd / cfdd in the layout) and L90P4 (90
layers: the default forms, rrtmg_sw_speed_flags) with both (FP64; no WRF real*4 runs of these).

CASES: NAME[_tLAYOUT]_SFX with SFX swsr1 (both switches), swsf1 (CPPWRF_SW_SFCDIR), swru1 (CPPWRF_SW_REUSE),
swsrg1 / swsrg0 (both, CPPWRF_SW_GATHER=1 / 0), swsrp16 / swsrp0 (both, CPPWRF_SW_GPOINT_PAD=16 / 0), swsrm512 (both,
CPPWRF_DEVICE_MEMORY_MIB=512); a cpu_sp NAME gives its cuda_sp_id case
(real_x_fp32_cpu_1h -> real_x_fp32_cuda_id_1h)."""
import importlib.util
import os

_DIR = os.path.dirname(os.path.abspath(__file__))


def _load(name):
    path = os.path.join(_DIR, name)
    spec = importlib.util.spec_from_file_location(f"cases._swspeed_{name[:-3]}", path)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


_G = [_load(n) for n in ("20_p2_p4.py", "52_aerrad.py", "69_coverage.py", "74_levels.py")]
_BASE = {c[0]: c for g in _G for c in g.CASES}
_BASE_DATA = {n: t for g in _G for n, t in getattr(g, "DATA", {}).items()}


def _id_name(n):  # cases/__init__.py's cuda_sp_id name of a cpu_sp case
    return n.replace("_cpu", "_cuda_id", 1) if "_cpu" in n else n + "_cuda_id"


_SR = (("CPPWRF_SW_SFCDIR", 1), ("CPPWRF_SW_REUSE", 1))
_FORMS = {"swsr1": _SR, "swsf1": (("CPPWRF_SW_SFCDIR", 1),), "swru1": (("CPPWRF_SW_REUSE", 1),),
          "swsrg1": _SR + (("CPPWRF_SW_GATHER", 1),), "swsrg0": _SR + (("CPPWRF_SW_GATHER", 0),),
          "swsrp16": _SR + (("CPPWRF_SW_GPOINT_PAD", 16),), "swsrp0": _SR + (("CPPWRF_SW_GPOINT_PAD", 0),),
          "swsrm512": _SR + (("CPPWRF_DEVICE_MEMORY_MIB", 512),)}
_DP = "r8_fp64_cuda_1h"
_ID = "fp32_cpu_1h"  # a cpu_sp base: its cuda_sp_id case
# (base case, suffix[, tiles layout])
_ARMS = []
for _b in (_DP, _ID):
    _ARMS += [(f"real_icl3_{_b}", s) for s in ("swsr1", "swsf1", "swru1", "swsrm512")]
    _ARMS += [(f"real_{t}_{_b}", "swsr1") for t in ("icl2", "swi1", "aer1", "aer2", "p4")]
_ARMS += [("real_aer3_r8d8_fp64_cuda_1h", "swsr1")]
_ARMS += [(f"real_icl3_{_DP}", s) for s in ("swsrg1", "swsrp16")]
_ARMS += [(f"real_icl3_{_ID}", s) for s in ("swsrg0", "swsrp0")]
_ARMS += [(f"real_icl3_{_DP}", "swsr1", "2x2")]
_ARMS += [(f"real_{t}_{_DP}", "swsr1") for t in ("ovl4i", "ovl5")] + [("real_l90p4_r8_fp64_cuda_10m", "swsr1")]

CASES, DATA = [], {}
for _n, _sfx, *_lay in _ARMS:
    _c = _BASE[_n]
    _name, _key = (_id_name(_n), "cuda_sp_id") if _c[1] == "cpu_sp" else (_n, _c[1])
    assert _key in ("cuda_dp", "cuda_sp_id"), _n
    _tiles = [f"run.tiles={_lay[0]}"] if _lay else []
    _name += (f"_t{_lay[0]}" if _lay else "") + f"_{_sfx}"
    _envs = [f"suite.env={e}={v}" for e, v in _FORMS[_sfx]]
    CASES.append((_name, _key, _c[2], list(_c[3]) + _tiles + _envs, _c[4], _c[5], dict(_c[6])))
    DATA[_name] = _BASE_DATA[_n]
