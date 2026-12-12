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
with layer-chunk gathers (rrtmg_sw_gpoint_gather) at 1, rrtmg_sw_gpoint at 0; default 1 together with
CPPWRF_SW_GPOINT_PAD=16 in the CUDA FP32 identity build (whose plain cases run that form, in daylight and at night),
0 without padding in the others. Arms (daylight: the 06 UTC cases of 52_aerrad.py): ICL3 (icloud 3) and AER1 (aer_opt
1: the aerosol arrays) in the FP32 identity build with 0 (rrtmg_sw_gpoint with the default padding), AER1 in the
FP64 build with 1; AER1 in the FP32 identity build also with CPPWRF_SW_GPOINT_PAD=0 (the gathers without padding)
and with both switches 0 (swold0: the identity build's form before 1.8.3).

CPPWRF_LW_BANDSWEEP=2 also on L90P4 (89 layers, 74_levels.py: rrtmg_lw_bandsweep2 above 60 layers in the FP64 build).
CPPWRF_SW_GATHER=0 also on AER2 (aer_opt 2) in the FP32 identity build.

The other switches, each a non-default form of the same computation (the arms keep the A/B forms exercised), on P4
(WSM6, Kain-Fritsch, YSU, Noah, RRTMG: the schemes the switches select forms of) in the FP64 build and the FP32
identity build (whose plain cases run the default forms):
  CPPWRF_DEVICE_MEMORY_MIB=512 (backend.cpp device_work_budget: the device counted as 512 MiB, so the work buffers
    take several column chunks; also on MYNN, MYNN's column work in chunks), CPPWRF_KF_SWEEP=0 (KF's plain form),
  CPPWRF_DYN_GATHER=0 (the dynamics' level loops), CPPWRF_WSM6_LEAN=0, CPPWRF_YSU_LEAN=0 (the forms before the lean
    ones), CPPWRF_CU_OVERLAP=0 (cumulus on the main stream), CPPWRF_GRAPHS=0 (launches without CUDA graphs),
  CPPWRF_COLUMN_BLOCK=16x1 (half-warp column blocks), CPPWRF_KF_COLUMN_BLOCK=8x1 (KF's own column block),
  CPPWRF_HALO_OVERLAP=0 (2 x 2 tiles: the halo exchange without the interior overlap),
  CPPWRF_LW_GPOINT_PAD=16 (FP64: the per-g-point LW kernel with a launch pad; the FP32 identity build sweeps bands),
  CPPWRF_SW_GPOINT_PAD=16 (FP64, on AER1, 06 UTC daylight; 0 in the FP32 identity build, whose default is 16).

CASES: see tests/verify/cases/__init__.py. Each case is NAME_SFXV: the case NAME (with run.tiles=LAYOUT: NAME_tLAYOUT)
with suite.env=SWITCH=V added (same configuration, reference, time, tolerances and data); SFX: lwbs
(CPPWRF_LW_BANDSWEEP), swg (CPPWRF_SW_GATHER), mem, kfsw, dyng, wsm6l, ysul, cuov, graphs, colb, kfcolb, halov,
lwpad, swpad, swold (CPPWRF_SW_GATHER and CPPWRF_SW_GPOINT_PAD both set to V); a cpu_sp NAME gives its cuda_sp_id
case."""
import importlib.util
import os

_DIR = os.path.dirname(os.path.abspath(__file__))


def _load(name):
    path = os.path.join(_DIR, name)
    spec = importlib.util.spec_from_file_location(f"cases._sw_{name[:-3]}", path)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


_G = [_load(n) for n in ("20_p2_p4.py", "35_mynn.py", "52_aerrad.py", "69_coverage.py", "74_levels.py")]
_BASE = {c[0]: c for g in _G for c in g.CASES}
_BASE_DATA = {n: t for g in _G for n, t in getattr(g, "DATA", {}).items()}


def _id_name(n):  # cases/__init__.py's cuda_sp_id name of a cpu_sp case
    return n.replace("_cpu", "_cuda_id", 1) if "_cpu" in n else n + "_cuda_id"


# (base case, switch, value, suffix[, tiles layout]); a cpu_sp base: its cuda_sp_id case
_LWBS = [("real_p4_fp32_cpu_1h", 1), ("real_p4_fp32_cpu_1h", 0), ("real_icl3_fp32_cpu_1h", 0),
         ("real_p4_r8_fp64_cuda_1h", 2), ("real_ovl1_r8_fp64_cuda_1h", 1)]
_LWBS += [(f"real_{t}_r8_fp64_cuda_1h", 2) for t in ("ovl1", "ovl3", "ovl4i", "ovl5")]
_LWBS += [("real_l90p4_r8_fp64_cuda_10m", 2)]
_ARMS = [(n, "CPPWRF_LW_BANDSWEEP", v, "lwbs") for n, v in _LWBS]
# the FP32 identity build's default is CPPWRF_SW_GATHER=1 with CPPWRF_SW_GPOINT_PAD=16: its arms set the other form
_ARMS += [(n, "CPPWRF_SW_GATHER", 0, "swg") for n in ("real_icl3_fp32_cpu_1h", "real_aer1_fp32_cpu_1h",
                                                       "real_aer2_fp32_cpu_1h")]
_ARMS += [("real_aer1_r8_fp64_cuda_1h", "CPPWRF_SW_GATHER", 1, "swg")]
_P4 = ("real_p4_r8_fp64_cuda_1h", "real_p4_fp32_cpu_1h")
_ARMS += [(n, "CPPWRF_DEVICE_MEMORY_MIB", 512, "mem") for n in _P4 + ("real_mynn_fp32_cpu_1h",)]
_ARMS += [(n, env, v, sfx) for env, v, sfx in (
    ("CPPWRF_KF_SWEEP", 0, "kfsw"), ("CPPWRF_DYN_GATHER", 0, "dyng"), ("CPPWRF_WSM6_LEAN", 0, "wsm6l"),
    ("CPPWRF_YSU_LEAN", 0, "ysul"), ("CPPWRF_CU_OVERLAP", 0, "cuov"), ("CPPWRF_GRAPHS", 0, "graphs"),
    ("CPPWRF_COLUMN_BLOCK", "16x1", "colb"), ("CPPWRF_KF_COLUMN_BLOCK", "8x1", "kfcolb")) for n in _P4]
_ARMS += [(n, "CPPWRF_HALO_OVERLAP", 0, "halov", "2x2") for n in _P4]
_ARMS += [("real_p4_r8_fp64_cuda_1h", "CPPWRF_LW_GPOINT_PAD", 16, "lwpad")]
_ARMS += [("real_aer1_r8_fp64_cuda_1h", "CPPWRF_SW_GPOINT_PAD", 16, "swpad"),
          ("real_aer1_fp32_cpu_1h", "CPPWRF_SW_GPOINT_PAD", 0, "swpad"),
          ("real_aer1_fp32_cpu_1h", ("CPPWRF_SW_GATHER", "CPPWRF_SW_GPOINT_PAD"), 0, "swold")]

CASES, DATA = [], {}
for _n, _env, _v, _sfx, *_lay in _ARMS:
    _c = _BASE[_n]
    _name, _key = (_id_name(_n), "cuda_sp_id") if _c[1] == "cpu_sp" else (_n, _c[1])
    _tiles = [f"run.tiles={_lay[0]}"] if _lay else []
    _name += f"_t{_lay[0]}" if _lay else ""
    _envs = [f"suite.env={e}={_v}" for e in (_env if isinstance(_env, tuple) else (_env,))]
    CASES.append((f"{_name}_{_sfx}{_v}", _key, _c[2], list(_c[3]) + _tiles + _envs, _c[4],
                  _c[5], dict(_c[6])))
    DATA[f"{_name}_{_sfx}{_v}"] = _BASE_DATA[_n]
