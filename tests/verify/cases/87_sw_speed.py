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

Surface SW outputs (WRF Registry restart-only, never in stock wrfout): SWDDIR, SWDDIF, SWDDIRC, SWVISDIR, SWVISDIF,
SWNIRDIR, SWNIRDIF, SWDDNI, SWDDNIC, DIFFUSE_FRAC. Every arm requires all ten in its compared streams
(suite.require_vars): arms whose WRF data tar carries wrfrst (FP64 ICL3, SWI1, AER1, AER2, AER2S, AER3, M28 at 06:30
UTC; SR1 at 02:30 and 05:00 UTC) compare wrfrst directly against WRF (suite.wrfrst); arms whose WRF data tar carries
wrfout only (all cuda_sp_id arms, FP64 ICL2, P4, L90NMPBL) compare wrfout against WRF and wrfrst against the same run
without the switches (suite.env_wrfrst). Daylight SR1 / OPB (slope_rad=1: DIFFUSE_FRAC) and L90NMPBL / X4L (Noah-MP:
SWDDIR / SWDDIF) also feed surface SW outputs directly into wrfout.

Arms. Daylight (06 UTC: 52_aerrad.py's ICL3, ICL2, SWI1, AER1, AER2, AER2S, M28, AER3): in both builds ICL3 (icloud 3)
with both switches, with each alone, with CPPWRF_DEVICE_MEMORY_MIB=512 (several column chunks of the smaller layout)
and with CPPWRF_MCICA_PAR=0; ICL2, SWI1 (swint_opt 1: SWDDIR / SWDDNI / SWDDIF and swint state in wrfrst), AER1 / AER2
(aer_opt 1 / 2: the aerosol arrays, kSwSfcDir only) with both; FP64 AER2S (aer_opt 2 RH-dependent), M28 (mp_physics 28,
aer_opt 0: kSwReuse with iceflag 5 snow optics) and AER3 (aer_opt 3) with both. The g-point kernel's forms: the FP64
build's default is KSwGpoint without launch padding, the FP32 identity build's KSwGpointGather with 16 KB: ICL3 with
both and CPPWRF_SW_GATHER=1 (FP64 gathers), CPPWRF_SW_GPOINT_PAD=16 (FP64 padding), CPPWRF_SW_GATHER=0 (FP32 identity
KSwGpoint, padded) and CPPWRF_SW_GPOINT_PAD=0 (FP32 identity gathers unpadded). 2 x 2 tiles in daylight: FP64 ICL3 and
FP32 identity SWI1. Sunrise / terminator (00 UTC across sunrise into daylight, mixed day/night and grazing sun): FP64
SR1 (5 h, slope_rad 1 + topo_shading 1, wrfrst at 02:30 and 05:00 UTC); FP32 identity OPA (6 h, cldovrlp 4 + idcor 1:
daylight SW mcalpha after smaller ccdd / cfdd), OPB (6 h, cldovrlp 3 + slope_rad 1 + topo_shading 1) and X4L (6 h,
Noah-MP). Above 48 layers in daylight: FP64 L90NMPBL (74_levels.py: 89 layers at 06 UTC daylight with Noah-MP; no WRF
real*4 >48-layer ref exists). Night columns (00 UTC, 1 h): P4 with both in both builds. No existing WRF daylight ref
runs cldovrlp 5 (69_coverage.py OVL5 and 88_fp32_options.py MYO2 are 00 UTC 1 h night runs) or FP64 cldovrlp 4;
daylight cldovrlp 4 / 5 in both FP64 and FP32 are covered on GPU by tests/unit/test_sw_batch_speed.cpp.

CASES: NAME[_tLAYOUT]_SFX with SFX swsr1 (both switches), swsf1 (CPPWRF_SW_SFCDIR), swru1 (CPPWRF_SW_REUSE),
swsrg1 / swsrg0 (both, CPPWRF_SW_GATHER=1 / 0), swsrp16 / swsrp0 (both, CPPWRF_SW_GPOINT_PAD=16 / 0), swsrm512 (both,
CPPWRF_DEVICE_MEMORY_MIB=512), swsrmp0 (both, CPPWRF_MCICA_PAR=0); a cpu_sp NAME gives its cuda_sp_id case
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


_G = [_load(n) for n in ("20_p2_p4.py", "49_terrain.py", "52_aerrad.py", "74_levels.py", "88_fp32_options.py")]
_BASE = {c[0]: c for g in _G for c in g.CASES}
_BASE_DATA = {n: t for g in _G for n, t in getattr(g, "DATA", {}).items()}


def _id_name(n):  # cases/__init__.py's cuda_sp_id name of a cpu_sp case
    return n.replace("_cpu", "_cuda_id", 1) if "_cpu" in n else n + "_cuda_id"


_SW_SFC_VARS = ("SWDDIR", "SWDDIF", "SWDDIRC", "SWVISDIR", "SWVISDIF",
                "SWNIRDIR", "SWNIRDIF", "SWDDNI", "SWDDNIC", "DIFFUSE_FRAC")
_REQ_SW_SFC = "suite.require_vars=" + ",".join(_SW_SFC_VARS)

# WRF reference runs whose data tars carry wrfrst files: (restart.interval, restart.end or None)
_WRF_RST = {
    "real_icl3_r8_fp64_cuda_1h": (1800, 1800),
    "real_swi1_r8_fp64_cuda_1h": (1800, 1800),
    "real_aer1_r8_fp64_cuda_1h": (1800, 1800),
    "real_aer2_r8_fp64_cuda_1h": (1800, 1800),
    "real_aer2s_r8_fp64_cuda_1h": (1800, 1800),
    "real_aer3_r8d8_fp64_cuda_1h": (1800, 1800),
    "real_m28_r8d8_fp64_cuda_1h": (1800, 1800),
    "real_sr1_r8_fp64_cuda_5h": (9000, None),  # wrfrst at 02:30 (night) and 05:00 (daylight) UTC
}

_SR = (("CPPWRF_SW_SFCDIR", 1), ("CPPWRF_SW_REUSE", 1))
_FORMS = {"swsr1": _SR, "swsf1": (("CPPWRF_SW_SFCDIR", 1),), "swru1": (("CPPWRF_SW_REUSE", 1),),
          "swsrg1": _SR + (("CPPWRF_SW_GATHER", 1),), "swsrg0": _SR + (("CPPWRF_SW_GATHER", 0),),
          "swsrp16": _SR + (("CPPWRF_SW_GPOINT_PAD", 16),), "swsrp0": _SR + (("CPPWRF_SW_GPOINT_PAD", 0),),
          "swsrm512": _SR + (("CPPWRF_DEVICE_MEMORY_MIB", 512),),
          "swsrmp0": _SR + (("CPPWRF_MCICA_PAR", 0),)}
_DP = "r8_fp64_cuda_1h"
_ID = "fp32_cpu_1h"  # a cpu_sp base: its cuda_sp_id case
# (base case, suffix[, tiles layout])
_ARMS = []
for _b in (_DP, _ID):
    _ARMS += [(f"real_icl3_{_b}", s) for s in ("swsr1", "swsf1", "swru1", "swsrm512", "swsrmp0")]
    _ARMS += [(f"real_{t}_{_b}", "swsr1") for t in ("icl2", "swi1", "aer1", "aer2", "p4")]
_ARMS += [(f"real_aer2s_{_DP}", "swsr1"), ("real_m28_r8d8_fp64_cuda_1h", "swsr1"),
          ("real_aer3_r8d8_fp64_cuda_1h", "swsr1")]
_ARMS += [(f"real_icl3_{_DP}", s) for s in ("swsrg1", "swsrp16")]
_ARMS += [(f"real_icl3_{_ID}", s) for s in ("swsrg0", "swsrp0")]
_ARMS += [(f"real_icl3_{_DP}", "swsr1", "2x2"), (f"real_swi1_{_ID}", "swsr1", "2x2")]
# Daylight >48 layers (89 layers at 06 UTC + Noah-MP), daylight sunrise/terminator + slope_rad / Noah-MP / cldovrlp 4
_ARMS += [
    ("real_l90nmpbl_r8_fp64_cuda_10m", "swsr1"),
    ("real_sr1_r8_fp64_cuda_5h", "swsr1"),
    ("real_opa_fp32_cpu_6h", "swsr1"),
    ("real_opb_fp32_cpu_6h", "swsr1"),
    ("real_x4l_fp32_cpu_6h", "swsr1"),
]

CASES, DATA = [], {}
for _n, _sfx, *_lay in _ARMS:
    _c = _BASE[_n]
    _name, _key = (_id_name(_n), "cuda_sp_id") if _c[1] == "cpu_sp" else (_n, _c[1])
    assert _key in ("cuda_dp", "cuda_sp_id"), _n
    _tiles = [f"run.tiles={_lay[0]}"] if _lay else []
    _name += (f"_t{_lay[0]}" if _lay else "") + f"_{_sfx}"
    _envs = [f"suite.env={e}={v}" for e, v in _FORMS[_sfx]]
    if _n in _WRF_RST:
        _iv, _end = _WRF_RST[_n]
        _rst = [f"restart.interval={_iv}"] + ([f"restart.end={_end}"] if _end is not None else []) + ["suite.wrfrst"]
    else:
        _iv = 1800 if _c[5] == 3600 else int(_c[5])
        _rst = [f"restart.interval={_iv}", f"restart.end={_iv}", "suite.env_wrfrst"]
    _tol = dict(_c[6], **{v: 0.0 for v in _SW_SFC_VARS})
    CASES.append((_name, _key, _c[2], list(_c[3]) + _tiles + _envs + _rst + [_REQ_SW_SFC], _c[4], _c[5], _tol))
    DATA[_name] = _BASE_DATA[_n]
