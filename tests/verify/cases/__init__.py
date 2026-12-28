# SPDX-License-Identifier: GPL-3.0-or-later
"""The cases of tests/verify/wrf_suite.py, one file per group: NN_<group>.py (loaded in the order of their names, so
the case order is fixed; a new group takes a free number) defines CASES, a list of
  (name, binary key, config, extra --set, WRF wrfout, time [s], {var: max rel L2 (whole domain)})
(binary key cpu_dp, cpu_sp (the CPU FP32 build, against WRF real*4 references; each also derived as a cuda_sp_id case,
below), cuda_dp or cuda (the fast CUDA FP32 build, -DCPPWRF_CUDA_FP32_IDENTITY=OFF); WRF wrfout: a file, or
{domain: file} for nests; tolerances all 0.0: compared
exactly in every variable of the wrfout file, the list names the variables that matter most for the case). A config
"dropin:<WRF run directory>" runs tools/cppwrf-wrf in a copy of that directory instead (wrf_suite.dropin_spec).
A group file may define STATUS, its rows of docs/STATUS.md's table of the CPU FP64 cases (wrf_suite.py
--status-table), and DATA, the data tars (tests/verify/vm_data.txt) each case reads, {name: "TAR,TAR"} in
vm_data.txt's order (tests/verify/case_data.py derives and checks them; tools/colab/colab_suite.sh --cases fetches
only those). restarts.py defines RESTARTS, the restart checks, and DATA for wrf_suite.py's special checks (Straka, the
restart checks). A group with drop-in cases defines DROPIN_LIKE, {drop-in case: the suite case of the same physics and
domains}, and where the drop-in's namelist.input has options that case does not, DROPIN_SETS, {drop-in case:
[section.key=value]} (tools/verified_combos.py, tools/verified_options.py: the tables of what each build has run;
wrf_suite.py checks the list against the run's translated configuration). Case names are unique."""
import glob
import importlib.util
import os
import re
import sys

_DIR = os.path.dirname(os.path.abspath(__file__))
if os.path.dirname(_DIR) not in sys.path:  # the group files import cases.common
    sys.path.insert(0, os.path.dirname(_DIR))


def _load(path):
    spec = importlib.util.spec_from_file_location(f"cases._{os.path.basename(path)[:-3]}", path)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


GROUPS = [_load(p) for p in sorted(glob.glob(os.path.join(_DIR, "[0-9][0-9]_*.py")))]
CASES = [c for g in GROUPS for c in g.CASES]
STATUS = [r for g in GROUPS for r in getattr(g, "STATUS", [])]
_dup = sorted({c[0] for c in CASES if [x[0] for x in CASES].count(c[0]) > 1})
if _dup:
    raise SystemExit(f"tests/verify/cases: case names defined twice: {', '.join(_dup)}")
from cases.restarts import RESTARTS  # noqa: E402,F401
import cases.restarts as _restarts  # noqa: E402
# the data tars each case and special check reads ("TAR,TAR" in tests/verify/vm_data.txt's order)
DATA = {n: t for g in GROUPS + [_restarts] for n, t in getattr(g, "DATA", {}).items()}
# The default CUDA FP32 identity build (CMake CPPWRF_CUDA_FP32_IDENTITY=ON by default; wrf_suite.py --cuda-sp-id):
# every cpu_sp case again on the GPU (key cuda_sp_id), against the same WRF real*4 reference at tolerance 0;
# real_p1_fp32_cpu -> real_p1_fp32_cuda_id. Its data are the cpu_sp case's.


def _id_name(n):
    return n.replace("_cpu", "_cuda_id", 1) if "_cpu" in n else n + "_cuda_id"


_ID = [(_id_name(c[0]), "cuda_sp_id") + tuple(c[2:]) for c in CASES if c[1] == "cpu_sp"]
CASES += _ID
DATA.update({_id_name(c[0]): DATA[c[0]] for c in CASES if c[1] == "cpu_sp" and c[0] in DATA})
# CUDA FP64 twins of CPU restart cases (key cuda_dp, the same configuration, overrides, reference and variables,
# tolerance 0): the schemes whose restart was proven on the CPU only (WSM3, WSM5, Grell-3D, MSKF, QNSE and EDKF,
# BouLac, Shin-Hong, gwd_opt 3, sst_skin / tmn_update, topo_wind, slope_rad / topo_shading, icloud 3, swint_opt 1,
# aer_opt 1, lightning, the Noah-MP option cases, surface analysis nudging); real_x_r8_fp64_cpu_1h_rst -> real_x_r8_fp64_cuda_1h_rst
_RESTART_GPU_TWINS = (
    "real_p4w3_r8_fp64_cpu_1h_rst", "real_p4w5_r8_fp64_cpu_1h_rst", "real_p8g3_r8_fp64_cpu_1h_rst",
    "real_m4_r8_fp64_cpu_1h_rst", "real_q4_r8_fp64_cpu_1h_rst", "real_q4m_r8_fp64_cpu_1h_rst",
    "real_bl1_r8_fp64_cpu_1h_rst", "real_shr_r8_fp64_cpu_1h_rst", "real_gsr_r8_fp64_cpu_1h_rst",
    "real_skvr_r8_fp64_cpu_6h_rst", "real_skn_r8_fp64_cpu_1h_rst", "real_tw1_r8_fp64_cpu_1h_rst",
    "real_tw2_r8_fp64_cpu_1h_rst", "real_sr1_r8_fp64_cpu_5h_rst", "real_sr1_r8_fp64_cpu_5h_nrst",
    "real_icl3_r8_fp64_cpu_1h_rst", "real_swi1_r8_fp64_cpu_1h_rst", "real_aer1_r8_fp64_cpu_1h_rst",
    "real_ltn2_r8_fp64_cpu_1h_rst", "real_ndv2_r8_fp64_cpu_1h_rst", "real_ndv5_r8_fp64_cpu_1h_rst",
    "real_nrun1_r8_fp64_cpu_1h_rst", "real_nwet1_r8_fp64_cpu_1h_rst", "real_sf1_r8_fp64_cpu_1h_rst",
    # option-level restart fields restarted on the CPU only: the aerosol optical depths (aer_opt 2: AER2, AER2S;
    # aer_opt 3: AER3, TAOD5503D), sst_skin with the NSST fields (NSTS), Noah-MP's wetland option (X4WET1), the
    # Pleim-Xiu LSM with pxlsm_modis_veg (PX1M), the FIS fields (FIS3) and auxhist3's output_diagnostics (A09)
    "real_aer2_r8_fp64_cpu_1h_rst", "real_aer2s_r8_fp64_cpu_1h_rst", "real_aer3_r8d8_fp64_cpu_1h_rst",
    "real_nsts_r8_fp64_cpu_1h_rst", "real_x4wet1_r8_fp64_cpu_6h_rst", "real_px1m_r8_fp64_cpu_1h_rst",
    "real_fis3_r8_fp64_cpu_1h_rst", "real_a09_r8_fp64_cpu_1h_rst")
_RT = [(c[0].replace("_fp64_cpu", "_fp64_cuda", 1), "cuda_dp") + tuple(c[2:]) for c in CASES
       if c[1] == "cpu_dp" and c[0] in _RESTART_GPU_TWINS]
if len(_RT) != len(_RESTART_GPU_TWINS) or {c[0] for c in _RT} & {c[0] for c in CASES}:
    raise SystemExit("tests/verify/cases: _RESTART_GPU_TWINS names a missing case or a twin defined already")
CASES += _RT
DATA.update({n.replace("_fp64_cpu", "_fp64_cuda", 1): DATA[n] for n in _RESTART_GPU_TWINS if n in DATA})


# GPU blind spots: wrf_suite.py --cuda-dp runs only the cuda_dp cases, so a configuration with only cpu_dp cases is
# never run on the GPU. Every case tag (_tag: real_<tag>_..., ideal_<case>, dropin_<case>) with a cpu_dp case needs a
# cuda_dp case of the same tag, unless it is listed here with the reason (a CPU-only feature, or a variant whose code
# the GPU suite runs through another tag's case). tests/verify/selftest.py fails on a tag missing from both;
# wrf_suite.py --cuda-dp prints them.
NO_GPU_TWIN = {
    "dropin_iev": "the drop-in run of IEVA's WRF directory: IEVA runs on the GPU in real_iev_r8_fp64_cuda_1h and the "
                  "drop-in path in the dropin_rsa_* / dropin_au1* cuda_dp cases",
    "dfi3r": "the restart after the digital filter initialisation (DFI3R); DFI3 has its cuda_dp case",
    "g9f2": "output metadata (global attributes) of A09's run; the A09 physics has its cuda_dp case",
    "g9f6c": "output metadata of N3 steps; N3 has its cuda_dp cases",
    "ievr": "IEVA restart check (IEVR against WRF restarted); IEV has its cuda_dp case",
    "m4c5": "MSKF with cudt 5, a variant of M4 (cuda_dp case real_m4_r8_fp64_cuda_1h)",
    "n3f1": "fed-back land use at the nest's start (host code at the nest's initialisation, the same on the GPU)",
    "ob1r": "observation nudging restart check (OB1R against WRF restarted); OB1 has its cuda_dp case",
    "p4bmj": "BMJ in P4, a variant of the BMJ cases with cuda_dp twins (P9BMJ)",
    "p9bmj5": "BMJ with cudt 5, a variant of P9BMJ (its cuda_dp case)",
    **{f"dropin_{t}": "alarms and files of the output streams, not run on the GPU: host code but for the BN2 kernel, which a stream "
                      "with files switches on (cases/model.cpp) as restart files do; the physics of P4, A09 and N3T20 "
                      "has cuda_dp cases" for t in ("p03b", "p03br", "p03bo", "p03bw", "p03d", "p03e", "p03er", "p03s", "p03sl",
                                                         "p03so", "p03z", "p03zr", "p03f", "p03fr", "p03h", "p03x", "p03xr", "p03xw", "p03xa", "p03xg", "p03xn", "p03xi",
                                                         "p03xv", "p03ya", "p03yar", "p03yg", "p03yi", "p03yir")},
    **{f"dropin_{t}": "the history alarm between two time steps or at every step (host code); the physics and the nest have "
                      "cuda_dp cases (real_iev_*, real_n2s1_*, real_n2s2_*)" for t in ("iev600", "n2s1", "n2s2")},
    "q1": "QNSE PBL; the GPU suite runs QNSE in Q4",
    "q1m": "QNSE with mfshconv 1; the GPU suite runs it in Q4M",
}


def _tag(name):
    """real_<tag>_...: <tag>; ideal_<case>_[r8_]fp64... / dropin_<case>_[r8_]fp64...: ideal_<case> / dropin_<case>
    (the idealized cases and the drop-in runs are tagged by their whole case name before the precision)."""
    if name.startswith("real_"):
        return name.split("_")[1] if name.count("_") >= 2 else None
    m = re.match(r"(ideal|dropin)_(.+?)_(?:r8d8_|r8_|r4_)?fp(?:64|32)", name)
    return f"{m[1]}_{m[2]}" if m else None


def gpu_twin_gaps(cases=None):
    """The case tags with a cpu_dp case and no cuda_dp case, not in NO_GPU_TWIN (sorted); and the NO_GPU_TWIN tags
    that have a cuda_dp case now or no case at all (stale entries)."""
    cases = CASES if cases is None else cases
    cpu = {_tag(c[0]) for c in cases if c[1] == "cpu_dp"} - {None}
    gpu = {_tag(c[0]) for c in cases if c[1] == "cuda_dp"} - {None}
    gaps = sorted(cpu - gpu - set(NO_GPU_TWIN))
    stale = sorted(t for t in NO_GPU_TWIN if t in gpu or t not in cpu)
    return gaps, stale
