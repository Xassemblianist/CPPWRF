# SPDX-License-Identifier: GPL-3.0-or-later
"""PBL parent, LES nests: bl_pbl_physics differing between domains (d01's scheme or 0, check_a_mundo), as WRF's
test/em_real/namelist.input.pbl-les (bl_pbl_physics = 1, 0, 0 with diff_opt 2 and km_opt 4, 3, 3). A domain without a
PBL scheme mixes vertically through diff_opt 2's vertical_diffusion_2 (the surface layer's fluxes at the bottom) with
the 3-D Smagorinsky (km_opt 3) or 1.5-order TKE (km_opt 2) coefficients; no PBL field crosses the nest boundary.

- PLK2N3 / PLK2N3R: N3 (d02 5 km) with YSU on d01 and no PBL on d02, diff_opt 2 on both, km_opt 4, 2 (the nest's
  1.5-order TKE, which WRF neither interpolates nor feeds back), no cumulus; 3 parent steps / 1 h, PLK2N3R restarted
  at 30 min.
- PLN3: PLK2N3 with km_opt 4, 3 (3-D Smagorinsky on the 5 km nest), 3 parent steps only: WRF itself blows up there
  later (segmentation fault within the hour in real*4, as KM3 on 15 km).
- PLT3 / PLT3R: N3T (d03 1.67 km inside d02 5 km inside d01 15 km) with bl_pbl_physics 1, 0, 0, cu_physics 1, 0, 0,
  diff_opt 2 and km_opt 4, 2, 2; 3 parent steps / 1 h, PLT3R restarted at 30 min.
- PLT3S: PLT3 with km_opt 4, 3, 3 (WRF's namelist.input.pbl-les layout), 3 parent steps; PLT3B: bl_pbl_physics 1, 1, 0
  (an LES nest of a PBL nest), cu_physics 1, 1, 0, km_opt 4, 4, 3, 3 parent steps. With km_opt 3 on these 5 km /
  1.67 km nests WRF itself blows up within the hour (segmentation fault), as KM3 on 15 km.
- PLK2N3 (and R), PLN3 in FP32 against WRF real*4 (the N3 real*4 inputs of run_N3_cpu_sp, base_PLR4).

References: wrfref (tag pblles, tests/verify/refs/pblles_refs.txt), WRF-4.8.0-r8 / real*4, data pblles_data.tar.

CASES: see tests/verify/cases/__init__.py."""
from cases.common import WR  # noqa: F401

_D = "2026-10-12_00:00:00"
_V = ("U", "V", "W", "THM", "QV", "QCLOUD", "QRAIN", "HFX", "LH", "UST", "PBLH", "T2", "RAINNC")
_D2 = ("d01", "d02")
_D3 = ("d01", "d02", "d03")
_N3S = ["run.run_time=180"]
_N3TS = ["run.run_time=180", "output.out_interval=1", "output.diag_interval=1", "d02.out_interval=3",
         "d02.diag_interval=3", "d03.out_interval=9", "d03.diag_interval=9"]
# the nest without PBL scheme (diff_opt 2 on every domain, d01's km_opt 4)
_PLN3 = ["phys.cu_physics=0", "dyn.diff_opt=2", "d02.phys_bl_pbl_physics=0", "d02.km_opt=3"]
_PLK2N3 = ["phys.cu_physics=0", "dyn.diff_opt=2", "d02.phys_bl_pbl_physics=0", "d02.km_opt=2"]
_PLT3 = ["dyn.diff_opt=2", "d02.phys_cu_physics=0", "d03.phys_cu_physics=0", "d02.phys_bl_pbl_physics=0",
         "d03.phys_bl_pbl_physics=0", "d02.km_opt=2", "d03.km_opt=2"]
_PLT3S = _PLT3[:-2] + ["d02.km_opt=3", "d03.km_opt=3"]
_PLT3B = ["dyn.diff_opt=2", "d03.phys_cu_physics=0", "d03.phys_bl_pbl_physics=0", "d03.km_opt=3"]


def _dir(run, steps):
    d = f"{WR}/run_{run}" + ("/steps" if steps else "")
    return ["real.dir=" + d, "phys.table_dir=" + d]


def _refs(run, steps, doms):
    return {d: f"{WR}/run_{run}" + ("/steps" if steps else "") + f"/wrfout_{d}_{_D}" for d in doms}


def _tol(doms):
    return {f"{d}.{x}": 0.0 for d in doms for x in _V}


def _two(tag, run, opts, binary="cpu_dp", prec="r8_fp64"):
    """3 parent steps, 1 h and 1 h restarted at 30 min of an N3 variant."""
    return [
        (f"real_{tag}_{prec}_cpu", binary, "configs/real_n3_steps.ini", _dir(run, True) + opts + _N3S,
         _refs(run, True, _D2), 180, _tol(_D2)),
        (f"real_{tag}_{prec}_cpu_1h", binary, "configs/real_n3.ini", _dir(run, False) + opts,
         _refs(run, False, _D2), 3600, _tol(_D2)),
        (f"real_{tag}r_{prec}_cpu_1h", binary, "configs/real_n3.ini", _dir(run, False) + opts + ["suite.restart_at=1800"],
         _refs(run, False, _D2), 3600, _tol(_D2)),
    ]


def _three(tag, run, opts, restart):
    c = [
        (f"real_{tag}_r8_fp64_cpu", "cpu_dp", "configs/real_n3t_r8.ini", _dir(run, True) + opts + _N3TS,
         _refs(run, True, _D3), 180, _tol(_D3)),
        (f"real_{tag}_r8_fp64_cpu_1h", "cpu_dp", "configs/real_n3t_r8.ini", _dir(run, False) + opts,
         _refs(run, False, _D3), 3600, _tol(_D3)),
    ]
    if restart:
        c.append((f"real_{tag}r_r8_fp64_cpu_1h", "cpu_dp", "configs/real_n3t_r8.ini",
                  _dir(run, False) + opts + ["suite.restart_at=1800"], _refs(run, False, _D3), 3600, _tol(_D3)))
    return c



def _steps3(tag, run, opts):
    """3 parent steps of an N3T variant (run_NAME: a 3-minute WRF run with history every minute on every domain)."""
    return [(f"real_{tag}_r8_fp64_cpu", "cpu_dp", "configs/real_n3t_r8.ini", _dir(run, False) + opts + _N3TS,
             _refs(run, False, _D3), 180, _tol(_D3))]


def _steps_only(tag, run, opts, binary, prec):
    """3 parent steps of an N3 variant (run_NAME: a 3-minute WRF run with history every minute, or its steps/)."""
    return [(f"real_{tag}_{prec}_cpu", binary, "configs/real_n3_steps.ini", ["real.dir=" + run, "phys.table_dir=" + run]
             + opts + _N3S, {d: f"{run}/wrfout_{d}_{_D}" for d in _D2}, 180, _tol(_D2))]


CASES = (_two("plk2n3", "PLK2N3_r8", _PLK2N3) + _steps_only("pln3", f"{WR}/run_PLN3_r8", _PLN3, "cpu_dp", "r8_fp64")
         + _three("plt3", "PLT3_r8", _PLT3, True) + _steps3("plt3s", "PLT3S_r8", _PLT3S)
         + _steps3("plt3b", "PLT3B_r8", _PLT3B))
# FP32 against WRF real*4 (run_*_r4: the N3 real*4 inputs of run_N3_cpu_sp, base_PLR4)
CASES += (_two("plk2n3", "PLK2N3_r4", _PLK2N3, "cpu_sp", "fp32")
          + _steps_only("pln3", f"{WR}/run_PLN3_r4", _PLN3, "cpu_sp", "fp32"))
# CUDA FP64 twins (tolerance 0) of the CPU FP64 cases
CASES += [(c[0].replace("_fp64_cpu", "_fp64_cuda"), "cuda_dp") + tuple(c[2:]) for c in list(CASES) if c[1] == "cpu_dp"]

STATUS = [
    ('PLK2N3', 'N3 with YSU on d01 and no PBL scheme on d02 (LES nest: diff_opt 2, km_opt 4, 2, the nest\'s '
               '1.5-order TKE); restarted at 30 min (PLK2N3R)', '1 h'),
    ('PLN3', 'PLK2N3 with km_opt 4, 3 (3-D Smagorinsky on the 5 km nest; WRF blows up later)', '3 parent steps'),
    ('PLT3', 'N3T with bl_pbl_physics 1, 0, 0, cu_physics 1, 0, 0, diff_opt 2, km_opt 4, 2, 2; restarted at 30 min '
             '(PLT3R)', '1 h'),
    ('PLT3S / PLT3B', 'PLT3 with km_opt 4, 3, 3 (WRF\'s namelist.input.pbl-les layout) / N3T with bl_pbl_physics 1, 1, '
                      '0, km_opt 4, 4, 3 (WRF blows up later with km_opt 3 on these nests)', '3 parent steps'),
]

DATA = {c[0]: "pblles_data.tar" for c in CASES}
