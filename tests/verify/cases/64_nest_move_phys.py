# SPDX-License-Identifier: GPL-3.0-or-later
"""Moving nests with WRF's CONUS and tropical physics suites (src/cases/real_physics.cpp phy_init_moved) against WRF
v4.8.0 dmpar (one MPI rank) built with "preset moves" (configure nesting 2, -DMOVE_NESTS), -r8 -fdefault-double-8
(the wrfref flavor r8d8dmmove; references tests/verify/refs/movephys_refs.txt, data movephys_data.tar), at tolerance
0 on both domains, with MV1's four moves of d02 (one parent cell at 1 min (+1, 0), 2 min (0, +1), 20 min (-1, -1) and
40 min (+1, -1)):
- MNC: N3 (d02 at (40, 30) of d01, ratio 3) with the CONUS suite (Thompson, Tiedtke, MYJ / Eta, Noah, RRTMG) and
  gwd_opt 1 on d01: the new points' phy_init with Thompson (no init without start_of_simulation), Tiedtke
  (tiedtkeinit), MYJ (myjsfcinit, myjpblinit) and Eta's U10E / V10E;
- MNT: N3 with the tropical suite (WSM6, New Tiedtke, YSU, sfclayrev, Noah, RRTMG): ntiedtkeinit;
3 parent steps with history every step (the first two moves) and 1 h, on the CPU and in CUDA FP64. FP64 only: the
FP32 build refuses these schemes on a moving nest (no real*4 reference).

CASES: see tests/verify/cases/__init__.py."""
from cases.common import WR  # noqa: F401

_D = "2026-10-12_00:00:00"
_DOMS = ("d01", "d02")
_MV1 = ["domains.num_moves=4", "domains.move_id=2,2,2,2", "domains.move_interval=1,2,20,40",
        "domains.move_cd_x=1,0,-1,1", "domains.move_cd_y=0,1,-1,-1"]
_CONUS = ["phys.mp_physics=8", "moist.species=qv,qc,qr,qi,qs,qg,qni,qnr", "phys.cu_physics=6", "phys.bl_pbl_physics=2",
          "phys.sf_sfclay_physics=2", "dyn.gwd_opt=1", "d02.gwd_opt=0"]
_TROP = ["phys.cu_physics=16"]
_BASE = ("U", "V", "W", "PH", "MU", "THM", "QV", "QCLOUD", "QRAIN", "HGT", "XLAT", "XLONG", "TSK", "HFX", "UST",
         "RAINC", "RAINNC", "RTHCUTEN")
_TOLC = {f"{d}.{x}": 0.0 for d in _DOMS for x in _BASE + ("QICE", "QNICE", "QNRAIN", "TKE_PBL", "U10E")}
_TOLT = {f"{d}.{x}": 0.0 for d in _DOMS for x in _BASE + ("QICE", "QSNOW", "QGRAUP")}


def _steps(run, sets):
    return ["real.dir=" + f"{WR}/{run}/steps", "phys.table_dir=" + f"{WR}/{run}/steps"] + sets + _MV1


def _hour(run, sets):
    return ["real.dir=" + f"{WR}/{run}", "phys.table_dir=" + f"{WR}/{run}"] + sets + _MV1


def _refs(path, date=_D):
    return {d: f"{path}/wrfout_{d}_{date}" for d in _DOMS}


CASES = []
for _tag, _sets, _tol in (("mnc", _CONUS, _TOLC), ("mnt", _TROP, _TOLT)):
    _run = f"run_{_tag.upper()}_r8"
    CASES += [
        *[(f"real_{_tag}_r8_fp64_{b}", f"{b}_dp", "configs/real_n3_steps.ini", _steps(_run, _sets),
           _refs(f"{WR}/{_run}/steps"), 180, _tol) for b in ("cpu", "cuda")],
        *[(f"real_{_tag}_r8_fp64_{b}_1h", f"{b}_dp", "configs/real_n3.ini", _hour(_run, _sets),
           _refs(f"{WR}/{_run}"), 3600, _tol) for b in ("cpu", "cuda")],
    ]

STATUS = [
    ('MNC', "MV1's four moves of d02 on N3 with WRF's CONUS suite (Thompson, Tiedtke, MYJ / Eta, Noah, RRTMG; "
            "gwd_opt 1 on d01; WRF dmpar with one MPI rank built with preset moves, -r8 -fdefault-double-8): both "
            "domains (3 parent steps and 1 h)", '1 h'),
    ('MNT', "MV1's four moves of d02 on N3 with WRF's tropical suite (WSM6, New Tiedtke, YSU, sfclayrev, Noah, "
            "RRTMG; WRF dmpar with one MPI rank built with preset moves, -r8 -fdefault-double-8): both domains "
            "(3 parent steps and 1 h)", '1 h'),
]

# the data tars (tests/verify/vm_data.txt) each case reads, in that file's order
DATA = {c[0]: 'movephys_data.tar' for c in CASES}
