# SPDX-License-Identifier: GPL-3.0-or-later
"""Digital filter initialisation
(&dfi_control dfi_opt, main/module_wrf_top.F wrf_dfi, share/dfi.F; src/cases/dfi.cpp): P4 (WSM6, Kain-Fritsch, RRTMG,
YSU, Noah) started from the filtered state, each against its WRF v4.8.0 run (wrfref workflow of
Xassemblianist/cppwrf-data, tags dfir8-20261202T1709Z and dfir4-20261202T1708Z: run_P4_r8's inputs; the real*4 runs on
run_P4_cpu_sp's, with the r4 build's RRTMG tables, directory base_P4R4), the Dolph filter (dfi_nfilter = 7) with a
cutoff of 3600 s, history every 10 min:
  DFI3: TDFI, backward to 23:40 the day before, forward from 23:50 to 00:10, then the 1 h forecast from 00:00;
  DFI2: DDFI, backward to 23:50, forward from 23:50 to 00:10, then the forecast from 00:00;
  DFL (dfi_opt 1) is refused: its forecast starts half the forward window late with WRF's clock quirks (start_domain's
        gmt of that time, XTIME and the radiation's xtime from the start after the boundary file's input_wrf), the
        history's START_DATE and km_opt_dfi / diff_opt_dfi, which are not ported (WRF references DFI1_r8 / DFI1_r4
        exist in the wrfref assets of the tags above);
  DFI3R: DFI3 with wrfrst at 30 min (WRF's DFI restart fields: the forward stage's accumulations, the saved surface
         fields, DFI_RH), resumed from it (a restart runs no DFI: check_a_mundo).
FP64 only: the FP32 build refuses dfi.opt (its filtered state differs from WRF real*4's already in the first frame;
the real*4 references DFI2_r4, DFI3_r4, DFI3R_r4 stay in dfi_data.tar).

CASES: see tests/verify/cases/__init__.py."""
from cases.common import WR  # noqa: F401

_D = "2026-10-12_00:00:00"
_T = {"U": 0.0, "V": 0.0, "W": 0.0, "PH": 0.0, "THM": 0.0, "QV": 0.0, "MU": 0.0, "QCLOUD": 0.0, "QRAIN": 0.0,
      "QICE": 0.0, "TSK": 0.0, "HFX": 0.0, "T2": 0.0, "RAINC": 0.0, "RAINNC": 0.0}
_1H = ["run.run_time=3600", "output.out_interval=10", "output.diag_interval=10"]
_CFG = "configs/real_p4_r8.ini"
# (tag, the reference's directory name, the forecast's first file, its last frame [s], the [dfi] keys)
_DFI = {
    "dfi3": ("DFI3", _D, 3600, ["dfi.opt=3", "dfi.bckstop=2026-10-11_23:40:00", "dfi.fwdstop=2026-10-12_00:10:00"]),
    "dfi2": ("DFI2", _D, 3600, ["dfi.opt=2", "dfi.bckstop=2026-10-11_23:50:00", "dfi.fwdstop=2026-10-12_00:10:00"]),
}
_COMMON = ["dfi.nfilter=7", "dfi.cutoff_seconds=3600"]

CASES = []
for _tag, (_dir, _first, _t, _keys) in _DFI.items():
    for _kind, _fl, _suffix in (("cpu_dp", "r8", "_r8_fp64_cpu_1h"), ("cuda_dp", "r8", "_r8_fp64_cuda_1h")):
        _run = f"{WR}/run_{_dir}_{_fl}"
        CASES.append((f"real_{_tag}{_suffix}", _kind, _CFG, [f"real.dir={_run}"] + _keys + _COMMON + _1H,
                      f"{_run}/wrfout_d01_{_first}", _t, _T))
# restart after the filtering: CPPWRF stops at 30 min, writes wrfrst (compared with WRF's) and resumes from it, against
# WRF's run in two parts (run.segment = 1800)
for _kind, _fl, _suffix in (("cpu_dp", "r8", "_r8_fp64_cpu_1h_rst"),):
    _run = f"{WR}/run_DFI3R_{_fl}"
    CASES.append((f"real_dfi3r{_suffix}", _kind, _CFG,
                  [f"real.dir={_run}"] + _DFI["dfi3"][3] + _COMMON + _1H + ["suite.restart_at=1800"],
                  f"{_run}/wrfout_d01_{_D}", 3600, _T))

# microphysics alone (WSM6; cumulus, PBL, surface layer, LSM and radiation off): MP6N without and DFI3MP with TDFI
# (DFI3's windows), against WRF runs of that namelist (wrfref tag rev173-20261204T0450Z, flavor r8, from run_P4_r8's
# inputs; data rev173_data.tar). phy_init's RAINNCV / SNOWNCV / GRAUPELNCV and mp_init's RAINNC / SNOWNC / GRAUPELNC
# resets at the forecast's start run without column physics too (start_em.F calls phy_init at every stage but the
# backward one)
_NOPHYS = ["phys.cu_physics=0", "phys.bl_pbl_physics=0", "phys.sf_sfclay_physics=0", "phys.sf_surface_physics=0",
           "phys.ra_lw_physics=0", "phys.ra_sw_physics=0"]
_MP = []
for _n, _keys in (("MP6N", []), ("DFI3MP", _DFI["dfi3"][3] + _COMMON)):
    _run = f"{WR}/run_{_n}_r8"
    for _kind, _suffix in (("cpu_dp", "_r8_fp64_cpu_1h"), ("cuda_dp", "_r8_fp64_cuda_1h")):
        _MP.append((f"real_{_n.lower()}{_suffix}", _kind, _CFG, [f"real.dir={_run}"] + _NOPHYS + _keys + _1H,
                    f"{_run}/wrfout_d01_{_D}", 3600, _T))
CASES += _MP

STATUS = [
    ("DFI3", "P4 + TDFI (dfi_opt 3, Dolph filter; backward 20 min, forward 20 min); restarted at 30 min (DFI3R)", "1 h"),
    ("DFI2", "P4 + DDFI (dfi_opt 2, Dolph filter; backward 10 min, forward 20 min)", "1 h"),
    ("MP6N / DFI3MP", "P4's WSM6 alone (no cumulus, PBL, surface layer, LSM, radiation); DFI3MP with DFI3's TDFI", "1 h"),
]

DATA = {c[0]: "rev173_data.tar" if c in _MP else "dfi_data.tar" for c in CASES}
